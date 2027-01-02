/**************************************************************************/
/*  godot_physx_space_3d.cpp                                              */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/
/* Copyright (c) 2014-present Godot Engine contributors (see AUTHORS.md). */
/* Copyright (c) 2007-2014 Juan Linietsky, Ariel Manzur.                  */
/*                                                                        */
/* Permission is hereby granted, free of charge, to any person obtaining  */
/* a copy of this software and associated documentation files (the        */
/* "Software"), to deal in the Software without restriction, including    */
/* without limitation the rights to use, copy, modify, merge, publish,    */
/* distribute, sublicense, and/or sell copies of the Software, and to     */
/* permit persons to whom the Software is furnished to do so, subject to  */
/* the following conditions:                                              */
/*                                                                        */
/* The above copyright notice and this permission notice shall be         */
/* included in all copies or substantial portions of the Software.        */
/*                                                                        */
/* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,        */
/* EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF     */
/* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. */
/* IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY   */
/* CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,   */
/* TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE      */
/* SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.                 */
/**************************************************************************/

#include "godot_physx_space_3d.h"

#include "../godot_physx_conversions.h"
#include "../godot_physx_project_settings.h"
#include "../objects/godot_physx_area_3d.h"
#include "../objects/godot_physx_body_3d.h"
#include "../objects/godot_physx_cloth_3d.h"
#include "../objects/godot_physx_particle_fluid_3d.h"
#include "../objects/godot_physx_soft_body_3d.h"
#include "../shapes/godot_physx_shape_3d.h"
#include "godot_physx_direct_state_3d.h"

#include "core/error/error_macros.h"
#include "core/math/face3.h"
#include "core/math/geometry_3d.h"
#include "core/math/math_defs.h"
#include "core/object/object.h"
#include "core/object/worker_thread_pool.h"
#include "core/os/mutex.h"
#include "core/os/os.h"
#include "core/profiling/profiling.h"

#include <PxPhysicsAPI.h>

#include <utility>

using namespace physx;

namespace {

struct AreaPriorityCompare {
	_FORCE_INLINE_ bool operator()(const GodotPhysXArea3D *a, const GodotPhysXArea3D *b) const {
		return a->get_priority() < b->get_priority();
	}
};

_FORCE_INLINE_ GodotPhysXBody3D *actor_body(const PxActor *p_actor) {
	return p_actor ? static_cast<GodotPhysXBody3D *>(p_actor->userData) : nullptr;
}

_FORCE_INLINE_ int shape_index(const PxShape *p_shape) {
	return p_shape ? (int)reinterpret_cast<uintptr_t>(p_shape->userData) : 0;
}

// Only asymmetric dynamic pairs reach this callback. PhysX can run it on
// multiple workers. Read the simulation filter data, never scene objects.
// Zero inverse mass and inertia for this contact only, leaving the body's
// response to all other contacts in the same step intact.
class MaskContacts : public PxContactModifyCallback {
public:
	void onContactModify(PxContactModifyPair *p_pairs, PxU32 p_count) override {
		for (PxU32 i = 0; i < p_count; ++i) {
			PxContactModifyPair &pair = p_pairs[i];
			const PxFilterData a = pair.shape[0]->getSimulationFilterData();
			const PxFilterData b = pair.shape[1]->getSimulationFilterData();
			if (!(a.word1 & b.word0)) {
				pair.contacts.setInvMassScale0(0);
				pair.contacts.setInvInertiaScale0(0);
			}
			if (!(b.word1 & a.word0)) {
				pair.contacts.setInvMassScale1(0);
				pair.contacts.setInvInertiaScale1(0);
			}
		}
	}
};
MaskContacts g_mask_contacts;

// Godot collision layer/mask + opt-in contact notification. The scene's shader data is one PxU32: non-zero while
// Visible Collision Shapes wants every pair's contact points (see GodotPhysXSpace3D::set_max_debug_contacts()).
PxFilterFlags godot_physx_filter_shader(
		PxFilterObjectAttributes attributes0, PxFilterData filter_data0,
		PxFilterObjectAttributes attributes1, PxFilterData filter_data1,
		PxPairFlags &pair_flags, const void *p_constant_block, PxU32 p_constant_block_size) {
	// Godot collision layer/mask applies to triggers too.
	const bool collide =
			(filter_data0.word0 & filter_data1.word1) ||
			(filter_data1.word0 & filter_data0.word1);
	if (!collide) {
		return PxFilterFlag::eSUPPRESS;
	}

	if (PxFilterObjectIsTrigger(attributes0) || PxFilterObjectIsTrigger(attributes1)) {
		pair_flags = PxPairFlag::eTRIGGER_DEFAULT;
		return PxFilterFlag::eDEFAULT;
	}
	// The scene keeps kinematic-static and kinematic-kinematic pairs (for areas, which are kinematic); between
	// bodies they have nothing to solve, as PhysX's default would have it.
	const bool moves0 = PxGetFilterObjectType(attributes0) != PxFilterObjectType::eRIGID_STATIC && !PxFilterObjectIsKinematic(attributes0);
	const bool moves1 = PxGetFilterObjectType(attributes1) != PxFilterObjectType::eRIGID_STATIC && !PxFilterObjectIsKinematic(attributes1);
	if (!moves0 && !moves1) {
		return PxFilterFlag::eSUPPRESS;
	}

	pair_flags = PxPairFlag::eCONTACT_DEFAULT;
	// One-way response applies between rigid bodies only: cloth, soft volumes and particles collide as before.
	const bool rigid0 = PxGetFilterObjectType(attributes0) == PxFilterObjectType::eRIGID_STATIC || PxGetFilterObjectType(attributes0) == PxFilterObjectType::eRIGID_DYNAMIC;
	const bool rigid1 = PxGetFilterObjectType(attributes1) == PxFilterObjectType::eRIGID_STATIC || PxGetFilterObjectType(attributes1) == PxFilterObjectType::eRIGID_DYNAMIC;
	const bool responds0 = moves0 && (!rigid0 || !rigid1 || (filter_data0.word1 & filter_data1.word0));
	const bool responds1 = moves1 && (!rigid0 || !rigid1 || (filter_data1.word1 & filter_data0.word0));
	if (!responds0 && !responds1) {
		// A static or kinematic body alone scans the other layer. Keep notifications.
		pair_flags.clear(PxPairFlag::eSOLVE_CONTACT);
	} else if (moves0 && moves1 && responds0 != responds1) {
		pair_flags |= PxPairFlag::eMODIFY_CONTACTS;
	}
	const bool debug_contacts = p_constant_block_size >= sizeof(PxU32) && *static_cast<const PxU32 *>(p_constant_block) != 0;
	if (debug_contacts && rigid0 && rigid1) {
		pair_flags |= PxPairFlag::eNOTIFY_TOUCH_FOUND | PxPairFlag::eNOTIFY_TOUCH_PERSISTS | PxPairFlag::eNOTIFY_CONTACT_POINTS;
	}
	if ((filter_data0.word2 | filter_data1.word2) & GodotPhysXBody3D::FILTER_REPORTS_CONTACTS) {
		pair_flags |= PxPairFlag::eNOTIFY_TOUCH_FOUND |
				PxPairFlag::eNOTIFY_TOUCH_PERSISTS |
				PxPairFlag::eNOTIFY_TOUCH_LOST |
				PxPairFlag::eNOTIFY_CONTACT_POINTS;
	}
	// A body with collision exceptions: the (stateless) shader can't look
	// them up, so its pairs go to g_filter_callback to decide.
	if ((filter_data0.word2 | filter_data1.word2) & GodotPhysXBody3D::FILTER_HAS_EXCEPTIONS) {
		return PxFilterFlag::eCALLBACK;
	}
	return PxFilterFlag::eDEFAULT;
}

// Collision exceptions (add_collision_exception_with()): a pair where either
// body excepts the other never collides. Only pairs the shader flags reach it.
class ExceptionFilterCallback : public PxSimulationFilterCallback {
	static const GodotPhysXBody3D *_body(const PxActor *p_actor, const PxFilterData &p_data) {
		return p_actor && p_data.word3 == GodotPhysXBody3D::FILTER_BODY_MARKER ? static_cast<const GodotPhysXBody3D *>(p_actor->userData) : nullptr;
	}

public:
	virtual PxFilterFlags pairFound(PxU64, PxFilterObjectAttributes, PxFilterData p_data0, const PxActor *p_a0, const PxShape *,
			PxFilterObjectAttributes, PxFilterData p_data1, const PxActor *p_a1, const PxShape *, PxPairFlags &) override {
		const GodotPhysXBody3D *b0 = _body(p_a0, p_data0);
		const GodotPhysXBody3D *b1 = _body(p_a1, p_data1);
		if (b0 && b1 && (b0->has_collision_exception(b1->get_self()) || b1->has_collision_exception(b0->get_self()))) {
			return PxFilterFlag::eSUPPRESS;
		}
		return PxFilterFlag::eDEFAULT;
	}
	virtual void pairLost(PxU64, PxFilterObjectAttributes, PxFilterData, PxFilterObjectAttributes, PxFilterData, bool) override {}
	virtual bool statusChange(PxU64 &, PxPairFlags &, PxFilterFlags &) override { return false; }
};

// Stateless: reaches bodies through PxActor::userData, so one instance is shared
// by every scene.
class ContactCallback : public PxSimulationEventCallback {
public:
	virtual void onContact(const PxContactPairHeader &p_header, const PxContactPair *p_pairs, PxU32 p_nb_pairs) override {
		// A body freed since the last step still gets the touch-lost report of its pairs here, flagged as a removed
		// actor: its actor may already be released and its GodotPhysXBody3D deleted, so neither is read. That side
		// is no body to report to or about (its pairs are flagged as removed shapes, skipped below).
		GodotPhysXBody3D *b0 = (p_header.flags & PxContactPairHeaderFlag::eREMOVED_ACTOR_0) ? nullptr : actor_body(p_header.actors[0]);
		GodotPhysXBody3D *b1 = (p_header.flags & PxContactPairHeaderFlag::eREMOVED_ACTOR_1) ? nullptr : actor_body(p_header.actors[1]);
		const bool r0 = b0 && b0->reports_contacts();
		const bool r1 = b1 && b1->reports_contacts();
#ifdef DEBUG_ENABLED
		GodotPhysXSpace3D *debug_space = nullptr;
		if (!(p_header.flags & (PxContactPairHeaderFlag::eREMOVED_ACTOR_0 | PxContactPairHeaderFlag::eREMOVED_ACTOR_1)) && p_header.actors[0]->getScene()) {
			debug_space = static_cast<GodotPhysXSpace3D *>(p_header.actors[0]->getScene()->userData);
			if (debug_space && !debug_space->wants_debug_contacts()) {
				debug_space = nullptr;
			}
		}
		if (!r0 && !r1 && !debug_space) {
			return;
		}
#else
		if (!r0 && !r1) {
			return;
		}
#endif

		PxContactPairPoint points[32];
		for (PxU32 i = 0; i < p_nb_pairs; i++) {
			const PxContactPair &cp = p_pairs[i];
			if (cp.flags & (PxContactPairFlag::eREMOVED_SHAPE_0 | PxContactPairFlag::eREMOVED_SHAPE_1)) {
				continue;
			}
			const int s0 = shape_index(cp.shapes[0]);
			const int s1 = shape_index(cp.shapes[1]);
			const PxU32 n = cp.extractContacts(points, 32);
			for (PxU32 j = 0; j < n; j++) {
				const PxContactPairPoint &p = points[j];
				const Vector3 pos = to_godot(p.position);
				const Vector3 nrm = to_godot(p.normal);
				const Vector3 imp = to_godot(p.impulse);
#ifdef DEBUG_ENABLED
				if (debug_space) {
					// The point on each shape: PhysX's normal points from the second shape to the first.
					debug_space->add_debug_contact(pos);
					debug_space->add_debug_contact(pos + nrm * p.separation);
				}
#endif
				if (r0) {
					GodotPhysXBody3D::Contact c;
					c.position = pos;
					c.normal = nrm;
					c.impulse = imp;
					c.local_shape = s0;
					c.collider = b1 ? b1->get_self() : RID();
					c.collider_id = b1 ? b1->get_instance_id() : ObjectID();
					c.collider_shape = s1;
					c.local_velocity = b0->get_velocity_at_position(pos);
					c.collider_velocity = b1 ? b1->get_velocity_at_position(pos) : Vector3();
					b0->add_contact(c);
				}
				if (r1) {
					GodotPhysXBody3D::Contact c;
					c.position = pos;
					c.normal = -nrm;
					c.impulse = -imp;
					c.local_shape = s1;
					c.collider = b0 ? b0->get_self() : RID();
					c.collider_id = b0 ? b0->get_instance_id() : ObjectID();
					c.collider_shape = s0;
					c.local_velocity = b1->get_velocity_at_position(pos);
					c.collider_velocity = b0 ? b0->get_velocity_at_position(pos) : Vector3();
					b1->add_contact(c);
				}
			}
		}
	}

	virtual void onTrigger(PxTriggerPair *p_pairs, PxU32 p_count) override {
		for (PxU32 i = 0; i < p_count; i++) {
			const PxTriggerPair &tp = p_pairs[i];
			if (tp.flags & (PxTriggerPairFlag::eREMOVED_SHAPE_TRIGGER | PxTriggerPairFlag::eREMOVED_SHAPE_OTHER)) {
				continue;
			}
			// triggerActor is always the area; otherActor is a rigid body
			// (PhysX does not report trigger-trigger pairs).
			GodotPhysXArea3D *area = static_cast<GodotPhysXArea3D *>(tp.triggerActor->userData);
			GodotPhysXBody3D *body = static_cast<GodotPhysXBody3D *>(tp.otherActor->userData);
			// A vehicle is its stand-in body here (GodotPhysXBody3D::set_vehicle_actor()).
			if (!area || !body) {
				continue;
			}
			const bool entered = tp.status & PxPairFlag::eNOTIFY_TOUCH_FOUND;
			area->report_body_overlap(body, shape_index(tp.otherShape), shape_index(tp.triggerShape), entered);
		}
	}
	virtual void onConstraintBreak(PxConstraintInfo *, PxU32) override {}
	virtual void onWake(PxActor **, PxU32) override {}
	virtual void onSleep(PxActor **, PxU32) override {}
	virtual void onAdvance(const PxRigidBody *const *, const PxTransform *, PxU32) override {}
};

ContactCallback g_contact_callback;
ExceptionFilterCallback g_filter_callback;

} //namespace

GodotPhysXSpace3D::GodotPhysXSpace3D(PxPhysics *p_physics, PxDefaultCpuDispatcher *p_dispatcher, PxCudaContextManager *p_cuda) {
	px_physics = p_physics;
	ERR_FAIL_NULL(px_physics);

	PxSceneDesc scene_desc(px_physics->getTolerancesScale());
	scene_desc.gravity = to_px(gravity);
	scene_desc.cpuDispatcher = p_dispatcher;
	scene_desc.filterShader = godot_physx_filter_shader;
	scene_desc.contactModifyCallback = &g_mask_contacts;
	scene_desc.filterCallback = &g_filter_callback;
	scene_desc.simulationEventCallback = &g_contact_callback;
	scene_desc.flags |= PxSceneFlag::eENABLE_ACTIVE_ACTORS;
	// Areas are kinematic actors: these pairs reach the filter shader, so an area sees static and kinematic bodies.
	scene_desc.staticKineFilteringMode = PxPairFilteringMode::eKEEP;
	scene_desc.kineKineFilteringMode = PxPairFilteringMode::eKEEP;
	if (GodotPhysXProjectSettings::stabilization) {
		// Damps low-mass stacked/piled bodies toward rest so they settle and
		// cross the sleep threshold instead of jittering forever. The same
		// mechanism Unity and Unreal expose as "stabilization".
		scene_desc.flags |= PxSceneFlag::eENABLE_STABILIZATION;
	}
	// Solver: PGS by default (matches other backends' feel in big rigid-body
	// scenes). TGS is opt-in via physics/physx_3d/simulation/solver_type -- it
	// holds joint chains steadier under sustained external forces like wind.
	scene_desc.solverType = GodotPhysXProjectSettings::solver_type == 1 ? PxSolverType::eTGS : PxSolverType::ePGS;

	if (GodotPhysXProjectSettings::enhanced_determinism) {
		// Same-binary/same-platform determinism, independent of worker count and
		// call order (not cross-platform). GPU dynamics stays off in this mode.
		scene_desc.flags |= PxSceneFlag::eENABLE_ENHANCED_DETERMINISM;
	}

	if (p_cuda) {
		px_cuda = p_cuda;
		scene_desc.cudaContextManager = p_cuda;
		scene_desc.flags |= PxSceneFlag::eENABLE_GPU_DYNAMICS;
		scene_desc.broadPhaseType = PxBroadPhaseType::eGPU;
		// Headroom for large scenes; PhysX grows some of these on demand but
		// warns if the initial capacity is exceeded. Sized for tens of thousands
		// of colliding rigid bodies plus a modest particle-contact budget for
		// PhysXParticleFluid3D; deformable surface/volume buffers stay off.
		scene_desc.gpuMaxNumPartitions = 8;
		scene_desc.gpuDynamicsConfig.tempBufferCapacity = 64 * 1024 * 1024;
		scene_desc.gpuDynamicsConfig.maxRigidContactCount = 4 * 1024 * 1024;
		scene_desc.gpuDynamicsConfig.maxRigidPatchCount = 1024 * 1024;
		scene_desc.gpuDynamicsConfig.heapCapacity = 256 * 1024 * 1024;
		scene_desc.gpuDynamicsConfig.foundLostPairsCapacity = 4 * 1024 * 1024;
		scene_desc.gpuDynamicsConfig.collisionStackSize = 256 * 1024 * 1024;
		// Non-zero so PxDeformableSurface (cloth) / PxDeformableVolume (GPU soft
		// bodies) can generate contacts; either touching anything with its
		// budget at 0 overflows and kills GPU sim.
		scene_desc.gpuDynamicsConfig.maxDeformableSurfaceContacts = 512 * 1024;
		scene_desc.gpuDynamicsConfig.maxDeformableVolumeContacts = 1024 * 1024;
		scene_desc.gpuDynamicsConfig.maxParticleContacts = 1 * 1024 * 1024;
		gpu_enabled = true;
	}

	px_scene = px_physics->createScene(scene_desc);
	ERR_FAIL_NULL(px_scene);
	px_scene->userData = this; // (the contact callback finds the space's debug contacts through it)

	default_material = px_physics->createMaterial(0.5f, 0.5f, 0.0f);
}

void GodotPhysXSpace3D::set_max_debug_contacts(int p_count) {
#ifdef DEBUG_ENABLED
	debug_contacts.resize(MAX(p_count, 0));
	debug_contact_count = 0;
	// Every pair reports its contacts from now on. Pairs that already exist keep their flags: Godot asks when a
	// viewport enters the tree, before its bodies exist (refiltering them would repeat their area enter events).
	const PxU32 report = p_count > 0 ? 1 : 0;
	px_scene->setFilterShaderData(&report, sizeof(report));
#endif
}

static LocalVector<PxMaterial *> pending_material_releases;
static BinaryMutex pending_material_mutex;

void GodotPhysXSpace3D::defer_material_release(PxMaterial *p_material) {
	if (!p_material) {
		return;
	}
	MutexLock lock(pending_material_mutex);
	pending_material_releases.push_back(p_material);
}

void GodotPhysXSpace3D::flush_material_releases() {
	MutexLock lock(pending_material_mutex);
	for (PxMaterial *m : pending_material_releases) {
		m->release();
	}
	pending_material_releases.clear();
}

void GodotPhysXSpace3D::hold_actor_materials(PxRigidActor *p_actor) {
	if (!p_actor) {
		return;
	}
	const PxU32 n = p_actor->getNbShapes();
	LocalVector<PxShape *> shapes;
	shapes.resize(n);
	p_actor->getShapes(shapes.ptr(), n);
	LocalVector<PxMaterial *> held;
	for (PxShape *shape : shapes) {
		const PxU16 nm = shape->getNbMaterials();
		LocalVector<PxMaterial *> mats;
		mats.resize(nm);
		shape->getMaterials(mats.ptr(), nm);
		for (PxMaterial *m : mats) {
			if (m && !held.has(m)) {
				m->acquireReference();
				held.push_back(m);
				defer_material_release(m);
			}
		}
	}
}

void GodotPhysXSpace3D::detach_all() {
	// Copied first: leaving takes each one out of these sets.
	LocalVector<GodotPhysXSoftBody3D *> leaving_soft_bodies;
	for (GodotPhysXSoftBody3D *sb : soft_bodies) {
		leaving_soft_bodies.push_back(sb);
	}
	for (GodotPhysXSoftBody3D *sb : leaving_soft_bodies) {
		sb->set_space(nullptr);
	}
	LocalVector<GodotPhysXCloth3D *> leaving_cloths;
	for (GodotPhysXCloth3D *cloth : cloths) {
		leaving_cloths.push_back(cloth);
	}
	for (GodotPhysXCloth3D *cloth : leaving_cloths) {
		cloth->set_space(nullptr);
	}
	LocalVector<GodotPhysXParticleFluid3D *> leaving_fluids;
	for (GodotPhysXParticleFluid3D *fluid : fluids) {
		leaving_fluids.push_back(fluid);
	}
	for (GodotPhysXParticleFluid3D *fluid : leaving_fluids) {
		fluid->set_space(nullptr);
	}
	LocalVector<GodotPhysXBody3D *> leaving_bodies;
	for (GodotPhysXBody3D *body : bodies) {
		leaving_bodies.push_back(body);
	}
	for (GodotPhysXBody3D *body : leaving_bodies) {
		body->set_space(nullptr);
	}
	LocalVector<GodotPhysXArea3D *> leaving_areas;
	for (GodotPhysXArea3D *area : areas) {
		leaving_areas.push_back(area);
	}
	for (GodotPhysXArea3D *area : leaving_areas) {
		area->set_space(nullptr);
	}
}

GodotPhysXSpace3D::~GodotPhysXSpace3D() {
	if (direct_state) {
		memdelete(direct_state);
	}
	if (default_material) {
		default_material->release();
	}
	if (px_scene) {
		px_scene->release();
	}
}

void GodotPhysXSpace3D::set_gravity_vector(const Vector3 &p_gravity) {
	gravity = p_gravity;
	if (px_scene) {
		px_scene->setGravity(to_px(gravity));
	}
}

void GodotPhysXSpace3D::set_gravity_magnitude(real_t p_magnitude) {
	gravity_magnitude = p_magnitude;
	set_gravity_vector(gravity_direction * gravity_magnitude);
}

void GodotPhysXSpace3D::set_gravity_direction(const Vector3 &p_direction) {
	gravity_direction = p_direction;
	set_gravity_vector(gravity_direction * gravity_magnitude);
}

void GodotPhysXSpace3D::set_param(PS3DE::SpaceParameter p_param, real_t p_value) {
	switch (p_param) {
		case PS3DE::SPACE_PARAM_BODY_LINEAR_VELOCITY_SLEEP_THRESHOLD:
			sleep_threshold_linear = p_value;
			break;
		case PS3DE::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD:
			sleep_threshold_angular = p_value;
			break;
		case PS3DE::SPACE_PARAM_BODY_TIME_TO_SLEEP:
			time_before_sleep = p_value;
			break;
		default:
			// Contact bias / recycle radius / solver iteration count are not
			// mapped onto PxScene yet.
			break;
	}
}

real_t GodotPhysXSpace3D::get_param(PS3DE::SpaceParameter p_param) const {
	switch (p_param) {
		case PS3DE::SPACE_PARAM_BODY_LINEAR_VELOCITY_SLEEP_THRESHOLD:
			return sleep_threshold_linear;
		case PS3DE::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD:
			return sleep_threshold_angular;
		case PS3DE::SPACE_PARAM_BODY_TIME_TO_SLEEP:
			return time_before_sleep;
		default:
			return 0.0;
	}
}

bool GodotPhysXSpace3D::has_awake_body_near(const AABB &p_bounds, uint32_t p_collision_layer, uint32_t p_collision_mask) const {
	const AABB reach = p_bounds.grow(0.2f);
	const PxBoxGeometry box(to_px(reach.size * 0.5f));
	PxOverlapHit hits[256];
	PxOverlapBuffer buffer(hits, 256);
	const PxQueryFilterData filter(PxQueryFlag::eDYNAMIC | PxQueryFlag::eNO_BLOCK);
	px_scene->overlap(box, PxTransform(to_px(reach.get_center())), buffer, filter);
	for (PxU32 i = 0; i < buffer.getNbTouches(); i++) {
		const PxOverlapHit &hit = buffer.getTouch(i);
		const PxFilterData fd = hit.shape->getSimulationFilterData();
		if (!(hit.shape->getFlags() & PxShapeFlag::eSIMULATION_SHAPE) || (!(fd.word0 & p_collision_mask) && !(fd.word1 & p_collision_layer))) {
			continue;
		}
		const PxRigidDynamic *body = hit.actor->is<PxRigidDynamic>();
		const PxArticulationLink *link = hit.actor->is<PxArticulationLink>();
		if ((body && !body->isSleeping()) || (link && !link->getArticulation().isSleeping())) {
			return true;
		}
	}
	return buffer.getNbTouches() == 256; // more than fit: some may be awake
}

void GodotPhysXSpace3D::wake_bodies_near(const AABB &p_bounds) {
	if (!px_scene || !p_bounds.is_finite()) {
		return;
	}
	const AABB reach = p_bounds.grow(0.05f);
	LocalVector<PxOverlapHit> hits;
	hits.resize(1024);
	PxOverlapBuffer buffer(hits.ptr(), hits.size());
	px_scene->overlap(PxBoxGeometry(to_px(reach.size * 0.5f)), PxTransform(to_px(reach.get_center())), buffer, PxQueryFilterData(PxQueryFlag::eDYNAMIC | PxQueryFlag::eNO_BLOCK));
	for (PxU32 i = 0; i < buffer.getNbTouches(); i++) {
		PxRigidDynamic *body = buffer.getTouch(i).actor->is<PxRigidDynamic>();
		if (body && !(body->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC) && body->isSleeping()) {
			body->wakeUp();
		}
	}
}

void GodotPhysXSpace3D::step(real_t p_step) {
	ERR_FAIL_NULL(px_scene);
	if (p_step <= 0.0) {
		return;
	}
	last_step = p_step;

	// Each stage is a profiler zone (Tracy / Perfetto builds; nothing otherwise) and is timed for
	// PhysX.space_get_step_stats().
	GodotProfileZoneGroupedFirst(_px_step, "PhysX: pre-solve");
	const OS *os = OS::get_singleton();
	const uint64_t t_start = os->get_ticks_usec();
	step_stats.actors_added = pending_actors_added;
	step_stats.actors_removed = pending_actors_removed;
	pending_actors_added = 0;
	pending_actors_removed = 0;

	for (GodotPhysXBody3D *body : contact_reporters) {
		body->clear_contacts();
	}

	// Bodies that integrate their own forces run their callback before the solve,
	// in place of the built-in gravity/damping/area integration.
	for (GodotPhysXBody3D *body : force_integrators) {
		body->call_force_integration();
	}
	for (GodotPhysXBody3D *body : constant_force_bodies) {
		body->apply_constant_forces();
	}
	_apply_separation_rays(p_step);
	for (GodotPhysXBody3D *body : motor_driven_bodies) {
		body->keep_awake();
	}

	GodotProfileZoneGrouped(_px_step, "PhysX: area overrides");
	const uint64_t t_overrides = os->get_ticks_usec();
	_apply_area_overrides();
	GodotProfileZoneGrouped(_px_step, "PhysX: area overlaps");
	const uint64_t t_overlaps = os->get_ticks_usec();
	_detect_area_overlaps();

	GodotProfileZoneGrouped(_px_step, "PhysX: simulate");
	const uint64_t t_simulate = os->get_ticks_usec();
	flush_material_releases(); // (see defer_material_release: removals reach this scene's sync below)
	debug_contact_count = 0;
	for (GodotPhysXCloth3D *cloth : cloths) {
		cloth->flush_changes();
	}
	for (GodotPhysXSoftBody3D *sb : soft_bodies) {
		sb->flush_gpu_changes();
	}
	px_scene->simulate((PxReal)p_step);
	GodotProfileZoneGrouped(_px_step, "PhysX: fetchResults");
	const uint64_t t_fetch = os->get_ticks_usec();
	px_scene->fetchResults(true); // fills body contact buffers via g_contact_callback

	GodotProfileZoneGrouped(_px_step, "PhysX: sync back");
	const uint64_t t_sync = os->get_ticks_usec();

	// Pull back actors that moved this step (eENABLE_ACTIVE_ACTORS), plus one
	// final pull for bodies that just went to sleep so their resting pose and
	// sleep state reach the node. Bodies asleep across the whole step cost
	// nothing.
	sync_bodies.clear();
	HashSet<GodotPhysXBody3D *> now_awake;

	PxU32 nb_active = 0;
	PxActor **active = px_scene->getActiveActors(nb_active);
	for (PxU32 i = 0; i < nb_active; i++) {
		// The active set also contains particle systems and any future deformable
		// actors; only rigid dynamics carry a GodotPhysXBody3D in userData.
		if (!active[i]->is<PxRigidDynamic>()) {
			continue;
		}
		if (GodotPhysXArea3D::is_area_actor(active[i])) {
			continue; // an area (kinematic): its userData is the area
		}
		GodotPhysXBody3D *body = static_cast<GodotPhysXBody3D *>(active[i]->userData);
		if (!body) {
			continue;
		}
		body->pull_transform_from_px();
		if (body->is_vehicle_proxy()) {
			continue; // a vehicle's identity: its pose and velocity kept current, nothing to call back
		}
		now_awake.insert(body);
		sync_bodies.push_back(body);
	}

	// finish_isosurface_extraction() first, for every fluid, before any of them
	// reads back: onPostSolve (already run for all fluids by the fetchResults()
	// above) kicks each fluid's smoothing kernel without syncing, so by this
	// point N concurrent fluids' GPU work is already in flight together --
	// finishing them here (sync + CPU clamp + extract) no longer serializes N
	// separate stalls the way syncing inline inside onPostSolve did.
	for (GodotPhysXParticleFluid3D *fluid : fluids) {
		fluid->finish_isosurface_extraction();
	}
	for (GodotPhysXParticleFluid3D *fluid : fluids) {
		fluid->read_back();
	}
	for (GodotPhysXCloth3D *cloth : cloths) {
		cloth->read_back();
	}
	// GPU soft bodies (PxDeformableVolume) simulated inside px_scene -- pull
	// their deformed state off the device. CPU soft bodies advance here, after
	// the rigid solve, so their per-vertex world query sees this step's final
	// rigid poses.
	if (!soft_bodies.is_empty()) {
		// What wakes a sleeping one: rigid bodies that moved, and actors that came, went or (static ones) moved.
		LocalVector<GodotPhysXSoftBody3D::AwakeBody> movers;
		movers.reserve(now_awake.size());
		for (const GodotPhysXBody3D *body : now_awake) {
			const PxRigidDynamic *dyn = body->get_px_actor() ? body->get_px_actor()->is<PxRigidDynamic>() : nullptr;
			if (!dyn) {
				continue;
			}
			const PxBounds3 b = dyn->getWorldBounds(1.0f);
			if (b.isEmpty()) {
				continue;
			}
			GodotPhysXSoftBody3D::AwakeBody mover;
			mover.self = body->get_self();
			mover.bounds = AABB(to_godot(b.minimum), to_godot(b.getDimensions()));
			mover.bounds.merge_with(AABB(mover.bounds.position - to_godot(dyn->getLinearVelocity()) * p_step, mover.bounds.size));
			mover.collision_layer = body->get_collision_layer();
			movers.push_back(mover);
		}
		const uint32_t static_timestamp = px_scene->getSceneQueryStaticTimestamp();
		const bool world_changed = static_timestamp != soft_static_timestamp || step_stats.actors_added > 0 || step_stats.actors_removed > 0;
		soft_static_timestamp = static_timestamp;
		stepping_soft_bodies.clear();
		for (GodotPhysXSoftBody3D *sb : soft_bodies) {
			sb->read_back((float)p_step);
			if (sb->prepare_step(p_step, gravity, movers, world_changed)) {
				stepping_soft_bodies.push_back(sb);
			}
		}
		get_direct_state(); // made here: the steps below share it
		if (stepping_soft_bodies.size() > 1) {
			WorkerThreadPool *pool = WorkerThreadPool::get_singleton();
			pool->wait_for_group_task_completion(pool->add_template_group_task(this, &GodotPhysXSpace3D::_step_soft_body, p_step, stepping_soft_bodies.size(), -1, true, SNAME("PhysXSoftBodies")));
		} else if (!stepping_soft_bodies.is_empty()) {
			_step_soft_body(0, p_step);
		}
		for (GodotPhysXSoftBody3D *sb : stepping_soft_bodies) {
			sb->push_bodies();
		}
	}

	for (GodotPhysXBody3D *body : awake_bodies) {
		if (!now_awake.has(body)) { // active last step, asleep now
			body->pull_transform_from_px();
			sync_bodies.push_back(body);
		}
	}

	awake_bodies = now_awake;

	const uint64_t t_end = os->get_ticks_usec();
	step_stats.step_usec = t_end - t_start;
	step_stats.pre_solve_usec = t_overrides - t_start;
	step_stats.area_overrides_usec = t_overlaps - t_overrides;
	step_stats.area_overlaps_usec = t_simulate - t_overlaps;
	step_stats.simulate_usec = t_fetch - t_simulate;
	step_stats.fetch_results_usec = t_sync - t_fetch;
	step_stats.sync_back_usec = t_end - t_sync;
	step_stats.synced_bodies = sync_bodies.size();
}

void GodotPhysXSpace3D::body_actor_gone(GodotPhysXBody3D *p_body) {
	for (GodotPhysXArea3D *area : areas) {
		area->body_actor_gone(p_body);
	}
}

void GodotPhysXSpace3D::body_shape_gone(GodotPhysXBody3D *p_body, int p_shape) {
	for (GodotPhysXArea3D *area : areas) {
		area->body_shape_gone(p_body, p_shape);
	}
}

void GodotPhysXSpace3D::body_removed_from_areas(GodotPhysXBody3D *p_body) {
	for (GodotPhysXArea3D *area : areas) {
		area->body_removed(p_body);
	}
	area_forces_dirty = true;
}

void GodotPhysXSpace3D::vehicle_proxy_gone(GodotPhysXBody3D *p_body) {
	for (GodotPhysXArea3D *area : areas) {
		area->body_actor_gone(p_body);
		area->body_removed(p_body);
	}
	area_force_bodies.erase(p_body);
	area_damped_bodies.erase(p_body);
	area_forces_dirty = true;
}

void GodotPhysXSpace3D::_forget_calling_area(const GodotPhysXArea3D *p_area) {
	for (GodotPhysXArea3D *&area : calling_areas) {
		if (area == p_area) {
			area = nullptr;
		}
	}
}

void GodotPhysXSpace3D::update_area_role(GodotPhysXArea3D *p_area) {
	if (!areas.has(p_area)) {
		return;
	}
	if (p_area->has_monitor_callbacks()) {
		monitoring_areas.insert(p_area);
	} else {
		monitoring_areas.erase(p_area);
		_forget_calling_area(p_area);
	}
	if (p_area->has_force_override()) {
		override_areas.insert(p_area);
	} else {
		override_areas.erase(p_area);
	}
	area_forces_dirty = true;
}

void GodotPhysXSpace3D::register_area(GodotPhysXArea3D *p_area) {
	areas.insert(p_area);
	area_by_rid.insert(p_area->get_self(), p_area);
	p_area->poll_tree_id = DynamicBVH::ID(); // (a leaf of another space's tree means nothing here)
	p_area->poll_step = 0;
	if (p_area->has_area_overlaps()) {
		area_overlap_trackers.insert(p_area); // (records kept from before it left a space)
	}
	update_area_role(p_area);
}

void GodotPhysXSpace3D::unregister_area(GodotPhysXArea3D *p_area) {
	areas.erase(p_area);
	monitoring_areas.erase(p_area);
	_forget_calling_area(p_area);
	override_areas.erase(p_area);
	area_forces_dirty = true;
	area_by_rid.erase(p_area->get_self());
	if (p_area->poll_tree_id.is_valid()) {
		area_poll_tree.remove(p_area->poll_tree_id);
		p_area->poll_tree_id = DynamicBVH::ID();
	}
	area_overlap_trackers.erase(p_area);
	if (area_overlap_trackers.is_empty()) {
		return;
	}
	LocalVector<GodotPhysXArea3D *> emptied;
	for (GodotPhysXArea3D *area : area_overlap_trackers) {
		area->area_removed(p_area);
		if (!area->has_area_overlaps()) {
			emptied.push_back(area);
		}
	}
	for (GodotPhysXArea3D *area : emptied) {
		area_overlap_trackers.erase(area);
	}
}

namespace {
struct AreaPollCollector {
	LocalVector<GodotPhysXArea3D *> *out = nullptr;
	bool operator()(void *p_data) {
		out->push_back(static_cast<GodotPhysXArea3D *>(p_data));
		return false; // all of them
	}
};
struct AreaPollOrder {
	bool operator()(const GodotPhysXArea3D *p_a, const GodotPhysXArea3D *p_b) const { return p_a->poll_order < p_b->poll_order; }
};
} //namespace

void GodotPhysXSpace3D::_detect_area_overlaps() {
	// Each monitoring area is checked against the monitorable areas whose layer / mask can meet some monitoring
	// area's ("polled"), but poll_area_overlap() only does anything for a pair whose world bounds meet or that was
	// touching (to report the exit): every other pair returns untouched. So a bounds tree of the polled areas finds
	// the pairs worth calling (#38: calling all 930 x 9,300 pairs was 52 ms a step, nearly all of them apart), plus
	// each monitoring area's touching records; they are called in the order the full loop over `areas` called them,
	// so the events and their order are the same. Bounds are refreshed once per step and kept, with the tree leaf,
	// while an area doesn't move. (The exact shape tests only run where the shapes' bounds meet: a playtest island
	// with 28 monitoring rock-wake areas of ~80 shapes each was ~35 ms of polls a step before that.)
	LocalVector<GodotPhysXArea3D *> monitoring;
	uint32_t monitoring_layers = 0;
	uint32_t monitoring_masks = 0;
	for (GodotPhysXArea3D *area : monitoring_areas) {
		if (area->wants_area_monitoring()) {
			monitoring.push_back(area);
			monitoring_layers |= area->get_collision_layer();
			monitoring_masks |= area->get_collision_mask();
		}
	}
	if (monitoring.is_empty()) {
		return;
	}
	area_poll_step++;
	uint32_t order = 0;
	for (GodotPhysXArea3D *area : areas) {
		const bool reachable = area->is_monitorable() && ((area->get_collision_layer() & monitoring_masks) || (area->get_collision_mask() & monitoring_layers));
		bool moved = false;
		if (reachable || area->wants_area_monitoring()) {
			moved = area->refresh_poll_bounds();
		}
		if (reachable) {
			area->poll_step = area_poll_step;
			area->poll_order = order++;
		}
		if (reachable && area->has_poll_bounds()) {
			if (!area->poll_tree_id.is_valid()) {
				area->poll_tree_id = area_poll_tree.insert(area->get_poll_aabb(), area);
			} else if (moved) {
				area_poll_tree.update(area->poll_tree_id, area->get_poll_aabb());
			}
		} else if (area->poll_tree_id.is_valid()) {
			area_poll_tree.remove(area->poll_tree_id);
			area->poll_tree_id = DynamicBVH::ID();
		}
	}
	LocalVector<GodotPhysXArea3D *> candidates;
	AreaPollCollector collector;
	collector.out = &candidates;
	for (GodotPhysXArea3D *area : monitoring) {
		candidates.clear();
		if (area->has_poll_bounds()) {
			area_poll_tree.aabb_query(area->get_poll_aabb(), collector); // (inclusive: a superset of AABB::intersects)
		}
		area->for_each_touching_area([&](const RID &p_rid) {
			GodotPhysXArea3D **other = area_by_rid.getptr(p_rid);
			if (other && (*other)->poll_step == area_poll_step) {
				candidates.push_back(*other);
			}
		});
		candidates.sort_custom<AreaPollOrder>();
		GodotPhysXArea3D *last = nullptr;
		for (GodotPhysXArea3D *other : candidates) {
			if (other != area && other != last) {
				area->poll_area_overlap(other);
			}
			last = other;
		}
		if (area->has_area_overlaps()) {
			area_overlap_trackers.insert(area);
		} else {
			area_overlap_trackers.erase(area);
		}
	}
}

void GodotPhysXSpace3D::set_default_damping(real_t p_linear, real_t p_angular) {
	default_linear_damp = p_linear;
	default_angular_damp = p_angular;
	for (GodotPhysXBody3D *body : bodies) {
		if (!area_damped_bodies.has(body)) {
			body->set_area_damping(default_linear_damp, default_angular_damp);
		}
	}
}

void GodotPhysXSpace3D::_rebuild_area_force_bodies() {
	area_forces_dirty = false;
	HashMap<GodotPhysXBody3D *, LocalVector<GodotPhysXArea3D *>> before = std::move(area_force_bodies);
	area_force_bodies.clear();
	for (GodotPhysXArea3D *area : override_areas) {
		if (!area->has_force_override()) {
			continue;
		}
		for (const KeyValue<GodotPhysXBody3D *, uint32_t> &E : area->get_overlapping_bodies()) {
			area_force_bodies[E.key].push_back(area);
		}
	}
	for (KeyValue<GodotPhysXBody3D *, LocalVector<GodotPhysXArea3D *>> &E : area_force_bodies) {
		E.value.sort_custom<AreaPriorityCompare>();
	}
	// A body whose areas changed wakes (as on Jolt): one asleep when an area came or went must feel the new gravity.
	for (const KeyValue<GodotPhysXBody3D *, LocalVector<GodotPhysXArea3D *>> &E : area_force_bodies) {
		HashMap<GodotPhysXBody3D *, LocalVector<GodotPhysXArea3D *>>::ConstIterator it = before.find(E.key);
		bool same = it && it->value.size() == E.value.size();
		for (uint32_t i = 0; same && i < E.value.size(); i++) {
			same = it->value[i] == E.value[i];
		}
		if (!same) {
			E.key->set_sleep_state(false);
		}
	}
	for (const KeyValue<GodotPhysXBody3D *, LocalVector<GodotPhysXArea3D *>> &E : before) {
		if (!area_force_bodies.has(E.key)) {
			E.key->set_sleep_state(false);
			E.key->set_area_forces(false); // (a vehicle: back to the space's gravity)
		}
	}
	// Bodies that left every overriding area go back to the defaults.
	for (GodotPhysXBody3D *body : area_damped_bodies) {
		if (!area_force_bodies.has(body)) {
			body->set_area_damping(default_linear_damp, default_angular_damp);
		}
	}
	area_damped_bodies.clear();
	for (const KeyValue<GodotPhysXBody3D *, LocalVector<GodotPhysXArea3D *>> &E : area_force_bodies) {
		area_damped_bodies.insert(E.key);
	}
}

// One override (gravity or a damping) combined as Godot Physics does: from the highest priority down, COMBINE adds,
// REPLACE replaces and stops, COMBINE_REPLACE adds and stops, REPLACE_COMBINE replaces and goes on; the space's default
// is added when nothing stopped.
template <typename T>
static void combine_override(PS3DE::AreaSpaceOverrideMode p_mode, const T &p_value, T &r_total, bool &r_done) {
	switch (p_mode) {
		case PS3DE::AREA_SPACE_OVERRIDE_COMBINE:
		case PS3DE::AREA_SPACE_OVERRIDE_COMBINE_REPLACE:
			r_total += p_value;
			r_done = p_mode == PS3DE::AREA_SPACE_OVERRIDE_COMBINE_REPLACE;
			break;
		case PS3DE::AREA_SPACE_OVERRIDE_REPLACE:
		case PS3DE::AREA_SPACE_OVERRIDE_REPLACE_COMBINE:
			r_total = p_value;
			r_done = p_mode == PS3DE::AREA_SPACE_OVERRIDE_REPLACE;
			break;
		default:
			break;
	}
}

// Gravity, damping and wind at p_pos from the overriding areas in p_areas (sorted by priority, lowest first).
void GodotPhysXSpace3D::_combine_areas(const LocalVector<GodotPhysXArea3D *> &p_areas, const Vector3 &p_pos, Vector3 &r_gravity, real_t &r_linear_damp, real_t &r_angular_damp, Vector3 &r_wind) const {
	r_gravity = Vector3();
	r_linear_damp = 0.0;
	r_angular_damp = 0.0;
	r_wind = Vector3();
	bool gravity_done = false;
	bool linear_done = false;
	bool angular_done = false;
	for (int i = (int)p_areas.size() - 1; i >= 0; i--) {
		const GodotPhysXArea3D *area = p_areas[i];
		if (!gravity_done && area->get_gravity_mode() != PS3DE::AREA_SPACE_OVERRIDE_DISABLED) {
			combine_override(area->get_gravity_mode(), area->gravity_at(p_pos), r_gravity, gravity_done);
		}
		if (!linear_done) {
			combine_override(area->get_linear_damp_mode(), area->get_linear_damp_value(), r_linear_damp, linear_done);
		}
		if (!angular_done) {
			combine_override(area->get_angular_damp_mode(), area->get_angular_damp_value(), r_angular_damp, angular_done);
		}
		r_wind += area->wind_at(p_pos);
	}
	if (!gravity_done) {
		r_gravity += gravity;
	}
	if (!linear_done) {
		r_linear_damp += default_linear_damp;
	}
	if (!angular_done) {
		r_angular_damp += default_angular_damp;
	}
}

Vector3 GodotPhysXSpace3D::get_body_total_gravity(const GodotPhysXBody3D *p_body) const {
	HashMap<GodotPhysXBody3D *, LocalVector<GodotPhysXArea3D *>>::ConstIterator it = area_force_bodies.find(const_cast<GodotPhysXBody3D *>(p_body));
	if (!it) {
		return gravity * p_body->get_gravity_scale();
	}
	Vector3 grav;
	real_t lin_damp;
	real_t ang_damp;
	Vector3 wind;
	_combine_areas(it->value, p_body->get_transform().origin, grav, lin_damp, ang_damp, wind);
	return grav * p_body->get_gravity_scale();
}

void GodotPhysXSpace3D::_apply_area_overrides() {
	if (area_forces_dirty) {
		_rebuild_area_force_bodies();
	}

	for (const KeyValue<GodotPhysXBody3D *, LocalVector<GodotPhysXArea3D *>> &E : area_force_bodies) {
		GodotPhysXBody3D *body = E.key;
		const bool vehicle = body->is_vehicle_proxy();
		if (!vehicle) {
			// A sleeping body is left alone (its damping was set while it was awake): it can stay asleep.
			if (body->is_sleeping()) {
				continue;
			}
			if (body->get_mode() != PS3DE::BODY_MODE_RIGID && body->get_mode() != PS3DE::BODY_MODE_RIGID_LINEAR) {
				continue;
			}
		}
		const LocalVector<GodotPhysXArea3D *> &list = E.value;

		const Vector3 pos = body->get_transform().origin;
		const real_t mass = MAX(body->get_mass(), (real_t)0.0001);
		const real_t gravity_scale = body->get_gravity_scale();

		Vector3 grav;
		real_t lin_damp = 0.0;
		real_t ang_damp = 0.0;
		Vector3 wind;
		_combine_areas(list, pos, grav, lin_damp, ang_damp, wind);

		if (vehicle) {
			// A vehicle applies its gravity and wind itself, and keeps its own damping (its handling is tuned).
			body->set_area_forces(true, grav, wind);
			continue;
		}

		// Gravity delta relative to what the scene already gives the body (the
		// world default, or nothing at gravity_scale 0), times its gravity
		// scale, plus wind, as a force; the damping goes to the body's own
		// solver damping, combined with its own per its modes.
		if (body->is_omitting_force_integration()) {
			// The node's own callback is the only force source: it reads the damping (and gravity) from its state.
			body->set_area_damping(lin_damp, ang_damp);
			continue;
		}
		const Vector3 builtin = gravity_scale == 0.0 ? Vector3() : gravity;
		body->apply_gravity_delta((grav * gravity_scale - builtin) * mass + wind);
		body->set_area_damping(lin_damp, ang_damp);
	}
	// gravity_scale other than 0 / 1 outside any overriding area: the rest of the scaled world gravity.
	for (GodotPhysXBody3D *body : gravity_scaled_bodies) {
		if (!area_force_bodies.has(body)) {
			body->apply_gravity_delta(gravity * (body->get_gravity_scale() - 1.0) * MAX(body->get_mass(), (real_t)0.0001));
		}
	}
}

void GodotPhysXSpace3D::call_queries() {
	GodotProfileZone("PhysX: callbacks");
	const uint64_t t_start = OS::get_singleton()->get_ticks_usec();
	// Notify bodies that moved or that just went to sleep this step.
	calling_bodies = sync_bodies;
	for (uint32_t i = 0; i < calling_bodies.size(); i++) {
		if (calling_bodies[i] != nullptr) {
			calling_bodies[i]->call_queries();
		}
	}
	calling_bodies.clear();
	calling_areas.clear();
	for (GodotPhysXArea3D *area : monitoring_areas) {
		calling_areas.push_back(area);
	}
	for (uint32_t i = 0; i < calling_areas.size(); i++) {
		if (calling_areas[i] != nullptr) {
			calling_areas[i]->call_queries();
		}
	}
	calling_areas.clear();
	step_stats.callbacks_usec = OS::get_singleton()->get_ticks_usec() - t_start;
}

Dictionary GodotPhysXSpace3D::get_step_stats_dictionary() const {
	Dictionary d;
	const StepStats &st = step_stats;
	d["step_usec"] = (int64_t)st.step_usec;
	d["pre_solve_usec"] = (int64_t)st.pre_solve_usec;
	d["area_overrides_usec"] = (int64_t)st.area_overrides_usec;
	d["area_overlaps_usec"] = (int64_t)st.area_overlaps_usec;
	d["simulate_usec"] = (int64_t)st.simulate_usec;
	d["fetch_results_usec"] = (int64_t)st.fetch_results_usec;
	d["sync_back_usec"] = (int64_t)st.sync_back_usec;
	d["callbacks_usec"] = (int64_t)st.callbacks_usec;
	d["actors_added"] = st.actors_added;
	d["actors_removed"] = st.actors_removed;
	d["synced_bodies"] = st.synced_bodies;
	d["bodies"] = bodies.size();
	d["areas"] = areas.size();
	if (!px_scene) {
		return d;
	}
	// PhysX gathers these on every step in every build (PX_ENABLE_SIM_STATS); this only copies them out.
	PxSimulationStatistics ps;
	px_scene->getSimulationStatistics(ps);
	// On GPU dynamics the narrow phase runs on the device and the contact pair counts only cover the pairs it leaves
	// to the CPU.
	d["gpu_dynamics"] = px_scene->getFlags().isSet(PxSceneFlag::eENABLE_GPU_DYNAMICS);
	d["active_dynamic_bodies"] = ps.nbActiveDynamicBodies;
	d["active_kinematic_bodies"] = ps.nbActiveKinematicBodies;
	d["dynamic_bodies"] = ps.nbDynamicBodies;
	d["kinematic_bodies"] = ps.nbKinematicBodies;
	d["static_bodies"] = ps.nbStaticBodies;
	d["active_constraints"] = ps.nbActiveConstraints;
	d["aggregates"] = ps.nbAggregates;
	d["broadphase_adds"] = ps.getNbBroadPhaseAdds();
	d["broadphase_removes"] = ps.getNbBroadPhaseRemoves();
	d["contact_pairs"] = ps.nbDiscreteContactPairsTotal;
	d["contact_pairs_cache_hits"] = ps.nbDiscreteContactPairsWithCacheHits;
	d["contact_pairs_touching"] = ps.nbDiscreteContactPairsWithContacts;
	d["new_pairs"] = ps.nbNewPairs;
	d["lost_pairs"] = ps.nbLostPairs;
	d["new_touches"] = ps.nbNewTouches;
	d["lost_touches"] = ps.nbLostTouches;
	d["solver_partitions"] = ps.nbPartitions;
	d["axis_solver_constraints"] = ps.nbAxisSolverConstraints;
	PxU32 trigger_pairs = 0;
	for (int a = 0; a < PxGeometryType::eGEOMETRY_COUNT; a++) {
		for (int b = a; b < PxGeometryType::eGEOMETRY_COUNT; b++) {
			trigger_pairs += ps.getRbPairStats(PxSimulationStatistics::eTRIGGER_PAIRS, (PxGeometryType::Enum)a, (PxGeometryType::Enum)b);
		}
	}
	d["trigger_pairs"] = trigger_pairs;
	return d;
}

void GodotPhysXSpace3D::_step_soft_body(uint32_t p_index, double p_step) {
	stepping_soft_bodies[p_index]->step(p_step, gravity);
}

GodotPhysXDirectSpaceState3D *GodotPhysXSpace3D::get_direct_state() {
	if (!direct_state) {
		direct_state = memnew(GodotPhysXDirectSpaceState3D);
		direct_state->space = this;
	}
	return direct_state;
}

namespace {

// Motion-test filter: skip the moving body's own actor and the caller's
// exclude sets, and skip triggers.
class MotionFilter : public PxQueryFilterCallback {
public:
	const PxRigidActor *self_actor = nullptr;
	const GodotPhysXBody3D *self_body = nullptr;
	const HashSet<RID> *exclude_bodies = nullptr;
	const HashSet<ObjectID> *exclude_objects = nullptr;
	uint32_t self_mask = 0;

	virtual PxQueryHitType::Enum preFilter(const PxFilterData &, const PxShape *p_shape, const PxRigidActor *p_actor, PxHitFlags &) override {
		if (p_actor == self_actor) {
			return PxQueryHitType::eNONE;
		}
		if (GodotPhysXArea3D::is_area_actor(p_actor)) {
			return PxQueryHitType::eNONE;
		}
		GodotPhysXBody3D *b = p_actor ? static_cast<GodotPhysXBody3D *>(p_actor->userData) : nullptr;
		if (!b) {
			return PxQueryHitType::eNONE;
		}
		if (exclude_bodies && exclude_bodies->has(b->get_self())) {
			return PxQueryHitType::eNONE;
		}
		// Collision exceptions, either way round (as Godot Physics' motion test).
		if (self_body && (self_body->has_collision_exception(b->get_self()) || b->has_collision_exception(self_body->get_self()))) {
			return PxQueryHitType::eNONE;
		}
		if (exclude_objects && exclude_objects->has(b->get_instance_id())) {
			return PxQueryHitType::eNONE;
		}
		// The moving body's own mask only (as Godot Physics' motion test), unlike contacts: what masks this body but
		// isn't masked by it bounces off it, and is no obstacle or floor to it.
		if (!(b->get_collision_layer() & self_mask)) {
			return PxQueryHitType::eNONE;
		}
		return PxQueryHitType::eBLOCK;
	}
	virtual PxQueryHitType::Enum postFilter(const PxFilterData &, const PxQueryHit &, const PxShape *, const PxRigidActor *) override {
		return PxQueryHitType::eBLOCK;
	}
};

// One-sided trimeshes (backface_collision off) in the motion test. PhysX's
// overlap and penetration queries treat every mesh triangle as two-sided, so
// a body deep in a one-sided mesh from behind -- jumping up through a one-way
// platform -- got pushed out of its front and reported as standing on it.
// Jolt skips a triangle whose plane has the shape's center behind it; the same
// check runs here, but only for deep overlaps: a body resting on or walking
// over a mesh overlaps it by about the margin and never pays for it. (A
// sweep's initial-overlap MTD can report a deep overlap as ~0 deep, so that
// path always checks -- it only runs when a sweep starts inside a mesh.)
// And a body already moving out the way it would be pushed is left to its own
// motion -- pushing it there would land it on the surface mid-jump.
constexpr PxReal ONE_SIDED_DEEP_PENETRATION = 0.05f;
constexpr PxReal ONE_SIDED_MOVING_OUT = 0.5f; // cos of the angle between motion and push-out
constexpr PxU32 ONE_SIDED_MAX_TRIANGLES = 64;

bool is_one_sided_trimesh(const PxRigidActor *p_actor, const PxShape *p_shape) {
	if (!p_actor || !p_shape || p_shape->getGeometry().getType() != PxGeometryType::eTRIANGLEMESH) {
		return false;
	}
	const GodotPhysXBody3D *body = static_cast<const GodotPhysXBody3D *>(p_actor->userData);
	const GodotPhysXBody3D::ShapeRef *sr = body ? body->get_shape_ref((int)reinterpret_cast<uintptr_t>(p_shape->userData)) : nullptr;
	return sr && sr->shape && !sr->shape->has_backface_collision();
}

// True when the shape's center is behind every mesh triangle it overlaps.
bool behind_one_sided_mesh(const PxGeometry &p_geom, const PxTransform &p_pose, const PxShape *p_mesh_shape, const PxTransform &p_mesh_pose) {
	const PxTriangleMeshGeometry &mesh = static_cast<const PxTriangleMeshGeometry &>(p_mesh_shape->getGeometry());
	PxU32 tris[ONE_SIDED_MAX_TRIANGLES];
	bool overflow = false;
	const PxU32 count = PxMeshQuery::findOverlapTriangleMesh(p_geom, p_pose, mesh, p_mesh_pose, tris, ONE_SIDED_MAX_TRIANGLES, 0, overflow);
	if (count == 0 || overflow) {
		return false;
	}
	for (PxU32 i = 0; i < count; i++) {
		PxTriangle tri;
		PxMeshQuery::getTriangle(mesh, p_mesh_pose, tris[i], tri);
		PxVec3 normal;
		tri.normal(normal);
		if (normal.dot(p_pose.p - tri.verts[0]) >= 0.0f) {
			return false;
		}
	}
	return true;
}

// A SeparationRayShape3D on a body: it runs along the shape's +Z from the
// shape's origin, length scaled with the shape.
struct SeparationRay {
	PxVec3 origin;
	PxVec3 dir;
	PxReal length = 0.0f;
	bool slide_on_slope = false;
};

SeparationRay separation_ray(const GodotPhysXShape3D *p_shape, const PxTransform &p_body_pose, const Transform3D &p_shape_xform, const Vector3 &p_body_scale) {
	const PxTransform pose = p_body_pose * to_px_scaled(p_shape_xform, p_body_scale);
	SeparationRay ray;
	ray.origin = pose.p;
	ray.dir = pose.q.rotate(PxVec3(0.0f, 0.0f, 1.0f));
	ray.length = (PxReal)(p_shape->get_ray_length() * (p_body_scale * p_shape_xform.basis.get_scale()).z);
	ray.slide_on_slope = p_shape->is_ray_sliding_on_slope();
	return ray;
}

// How far a separation ray's tip is past what it hit, and which way that
// pushes the body: back along the ray, or (slide_on_slope) out along the
// surface normal. False if the tip isn't in anything.
bool separation_ray_push(const SeparationRay &p_ray, const PxRaycastHit &p_hit, PxVec3 &r_dir, PxReal &r_amount) {
	const PxReal depth = p_ray.length - p_hit.distance;
	if (depth <= 0.0f) {
		return false;
	}
	if (p_ray.slide_on_slope) {
		r_dir = p_hit.normal;
		r_amount = depth * p_hit.normal.dot(-p_ray.dir);
	} else {
		r_dir = -p_ray.dir;
		r_amount = depth;
	}
	return r_amount > 0.0f;
}

// Whether to ignore an initial overlap of a motion test's shape with a mesh.
// p_depth < 0: depth unknown, always check.
bool skip_one_sided_overlap(const PxRigidActor *p_actor, const PxShape *p_shape, PxReal p_depth, const PxVec3 &p_push_dir, const PxVec3 &p_motion_dir,
		const PxGeometry &p_geom, const PxTransform &p_pose) {
	if (!is_one_sided_trimesh(p_actor, p_shape)) {
		return false;
	}
	if (p_motion_dir.dot(p_push_dir) > ONE_SIDED_MOVING_OUT) {
		return true;
	}
	return (p_depth < 0.0f || p_depth > ONE_SIDED_DEEP_PENETRATION) && behind_one_sided_mesh(p_geom, p_pose, p_shape, p_actor->getGlobalPose() * p_shape->getLocalPose());
}

constexpr PxU32 ROUND_CONTACT_MAX_TRIANGLES = 64;

enum RoundContact {
	ROUND_CONTACT_NONE, // overlaps no triangle
	ROUND_CONTACT_CORE_INSIDE, // the core crosses a triangle: no direction to push
	ROUND_CONTACT_FOUND,
};

// Where a capsule or sphere (core segment p_a..p_b, a point for a sphere) that
// overlaps a triangle mesh or height field really touches it: the deepest of
// the triangles it overlaps, as the direction from the touch point to the core
// and how far the round shape is in (<= 0: only touching). PhysX's own result
// for a sweep that starts overlapping a mesh isn't that contact -- its depth is
// the push along whichever axis it picked (32 cm back along the walk for a
// 3.5 cm lip between two floor pieces) and its position can be a vertex a meter
// away -- so a walking character was snapped sideways by tens of centimeters.
RoundContact round_mesh_contact(const PxGeometry &p_geom, const PxTransform &p_pose, const PxVec3 &p_a, const PxVec3 &p_b, PxReal p_radius,
		const PxShape *p_mesh_shape, const PxTransform &p_mesh_pose, PxVec3 &r_normal, PxReal &r_depth, PxVec3 &r_point) {
	const PxGeometry &mesh = p_mesh_shape->getGeometry();
	PxU32 tris[ROUND_CONTACT_MAX_TRIANGLES];
	bool overflow = false;
	PxU32 count = 0;
	if (mesh.getType() == PxGeometryType::eTRIANGLEMESH) {
		count = PxMeshQuery::findOverlapTriangleMesh(p_geom, p_pose, static_cast<const PxTriangleMeshGeometry &>(mesh), p_mesh_pose, tris, ROUND_CONTACT_MAX_TRIANGLES, 0, overflow);
	} else {
		count = PxMeshQuery::findOverlapHeightField(p_geom, p_pose, static_cast<const PxHeightFieldGeometry &>(mesh), p_mesh_pose, tris, ROUND_CONTACT_MAX_TRIANGLES, 0, overflow);
	}
	if (count == 0) {
		return ROUND_CONTACT_NONE;
	}
	const Vector3 a = to_godot(p_a);
	const Vector3 b = to_godot(p_b);
	real_t best = Math::INF;
	Vector3 best_core;
	Vector3 best_tri;
	for (PxU32 i = 0; i < count; i++) {
		PxTriangle tri;
		if (mesh.getType() == PxGeometryType::eTRIANGLEMESH) {
			PxMeshQuery::getTriangle(static_cast<const PxTriangleMeshGeometry &>(mesh), p_mesh_pose, tris[i], tri);
		} else {
			PxMeshQuery::getTriangle(static_cast<const PxHeightFieldGeometry &>(mesh), p_mesh_pose, tris[i], tri);
		}
		const Face3 face(to_godot(tri.verts[0]), to_godot(tri.verts[1]), to_godot(tri.verts[2]));
		if (a != b && Geometry3D::segment_intersects_triangle(a, b, face.vertex[0], face.vertex[1], face.vertex[2])) {
			return ROUND_CONTACT_CORE_INSIDE;
		}
		// Closest pair: an end of the core against the face, or the core
		// against one of the face's edges.
		const Vector3 ends[2] = { a, b };
		for (const Vector3 &end : ends) {
			const Vector3 on_tri = face.get_closest_point_to(end);
			const real_t d = end.distance_squared_to(on_tri);
			if (d < best) {
				best = d;
				best_core = end;
				best_tri = on_tri;
			}
		}
		for (int e = 0; e < 3; e++) {
			Vector3 on_core;
			Vector3 on_edge;
			Geometry3D::get_closest_points_between_segments(a, b, face.vertex[e], face.vertex[(e + 1) % 3], on_core, on_edge);
			const real_t d = on_core.distance_squared_to(on_edge);
			if (d < best) {
				best = d;
				best_core = on_core;
				best_tri = on_edge;
			}
		}
	}
	const real_t dist = Math::sqrt(best);
	if (dist < (real_t)1e-4) {
		return ROUND_CONTACT_CORE_INSIDE;
	}
	r_normal = to_px((best_core - best_tri) / dist);
	r_depth = p_radius - (PxReal)dist;
	r_point = to_px(best_tri);
	return ROUND_CONTACT_FOUND;
}

} //namespace

bool GodotPhysXSpace3D::test_body_motion(GodotPhysXBody3D *p_body, const PS3DT::MotionParameters &p_params, PS3DT::MotionResult *r_result) {
	ERR_FAIL_NULL_V(px_scene, false);
	ERR_FAIL_NULL_V(p_body, false);

	if (r_result) {
		*r_result = PS3DT::MotionResult();
		r_result->travel = p_params.motion;
		r_result->collision_safe_fraction = 1.0;
		r_result->collision_unsafe_fraction = 1.0;
	}

	const int shape_count = p_body->get_shape_count();
	if (shape_count == 0) {
		return false;
	}

	const PxReal margin = MAX((PxReal)p_params.margin, 0.0001f);
	// PhysX poses carry no scale, so the mover's node scale is baked into its
	// query geometry (combined with any per-shape transform scale).
	const Vector3 motion_scale = p_params.from.basis.get_scale();

	MotionFilter filter;
	filter.self_actor = p_body->get_px_actor();
	filter.self_body = p_body;
	filter.exclude_bodies = &p_params.exclude_bodies;
	filter.exclude_objects = &p_params.exclude_objects;
	filter.self_mask = p_body->get_collision_mask();
	PxQueryFilterData fd(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER);
	const PxVec3 motion_dir = p_params.motion.length() > CMP_EPSILON ? to_px(p_params.motion.normalized()) : PxVec3(0.0f);

	// --- Depenetration recovery -------------------------------------------------
	PxVec3 recover(0.0f);
	// Deepest penetration seen, used as the collision report when there's no
	// sweep hit but the body was pushed out of something.
	PxF32 rec_depth = 0.0f;
	PxVec3 rec_normal(0.0f);
	PxVec3 rec_point(0.0f);
	const PxRigidActor *rec_actor = nullptr;
	const PxShape *rec_shape = nullptr;
	int rec_local = 0;

	// Each body's push is weighted by its collision priority over the average of all it overlaps, as in Godot Physics
	// and Jolt: out of a high-priority body first, giving way to a low-priority one.
	const auto priority_of = [](const PxRigidActor *p_actor) -> PxReal {
		const GodotPhysXBody3D *other = actor_body(p_actor);
		return other ? (PxReal)other->get_collision_priority() : 1.0f;
	};

	for (int iter = 0; iter < 4; iter++) {
		PxVec3 iter_recover(0.0f);
		PxReal priority_sum = 0.0f;
		int push_count = 0;
		bool any = false;
		for (int i = 0; i < shape_count; i++) {
			const GodotPhysXBody3D::ShapeRef *sr = p_body->get_shape_ref(i);
			if (sr && !sr->disabled && sr->shape && sr->shape->is_separation_ray()) {
				// Push the body back until the ray's tip sits on what it hit --
				// the character stands on the ray (and steps up onto ledges
				// lower than it reaches).
				const SeparationRay ray = separation_ray(sr->shape, PxTransform(recover) * to_px(p_params.from), sr->xform, motion_scale);
				PxRaycastBuffer rh;
				PxVec3 push_dir;
				PxReal amount;
				if (px_scene->raycast(ray.origin, ray.dir, ray.length, rh, PxHitFlag::ePOSITION | PxHitFlag::eNORMAL, fd, &filter) &&
						rh.hasBlock && separation_ray_push(ray, rh.block, push_dir, amount)) {
					const PxReal priority = priority_of(rh.block.actor);
					iter_recover += push_dir * (amount * priority);
					priority_sum += priority;
					push_count++;
					any = true;
					if (iter == 0 && amount > rec_depth) {
						rec_depth = amount;
						rec_normal = push_dir;
						rec_point = rh.block.position;
						rec_actor = rh.block.actor;
						rec_shape = rh.block.shape;
						rec_local = i;
					}
				}
				continue;
			}
			if (!sr || sr->disabled || !sr->shape || !sr->shape->is_valid()) {
				continue;
			}
			const GodotPhysXShape3D::ScaledGeometry sg = sr->shape->scaled_geometry(motion_scale * sr->xform.basis.get_scale());
			const PxTransform pose = PxTransform(recover) * to_px(p_params.from) * to_px_scaled(sr->xform, motion_scale) * sg.local_pose;

			PxOverlapHit touches[16];
			PxOverlapBuffer buf(touches, 16);
			PxQueryFilterData ofd(fd.flags | PxQueryFlag::eNO_BLOCK);
			px_scene->overlap(sg.geom.any(), pose, buf, ofd, &filter);
			for (PxU32 t = 0; t < buf.getNbTouches(); t++) {
				const PxOverlapHit &h = buf.getTouch(t);
				PxVec3 dir;
				PxF32 depth;
				const PxTransform other_pose = h.actor->getGlobalPose() * h.shape->getLocalPose();
				if (PxGeometryQuery::computePenetration(dir, depth, sg.geom.any(), pose, h.shape->getGeometry(), other_pose)) {
					if (skip_one_sided_overlap(h.actor, h.shape, depth, dir, motion_dir, sg.geom.any(), pose)) {
						continue;
					}
					const PxReal priority = priority_of(h.actor);
					iter_recover += dir * ((depth + margin) * priority);
					priority_sum += priority;
					push_count++;
					any = true;
					if (iter == 0 && depth > rec_depth) {
						rec_depth = depth;
						rec_normal = dir;
						rec_point = pose.p;
						rec_actor = h.actor;
						rec_shape = h.shape;
						rec_local = i;
					}
				}
			}
		}
		if (!any) {
			break;
		}
		const PxReal average_priority = PxMax(priority_sum / (PxReal)push_count, (PxReal)CMP_EPSILON);
		recover += iter_recover * (0.4f / average_priority);
	}

	const PxVec3 recover_motion = recover;
	const PxTransform recovered_from = PxTransform(recover_motion) * to_px(p_params.from);

	// --- Sweep ---------------------------------------------------------------
	const real_t motion_len = p_params.motion.length();
	real_t safe_fraction = 1.0;
	PxSweepHit best_hit;
	int best_local = 0; // which of the body's shapes hit
	bool has_hit = false;

	// Extra depenetration from geometry that computePenetration() can't handle
	// (triangle meshes, height fields): the swept MTD below fills this in.
	PxVec3 mtd_recover(0.0f);

	if (motion_len > CMP_EPSILON) {
		const PxVec3 unit_dir = to_px(p_params.motion / motion_len);
		// A capsule or sphere that starts the sweep overlapping a triangle mesh or
		// height field is pushed out first and swept again from there (as Godot
		// Physics and Jolt recover before they sweep): a sweep from inside reports
		// only the push-out, and following that sideways along a step's edge lifts
		// the body over steps far too tall to walk up.
		bool resweep = false;
		PxSweepHit resting_hit;
		bool resting = false;
		int resting_local = 0;
		for (int pass = 0; pass < 2; pass++) {
			if (pass == 1) {
				if (!resweep) {
					break;
				}
				// The first sweep's floor, if it found nothing it was stopped by.
				resting = has_hit && safe_fraction == (real_t)1.0;
				resting_hit = best_hit;
				resting_local = best_local;
				safe_fraction = 1.0;
				best_hit = PxSweepHit();
				has_hit = false;
			}
			const PxTransform sweep_from = PxTransform(mtd_recover) * recovered_from;
			for (int i = 0; i < shape_count; i++) {
				const GodotPhysXBody3D::ShapeRef *sr = p_body->get_shape_ref(i);
				if (sr && !sr->disabled && sr->shape && sr->shape->is_separation_ray()) {
					// Rays only take part in the motion when snapping to the floor
					// (collide_separation_ray), or acting as a regular shape with
					// slide_on_slope -- as on Godot Physics and Jolt. The tip moves
					// with the body; cast it along the motion.
					if (!p_params.collide_separation_ray && !sr->shape->is_ray_sliding_on_slope()) {
						continue;
					}
					const SeparationRay ray = separation_ray(sr->shape, sweep_from, sr->xform, motion_scale);
					PxRaycastBuffer rh;
					if (px_scene->raycast(ray.origin + ray.dir * ray.length, unit_dir, (PxReal)motion_len, rh, PxHitFlag::ePOSITION | PxHitFlag::eNORMAL, fd, &filter) &&
							rh.hasBlock && rh.block.normal.dot(-unit_dir) >= 0.001f) {
						const real_t frac = CLAMP((real_t)rh.block.distance / motion_len, (real_t)0.0, (real_t)1.0);
						if (frac < safe_fraction) {
							safe_fraction = frac;
							best_hit.actor = rh.block.actor;
							best_hit.shape = rh.block.shape;
							best_hit.position = rh.block.position;
							best_hit.normal = rh.block.normal;
							best_hit.distance = rh.block.distance;
							best_hit.faceIndex = rh.block.faceIndex;
							best_local = i;
							has_hit = true;
						}
					}
					continue;
				}
				if (!sr || sr->disabled || !sr->shape || !sr->shape->is_valid()) {
					continue;
				}
				const GodotPhysXShape3D::ScaledGeometry sg = sr->shape->scaled_geometry(motion_scale * sr->xform.basis.get_scale());
				const PxTransform pose = sweep_from * to_px_scaled(sr->xform, motion_scale) * sg.local_pose;

				PxSweepBuffer hit;
				if (px_scene->sweep(sg.geom.any(), pose, unit_dir, (PxReal)motion_len, hit,
							PxHitFlag::ePOSITION | PxHitFlag::eNORMAL | PxHitFlag::eMTD,
							fd, &filter, nullptr, 0.0f) &&
						hit.hasBlock) {
					// Internal-edge fix: sweeping over a triangle-mesh surface catches
					// on the shared edges between facets and PhysX hands back the edge
					// normal (often axis-aligned, looks like a wall). A capsule or
					// sphere gets its true contact normal instead -- from the touch
					// point to the nearest point of its core -- which is straight up on
					// a flat floor's internal edges, and tilted on a real ledge's edge
					// as far as the ledge is low (so a low lip is walked up and a tall
					// step stops it, as on Godot Physics and Jolt). Other shapes get the
					// triangle's face normal, so a walking box slides on the surface
					// instead of hitting phantom steps.
					const PxGeometryType::Enum mover_type = sg.geom.any().getType();
					if (hit.block.actor && hit.block.shape && (mover_type == PxGeometryType::eCAPSULE || mover_type == PxGeometryType::eSPHERE) &&
							(hit.block.shape->getGeometry().getType() == PxGeometryType::eTRIANGLEMESH || hit.block.shape->getGeometry().getType() == PxGeometryType::eHEIGHTFIELD)) {
						const PxVec3 center = pose.p + unit_dir * PxMax(hit.block.distance, 0.0f);
						PxVec3 a = center;
						PxVec3 ab(0.0f);
						PxReal radius;
						if (mover_type == PxGeometryType::eCAPSULE) {
							// PhysX capsules lie along their local X axis.
							const PxCapsuleGeometry &capsule = static_cast<const PxCapsuleGeometry &>(sg.geom.any());
							const PxVec3 half = pose.q.getBasisVector0() * capsule.halfHeight;
							a = center - half;
							ab = half * 2.0f;
							radius = capsule.radius;
						} else {
							radius = static_cast<const PxSphereGeometry &>(sg.geom.any()).radius;
						}
						if (hit.block.distance <= 0.0f) {
							// Starts overlapping: take the contact from the triangles
							// themselves (see round_mesh_contact).
							PxVec3 normal;
							PxReal depth;
							PxVec3 point;
							const RoundContact contact = round_mesh_contact(sg.geom.any(), pose, a, a + ab, radius, hit.block.shape,
									hit.block.actor->getGlobalPose() * hit.block.shape->getLocalPose(), normal, depth, point);
							if (contact == ROUND_CONTACT_NONE) {
								continue;
							}
							if (contact == ROUND_CONTACT_FOUND) {
								hit.block.normal = normal;
								hit.block.distance = -PxMax(depth, 0.0f);
								hit.block.position = point;
							}
						} else {
							const PxReal len2 = ab.magnitudeSquared();
							const PxReal s = len2 > 1e-8f ? PxClamp((hit.block.position - a).dot(ab) / len2, 0.0f, 1.0f) : 0.0f;
							const PxVec3 to_core = a + ab * s - hit.block.position;
							const PxReal dist = to_core.magnitude();
							if (dist > 1e-4f) {
								hit.block.normal = to_core / dist;
							}
						}
					} else if (hit.block.actor && hit.block.shape && hit.block.faceIndex != 0xffffffffu &&
							hit.block.shape->getGeometry().getType() == PxGeometryType::eTRIANGLEMESH) {
						const PxTransform hit_pose = hit.block.actor->getGlobalPose() *
								hit.block.shape->getLocalPose();
						PxTriangle tri;
						PxMeshQuery::getTriangle(
								static_cast<const PxTriangleMeshGeometry &>(hit.block.shape->getGeometry()),
								hit_pose, hit.block.faceIndex, tri);
						PxVec3 face_n;
						tri.normal(face_n);
						if (face_n.dot(hit.block.normal) < 0.0f) {
							face_n = -face_n;
						}
						hit.block.normal = face_n;
					}
					// eMTD reports an initial overlap as a negative distance with the
					// push-out normal. The body isn't blocked from moving -- it just
					// needs depenetrating -- so record the push and don't clamp the
					// travel. This is the only depenetration path for tri-mesh /
					// height-field terrain (computePenetration() rejects those).
					if (hit.block.distance <= 0.0f) {
						const PxF32 pen = -hit.block.distance;
						if (skip_one_sided_overlap(hit.block.actor, hit.block.shape, -1.0f, hit.block.normal, motion_dir, sg.geom.any(), pose)) {
							continue;
						}
						mtd_recover += hit.block.normal * (pen + margin);
						const bool round = mover_type == PxGeometryType::eCAPSULE || mover_type == PxGeometryType::eSPHERE;
						// A sweep that starts overlapping a mesh reports only that
						// overlap, never what else of the mesh is ahead -- standing on
						// a floor, the edge of a step walked into -- so a capsule or
						// sphere sweeps again from where it's pushed out to. A push-out
						// back against the way the body moves (an edge or a step it
						// walks into) is left to that second sweep.
						const PxReal push_back = -(hit.block.normal.x * unit_dir.x + hit.block.normal.z * unit_dir.z);
						if (pass == 0 && round && (hit.block.shape->getGeometry().getType() == PxGeometryType::eTRIANGLEMESH || hit.block.shape->getGeometry().getType() == PxGeometryType::eHEIGHTFIELD)) {
							resweep = true;
							if (push_back > 0.02f) {
								continue;
							}
						}
						// Only report a floor-like overlap so move_and_slide keeps a
						// character grounded. Near-horizontal push-outs here are
						// almost always a facet edge the capsule is grazing -- just
						// depenetrate, don't treat it as a wall that stops the travel
						// (that leaves a walking character frozen mid-slope).
						// A capsule's or sphere's push-out is its true contact normal
						// (above), never a facet edge, so one it's pressed into -- a
						// wall, a step's edge, a lip -- stops the travel there and
						// move_and_slide slides the rest along it: up a low lip's
						// edge, not up a tall step's. Otherwise the body would sink
						// into the step a little each frame and be pushed out over
						// its top.
						const bool pressed = round && (push_back > 0.02f || (hit.block.normal.y <= 0.3f && hit.block.normal.dot(-unit_dir) >= 0.001f));
						// A floor it's moving straight away from isn't one: a jump leaves it, however deep it started.
						const bool leaving = hit.block.normal.dot(unit_dir) > 0.001f;
						if (!pressed && !leaving && hit.block.normal.y > 0.3f && (!has_hit || safe_fraction > (real_t)0.0)) {
							best_hit = hit.block;
							best_local = i;
							has_hit = true;
						} else if (pressed) {
							safe_fraction = 0.0;
							best_hit = hit.block;
							best_local = i;
							has_hit = true;
						}
						continue;
					}
					// Ignore contacts that don't actually oppose the motion: a hit
					// whose normal faces along (rather than against) the sweep is a
					// grazing/edge contact from sliding on a surface.
					const PxReal approach = hit.block.normal.dot(-unit_dir);
					if (approach < 0.001f) {
						continue;
					}
					// Stop the margin short of the surface, as Godot Physics and Jolt leave it. A character
					// resting in true contact rubs what it stands on through the kinematic capsule's friction,
					// and riding that body's motion feeds it back: a loose box spins up and throws it off.
					// (Limited for a glancing hit, where the same gap would cost a long way back along the motion.)
					const PxReal backoff = margin / PxMax(approach, 0.25f);
					const real_t frac = CLAMP((real_t)(hit.block.distance - backoff) / motion_len, (real_t)0.0, (real_t)1.0);
					if (frac < safe_fraction) {
						safe_fraction = frac;
						best_hit = hit.block;
						best_local = i;
						has_hit = true;
					}
				}
			}
		}
		if (!has_hit && resting) {
			best_hit = resting_hit;
			best_local = resting_local;
			has_hit = true;
		}
	}

	const PxVec3 total_recover = recover_motion + mtd_recover;

	if (r_result) {
		r_result->travel = to_godot(total_recover) + p_params.motion * safe_fraction;
		r_result->remainder = p_params.motion - p_params.motion * safe_fraction;
		r_result->collision_safe_fraction = safe_fraction;
		r_result->collision_unsafe_fraction = safe_fraction;

		// As for the floor-like overlap above: what the motion moves away from it didn't hit.
		const bool recovery_hit = p_params.recovery_as_collision && rec_actor && rec_depth > (PxReal)CMP_EPSILON &&
				(motion_len <= CMP_EPSILON || rec_normal.dot(to_px(p_params.motion / motion_len)) <= 0.001f);

		if (has_hit) {
			GodotPhysXBody3D *other = static_cast<GodotPhysXBody3D *>(best_hit.actor->userData);
			PS3DT::MotionCollision &c = r_result->collisions[0];
			c.position = to_godot(best_hit.position);
			c.normal = to_godot(best_hit.normal);
			c.collider = other ? other->get_self() : RID();
			c.collider_id = other ? other->get_instance_id() : ObjectID();
			c.collider_velocity = other ? other->get_velocity_at_position(c.position) : Vector3();
			c.local_shape = best_local;
			c.collider_shape = best_hit.shape ? (int)reinterpret_cast<uintptr_t>(best_hit.shape->userData) : 0;
			c.depth = margin;
			r_result->collision_count = 1;
			r_result->collision_depth = margin;
		} else if (recovery_hit) {
			GodotPhysXBody3D *other = static_cast<GodotPhysXBody3D *>(rec_actor->userData);
			PS3DT::MotionCollision &c = r_result->collisions[0];
			c.position = to_godot(rec_point);
			c.normal = to_godot(rec_normal);
			c.collider = other ? other->get_self() : RID();
			c.collider_id = other ? other->get_instance_id() : ObjectID();
			c.collider_velocity = other ? other->get_velocity_at_position(c.position) : Vector3();
			c.local_shape = rec_local;
			c.collider_shape = rec_shape ? (int)reinterpret_cast<uintptr_t>(rec_shape->userData) : 0;
			c.depth = rec_depth;
			r_result->collision_count = 1;
			r_result->collision_depth = rec_depth;
		}

		return has_hit || recovery_hit;
	}

	return has_hit || (p_params.recovery_as_collision && rec_depth > (PxReal)CMP_EPSILON);
}

void GodotPhysXSpace3D::_apply_separation_rays(real_t p_step) {
	if (separation_ray_bodies.is_empty() || p_step <= 0.0) {
		return;
	}
	// Each ray whose tip is in something gets an impulse at the contact, like
	// an inelastic solver contact along the ray (or the surface normal with
	// slide_on_slope), with friction: it stops the tip sinking further,
	// and lifts out only the depth past a small slop, a fraction per step
	// (Baumgarte). Lifting it out in one step kicks a body hard enough to flip
	// it when one ray meets a bump, and a bigger lift than that keeps pumping
	// energy in -- a sled on four rays rocked over a bump forever. Friction
	// (the two materials' coefficients combined as on Jolt, sqrt(a * b)) then
	// stops the contact sliding, up to mu times that push. Whatever it stands
	// on gets the opposite impulse if it's dynamic.
	constexpr PxReal SLOP = 0.02f; // m, as Jolt's penetration slop
	constexpr PxReal BAUMGARTE = 0.2f;
	constexpr PxReal MAX_SEPARATION_SPEED = 4.0f; // m/s
	for (GodotPhysXBody3D *body : separation_ray_bodies) {
		PxRigidDynamic *dyn = body->get_px_actor() ? body->get_px_actor()->is<PxRigidDynamic>() : nullptr;
		if (!dyn || !dyn->getScene() || dyn->isSleeping()) {
			continue;
		}
		MotionFilter filter;
		filter.self_actor = dyn;
		filter.self_body = body;
		filter.self_mask = body->get_collision_mask();
		const PxQueryFilterData fd(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER);

		const PxTransform pose = dyn->getGlobalPose();
		const PxVec3 com = pose.transform(dyn->getCMassLocalPose().p);
		const Vector3 scale = body->get_transform().basis.get_scale();
		for (int i = 0; i < body->get_shape_count(); i++) {
			const GodotPhysXBody3D::ShapeRef *sr = body->get_shape_ref(i);
			if (!sr || sr->disabled || !sr->shape || !sr->shape->is_separation_ray()) {
				continue;
			}
			const SeparationRay ray = separation_ray(sr->shape, pose, sr->xform, scale);
			PxRaycastBuffer rh;
			PxVec3 n;
			PxReal amount;
			if (!px_scene->raycast(ray.origin, ray.dir, ray.length, rh, PxHitFlag::ePOSITION | PxHitFlag::eNORMAL, fd, &filter) ||
					!rh.hasBlock || !separation_ray_push(ray, rh.block, n, amount)) {
				continue;
			}
			const PxVec3 contact = rh.block.position;
			const PxVec3 r = contact - com;
			// Velocity change at the contact, along n, per unit impulse.
			PxVec3 dl, da;
			PxRigidBodyExt::computeVelocityDeltaFromImpulse(*dyn, n, r.cross(n), dl, da);
			const PxReal k = dl.dot(n) + da.cross(r).dot(n);
			if (k <= 0.0f) {
				continue;
			}
			const PxReal vn = (dyn->getLinearVelocity() + dyn->getAngularVelocity().cross(r)).dot(n);
			const PxReal target = MIN(MAX(amount - SLOP, 0.0f) * BAUMGARTE / (PxReal)p_step, MAX_SEPARATION_SPEED);
			if (vn >= target) {
				continue;
			}
			const PxReal jn = (target - vn) / k;
			PxVec3 total = n * jn;

			// Friction: cancel the contact's sliding velocity (as it will be
			// after the push), at most mu * jn.
			PxReal mu = (PxReal)(real_t)body->get_param(PS3DE::BODY_PARAM_FRICTION);
			PxMaterial *other_material = nullptr;
			if (rh.block.shape && rh.block.shape->getNbMaterials() > 0) {
				rh.block.shape->getMaterials(&other_material, 1);
			}
			mu = other_material ? PxSqrt(MAX(mu, 0.0f) * MAX(other_material->getDynamicFriction(), 0.0f)) : MAX(mu, 0.0f);
			const PxVec3 v_after = dyn->getLinearVelocity() + dl * jn + (dyn->getAngularVelocity() + da * jn).cross(r);
			PxVec3 vt = v_after - n * v_after.dot(n);
			const PxReal vt_len = vt.magnitude();
			if (mu > 0.0f && vt_len > 1e-4f) {
				const PxVec3 t = vt / vt_len;
				PxVec3 tl, ta;
				PxRigidBodyExt::computeVelocityDeltaFromImpulse(*dyn, t, r.cross(t), tl, ta);
				const PxReal kt = tl.dot(t) + ta.cross(r).dot(t);
				if (kt > 0.0f) {
					total -= t * MIN(vt_len / kt, mu * jn);
				}
			}

			PxRigidBodyExt::addForceAtPos(*dyn, total, contact, PxForceMode::eIMPULSE, false);
			if (PxRigidDynamic *other = rh.block.actor ? rh.block.actor->is<PxRigidDynamic>() : nullptr) {
				if (!(other->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC)) {
					PxRigidBodyExt::addForceAtPos(*other, -total, contact, PxForceMode::eIMPULSE, true);
				}
			}
		}
	}
}
