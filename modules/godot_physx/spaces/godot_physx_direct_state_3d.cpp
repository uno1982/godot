/**************************************************************************/
/*  godot_physx_direct_state_3d.cpp                                       */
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

#include "godot_physx_direct_state_3d.h"

#include "../godot_physx_conversions.h"
#include "../godot_physx_server_3d.h"
#include "../objects/godot_physx_area_3d.h"
#include "../objects/godot_physx_body_3d.h"
#include "../shapes/godot_physx_shape_3d.h"
#include "godot_physx_space_3d.h"

#include "core/error/error_macros.h"
#include "core/math/math_defs.h"
#include "core/object/object.h"
#include "core/templates/hash_set.h"
#include "core/templates/local_vector.h"

#include <PxImmediateMode.h>
#include <PxPhysicsAPI.h>

using namespace physx;

/* ------------------------------------------------------------------------ */
/*  Direct body state                                                       */
/* ------------------------------------------------------------------------ */

Vector3 GodotPhysXDirectBodyState3D::get_total_gravity() const {
	GodotPhysXSpace3D *sp = body->get_space();
	return sp ? sp->get_body_total_gravity(body) : Vector3();
}

real_t GodotPhysXDirectBodyState3D::get_total_linear_damp() const {
	return body->get_total_linear_damp();
}

real_t GodotPhysXDirectBodyState3D::get_total_angular_damp() const {
	return body->get_total_angular_damp();
}

Vector3 GodotPhysXDirectBodyState3D::get_center_of_mass() const {
	return body->get_center_of_mass_relative();
}

Vector3 GodotPhysXDirectBodyState3D::get_center_of_mass_local() const {
	return body->get_center_of_mass_local();
}

Basis GodotPhysXDirectBodyState3D::get_principal_inertia_axes() const {
	return body->get_principal_inertia_axes();
}

Vector3 GodotPhysXDirectBodyState3D::get_inverse_inertia() const {
	return body->get_inverse_inertia();
}

real_t GodotPhysXDirectBodyState3D::get_inverse_mass() const {
	const real_t m = body->get_mass();
	return m > 0.0 ? 1.0 / m : 0.0;
}

Basis GodotPhysXDirectBodyState3D::get_inverse_inertia_tensor() const {
	using namespace physx;
	if (PxRigidActor *actor = body->get_px_actor()) {
		if (PxRigidDynamic *dyn = actor->is<PxRigidDynamic>()) {
			// PhysX stores inertia diagonalized in the body's own principal-axis
			// frame (getCMassLocalPose(), not necessarily the actor's own local
			// axes); anything driving a body purely through
			// PhysicsDirectBodyState3D (e.g. VehicleBody3D's wheel friction)
			// needs the WORLD-space tensor this base class's contract promises
			// -- an identity stub here silently fed a wrong-but-plausible value
			// into any such calculation instead of the real one. A real repro
			// (VehicleBody3D on this backend) confirmed this specific stub was
			// NOT the cause of two separate observed bugs (a stalled car, a
			// runaway steering spin -- both traced to unrelated causes; see
			// their own commits/notes) -- swapping this function between the
			// identity stub and this real computation produced byte-identical
			// results in both repros. Kept anyway: it's still a real, confirmed
			// gap against the base class's own documented contract, and a
			// wrong value here would matter for any scenario with real
			// rotational coupling neither repro happened to exercise.
			const PxVec3 inv_inertia = dyn->getMassSpaceInvInertiaTensor();
			const PxQuat principal_rot = dyn->getGlobalPose().q * dyn->getCMassLocalPose().q;
			const Basis r(to_godot(principal_rot));
			Basis diag;
			diag[0] = Vector3(inv_inertia.x, 0, 0);
			diag[1] = Vector3(0, inv_inertia.y, 0);
			diag[2] = Vector3(0, 0, inv_inertia.z);
			return r * diag * r.transposed();
		}
	}
	return Basis();
}

void GodotPhysXDirectBodyState3D::set_linear_velocity(const Vector3 &p_velocity) {
	body->set_linear_velocity(p_velocity);
}

Vector3 GodotPhysXDirectBodyState3D::get_linear_velocity() const {
	return body->get_linear_velocity();
}

void GodotPhysXDirectBodyState3D::set_angular_velocity(const Vector3 &p_velocity) {
	body->set_angular_velocity(p_velocity);
}

Vector3 GodotPhysXDirectBodyState3D::get_angular_velocity() const {
	return body->get_angular_velocity();
}

void GodotPhysXDirectBodyState3D::set_transform(const Transform3D &p_transform) {
	body->set_state(PS3DE::BODY_STATE_TRANSFORM, p_transform);
}

Transform3D GodotPhysXDirectBodyState3D::get_transform() const {
	return body->get_transform();
}

Vector3 GodotPhysXDirectBodyState3D::get_velocity_at_local_position(const Vector3 &p_position) const {
	// p_position is an offset from the body origin in world axes
	// (CharacterBody3D passes the floor contact point minus the platform's
	// origin).
	return body->get_velocity_at_position(body->get_transform().origin + p_position);
}

void GodotPhysXDirectBodyState3D::apply_central_impulse(const Vector3 &p_impulse) {
	body->apply_central_impulse(p_impulse);
}

void GodotPhysXDirectBodyState3D::apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position) {
	body->apply_impulse(p_impulse, p_position);
}

void GodotPhysXDirectBodyState3D::apply_torque_impulse(const Vector3 &p_impulse) {
	body->apply_torque_impulse(p_impulse);
}

void GodotPhysXDirectBodyState3D::apply_central_force(const Vector3 &p_force) {
	body->apply_central_force(p_force);
}

void GodotPhysXDirectBodyState3D::apply_force(const Vector3 &p_force, const Vector3 &p_position) {
	body->apply_force(p_force, p_position);
}

void GodotPhysXDirectBodyState3D::apply_torque(const Vector3 &p_torque) {
	body->apply_torque(p_torque);
}

void GodotPhysXDirectBodyState3D::add_constant_central_force(const Vector3 &p_force) {
	body->add_constant_central_force(p_force);
}

void GodotPhysXDirectBodyState3D::add_constant_force(const Vector3 &p_force, const Vector3 &p_position) {
	body->add_constant_force(p_force, p_position);
}

void GodotPhysXDirectBodyState3D::add_constant_torque(const Vector3 &p_torque) {
	body->add_constant_torque(p_torque);
}

void GodotPhysXDirectBodyState3D::set_constant_force(const Vector3 &p_force) {
	body->set_constant_force(p_force);
}

Vector3 GodotPhysXDirectBodyState3D::get_constant_force() const {
	return body->get_constant_force();
}

void GodotPhysXDirectBodyState3D::set_constant_torque(const Vector3 &p_torque) {
	body->set_constant_torque(p_torque);
}

Vector3 GodotPhysXDirectBodyState3D::get_constant_torque() const {
	return body->get_constant_torque();
}

void GodotPhysXDirectBodyState3D::set_collision_layer(uint32_t p_layer) {
	body->set_collision_layer(p_layer);
}

uint32_t GodotPhysXDirectBodyState3D::get_collision_layer() const {
	return body->get_collision_layer();
}

void GodotPhysXDirectBodyState3D::set_collision_mask(uint32_t p_mask) {
	body->set_collision_mask(p_mask);
}

uint32_t GodotPhysXDirectBodyState3D::get_collision_mask() const {
	return body->get_collision_mask();
}

void GodotPhysXDirectBodyState3D::set_sleep_state(bool p_sleep) {
	body->set_sleep_state(p_sleep);
}

bool GodotPhysXDirectBodyState3D::is_sleeping() const {
	return body->is_sleeping();
}

real_t GodotPhysXDirectBodyState3D::get_step() const {
	GodotPhysXSpace3D *sp = body->get_space();
	return sp ? sp->get_last_step() : 0.0;
}

RequiredResult<PhysicsDirectSpaceState3D> GodotPhysXDirectBodyState3D::get_space_state() {
	return body->get_space()->get_direct_state();
}

int GodotPhysXDirectBodyState3D::get_contact_count() const {
	return body->get_contact_count();
}

Vector3 GodotPhysXDirectBodyState3D::get_contact_local_position(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, body->get_contact_count(), Vector3());
	return body->get_contact(p_contact_idx).position;
}

Vector3 GodotPhysXDirectBodyState3D::get_contact_local_normal(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, body->get_contact_count(), Vector3());
	return body->get_contact(p_contact_idx).normal;
}

Vector3 GodotPhysXDirectBodyState3D::get_contact_impulse(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, body->get_contact_count(), Vector3());
	return body->get_contact(p_contact_idx).impulse;
}

int GodotPhysXDirectBodyState3D::get_contact_local_shape(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, body->get_contact_count(), 0);
	return body->get_contact(p_contact_idx).local_shape;
}

Vector3 GodotPhysXDirectBodyState3D::get_contact_local_velocity_at_position(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, body->get_contact_count(), Vector3());
	return body->get_contact(p_contact_idx).local_velocity;
}

RID GodotPhysXDirectBodyState3D::get_contact_collider(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, body->get_contact_count(), RID());
	return body->get_contact(p_contact_idx).collider;
}

Vector3 GodotPhysXDirectBodyState3D::get_contact_collider_position(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, body->get_contact_count(), Vector3());
	return body->get_contact(p_contact_idx).position;
}

ObjectID GodotPhysXDirectBodyState3D::get_contact_collider_id(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, body->get_contact_count(), ObjectID());
	return body->get_contact(p_contact_idx).collider_id;
}

int GodotPhysXDirectBodyState3D::get_contact_collider_shape(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, body->get_contact_count(), 0);
	return body->get_contact(p_contact_idx).collider_shape;
}

Vector3 GodotPhysXDirectBodyState3D::get_contact_collider_velocity_at_position(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, body->get_contact_count(), Vector3());
	return body->get_contact(p_contact_idx).collider_velocity;
}

/* ------------------------------------------------------------------------ */
/*  Direct space state (scene queries)                                      */
/* ------------------------------------------------------------------------ */

namespace {

_FORCE_INLINE_ GodotPhysXBody3D *body_of(const PxActor *p_actor) {
	return p_actor ? static_cast<GodotPhysXBody3D *>(p_actor->userData) : nullptr;
}

_FORCE_INLINE_ int shape_index_of(const PxShape *p_shape) {
	return p_shape ? (int)reinterpret_cast<uintptr_t>(p_shape->userData) : 0;
}

// An area's actor carries the GodotPhysXArea3D in userData (a body's carries the GodotPhysXBody3D); its name tells
// them apart (not the trigger flag: a passive area's shapes aren't triggers).
_FORCE_INLINE_ bool is_area_shape(const PxShape *p_shape) {
	return p_shape && GodotPhysXArea3D::is_area_actor(p_shape->getActor());
}

_FORCE_INLINE_ GodotPhysXArea3D *area_of(const PxActor *p_actor) {
	return p_actor ? static_cast<GodotPhysXArea3D *>(p_actor->userData) : nullptr;
}

// What a query hit: a body or an area.
struct QueryHitObject {
	RID rid;
	ObjectID instance_id;
	GodotPhysXBody3D *body = nullptr;
};

QueryHitObject hit_object(const PxRigidActor *p_actor, const PxShape *p_shape) {
	QueryHitObject o;
	if (is_area_shape(p_shape)) {
		if (GodotPhysXArea3D *area = area_of(p_actor)) {
			o.rid = area->get_self();
			o.instance_id = area->get_instance_id();
		}
	} else if (GodotPhysXBody3D *body = body_of(p_actor)) {
		o.rid = body->get_self();
		o.instance_id = body->get_instance_id();
		o.body = body;
	}
	return o;
}

// Applies Godot's collision mask, RID exclude list, collide_with_bodies /
// collide_with_areas, and -- for the viewport's picking ray -- the objects'
// input_ray_pickable.
class QueryFilter : public PxQueryFilterCallback {
public:
	const HashSet<RID> *exclude = nullptr;
	uint32_t collision_mask = UINT32_MAX;
	bool collide_with_bodies = true;
	bool collide_with_areas = false;
	bool picking = false;

	template <typename T>
	void set_from(const T &p_parameters) {
		exclude = &p_parameters.exclude;
		collision_mask = p_parameters.collision_mask;
		collide_with_bodies = p_parameters.collide_with_bodies;
		collide_with_areas = p_parameters.collide_with_areas;
	}

	virtual PxQueryHitType::Enum preFilter(const PxFilterData &, const PxShape *p_shape, const PxRigidActor *p_actor, PxHitFlags &) override {
		RID self;
		uint32_t layer = 0;
		bool pickable = true;
		if (is_area_shape(p_shape)) {
			const GodotPhysXArea3D *a = collide_with_areas ? area_of(p_actor) : nullptr;
			if (!a) {
				return PxQueryHitType::eNONE;
			}
			self = a->get_self();
			layer = a->get_collision_layer();
			pickable = a->is_ray_pickable();
		} else {
			const GodotPhysXBody3D *b = collide_with_bodies ? body_of(p_actor) : nullptr;
			if (!b) {
				return PxQueryHitType::eNONE;
			}
			self = b->get_self();
			layer = b->get_collision_layer();
			pickable = b->is_ray_pickable();
		}
		if ((layer & collision_mask) == 0) {
			return PxQueryHitType::eNONE;
		}
		if (picking && !pickable) {
			return PxQueryHitType::eNONE;
		}
		if (exclude && exclude->has(self)) {
			return PxQueryHitType::eNONE;
		}
		return PxQueryHitType::eBLOCK;
	}

	virtual PxQueryHitType::Enum postFilter(const PxFilterData &, const PxQueryHit &, const PxShape *, const PxRigidActor *) override {
		return PxQueryHitType::eBLOCK;
	}
};

const GodotPhysXShape3D *godot_shape_of(const PxRigidActor *p_actor, const PxShape *p_shape) {
	const GodotPhysXBody3D *body = is_area_shape(p_shape) ? nullptr : body_of(p_actor);
	if (!body || !p_shape) {
		return nullptr;
	}
	const GodotPhysXBody3D::ShapeRef *sr = body->get_shape_ref(shape_index_of(p_shape));
	return sr ? sr->shape : nullptr;
}

// Ray queries: a trimesh back face only counts when the shape has
// backface_collision on AND the query asks for back faces (Jolt's rule).
// eMESH_BOTH_SIDES (needed for hit_back_faces on height fields) is cleared for
// triangle meshes: PhysX hands a mesh's one closest hit to postFilter, so
// letting it see back faces there would hide a front face behind them, and on a
// back-face mesh it ties each triangle with its coplanar flipped copy (half the
// normals then point away from the ray). One-sided, a ray meets the original
// from the front and the flipped copy from behind -- always facing the ray.
class RayQueryFilter : public QueryFilter {
public:
	bool hit_back_faces = true;
	bool hit_from_inside = false;

	virtual PxQueryHitType::Enum preFilter(const PxFilterData &p_data, const PxShape *p_shape, const PxRigidActor *p_actor, PxHitFlags &r_flags) override {
		const PxQueryHitType::Enum type = QueryFilter::preFilter(p_data, p_shape, p_actor, r_flags);
		if (type != PxQueryHitType::eNONE && p_shape->getGeometry().getType() == PxGeometryType::eTRIANGLEMESH) {
			r_flags.clear(PxHitFlag::eMESH_BOTH_SIDES);
		}
		return type;
	}

	virtual PxQueryHitType::Enum postFilter(const PxFilterData &, const PxQueryHit &p_hit, const PxShape *p_shape, const PxRigidActor *p_actor) override {
		// A ray that STARTS inside a solid shape: PhysX reports it at distance 0. Godot (and Jolt) skip that shape
		// unless hit_from_inside is set -- character code casts from inside its own capsule (foot IK, ground and
		// ledge probes) and must reach the ground below. Meshes and height fields have no inside: left as they are.
		if (!hit_from_inside && p_shape && static_cast<const PxLocationHit &>(p_hit).distance <= 0.0f) {
			const PxGeometryType::Enum gt = p_shape->getGeometry().getType();
			if (gt == PxGeometryType::eSPHERE || gt == PxGeometryType::eCAPSULE || gt == PxGeometryType::eBOX ||
					gt == PxGeometryType::eCONVEXMESH) {
				return PxQueryHitType::eNONE;
			}
		}
		if (!p_shape || !p_actor || p_hit.faceIndex == 0xFFFFFFFF || p_shape->getGeometry().getType() != PxGeometryType::eTRIANGLEMESH) {
			return PxQueryHitType::eBLOCK;
		}
		const GodotPhysXShape3D *shape = godot_shape_of(p_actor, p_shape);
		if (!shape) {
			return PxQueryHitType::eBLOCK;
		}
		if (!shape->has_backface_collision() || hit_back_faces) {
			return PxQueryHitType::eBLOCK; // one-sided (see preFilter): only faces toward the ray are hit
		}
		// A flipped copy is a back face of the source triangle.
		bool back = false;
		shape->source_face_index(p_hit.faceIndex, back);
		return back ? PxQueryHitType::eNONE : PxQueryHitType::eBLOCK;
	}
};

GodotPhysXShape3D *query_shape(RID p_shape_rid) {
	GodotPhysXServer3D *server = GodotPhysXServer3D::get_singleton();
	if (!server) {
		return nullptr;
	}
	GodotPhysXShape3D *shape = server->get_shape(p_shape_rid);
	if (!shape || !(shape->is_valid() || shape->is_separation_ray())) {
		return nullptr;
	}
	return shape;
}

// A SeparationRayShape3D has no PhysX geometry. What it touches is what a ray along it (its +Z) hits; moved, it's swept
// as a capsule too thin to matter.
constexpr float RAY_SHAPE_RADIUS = 0.0005f;

struct RayShape {
	Vector3 from;
	Vector3 direction;
	real_t length = 0.0;

	RayShape(const GodotPhysXShape3D *p_shape, const Transform3D &p_transform) {
		const Vector3 along = p_transform.basis.get_column(2) * p_shape->get_ray_length();
		from = p_transform.origin;
		length = along.length();
		direction = length > CMP_EPSILON ? along / length : Vector3(0, 0, 1);
	}

	Vector3 get_tip() const { return from + direction * length; }
};

// The shapes a ray shape touches, up to p_max: those its ray enters from outside.
void ray_shape_touches(PxScene *p_scene, const RayShape &p_ray, const PS3DT::ShapeParameters &p_parameters, int p_max, LocalVector<PxRaycastHit> &r_hits) {
	r_hits.clear();
	if (p_max <= 0 || p_ray.length <= CMP_EPSILON) {
		return;
	}
	RayQueryFilter filter;
	filter.set_from(p_parameters);
	const PxQueryFilterData fd(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER | PxQueryFlag::ePOSTFILTER | PxQueryFlag::eNO_BLOCK);
	r_hits.resize(p_max);
	PxRaycastBuffer buffer(r_hits.ptr(), (PxU32)p_max);
	p_scene->raycast(to_px(p_ray.from), to_px(p_ray.direction), (PxReal)p_ray.length, buffer, PxHitFlag::ePOSITION | PxHitFlag::eNORMAL | PxHitFlag::eFACE_INDEX, fd, &filter);
	r_hits.resize(buffer.getNbTouches());
}

// A ray shape on the move meets what it wasn't touching already (as on Godot Physics and Jolt).
class RaySweepFilter : public QueryFilter {
public:
	virtual PxQueryHitType::Enum postFilter(const PxFilterData &, const PxQueryHit &p_hit, const PxShape *, const PxRigidActor *) override {
		return static_cast<const PxLocationHit &>(p_hit).distance <= 0.0f ? PxQueryHitType::eNONE : PxQueryHitType::eBLOCK;
	}
};

// How far a shape moving from p_pose, first stopped at p_distance, has to go to overlap what it met: a query for the
// contact there finds it (as ShapeCast3D does). PhysX's sweeps of boxes and hulls stop a few millimeters short.
real_t overlap_distance(const PxGeometry &p_shape, const PxTransform &p_pose, const PxVec3 &p_direction, real_t p_distance, const PxSweepHit &p_hit) {
	const PxTransform collider_pose = p_hit.actor->getGlobalPose() * p_hit.shape->getLocalPose();
	real_t further = 0.001;
	for (; further < 0.05; further *= 2.0) {
		const PxTransform pose(p_pose.p + p_direction * PxReal(p_distance + further), p_pose.q);
		if (PxGeometryQuery::overlap(p_shape, pose, p_hit.shape->getGeometry(), collider_pose)) {
			break;
		}
	}
	return p_distance + further;
}

// Where a query's shape and a collider touch: a point on each, and which way the shape has to move to come out.
struct QueryContact {
	Vector3 on_shape;
	Vector3 on_collider;
	Vector3 normal;
	real_t depth = 0.0;
};

class QueryContactRecorder : public immediate::PxContactRecorder {
public:
	LocalVector<QueryContact> &contacts;

	explicit QueryContactRecorder(LocalVector<QueryContact> &r_contacts) :
			contacts(r_contacts) {}

	virtual bool recordContacts(const PxContactPoint *p_points, PxU32 p_count, PxU32) override {
		for (PxU32 i = 0; i < p_count; i++) {
			if (p_points[i].separation > 0.0f) {
				continue;
			}
			QueryContact contact;
			contact.normal = to_godot(p_points[i].normal);
			contact.depth = -p_points[i].separation;
			contact.on_collider = to_godot(p_points[i].point);
			contact.on_shape = contact.on_collider - contact.normal * contact.depth;
			contacts.push_back(contact);
		}
		return true;
	}
};

// PhysX's contact cache, for the one call.
class QueryContactCache : public PxCacheAllocator {
	alignas(16) PxU8 stack[16384];
	LocalVector<PxU8 *> heap;
	PxU32 used = 0;

public:
	virtual PxU8 *allocateCacheData(const PxU32 p_size) override {
		const PxU32 size = (p_size + 15) & ~15u;
		if (used + size <= sizeof(stack)) {
			used += size;
			return stack + used - size;
		}
		heap.push_back(static_cast<PxU8 *>(memalloc(size + 16)));
		return reinterpret_cast<PxU8 *>((reinterpret_cast<uintptr_t>(heap[heap.size() - 1]) + 15) & ~uintptr_t(15));
	}

	~QueryContactCache() {
		for (PxU8 *block : heap) {
			memfree(block);
		}
	}
};

// The contacts between a query's shape and a collider it overlaps.
void query_contacts(const PxGeometry &p_shape, const PxTransform &p_pose, const PxOverlapHit &p_hit, LocalVector<QueryContact> &r_contacts) {
	r_contacts.clear();
	const PxGeometry &collider = p_hit.shape->getGeometry();
	const PxTransform collider_pose = p_hit.actor->getGlobalPose() * p_hit.shape->getLocalPose();
	const bool surface = p_shape.getType() >= PxGeometryType::eTRIANGLEMESH;
	if (!surface || collider.getType() < PxGeometryType::eTRIANGLEMESH) {
		const PxGeometry *shape_list = &p_shape;
		const PxGeometry *collider_list = &collider;
		PxCache cache;
		QueryContactCache allocator;
		QueryContactRecorder recorder(r_contacts);
		immediate::PxGenerateContacts(&shape_list, &collider_list, &p_pose, &collider_pose, &cache, 1, recorder, 0.001f, 0.01f, 1.0f, allocator);
		// PhysX gives a contact's point on either one, by the pair of types. On the collider, it's inside the shape (and
		// so is a point half as deep); on the shape, half the depth on is outside it, by that much. Asked of a solid one of
		// the two. (pointDistance() returns the square distance, 0 inside.)
		for (QueryContact &contact : r_contacts) {
			const Vector3 point = contact.on_collider;
			const Vector3 half = contact.normal * (contact.depth * 0.5);
			const real_t outside = 0.25 * contact.depth * 0.25 * contact.depth;
			const bool on_shape = surface
					? PxGeometryQuery::pointDistance(to_px(point + half), collider, collider_pose) < outside
					: PxGeometryQuery::pointDistance(to_px(point - half), p_shape, p_pose) > outside;
			if (on_shape) {
				contact.on_shape = point;
				contact.on_collider = point + contact.normal * contact.depth;
			}
		}
	}
}

// If a collider's contacts go deeper than r_deepest: the new depth, and where, at the middle of the contacts that face
// the same way there (a box flat on a wall: the middle of where they meet, not one of its corners).
bool deeper_contact(const LocalVector<QueryContact> &p_contacts, real_t &r_deepest, Vector3 &r_point, Vector3 &r_normal) {
	const QueryContact *best = nullptr;
	for (const QueryContact &contact : p_contacts) {
		if (best == nullptr || contact.depth > best->depth) {
			best = &contact;
		}
	}
	if (best == nullptr || best->depth <= r_deepest) {
		return false;
	}
	Vector3 middle;
	int count = 0;
	for (const QueryContact &contact : p_contacts) {
		if (contact.depth > best->depth - 0.001 && contact.normal.dot(best->normal) > 0.999) {
			middle += contact.on_collider;
			count++;
		}
	}
	r_deepest = best->depth;
	r_point = middle / count;
	r_normal = best->normal;
	return true;
}

} //namespace

bool GodotPhysXDirectSpaceState3D::intersect_ray(const PS3DT::RayParameters &p_parameters, PS3DT::RayResult &r_result) {
	PxScene *scene = space ? space->get_px_scene() : nullptr;
	ERR_FAIL_NULL_V(scene, false);

	const Vector3 delta = p_parameters.to - p_parameters.from;
	const real_t dist = delta.length();
	if (dist <= CMP_EPSILON) {
		return false;
	}

	RayQueryFilter filter;
	filter.set_from(p_parameters);
	filter.picking = p_parameters.pick_ray;
	filter.hit_back_faces = p_parameters.hit_back_faces;
	filter.hit_from_inside = p_parameters.hit_from_inside;

	PxQueryFilterData fd(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER | PxQueryFlag::ePOSTFILTER);
	PxHitFlags hit_flags = PxHitFlag::ePOSITION | PxHitFlag::eNORMAL | PxHitFlag::eFACE_INDEX;
	if (p_parameters.hit_back_faces) {
		hit_flags |= PxHitFlag::eMESH_BOTH_SIDES;
	}

	PxRaycastBuffer hit;
	const bool has_hit = scene->raycast(to_px(p_parameters.from), to_px(delta / dist), (PxReal)dist, hit, hit_flags, fd, &filter);
	if (!has_hit || !hit.hasBlock) {
		return false;
	}

	const PxRaycastHit &b = hit.block;
	const QueryHitObject o = hit_object(b.actor, b.shape);
	r_result.position = to_godot(b.position);
	// Started inside (hit_from_inside): Godot reports a zero normal there.
	r_result.normal = b.distance <= 0.0f ? Vector3() : to_godot(b.normal);
	r_result.rid = o.rid;
	r_result.collider_id = o.instance_id;
	r_result.shape = shape_index_of(b.shape);
	r_result.face_index = (b.faceIndex == 0xFFFFFFFF) ? -1 : (int)b.faceIndex;
	if (r_result.face_index >= 0 && b.shape && b.shape->getGeometry().getType() == PxGeometryType::eTRIANGLEMESH) {
		// Godot's face order, not the cooked one.
		if (const GodotPhysXShape3D *shape = godot_shape_of(b.actor, b.shape)) {
			bool back = false;
			r_result.face_index = shape->source_face_index(b.faceIndex, back);
		}
	}
	return true;
}

int GodotPhysXDirectSpaceState3D::intersect_point(const PS3DT::PointParameters &p_parameters, PS3DT::ShapeResult *r_results, int p_result_max) {
	PxScene *scene = space ? space->get_px_scene() : nullptr;
	ERR_FAIL_NULL_V(scene, 0);
	if (p_result_max <= 0) {
		return 0;
	}

	QueryFilter filter;
	filter.set_from(p_parameters);
	PxQueryFilterData fd(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER | PxQueryFlag::eNO_BLOCK);

	LocalVector<PxOverlapHit> touches;
	touches.resize(p_result_max);
	PxOverlapBuffer buf(touches.ptr(), (PxU32)p_result_max);

	// A near-zero sphere approximates a point overlap.
	const PxSphereGeometry probe(0.001f);
	scene->overlap(probe, PxTransform(to_px(p_parameters.position)), buf, fd, &filter);

	int count = 0;
	for (PxU32 i = 0; i < buf.getNbTouches() && count < p_result_max; i++) {
		const QueryHitObject o = hit_object(buf.getTouch(i).actor, buf.getTouch(i).shape);
		if (!o.rid.is_valid()) {
			continue;
		}
		r_results[count].rid = o.rid;
		r_results[count].collider_id = o.instance_id;
		r_results[count].shape = shape_index_of(buf.getTouch(i).shape);
		count++;
	}
	return count;
}

int GodotPhysXDirectSpaceState3D::intersect_shape(const PS3DT::ShapeParameters &p_parameters, PS3DT::ShapeResult *r_results, int p_result_max) {
	PxScene *scene = space ? space->get_px_scene() : nullptr;
	ERR_FAIL_NULL_V(scene, 0);
	GodotPhysXShape3D *shape = query_shape(p_parameters.shape_rid);
	ERR_FAIL_NULL_V(shape, 0);
	if (shape->is_separation_ray()) {
		LocalVector<PxRaycastHit> hits;
		ray_shape_touches(scene, RayShape(shape, p_parameters.transform), p_parameters, p_result_max, hits);
		int found = 0;
		for (const PxRaycastHit &hit : hits) {
			const QueryHitObject o = hit_object(hit.actor, hit.shape);
			if (!o.rid.is_valid()) {
				continue;
			}
			r_results[found].rid = o.rid;
			r_results[found].collider_id = o.instance_id;
			r_results[found].shape = shape_index_of(hit.shape);
			found++;
		}
		return found;
	}
	const GodotPhysXShape3D::ScaledGeometry g = shape->scaled_geometry(p_parameters.transform.basis.get_scale());
	if (p_result_max <= 0) {
		return 0;
	}

	QueryFilter filter;
	filter.set_from(p_parameters);
	PxQueryFilterData fd(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER | PxQueryFlag::eNO_BLOCK);

	LocalVector<PxOverlapHit> touches;
	touches.resize(p_result_max);
	PxOverlapBuffer buf(touches.ptr(), (PxU32)p_result_max);

	const PxTransform pose = to_px(p_parameters.transform) * g.local_pose;
	scene->overlap(g.geom.any(), pose, buf, fd, &filter);

	int count = 0;
	for (PxU32 i = 0; i < buf.getNbTouches() && count < p_result_max; i++) {
		const QueryHitObject o = hit_object(buf.getTouch(i).actor, buf.getTouch(i).shape);
		if (!o.rid.is_valid()) {
			continue;
		}
		r_results[count].rid = o.rid;
		r_results[count].collider_id = o.instance_id;
		r_results[count].shape = shape_index_of(buf.getTouch(i).shape);
		count++;
	}
	return count;
}

bool GodotPhysXDirectSpaceState3D::cast_motion(const PS3DT::ShapeParameters &p_parameters, real_t &p_closest_safe, real_t &p_closest_unsafe, PS3DT::ShapeRestInfo *r_info) {
	p_closest_safe = 1.0;
	p_closest_unsafe = 1.0;

	PxScene *scene = space ? space->get_px_scene() : nullptr;
	ERR_FAIL_NULL_V(scene, false);
	GodotPhysXShape3D *shape = query_shape(p_parameters.shape_rid);
	ERR_FAIL_NULL_V(shape, false);

	const real_t motion_len = p_parameters.motion.length();
	if (motion_len <= CMP_EPSILON) {
		return true;
	}

	PxQueryFilterData fd(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER);
	const PxVec3 direction = to_px(p_parameters.motion / motion_len);
	PxGeometryHolder moving;
	PxTransform pose;
	PxSweepBuffer hit;
	bool has_hit;
	if (shape->is_separation_ray()) {
		const RayShape ray(shape, p_parameters.transform);
		RaySweepFilter filter;
		filter.set_from(p_parameters);
		fd.flags |= PxQueryFlag::ePOSTFILTER;
		// (A PhysX capsule lies along its X.)
		moving.storeAny(PxCapsuleGeometry(RAY_SHAPE_RADIUS, MAX((PxReal)ray.length * 0.5f - RAY_SHAPE_RADIUS, 1e-4f)));
		pose = PxTransform(to_px(ray.from + ray.direction * ray.length * 0.5), PxShortestRotation(PxVec3(1, 0, 0), to_px(ray.direction)));
		has_hit = scene->sweep(moving.any(), pose, direction, (PxReal)motion_len, hit, PxHitFlag::ePOSITION | PxHitFlag::eNORMAL, fd, &filter);
	} else {
		const GodotPhysXShape3D::ScaledGeometry g = shape->scaled_geometry(p_parameters.transform.basis.get_scale());
		QueryFilter filter;
		filter.set_from(p_parameters);
		moving = g.geom;
		pose = to_px(p_parameters.transform) * g.local_pose;
		has_hit = scene->sweep(moving.any(), pose, direction, (PxReal)motion_len, hit, PxHitFlag::ePOSITION | PxHitFlag::eNORMAL, fd, &filter);
	}

	if (!has_hit || !hit.hasBlock) {
		return true;
	}

	const real_t frac = CLAMP((real_t)hit.block.distance / motion_len, (real_t)0.0, (real_t)1.0);
	p_closest_safe = frac;
	p_closest_unsafe = MIN(overlap_distance(moving.any(), pose, direction, hit.block.distance, hit.block) / motion_len, (real_t)1.0);
	if (r_info) {
		const QueryHitObject o = hit_object(hit.block.actor, hit.block.shape);
		r_info->point = to_godot(hit.block.position);
		r_info->normal = to_godot(hit.block.normal);
		r_info->rid = o.rid;
		r_info->collider_id = o.instance_id;
		r_info->shape = shape_index_of(hit.block.shape);
		r_info->linear_velocity = o.body ? o.body->get_velocity_at_position(r_info->point) : Vector3();
	}
	return true;
}

bool GodotPhysXDirectSpaceState3D::collide_shape(const PS3DT::ShapeParameters &p_parameters, Vector3 *r_results, int p_result_max, int &r_result_count) {
	r_result_count = 0; // in pairs: a point on the shape and one on the collider
	PxScene *scene = space ? space->get_px_scene() : nullptr;
	ERR_FAIL_NULL_V(scene, false);
	GodotPhysXShape3D *shape = query_shape(p_parameters.shape_rid);
	ERR_FAIL_NULL_V(shape, false);
	if (shape->is_separation_ray()) {
		const RayShape ray(shape, p_parameters.transform);
		LocalVector<PxRaycastHit> hits;
		ray_shape_touches(scene, ray, p_parameters, p_result_max, hits);
		for (const PxRaycastHit &hit : hits) {
			r_results[r_result_count * 2] = ray.get_tip();
			r_results[r_result_count * 2 + 1] = to_godot(hit.position);
			r_result_count++;
		}
		return r_result_count > 0;
	}
	const GodotPhysXShape3D::ScaledGeometry g = shape->scaled_geometry(p_parameters.transform.basis.get_scale());
	if (p_result_max <= 0) {
		return false;
	}

	QueryFilter filter;
	filter.set_from(p_parameters);
	PxQueryFilterData fd(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER | PxQueryFlag::eNO_BLOCK);

	LocalVector<PxOverlapHit> touches;
	touches.resize(p_result_max);
	PxOverlapBuffer buf(touches.ptr(), (PxU32)p_result_max);

	const PxTransform pose = to_px(p_parameters.transform) * g.local_pose;
	scene->overlap(g.geom.any(), pose, buf, fd, &filter);

	LocalVector<QueryContact> contacts;
	for (PxU32 i = 0; i < buf.getNbTouches(); i++) {
		query_contacts(g.geom.any(), pose, buf.getTouch(i), contacts);
		for (const QueryContact &contact : contacts) {
			if (r_result_count == p_result_max) {
				return true;
			}
			r_results[r_result_count * 2] = contact.on_shape;
			r_results[r_result_count * 2 + 1] = contact.on_collider;
			r_result_count++;
		}
	}
	return r_result_count > 0;
}

bool GodotPhysXDirectSpaceState3D::rest_info(const PS3DT::ShapeParameters &p_parameters, PS3DT::ShapeRestInfo *r_info) {
	PxScene *scene = space ? space->get_px_scene() : nullptr;
	ERR_FAIL_NULL_V(scene, false);
	GodotPhysXShape3D *shape = query_shape(p_parameters.shape_rid);
	ERR_FAIL_NULL_V(shape, false);
	if (shape->is_separation_ray()) {
		const RayShape ray(shape, p_parameters.transform);
		LocalVector<PxRaycastHit> hits;
		ray_shape_touches(scene, ray, p_parameters, 32, hits);
		const PxRaycastHit *deepest = nullptr;
		for (const PxRaycastHit &hit : hits) {
			if (deepest == nullptr || hit.distance < deepest->distance) {
				deepest = &hit;
			}
		}
		if (deepest == nullptr) {
			return false;
		}
		const QueryHitObject o = hit_object(deepest->actor, deepest->shape);
		r_info->point = to_godot(deepest->position);
		r_info->normal = shape->is_ray_sliding_on_slope() ? to_godot(deepest->normal) : -ray.direction;
		r_info->rid = o.rid;
		r_info->collider_id = o.instance_id;
		r_info->shape = shape_index_of(deepest->shape);
		r_info->linear_velocity = o.body ? o.body->get_velocity_at_position(r_info->point) : Vector3();
		return true;
	}
	const GodotPhysXShape3D::ScaledGeometry g = shape->scaled_geometry(p_parameters.transform.basis.get_scale());

	QueryFilter filter;
	filter.set_from(p_parameters);
	PxQueryFilterData fd(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER | PxQueryFlag::eNO_BLOCK);

	constexpr PxU32 MAX_TOUCHES = 32;
	PxOverlapHit touches[MAX_TOUCHES];
	PxOverlapBuffer buf(touches, MAX_TOUCHES);
	const PxTransform pose = to_px(p_parameters.transform) * g.local_pose;
	scene->overlap(g.geom.any(), pose, buf, fd, &filter);

	const PxOverlapHit *deepest_hit = nullptr;
	real_t deepest = -1.0;
	LocalVector<QueryContact> contacts;
	for (PxU32 i = 0; i < buf.getNbTouches(); i++) {
		query_contacts(g.geom.any(), pose, buf.getTouch(i), contacts);
		if (deeper_contact(contacts, deepest, r_info->point, r_info->normal)) {
			deepest_hit = &buf.getTouch(i);
		}
	}
	if (deepest_hit == nullptr) {
		return false;
	}

	const QueryHitObject o = hit_object(deepest_hit->actor, deepest_hit->shape);
	r_info->rid = o.rid;
	r_info->collider_id = o.instance_id;
	r_info->shape = shape_index_of(deepest_hit->shape);
	r_info->linear_velocity = o.body ? o.body->get_velocity_at_position(r_info->point) : Vector3();
	return true;
}

void GodotPhysXDirectSpaceState3D::find_point_contacts(const LocalVector<Vector3> &p_points, real_t p_radius, uint32_t p_collision_mask, const HashSet<RID> &p_exclude, LocalVector<Plane> &r_planes, LocalVector<PxRigidActor *> *r_actors, LocalVector<SurfaceMaterial> *r_materials) const {
	r_planes.resize(p_points.size());
	for (Plane &plane : r_planes) {
		plane = Plane();
	}
	if (r_actors) {
		r_actors->resize(p_points.size());
		for (PxRigidActor *&actor : *r_actors) {
			actor = nullptr;
		}
	}
	if (r_materials) {
		r_materials->resize(p_points.size());
		for (SurfaceMaterial &material : *r_materials) {
			material = SurfaceMaterial();
		}
	}
	PxScene *scene = space ? space->get_px_scene() : nullptr;
	if (!scene || p_points.is_empty()) {
		return;
	}

	AABB bounds(p_points[0], Vector3());
	for (const Vector3 &point : p_points) {
		bounds.expand_to(point);
	}
	bounds.grow_by(p_radius);
	if (!bounds.is_finite()) {
		return;
	}

	QueryFilter filter;
	filter.exclude = &p_exclude;
	filter.collision_mask = p_collision_mask;
	const PxQueryFilterData fd(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER | PxQueryFlag::eNO_BLOCK);
	LocalVector<PxOverlapHit> touches;
	PxU32 touch_count = 0;
	for (PxU32 room = 32;; room *= 4) {
		touches.resize(room);
		PxOverlapBuffer buf(touches.ptr(), room);
		scene->overlap(PxBoxGeometry(to_px(bounds.size * 0.5)), PxTransform(to_px(bounds.get_center())), buf, fd, &filter);
		touch_count = buf.getNbTouches();
		if (touch_count < room || room >= 8192) {
			break;
		}
	}
	if (touch_count == 0) {
		return;
	}

	LocalVector<PxBounds3> touch_bounds;
	touch_bounds.resize(touch_count);
	for (PxU32 i = 0; i < touch_count; i++) {
		const PxTransform pose = touches[i].actor->getGlobalPose() * touches[i].shape->getLocalPose();
		PxGeometryQuery::computeGeomBounds(touch_bounds[i], touches[i].shape->getGeometry(), pose, (float)p_radius, 1.0f);
	}

	LocalVector<SurfaceMaterial> touch_materials;
	touch_materials.resize(touch_count);
	for (PxU32 i = 0; i < touch_count; i++) {
		PxMaterial *material = nullptr;
		touches[i].shape->getMaterials(&material, 1);
		if (material) {
			touch_materials[i].friction = material->getDynamicFriction();
			touch_materials[i].bounce = material->getRestitution();
		}
	}

	const PxSphereGeometry sphere((PxReal)p_radius);
	LocalVector<QueryContact> contacts;
	for (uint32_t i = 0; i < p_points.size(); i++) {
		const PxTransform pose(to_px(p_points[i]));
		real_t deepest = -1.0;
		Vector3 point;
		Vector3 normal;
		int nearest = -1;
		for (PxU32 k = 0; k < touch_count; k++) {
			if (!touch_bounds[k].contains(pose.p)) {
				continue;
			}
			query_contacts(sphere, pose, touches[k], contacts);
			const real_t before = deepest;
			deeper_contact(contacts, deepest, point, normal);
			if (deepest != before) {
				nearest = (int)k;
			}
		}
		if (normal.is_finite() && normal.length_squared() > 0.25) {
			r_planes[i] = Plane(normal.normalized(), point);
			if (r_materials) {
				(*r_materials)[i] = touch_materials[nearest];
			}
			if (r_actors) {
				(*r_actors)[i] = touches[nearest].actor;
			}
		}
	}
}

Vector3 GodotPhysXDirectSpaceState3D::get_closest_point_to_object_volume(RID p_object, const Vector3 p_point) const {
	GodotPhysXServer3D *server = GodotPhysXServer3D::get_singleton();
	ERR_FAIL_NULL_V(server, p_point);
	GodotPhysXBody3D *body = server->get_body(p_object);
	ERR_FAIL_NULL_V(body, p_point);
	PxRigidActor *actor = body->get_px_actor();
	ERR_FAIL_NULL_V(actor, p_point);

	real_t best_dist_sq = 1e30;
	Vector3 best = p_point;
	PxU32 nb = actor->getNbShapes();
	LocalVector<PxShape *> shapes;
	shapes.resize(nb);
	actor->getShapes(shapes.ptr(), nb);
	for (PxU32 i = 0; i < nb; i++) {
		const PxTransform pose = actor->getGlobalPose() * shapes[i]->getLocalPose();
		PxVec3 closest;
		// pointDistance() returns the SQUARE distance, 0.0 when the point is inside.
		const PxReal dist_sq = PxGeometryQuery::pointDistance(to_px(p_point), shapes[i]->getGeometry(), pose, &closest);
		if (dist_sq < 0.0f) {
			continue; // unsupported geometry
		}
		if ((real_t)dist_sq < best_dist_sq) {
			best_dist_sq = dist_sq;
			best = (dist_sq > 0.0f) ? to_godot(closest) : p_point;
		}
	}
	return best;
}
