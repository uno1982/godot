/**************************************************************************/
/*  godot_physx_soft_volume_3d.cpp                                        */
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

#include "godot_physx_soft_volume_3d.h"

#include "../godot_physx_conversions.h"
#include "../spaces/godot_physx_space_3d.h"

#include "core/error/error_macros.h"
#include "core/math/math_funcs.h"
#include "core/templates/hash_map.h"

// PxDeformableVolume (tetrahedral FEM soft body) is a PhysX 5 GPU/CUDA-only
// feature -- unreachable on a physx_gpu=no build regardless of what's
// actually in this file. The #else stub below keeps build() returning
// false, which is exactly the signal GodotPhysXSoftBody3D::_try_build_gpu()
// already treats as "fall back to the CPU XPBD solver" (see
// objects/godot_physx_soft_body_3d.cpp) -- no changes needed there.
#ifdef GODOT_PHYSX_GPU

#include <PxPhysicsAPI.h>
#include <extensions/PxCudaHelpersExt.h>
#include <extensions/PxDeformableVolumeExt.h>

using namespace physx;

// Seconds a volume stays awake after it's disturbed (PhysX's own default wake counter).
static constexpr float WAKE_SECONDS = 0.4f;
// Vertex speeds are averaged over this long to tell whether the volume rests, s.
static constexpr float REST_WINDOW = 0.1f;
// The fastest a point impulse pushes its own vertex past the rest of the body, m/s.
static constexpr float MAX_DENT_SPEED = 10.0f;

GodotPhysXSoftVolume3D::~GodotPhysXSoftVolume3D() {
	_destroy();
}

void GodotPhysXSoftVolume3D::_destroy() {
	if (volume) {
		if (space && space->get_px_scene()) {
			space->get_px_scene()->removeActor(*volume);
		}
		volume->release();
		volume = nullptr;
	}
	if (shape) {
		shape->release();
		shape = nullptr;
	}
	if (material) {
		material->release();
		material = nullptr;
	}
	if (volume_mesh) {
		volume_mesh->release();
		volume_mesh = nullptr;
	}
	if (readback && cuda) {
		PxVec4 *rb = static_cast<PxVec4 *>(readback);
		PX_EXT_PINNED_MEMORY_FREE(*cuda, rb);
	}
	readback = nullptr;
	coll_vertex_count = 0;
	simulated_once = false;
	welded_to_coll.clear();
	base_inv_mass.clear();
	pinned.clear();
	pin_target.clear();
	pending_dent.clear();
	masses_dirty = false;
	filter_dirty = false;
	impulse_pending = false;
	pending_central = Vector3();
	pending_points = Vector3();
	pending_moment = Vector3();
	read_asleep = false;
	read_positions.clear();
	previous_positions.clear();
	window_positions.clear();
	window_time = 0.0f;
	read_normals.clear();
	surface_indices.clear();
}

bool GodotPhysXSoftVolume3D::build(GodotPhysXSpace3D *p_space, const Vector<Vector3> &p_world_verts,
		const Vector<int32_t> &p_indices, const Transform3D &p_xform, const Params &p_params) {
	_destroy();
	space = p_space;
	if (!space) {
		return false;
	}
	PxPhysics *physics = space->get_px_physics();
	PxScene *scene = space->get_px_scene();
	cuda = space->get_px_cuda();
	if (!physics || !scene || !cuda) {
		return false;
	}
	const int nv = p_world_verts.size();
	const int ni = p_indices.size();
	if (nv < 4 || ni < 12 || (ni % 3) != 0) {
		return false;
	}

	// The volume simulates in world space -- bake the render mesh's placement in.
	LocalVector<PxVec3> verts;
	verts.resize(nv);
	for (int i = 0; i < nv; i++) {
		verts[i] = to_px(p_xform.xform(p_world_verts[i]));
	}
	LocalVector<PxU32> tris;
	tris.resize(ni);
	surface_indices.resize(ni);
	for (int i = 0; i < ni; i++) {
		tris[i] = (PxU32)p_indices[i];
		surface_indices[i] = p_indices[i];
	}

	PxCookingParams cook(physics->getTolerancesScale());
	cook.buildGPUData = true;
	cook.meshWeldTolerance = 1.0e-5f;
	cook.meshPreprocessParams = PxMeshPreprocessingFlags(PxMeshPreprocessingFlag::eWELD_VERTICES);

	PxSimpleTriangleMesh surface_mesh;
	surface_mesh.points.count = (PxU32)nv;
	surface_mesh.points.stride = sizeof(PxVec3);
	surface_mesh.points.data = verts.ptr();
	surface_mesh.triangles.count = (PxU32)(ni / 3);
	surface_mesh.triangles.stride = 3 * sizeof(PxU32);
	surface_mesh.triangles.data = tris.ptr();

	// Conforming tet mesh: its collision-mesh surface vertices match the input,
	// so readback maps straight onto the render mesh (no skinning pass).
	volume_mesh = PxDeformableVolumeExt::createDeformableVolumeMeshNoVoxels(
			cook, surface_mesh, physics->getPhysicsInsertionCallback());
	if (!volume_mesh) {
		return false; // mesh not watertight / manifold -> caller falls back to CPU
	}

	volume = physics->createDeformableVolume(*cuda);
	if (!volume) {
		_destroy();
		return false;
	}

	material = physics->createDeformableVolumeMaterial(
			p_params.youngs_modulus, p_params.poisson_ratio, p_params.dynamic_friction, p_params.damping);

	const PxShapeFlags shape_flags = PxShapeFlag::eSCENE_QUERY_SHAPE | PxShapeFlag::eSIMULATION_SHAPE;
	shape = physics->createShape(PxTetrahedronMeshGeometry(volume_mesh->getCollisionMesh()), &material, 1, true, shape_flags);
	if (!shape) {
		_destroy();
		return false;
	}
	volume->attachShape(*shape);
	// Same layer/mask convention as the module's rigid bodies (word0 = layer,
	// word1 = mask) so godot_physx_filter_shader lets it collide with them.
	collision_layer = p_params.collision_layer;
	collision_mask = p_params.collision_mask;
	const PxFilterData fd(collision_layer, collision_mask, 0, 0);
	shape->setSimulationFilterData(fd);
	shape->setQueryFilterData(fd);
	// A contact margin so volume-vs-volume and volume-vs-rigid contacts are
	// found before full interpenetration.
	shape->setContactOffset(0.05f);
	shape->setRestOffset(0.02f);
	volume->attachSimulationMesh(*volume_mesh->getSimulationMesh(), *volume_mesh->getDeformableVolumeAuxData());
	scene->addActor(*volume);

	volume->setDeformableBodyFlag(PxDeformableBodyFlag::eDISABLE_SELF_COLLISION, true);
	volume->setSolverIterationCounts(MAX(p_params.solver_iterations, 15));
	volume->setMaxLinearVelocity(p_params.max_speed);
	volume->setMaxDepenetrationVelocity(3.0f);
	sleep_speed = p_params.sleep_speed;
	time_before_sleep = p_params.time_before_sleep;
	_set_resting(false);

	// Host mirror: place, mass, push to device, then free (we keep only a
	// readback buffer of our own).
	PxVec4 *sim_pos = nullptr;
	PxVec4 *sim_vel = nullptr;
	PxVec4 *coll_pos = nullptr;
	PxVec4 *rest_pos = nullptr;
	PxDeformableVolumeExt::allocateAndInitializeHostMirror(*volume, cuda, sim_pos, sim_vel, coll_pos, rest_pos);

	// The vertices already carry the world placement, so only apply mass here.
	const PxTetrahedronMesh *sim_mesh = volume_mesh->getSimulationMesh();
	total_mass = MAX((float)p_params.total_mass, 0.001f);
	const float volume_m3 = MAX((float)_estimate_mesh_volume(p_world_verts, p_indices, p_xform), 1.0e-4f);
	const float density = total_mass / volume_m3;
	PxDeformableVolumeExt::updateMass(*volume, density, 50.0f, sim_pos);
	PxDeformableVolumeExt::copyToDevice(*volume, PxDeformableVolumeDataFlag::eALL, sim_pos, sim_vel, coll_pos, rest_pos);

	// Keep the per-vertex inverse mass PhysX assigned -- pinning zeroes it and
	// unpinning restores from here. (NoVoxels: sim mesh == collision mesh.)
	const uint32_t sim_nv = sim_mesh->getNbVertices();
	base_inv_mass.resize(sim_nv);
	for (uint32_t i = 0; i < sim_nv; i++) {
		base_inv_mass[i] = sim_pos[i].w;
	}
	pinned.resize(sim_nv);
	pin_target.resize(sim_nv);
	pending_dent.resize(sim_nv);
	for (uint32_t i = 0; i < sim_nv; i++) {
		pinned[i] = 0;
		pin_target[i] = Vector3(NAN, 0, 0);
		pending_dent[i] = Vector3();
	}

	// Build render(welded) -> collision-vertex map from rest positions.
	const PxTetrahedronMesh *coll_mesh = volume_mesh->getCollisionMesh();
	coll_vertex_count = coll_mesh->getNbVertices();
	const PxVec3 *coll_v = coll_mesh->getVertices();
	HashMap<uint64_t, uint32_t> lut;
	const float q = 1000.0f; // 1mm quantization for the position match
	auto key_of = [q](const PxVec3 &p) -> uint64_t {
		const uint64_t x = (uint64_t)(uint32_t)(int32_t)Math::round(p.x * q);
		const uint64_t y = (uint64_t)(uint32_t)(int32_t)Math::round(p.y * q);
		const uint64_t z = (uint64_t)(uint32_t)(int32_t)Math::round(p.z * q);
		return (x * 73856093ULL) ^ (y * 19349663ULL) ^ (z * 83492791ULL);
	};
	for (uint32_t i = 0; i < coll_vertex_count; i++) {
		lut[key_of(coll_v[i])] = i;
	}
	welded_to_coll.resize(nv);
	for (int i = 0; i < nv; i++) {
		const PxVec3 &w = verts[i];
		const HashMap<uint64_t, uint32_t>::ConstIterator it = lut.find(key_of(w));
		if (it) {
			welded_to_coll[i] = it->value;
		} else {
			// Nearest fallback (rare: cook nudged a vertex past the quant cell).
			uint32_t best = 0;
			float best_d = 1.0e30f;
			for (uint32_t c = 0; c < coll_vertex_count; c++) {
				const float d = (coll_v[c] - w).magnitudeSquared();
				if (d < best_d) {
					best_d = d;
					best = c;
				}
			}
			welded_to_coll[i] = best;
		}
	}

	PX_EXT_PINNED_MEMORY_FREE(*cuda, sim_pos);
	PX_EXT_PINNED_MEMORY_FREE(*cuda, sim_vel);
	PX_EXT_PINNED_MEMORY_FREE(*cuda, coll_pos);
	PX_EXT_PINNED_MEMORY_FREE(*cuda, rest_pos);

	readback = PX_EXT_PINNED_MEMORY_ALLOC(PxVec4, *cuda, coll_vertex_count);
	read_positions.resize(coll_vertex_count);
	read_normals.resize(coll_vertex_count);
	for (uint32_t i = 0; i < coll_vertex_count; i++) {
		read_positions[i] = Vector3(coll_v[i].x, coll_v[i].y, coll_v[i].z);
		read_normals[i] = Vector3(0, 1, 0);
	}
	simulated_once = false;
	_recompute_normals_and_bounds();
	return true;
}

void GodotPhysXSoftVolume3D::apply_params(const Params &p_params) {
	if (!volume) {
		return;
	}
	if (material) {
		material->setYoungsModulus(p_params.youngs_modulus);
		material->setPoissons(CLAMP(p_params.poisson_ratio, 0.0f, 0.49f));
		material->setDynamicFriction(p_params.dynamic_friction);
		material->setElasticityDamping(p_params.damping);
	}
	volume->setSolverIterationCounts(MAX(p_params.solver_iterations, 1));
	volume->setMaxLinearVelocity(p_params.max_speed);
	sleep_speed = p_params.sleep_speed;
	time_before_sleep = p_params.time_before_sleep;
	const float new_mass = MAX(p_params.total_mass, 0.001f);
	if (new_mass != total_mass) {
		for (float &w : base_inv_mass) {
			w *= total_mass / new_mass;
		}
		total_mass = new_mass;
		masses_dirty = true;
	}
	if (collision_layer != p_params.collision_layer || collision_mask != p_params.collision_mask) {
		collision_layer = p_params.collision_layer;
		collision_mask = p_params.collision_mask;
		filter_dirty = true;
	}
	wake_up();
}

void GodotPhysXSoftVolume3D::wake_up() {
	if (volume) {
		read_asleep = false;
		_set_resting(false);
		volume->setWakeCounter(WAKE_SECONDS);
	}
}

// PhysX's own sleep test rarely passes on a floor: its contacts let a resting vertex fall for one step and push it back in
// the next, by up to 15 mm. So PhysX only gets a threshold that lets the volume sleep once _update_rest() says so.
void GodotPhysXSoftVolume3D::_set_resting(bool p_resting) {
	resting = p_resting;
	rest_time = 0.0f;
	const float threshold = p_resting ? 3.0f : 0.0f;
	volume->setSleepThreshold(threshold);
	volume->setSettlingThreshold(threshold * 2.0f);
}

// Compares positions averaged over two steps and a window apart, where the contacts' back and forth cancels out.
void GodotPhysXSoftVolume3D::_update_rest(float p_dt) {
	if (sleep_speed <= 0.0f || p_dt <= 0.0f) {
		return;
	}
	const uint32_t n = read_positions.size();
	window_time += p_dt;
	if (previous_positions.size() == n && (window_positions.size() != n || window_time >= REST_WINDOW)) {
		const float limit = sleep_speed * window_time;
		bool slow = window_positions.size() == n;
		window_positions.resize(n);
		for (uint32_t i = 0; i < n; i++) {
			const Vector3 average = (read_positions[i] + previous_positions[i]) * 0.5f;
			slow = slow && average.distance_squared_to(window_positions[i]) < limit * limit;
			window_positions[i] = average;
		}
		rest_time = slow ? rest_time + window_time : 0.0f;
		window_time = 0.0f;
		if (!resting && rest_time >= time_before_sleep && !_awake_body_near()) {
			_set_resting(true);
			volume->setWakeCounter(p_dt);
		}
	}
	previous_positions = read_positions;
}

bool GodotPhysXSoftVolume3D::is_sleeping() const {
	return volume && volume->isSleeping();
}

// A change of collision layer or mask only counts when the volume enters the scene: take it out and put it back as it is.
void GodotPhysXSoftVolume3D::_readd() {
	const uint32_t sim_nv = base_inv_mass.size();
	PxVec4 *sim_pos = PX_EXT_PINNED_MEMORY_ALLOC(PxVec4, *cuda, sim_nv);
	PxVec4 *sim_vel = PX_EXT_PINNED_MEMORY_ALLOC(PxVec4, *cuda, sim_nv);
	PxVec4 *coll_pos = PX_EXT_PINNED_MEMORY_ALLOC(PxVec4, *cuda, coll_vertex_count);
	PxVec4 *rest_pos = PX_EXT_PINNED_MEMORY_ALLOC(PxVec4, *cuda, coll_vertex_count);
	Ext::PxCudaHelpersExt::copyDToH(*cuda, sim_pos, volume->getSimPositionInvMassBufferD(), sim_nv);
	Ext::PxCudaHelpersExt::copyDToH(*cuda, sim_vel, volume->getSimVelocityBufferD(), sim_nv);
	Ext::PxCudaHelpersExt::copyDToH(*cuda, coll_pos, volume->getPositionInvMassBufferD(), coll_vertex_count);
	Ext::PxCudaHelpersExt::copyDToH(*cuda, rest_pos, volume->getRestPositionBufferD(), coll_vertex_count);

	PxScene *scene = space->get_px_scene();
	scene->removeActor(*volume);
	const PxFilterData fd(collision_layer, collision_mask, 0, 0);
	shape->setSimulationFilterData(fd);
	shape->setQueryFilterData(fd);
	scene->addActor(*volume);
	PxDeformableVolumeExt::copyToDevice(*volume, PxDeformableVolumeDataFlag::eALL, sim_pos, sim_vel, coll_pos, rest_pos);

	PX_EXT_PINNED_MEMORY_FREE(*cuda, sim_pos);
	PX_EXT_PINNED_MEMORY_FREE(*cuda, sim_vel);
	PX_EXT_PINNED_MEMORY_FREE(*cuda, coll_pos);
	PX_EXT_PINNED_MEMORY_FREE(*cuda, rest_pos);
}

// See GodotPhysXSpace3D::has_awake_body_near().
bool GodotPhysXSoftVolume3D::_awake_body_near() const {
	return space->has_awake_body_near(bounds, collision_layer, collision_mask);
}

void GodotPhysXSoftVolume3D::flush_changes() {
	if (volume && (resting || volume->isSleeping()) && _awake_body_near()) {
		wake_up();
	}
	if (!volume || (!filter_dirty && !masses_dirty && !impulse_pending)) {
		return;
	}
	if (filter_dirty) {
		_readd();
	}
	if (masses_dirty) {
		const uint32_t sim_nv = base_inv_mass.size();
		PxVec4 *sp = PX_EXT_PINNED_MEMORY_ALLOC(PxVec4, *cuda, sim_nv);
		Ext::PxCudaHelpersExt::copyDToH(*cuda, sp, volume->getSimPositionInvMassBufferD(), sim_nv);
		for (uint32_t i = 0; i < sim_nv; i++) {
			sp[i].w = pinned[i] ? 0.0f : base_inv_mass[i];
			if (pinned[i] && !Math::is_nan(pin_target[i].x)) {
				sp[i] = PxVec4(to_px(pin_target[i]), 0.0f);
			}
		}
		Ext::PxCudaHelpersExt::copyHToD(*cuda, volume->getSimPositionInvMassBufferD(), sp, sim_nv);
		volume->markDirty(PxDeformableVolumeDataFlag::eSIM_POSITION_INVMASS);
		PX_EXT_PINNED_MEMORY_FREE(*cuda, sp);
	}
	if (impulse_pending) {
		_flush_impulses();
	}
	filter_dirty = false;
	masses_dirty = false;
	impulse_pending = false;
	wake_up();
}

// The solver loses the momentum of a vertex that moves much faster than its neighbors, so an impulse is given to the
// whole body as the push and spin it amounts to, and its own vertex only gets a dent on top.
void GodotPhysXSoftVolume3D::_flush_impulses() {
	const uint32_t sim_nv = base_inv_mass.size();
	Vector3 center;
	for (uint32_t i = 0; i < sim_nv; i++) {
		center += read_positions[i] * (_vertex_mass(i) / total_mass);
	}
	// The dents carry at most a tenth of the impulse, and the body's push and spin make up the rest.
	float dent_sum = 0.0f;
	for (uint32_t i = 0; i < sim_nv; i++) {
		pending_dent[i] = pending_dent[i].limit_length(MAX_DENT_SPEED);
		dent_sum += pending_dent[i].length() * _vertex_mass(i);
	}
	const float dent_scale = dent_sum > 0.0f ? MIN(1.0f, 0.1f * pending_points.length() / dent_sum) : 0.0f;
	Vector3 impulse = pending_central + pending_points;
	Vector3 torque = pending_moment - (center - read_positions[0]).cross(pending_points);
	for (uint32_t i = 0; i < sim_nv; i++) {
		pending_dent[i] *= dent_scale;
		const Vector3 carried = pending_dent[i] * _vertex_mass(i);
		impulse -= carried;
		torque -= (read_positions[i] - center).cross(carried);
	}
	Basis inertia = Basis::from_scale(Vector3());
	for (uint32_t i = 0; i < sim_nv; i++) {
		const Vector3 r = read_positions[i] - center;
		const float m = _vertex_mass(i);
		const float rr = r.length_squared();
		for (int row = 0; row < 3; row++) {
			for (int col = 0; col < 3; col++) {
				inertia.rows[row][col] += m * ((row == col ? rr : 0.0f) - r[row] * r[col]);
			}
		}
	}
	const Vector3 spin = Math::abs(inertia.determinant()) > 1.0e-18 ? inertia.inverse().xform(torque) : Vector3();
	const Vector3 push = impulse / total_mass;

	PxVec4 *sv = PX_EXT_PINNED_MEMORY_ALLOC(PxVec4, *cuda, sim_nv);
	Ext::PxCudaHelpersExt::copyDToH(*cuda, sv, volume->getSimVelocityBufferD(), sim_nv);
	for (uint32_t i = 0; i < sim_nv; i++) {
		if (!pinned[i]) {
			const Vector3 dv = push + spin.cross(read_positions[i] - center) + pending_dent[i];
			sv[i].x += dv.x;
			sv[i].y += dv.y;
			sv[i].z += dv.z;
		}
		pending_dent[i] = Vector3();
	}
	Ext::PxCudaHelpersExt::copyHToD(*cuda, volume->getSimVelocityBufferD(), sv, sim_nv);
	volume->markDirty(PxDeformableVolumeDataFlag::eSIM_VELOCITY);
	PX_EXT_PINNED_MEMORY_FREE(*cuda, sv);
	pending_central = Vector3();
	pending_points = Vector3();
	pending_moment = Vector3();
}

void GodotPhysXSoftVolume3D::read_back(float p_dt) {
	if (!volume || coll_vertex_count == 0) {
		return;
	}
	simulated_once = true;
	const bool asleep = volume->isSleeping();
	if (asleep && read_asleep) {
		return; // it hasn't moved
	}
	if (read_asleep && resting) {
		_set_resting(false); // something touched it
	}
	read_asleep = asleep;
	PxVec4 *hp = static_cast<PxVec4 *>(readback);
	Ext::PxCudaHelpersExt::copyDToH(*cuda, hp, volume->getPositionInvMassBufferD(), coll_vertex_count);
	for (uint32_t i = 0; i < coll_vertex_count; i++) {
		read_positions[i] = Vector3(hp[i].x, hp[i].y, hp[i].z);
	}
	_recompute_normals_and_bounds();
	if (!asleep) {
		_update_rest(p_dt);
	}
}

void GodotPhysXSoftVolume3D::_recompute_normals_and_bounds() {
	const uint32_t n = read_positions.size();
	if (n == 0) {
		bounds = AABB();
		return;
	}
	for (uint32_t i = 0; i < n; i++) {
		read_normals[i] = Vector3();
	}
	for (uint32_t t = 0; t + 2 < surface_indices.size(); t += 3) {
		const uint32_t a = welded_to_coll[surface_indices[t]];
		const uint32_t b = welded_to_coll[surface_indices[t + 1]];
		const uint32_t c = welded_to_coll[surface_indices[t + 2]];
		const Vector3 fn = (read_positions[b] - read_positions[a]).cross(read_positions[c] - read_positions[a]);
		read_normals[a] += fn;
		read_normals[b] += fn;
		read_normals[c] += fn;
	}
	AABB bb(read_positions[0], Vector3());
	for (uint32_t i = 0; i < n; i++) {
		const float len = read_normals[i].length();
		read_normals[i] = len > CMP_EPSILON ? read_normals[i] / len : Vector3(0, 1, 0);
		bb.expand_to(read_positions[i]);
	}
	bounds = bb;
}

Vector3 GodotPhysXSoftVolume3D::get_vertex_position(uint32_t p_welded_index) const {
	if (p_welded_index >= welded_to_coll.size()) {
		return Vector3();
	}
	return read_positions[welded_to_coll[p_welded_index]];
}

Vector3 GodotPhysXSoftVolume3D::get_vertex_normal(uint32_t p_welded_index) const {
	if (p_welded_index >= welded_to_coll.size()) {
		return Vector3(0, 1, 0);
	}
	return read_normals[welded_to_coll[p_welded_index]];
}

void GodotPhysXSoftVolume3D::set_pins(const Vector<int> &p_welded_indices, const Vector<Vector3> &p_targets) {
	if (!volume || base_inv_mass.is_empty()) {
		return;
	}
	const uint32_t sim_nv = base_inv_mass.size();
	LocalVector<uint8_t> now_pinned;
	LocalVector<Vector3> now_target;
	now_pinned.resize(sim_nv);
	now_target.resize(sim_nv);
	for (uint32_t i = 0; i < sim_nv; i++) {
		now_pinned[i] = 0;
		now_target[i] = Vector3(NAN, 0, 0);
	}
	for (int k = 0; k < p_welded_indices.size(); k++) {
		const int wi = p_welded_indices[k];
		if (wi < 0 || (uint32_t)wi >= welded_to_coll.size()) {
			continue;
		}
		const uint32_t s = welded_to_coll[wi];
		now_pinned[s] = 1;
		if (k < p_targets.size() && p_targets[k].is_finite()) {
			now_target[s] = p_targets[k];
		}
	}
	// SoftBody3D sends its attached points every frame, moved or not: only a real change is sent on.
	for (uint32_t i = 0; i < sim_nv; i++) {
		const bool same_target = Math::is_nan(now_target[i].x) ? Math::is_nan(pin_target[i].x) : now_target[i] == pin_target[i];
		if (now_pinned[i] != pinned[i] || !same_target) {
			masses_dirty = true;
			break;
		}
	}
	pinned = now_pinned;
	pin_target = now_target;
}

void GodotPhysXSoftVolume3D::add_central_impulse(const Vector3 &p_impulse) {
	if (!volume || base_inv_mass.is_empty()) {
		return;
	}
	pending_central += p_impulse;
	impulse_pending = true;
}

void GodotPhysXSoftVolume3D::add_point_impulse(uint32_t p_welded_index, const Vector3 &p_impulse) {
	if (!volume || p_welded_index >= welded_to_coll.size()) {
		return;
	}
	const uint32_t s = welded_to_coll[p_welded_index];
	if (pinned[s]) {
		return;
	}
	pending_points += p_impulse;
	pending_moment += (read_positions[s] - read_positions[0]).cross(p_impulse);
	pending_dent[s] += p_impulse * base_inv_mass[s];
	impulse_pending = true;
}

double GodotPhysXSoftVolume3D::_estimate_mesh_volume(const Vector<Vector3> &p_verts, const Vector<int32_t> &p_indices, const Transform3D &p_xform) {
	double v = 0.0;
	for (int t = 0; t + 2 < p_indices.size(); t += 3) {
		const Vector3 a = p_xform.xform(p_verts[p_indices[t]]);
		const Vector3 b = p_xform.xform(p_verts[p_indices[t + 1]]);
		const Vector3 c = p_xform.xform(p_verts[p_indices[t + 2]]);
		v += (double)a.dot(b.cross(c));
	}
	return Math::abs(v) / 6.0;
}

#else // !GODOT_PHYSX_GPU

// volume stays null forever -- is_valid() (inline in the header) correctly
// reports false always, which _try_build_gpu() (in
// godot_physx_soft_body_3d.cpp) already treats as "use the CPU solver".

GodotPhysXSoftVolume3D::~GodotPhysXSoftVolume3D() {
}

bool GodotPhysXSoftVolume3D::build(GodotPhysXSpace3D *p_space, const Vector<Vector3> &p_world_verts,
		const Vector<int32_t> &p_indices, const Transform3D &p_xform, const Params &p_params) {
	WARN_PRINT_ONCE("SoftBody3D (PhysX backend): the GPU deformable-volume solver requires a physx_gpu=yes build with a CUDA device -- this module was built without GPU support, falling back to the CPU solver.");
	return false;
}

void GodotPhysXSoftVolume3D::apply_params(const Params &p_params) {
}

void GodotPhysXSoftVolume3D::read_back(float p_dt) {
}

void GodotPhysXSoftVolume3D::flush_changes() {
}

void GodotPhysXSoftVolume3D::wake_up() {
}

bool GodotPhysXSoftVolume3D::is_sleeping() const {
	return false;
}

Vector3 GodotPhysXSoftVolume3D::get_vertex_position(uint32_t p_welded_index) const {
	return Vector3();
}

Vector3 GodotPhysXSoftVolume3D::get_vertex_normal(uint32_t p_welded_index) const {
	return Vector3();
}

void GodotPhysXSoftVolume3D::set_pins(const Vector<int> &p_welded_indices, const Vector<Vector3> &p_targets) {
}

void GodotPhysXSoftVolume3D::add_central_impulse(const Vector3 &p_impulse) {
}

void GodotPhysXSoftVolume3D::add_point_impulse(uint32_t p_welded_index, const Vector3 &p_impulse) {
}

#endif // GODOT_PHYSX_GPU
