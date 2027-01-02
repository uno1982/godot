/**************************************************************************/
/*  godot_physx_soft_body_3d.cpp                                          */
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

#include "godot_physx_soft_body_3d.h"

#include "../godot_physx_project_settings.h"
#include "../spaces/godot_physx_direct_state_3d.h"
#include "../spaces/godot_physx_space_3d.h"

#include "core/config/engine.h"
#include "core/config/project_settings.h"
#include "core/object/object.h"
#include "core/os/thread.h"
#include "core/templates/hash_map.h"
#include "servers/physics_3d/physics_server_3d.h"
#include "servers/rendering/rendering_server.h"
#include "servers/rendering/rendering_server_enums.h"

GodotPhysXSoftBody3D::~GodotPhysXSoftBody3D() {
	pending_rebuilds.erase(this);
	set_space(nullptr);
	if (volume) {
		memdelete(volume);
	}
}

void GodotPhysXSoftBody3D::set_space(GodotPhysXSpace3D *p_space) {
	if (space == p_space) {
		return;
	}
	if (space) {
		space->unregister_soft_body(this);
	}
	// The GPU volume is bound to a scene; drop it on space change and let the
	// next set_mesh / rebuild decide the path again.
	if (volume) {
		memdelete(volume);
		volume = nullptr;
		using_gpu = false;
	}
	space = p_space;
	wake_up();
	if (space) {
		space->register_soft_body(this);
		if (mesh_ready) {
			_rebuild_from_mesh();
		}
	}
}

void GodotPhysXSoftBody3D::_apply_solver_settings() {
	wake_up();
	if (using_gpu && volume) {
		volume->apply_params(_gpu_params());
		return;
	}
	XPBDClothSolver::Settings s = solver.settings;
	s.substeps = MAX(simulation_precision, 1);
	// Edges and quad shear diagonals, no bend constraints, and linear_stiffness mapped to an XPBD compliance as Godot's Jolt soft bodies do:
	// a classic PBD edge moved by k of its error matches XPBD's w / (w1 + w2 + compliance / dt^2) when
	// compliance = dt^2 * (1 / k - 1) * (w1 + w2), with the vertices' mass taken as total_mass / vertex count.
	const float k = CLAMP((float)linear_stiffness, 0.001f, 1.0f);
	const float sdt = 1.0f / (float)Engine::get_singleton()->get_user_physics_ticks_per_second() / (float)s.substeps;
	const float w1_plus_w2 = 2.0f * (float)MAX(solver.vertex_count(), 1) / MAX((float)total_mass, 0.001f);
	s.bending = false;
	s.quad_shear = true;
	s.stretch_compliance = sdt * sdt * (1.0f / k - 1.0f) * w1_plus_w2;
	s.damping = MAX((float)damping_coefficient, 0.0f);
	s.drag = MAX((float)drag_coefficient, 0.0f);
	s.lift = 0.0f;
	// Only a guard against blow-ups, as Jolt's 500 m/s: fast vertices are swept for contacts (_resolve_contacts).
	s.max_speed = 500.0f;
	// pressure_coefficient is a gas pressure (n R T), as Godot's Jolt soft bodies: the body holds the volume where it
	// balances gravity and its edges, and a squeezed body pushes back harder.
	s.pressure = 0.0f;
	s.gas_pressure = MAX((float)pressure_coefficient, 0.0f);
	if (mesh_ready) {
		const float area = solver.rest_surface_area();
		s.density = area > CMP_EPSILON ? MAX((float)total_mass, 0.001f) / area : 0.2f;
	}
	solver.settings = s;
	if (mesh_ready) {
		solver.update_compliances(); // built before the vertex count was known
		solver.set_total_mass(MAX((float)total_mass, 0.001f)); // and maybe before the mass was
	}
}

void GodotPhysXSoftBody3D::build_pending() {
	if (pending_rebuilds.is_empty()) {
		return;
	}
	LocalVector<GodotPhysXSoftBody3D *> bodies;
	for (GodotPhysXSoftBody3D *body : pending_rebuilds) {
		bodies.push_back(body);
	}
	pending_rebuilds.clear();
	for (GodotPhysXSoftBody3D *body : bodies) {
		body->rebuild_pending = false;
		body->_rebuild_from_mesh(body->rebuild_keep_state);
	}
}

void GodotPhysXSoftBody3D::_rebuild_from_mesh(bool p_keep_state) {
	if (mesh.is_valid() && mesh_arrays_of != mesh && !Thread::is_main_thread()) {
		// With physics/3d/run_on_separate_thread, reading the mesh back from the
		// RenderingServer here would wait for the main thread, which may itself be
		// waiting for this thread in sync(). Build in the next flush_queries()
		// instead; the body keeps its current state until then. A re-seed asked
		// for meanwhile wins over keeping the state.
		rebuild_keep_state = rebuild_pending ? (rebuild_keep_state && p_keep_state) : p_keep_state;
		rebuild_pending = true;
		pending_rebuilds.insert(this);
		return;
	}
	const bool was_running = p_keep_state && mesh_ready && placed;
	Vector<Vector3> prev_positions;
	Vector<Vector3> prev_velocities;
	if (was_running) {
		const LocalVector<Vector3> &sp = solver.get_positions();
		const LocalVector<Vector3> &sv = solver.get_velocities();
		prev_positions.resize(sp.size());
		prev_velocities.resize(sv.size());
		for (uint32_t i = 0; i < sp.size(); i++) {
			prev_positions.write[i] = sp[i];
			prev_velocities.write[i] = sv[i];
		}
	}

	mesh_ready = false;
	map_visual_to_physics.clear();
	visual_vertex_count = 0;
	solver.clear();
	if (volume) {
		memdelete(volume);
		volume = nullptr;
	}
	using_gpu = false;

	if (mesh.is_null()) {
		return;
	}

	if (mesh_arrays_of != mesh) {
		mesh_arrays = RenderingServer::get_singleton()->mesh_surface_get_arrays(mesh, 0);
		mesh_arrays_of = mesh;
	}
	const Array &arrays = mesh_arrays;
	if (arrays.is_empty()) {
		return;
	}
	const Vector<Vector3> vertices = arrays[RSE::ARRAY_VERTEX];
	const Vector<int> indices = arrays[RSE::ARRAY_INDEX];
	ERR_FAIL_COND_MSG(vertices.is_empty(), "Soft body mesh needs vertices.");
	ERR_FAIL_COND_MSG(indices.is_empty(), "Soft body mesh needs indices.");

	visual_vertex_count = vertices.size();
	map_visual_to_physics.resize(visual_vertex_count);

	// Weld coincident render vertices (UV/normal seams) to one solver vertex.
	HashMap<Vector3, uint32_t> unique;
	PackedVector3Array welded;
	for (uint32_t i = 0; i < visual_vertex_count; i++) {
		const Vector3 &v = vertices[i];
		HashMap<Vector3, uint32_t>::Iterator e = unique.find(v);
		uint32_t id;
		if (e) {
			id = e->value;
		} else {
			id = welded.size();
			unique[v] = id;
			welded.push_back(v);
		}
		map_visual_to_physics[i] = id;
	}

	PackedInt32Array welded_indices;
	welded_indices.resize(indices.size());
	for (int i = 0; i < indices.size(); i++) {
		welded_indices.write[i] = (int32_t)map_visual_to_physics[indices[i]];
	}

	// GPU path first (per-body Auto): a PxDeformableVolume if the mesh cooks and
	// CUDA is up. Only once the node has handed us its world transform -- a
	// volume is a live scene actor the moment it's added, so building it at the
	// origin would have it eject off the floor. Before that, fall through to the
	// CPU solver (which is gated in step()); set_transform() rebuilds.
	if (placed && _try_build_gpu(welded, welded_indices)) {
		using_gpu = true;
		mesh_ready = true;
		_sync_gpu_pins(); // re-apply any pins set before the volume existed
		return;
	}

	_apply_solver_settings(); // which constraints build_mesh makes
	solver.build_mesh(welded, welded_indices);
	if (!solver.is_built()) {
		return;
	}
	mesh_ready = true;
	normals.resize(solver.vertex_count());

	// Re-apply pins requested before the mesh was available (scene load order,
	// deferred pin_point calls) -- matches GodotPhysics/Jolt behavior.
	for (const int rp : pinned_render_points) {
		if (rp >= 0 && rp < (int)visual_vertex_count) {
			solver.set_pinned((int)map_visual_to_physics[rp], true);
		}
	}

	_apply_solver_settings();
	solver.set_rest_length_scale(1.0f - CLAMP((float)shrinking_factor, 0.0f, 0.99f));
	solver.reset(transform);
	if (was_running && prev_positions.size() == solver.vertex_count()) {
		// Same geometry, just a mesh-handle swap -- carry the live state over.
		LocalVector<Vector3> &p = solver.positions_mut();
		LocalVector<Vector3> &v = solver.velocities_mut();
		for (int i = 0; i < prev_positions.size(); i++) {
			p[i] = prev_positions[i];
			v[i] = prev_velocities[i];
		}
	}
	_update_normals_and_bounds();
}

GodotPhysXSoftVolume3D::Params GodotPhysXSoftBody3D::_gpu_params() const {
	GodotPhysXSoftVolume3D::Params p;
	const float k = CLAMP((float)linear_stiffness, 0.0f, 1.0f);
	p.youngs_modulus = Math::lerp(2.0e4f, 5.0e7f, k * k);
	// pressure_coefficient (0..~100) -> Poisson ratio toward the 0.49 near-
	// incompressible limit; 0 leaves it a soft, compressible blob.
	p.poisson_ratio = CLAMP(0.30f + (float)pressure_coefficient / 100.0f * 0.19f, 0.05f, 0.49f);
	p.damping = MAX((float)damping_coefficient, 0.0f);
	p.dynamic_friction = 0.5f;
	p.total_mass = MAX((float)total_mass, 0.001f);
	p.solver_iterations = CLAMP(simulation_precision, 4, 60);
	p.max_speed = 30.0f;
	p.collision_layer = collision_layer;
	p.collision_mask = collision_mask;
	const bool may_sleep = can_sleep && GodotPhysXProjectSettings::allow_sleep && space;
	p.sleep_speed = may_sleep ? (float)space->get_sleep_threshold_linear() : 0.0f;
	p.time_before_sleep = space ? (float)space->get_time_before_sleep() : 0.5f;
	return p;
}

bool GodotPhysXSoftBody3D::_try_build_gpu(const PackedVector3Array &p_welded, const PackedInt32Array &p_indices) {
	if (!space || !space->get_px_cuda()) {
		return false;
	}
	// Mode resolution: node metadata "physx_soft_mode" overrides the project
	// setting; both can force CPU or GPU, otherwise it's Auto (try GPU). Read
	// the setting live so a runtime change (e.g. a test or a demo toggle) takes
	// effect on the next rebuild.
	int mode = 0; // 0 Auto, 1 CPU, 2 GPU
	if (ProjectSettings *ps = ProjectSettings::get_singleton()) {
		const Variant v = ps->get("physics/physx_3d/soft_body/mode");
		if (v.get_type() == Variant::INT) {
			mode = (int)v;
		}
	}
	if (instance_id.is_valid()) {
		Object *obj = ObjectDB::get_instance(instance_id);
		if (obj && obj->has_meta("physx_soft_mode")) {
			const String m = String(obj->get_meta("physx_soft_mode")).to_lower();
			if (m == "cpu") {
				mode = 1;
			} else if (m == "gpu") {
				mode = 2;
			}
		}
	}
	if (mode == 1) {
		return false;
	}

	Vector<Vector3> wv;
	wv.resize(p_welded.size());
	for (int i = 0; i < p_welded.size(); i++) {
		wv.write[i] = p_welded[i];
	}
	Vector<int32_t> idx;
	idx.resize(p_indices.size());
	for (int i = 0; i < p_indices.size(); i++) {
		idx.write[i] = p_indices[i];
	}

	GodotPhysXSoftVolume3D *v = memnew(GodotPhysXSoftVolume3D);
	if (!v->build(space, wv, idx, transform, _gpu_params())) {
		memdelete(v);
		if (mode == 2) {
			ERR_PRINT("PhysX: SoftBody3D forced to GPU but the mesh could not be tetrahedralized; it will be inert.");
		}
		return false;
	}
	volume = v;
	print_verbose("PhysX: SoftBody3D -> GPU PxDeformableVolume.");
	if (GodotPhysXProjectSettings::solver_type != 1) { // not TGS
		static bool warned = false;
		if (!warned) {
			warned = true;
			WARN_PRINT("PhysX: GPU soft bodies (PxDeformableVolume) resolve soft-vs-soft contact reliably only under "
					   "the TGS solver. On PGS the contact is soft and transient -- a pile settles but slowly compacts "
					   "as bodies sink through each other. Set physics/physx_3d/simulation/solver_type = TGS for firm "
					   "soft-vs-soft stacking. Soft-vs-rigid is unaffected.");
		}
	}
	return true;
}

void GodotPhysXSoftBody3D::set_mesh(RID p_mesh) {
	if (p_mesh == mesh) {
		return;
	}
	// The node swaps in a private duplicate of the mesh on its first draw. Same
	// geometry, so keep the running sim rather than snapping back to the rest
	// pose -- _rebuild_from_mesh() preserves positions when the vertex count is
	// unchanged.
	mesh = p_mesh;
	_rebuild_from_mesh(true);
}

void GodotPhysXSoftBody3D::set_transform(const Transform3D &p_transform) {
	if (placed) {
		// After its first placement the node makes itself top-level and re-sends
		// its transform as identity -- that is bookkeeping, not a move. Only a
		// real, different transform (an explicit runtime reposition) re-seeds
		// the body.
		if (p_transform.is_equal_approx(Transform3D()) || p_transform.is_equal_approx(transform)) {
			return;
		}
	}
	const bool first_placement = !placed;
	transform = p_transform;
	placed = true;
	wake_up();
	if (mesh_ready && (using_gpu || first_placement)) {
		// GPU: the volume bakes its placement into the cooked vertices, so any
		// move is a rebuild. First real placement: rebuild too, so the GPU path
		// (which was skipped while unplaced) now gets its shot.
		_rebuild_from_mesh();
	} else if (mesh_ready) {
		solver.reset(transform);
		_update_normals_and_bounds();
	}
}

void GodotPhysXSoftBody3D::set_simulation_precision(int p_precision) {
	simulation_precision = MAX(p_precision, 1);
	_apply_solver_settings();
}

void GodotPhysXSoftBody3D::set_total_mass(real_t p_mass) {
	total_mass = MAX(p_mass, 0.001);
	_apply_solver_settings();
}

void GodotPhysXSoftBody3D::set_linear_stiffness(real_t p_stiffness) {
	linear_stiffness = CLAMP(p_stiffness, 0.0, 1.0);
	_apply_solver_settings();
}

void GodotPhysXSoftBody3D::set_shrinking_factor(real_t p_factor) {
	shrinking_factor = p_factor;
	wake_up();
	if (mesh_ready) {
		solver.set_rest_length_scale(1.0f - CLAMP((float)shrinking_factor, 0.0f, 0.99f));
	}
}

void GodotPhysXSoftBody3D::set_pressure_coefficient(real_t p_pressure) {
	pressure_coefficient = MAX(p_pressure, 0.0);
	_apply_solver_settings();
}

void GodotPhysXSoftBody3D::set_damping_coefficient(real_t p_damping) {
	damping_coefficient = MAX(p_damping, 0.0);
	_apply_solver_settings();
}

void GodotPhysXSoftBody3D::set_drag_coefficient(real_t p_drag) {
	drag_coefficient = MAX(p_drag, 0.0);
	_apply_solver_settings();
}

void GodotPhysXSoftBody3D::_sync_gpu_pins() {
	if (!using_gpu || !volume) {
		return;
	}
	Vector<int> idx;
	Vector<Vector3> targets;
	for (const int rp : pinned_render_points) {
		if (rp >= (int)visual_vertex_count) {
			continue;
		}
		idx.push_back((int)map_visual_to_physics[rp]);
		const HashMap<int, Vector3>::ConstIterator t = pin_targets.find(rp);
		targets.push_back(t ? t->value : Vector3(NAN, 0, 0));
	}
	volume->set_pins(idx, targets);
}

void GodotPhysXSoftBody3D::move_point(int p_point_index, const Vector3 &p_global_position) {
	if (p_point_index < 0) {
		return;
	}
	// SoftBody3D sends its attached points every frame, moved or not: only a real move wakes the body.
	const HashMap<int, Vector3>::ConstIterator target = pin_targets.find(p_point_index);
	if (!target || target->value != p_global_position) {
		wake_up();
	}
	pinned_render_points.insert(p_point_index); // a moved point is a pinned point
	pin_targets[p_point_index] = p_global_position;
	if (using_gpu) {
		_sync_gpu_pins();
	} else if (mesh_ready && p_point_index < (int)visual_vertex_count) {
		solver.set_pin_target((int)map_visual_to_physics[p_point_index], p_global_position);
	}
}

Vector3 GodotPhysXSoftBody3D::get_point_global_position(int p_point_index) const {
	ERR_FAIL_INDEX_V(p_point_index, (int)visual_vertex_count, Vector3());
	const uint32_t v = map_visual_to_physics[p_point_index];
	if (using_gpu && volume) {
		return volume->get_vertex_position(v);
	}
	return solver.get_positions()[v];
}

void GodotPhysXSoftBody3D::pin_point(int p_point_index, bool p_pin) {
	if (p_point_index < 0) {
		return;
	}
	if (p_pin != pinned_render_points.has(p_point_index)) {
		wake_up();
	}
	if (p_pin) {
		pinned_render_points.insert(p_point_index);
	} else {
		pinned_render_points.erase(p_point_index);
		pin_targets.erase(p_point_index);
	}
	if (using_gpu) {
		_sync_gpu_pins();
	} else if (mesh_ready && p_point_index < (int)visual_vertex_count) {
		solver.set_pinned((int)map_visual_to_physics[p_point_index], p_pin);
	}
}

bool GodotPhysXSoftBody3D::is_point_pinned(int p_point_index) const {
	if (mesh_ready && p_point_index >= 0 && p_point_index < (int)visual_vertex_count) {
		return solver.is_pinned((int)map_visual_to_physics[p_point_index]);
	}
	return pinned_render_points.has(p_point_index);
}

void GodotPhysXSoftBody3D::unpin_all() {
	wake_up();
	pinned_render_points.clear();
	pin_targets.clear();
	if (using_gpu) {
		_sync_gpu_pins();
		return;
	}
	const int n = solver.vertex_count();
	for (int i = 0; i < n; i++) {
		solver.set_pinned(i, false);
	}
}

void GodotPhysXSoftBody3D::apply_point_impulse(int p_point_index, const Vector3 &p_impulse) {
	ERR_FAIL_INDEX(p_point_index, (int)visual_vertex_count);
	const uint32_t v = map_visual_to_physics[p_point_index];
	if (using_gpu && volume) {
		volume->add_point_impulse(v, p_impulse);
		return;
	}
	if (solver.is_pinned((int)v)) {
		return;
	}
	wake_up();
	solver.velocities_mut()[v] += p_impulse * solver.get_inverse_mass((int)v);
}

void GodotPhysXSoftBody3D::apply_point_force(int p_point_index, const Vector3 &p_force, double p_delta) {
	apply_point_impulse(p_point_index, p_force * p_delta);
}

void GodotPhysXSoftBody3D::apply_central_impulse(const Vector3 &p_impulse) {
	if (using_gpu && volume) {
		volume->add_central_impulse(p_impulse);
		return;
	}
	const int n = solver.vertex_count();
	if (n == 0) {
		return;
	}
	wake_up();
	const Vector3 dv = p_impulse / MAX((float)total_mass, 0.001f);
	LocalVector<Vector3> &vel = solver.velocities_mut();
	for (int i = 0; i < n; i++) {
		if (!solver.is_pinned(i)) {
			vel[i] += dv;
		}
	}
}

void GodotPhysXSoftBody3D::apply_central_force(const Vector3 &p_force, double p_delta) {
	apply_central_impulse(p_force * p_delta);
}

void GodotPhysXSoftBody3D::_update_normals_and_bounds() {
	const LocalVector<Vector3> &pos = solver.get_positions();
	const LocalVector<int> &idx = solver.get_indices();
	const int n = pos.size();
	if (n == 0) {
		bounds = AABB();
		return;
	}
	normals.resize(n);
	for (int i = 0; i < n; i++) {
		normals[i] = Vector3();
	}
	for (uint32_t t = 0; t + 2 < idx.size(); t += 3) {
		const int a = idx[t];
		const int b = idx[t + 1];
		const int c = idx[t + 2];
		const Vector3 fn = (pos[b] - pos[a]).cross(pos[c] - pos[a]);
		normals[a] += fn;
		normals[b] += fn;
		normals[c] += fn;
	}
	AABB b(pos[0], Vector3());
	for (int i = 0; i < n; i++) {
		const float len = normals[i].length();
		normals[i] = len > CMP_EPSILON ? normals[i] / len : Vector3(0, 1, 0);
		b.expand_to(pos[i]);
	}
	bounds = b;
}

// Before the step: one query per vertex for the surface nearest to it (the one it's deepest in), looking as far as the
// fastest vertex can travel this frame. The solver keeps every vertex out of its surface in each substep, as Jolt does: left to sink in during
// the step and pushed back out after it, a resting body would be squeezed and released every frame, which walks and
// spins it in place.
void GodotPhysXSoftBody3D::_find_contacts(float p_dt) {
	solver.clear_contacts();
	contact_reach = 0.0f;
	if (!space) {
		return;
	}
	solver.contact_radius = POINT_RADIUS;
	solver.contact_friction = FRICTION;
	solver.contact_after_velocity = true;
	const LocalVector<Vector3> &vel = solver.get_velocities();
	float fastest_sq = 0.0f;
	for (uint32_t i = 0; i < vel.size(); i++) {
		fastest_sq = MAX(fastest_sq, vel[i].length_squared());
	}
	// Twice the radius at least: a vertex resting on a surface sits one radius out, right at the edge of a radius-sized
	// query, and missing its surface on some frames lets it sink and be pushed back out (Jolt finds the nearest surface
	// whatever its distance).
	contact_reach = 2.0f * POINT_RADIUS + MIN(Math::sqrt(fastest_sq) * p_dt * 1.5f, 0.5f);
	space->get_direct_state()->find_point_contacts(solver.get_positions(), contact_reach, collision_mask, collision_exceptions, contact_planes);
	for (uint32_t i = 0; i < contact_planes.size(); i++) {
		const Plane &plane = contact_planes[i];
		if (!plane.normal.is_zero_approx() && !solver.is_pinned((int)i)) {
			solver.set_contact((int)i, plane.get_center(), plane.normal);
		}
	}
}

// After the step: a vertex that moved farther than the query looked may have passed through a surface it never saw.
// Cast along its path and keep it on the near side of the first surface it crossed, with the friction the solver
// gives the vertices it held.
void GodotPhysXSoftBody3D::_resolve_contacts(float p_dt) {
	LocalVector<Vector3> &pos = solver.positions_mut();
	LocalVector<Vector3> &vel = solver.velocities_mut();
	const int n = solver.vertex_count();
	contact_count = 0;
	PhysicsDirectSpaceState3D *ss = space ? space->get_direct_state() : nullptr;
	PS3DT::RayParameters ray;
	ray.collision_mask = collision_mask;
	ray.collide_with_bodies = true;
	ray.collide_with_areas = false;
	ray.exclude = collision_exceptions;
	ray.hit_back_faces = false; // a vertex under a height field moving up would otherwise be held under it
	const bool can_sweep = ss && frame_start.size() == (uint32_t)n;

	for (int i = 0; i < n; i++) {
		if (solver.is_pinned(i)) {
			continue;
		}
		if (solver.is_touching(i)) {
			contact_count++; // held by the solver, which applied its friction
			continue;
		}
		if (can_sweep) {
			const Vector3 motion = pos[i] - frame_start[i];
			const float dist = motion.length();
			if (dist > contact_reach) {
				ray.from = frame_start[i];
				ray.to = pos[i] + motion * (POINT_RADIUS / dist);
				PS3DT::RayResult hit;
				if (ss->intersect_ray(ray, hit) && hit.normal.dot(motion) < 0.0f) {
					const float sd = (pos[i] - hit.position).dot(hit.normal) - POINT_RADIUS;
					if (sd < 0.0f) {
						pos[i] -= hit.normal * sd;
						contact_count++;
						const Vector3 &normal = hit.normal;
						const float vn = vel[i].dot(normal);
						const Vector3 vt = vel[i] - normal * vn;
						const float vt_len = vt.length();
						const float keep = vt_len > 1.0e-9f ? 1.0f - MIN(FRICTION * -sd / (vt_len * p_dt), 1.0f) : 1.0f;
						vel[i] = vt * keep + normal * MAX(vn, 0.0f);
					}
				}
			}
		}
	}
}

void GodotPhysXSoftBody3D::_fall_asleep() {
	sleeping = true;
	for (Vector3 &v : solver.velocities_mut()) {
		v = Vector3();
	}
	_find_contacts(0.0f);
	support = contact_planes;
}

// Whether the surfaces a sleeping body rests against are still where they were when it fell asleep.
bool GodotPhysXSoftBody3D::_support_changed(const LocalVector<Vector3> &p_positions) const {
	if (support.size() != contact_planes.size()) {
		return true;
	}
	for (uint32_t i = 0; i < support.size(); i++) {
		const Plane &was = support[i];
		const Plane &now = contact_planes[i];
		if (was.normal.dot(now.normal) < 0.99f && !(was.normal.is_zero_approx() && now.normal.is_zero_approx())) {
			return true;
		}
		if (Math::abs(was.distance_to(p_positions[i]) - now.distance_to(p_positions[i])) > 0.001f) {
			return true;
		}
	}
	return false;
}

// PhysX wakes a sleeping volume that a moving body touches, but not one whose floor moves or goes away, or when gravity changes.
void GodotPhysXSoftBody3D::_check_gpu_wake(const Vector3 &p_gravity, bool p_world_changed) {
	const bool gravity_changed = p_gravity != last_gravity;
	last_gravity = p_gravity;
	if (!volume || !volume->is_sleeping()) {
		gpu_support_known = false;
		return;
	}
	if (gravity_changed) {
		wake_up();
		return;
	}
	if (gpu_support_known && !p_world_changed) {
		return;
	}
	const LocalVector<Vector3> &pos = volume->get_positions();
	space->get_direct_state()->find_point_contacts(pos, GPU_SUPPORT_REACH, collision_mask, HashSet<RID>(), contact_planes);
	if (!gpu_support_known) {
		support = contact_planes;
		gpu_support_known = true;
	} else if (_support_changed(pos)) {
		wake_up();
	}
}

void GodotPhysXSoftBody3D::set_sleeping(bool p_sleeping) {
	if (!p_sleeping) {
		wake_up();
	} else if (!using_gpu && mesh_ready && placed && !sleeping) {
		_fall_asleep();
	}
}

void GodotPhysXSoftBody3D::set_sleep_allowed(bool p_allowed) {
	can_sleep = p_allowed;
	_apply_solver_settings(); // (which wakes it)
}

bool GodotPhysXSoftBody3D::prepare_step(double p_delta, const Vector3 &p_gravity, const LocalVector<AwakeBody> &p_awake_bodies, bool p_world_changed) {
	if (using_gpu) {
		_check_gpu_wake(p_gravity, p_world_changed);
		return false; // the PxDeformableVolume advances inside px_scene->simulate()
	}
	// Wait for the node to hand us its world transform -- stepping from the
	// mesh-local rest pose would drop the body through the floor and the
	// collision pass would then fling it out.
	if (!mesh_ready || !placed || p_delta <= 0.0) {
		return false;
	}
	if (p_gravity != last_gravity) {
		last_gravity = p_gravity;
		wake_up();
	}
	// A moving body at this one keeps it awake, as on Jolt.
	const AABB reach = bounds.grow(2.0f * POINT_RADIUS);
	disturbed = false;
	for (const AwakeBody &body : p_awake_bodies) {
		if ((collision_mask & body.collision_layer) && reach.intersects(body.bounds) && !collision_exceptions.has(body.self)) {
			disturbed = true;
			wake_up();
			break;
		}
	}
	check_support = sleeping && p_world_changed;
	return !sleeping || check_support;
}

void GodotPhysXSoftBody3D::step(double p_delta, const Vector3 &p_gravity) {
	if (sleeping) {
		if (!check_support) {
			return;
		}
		_find_contacts(0.0f);
		if (!_support_changed(solver.get_positions())) {
			return;
		}
		wake_up();
	}

	const LocalVector<Vector3> &start = solver.get_positions();
	frame_start.resize(start.size());
	for (uint32_t i = 0; i < start.size(); i++) {
		frame_start[i] = start[i];
	}
	_find_contacts((float)p_delta);
	solver.step((float)p_delta, p_gravity, Vector3());
	_resolve_contacts((float)p_delta);
	_damp_rigid_drift();
	_update_normals_and_bounds();

	const float threshold = (float)space->get_sleep_threshold_linear();
	float fastest_sq = 0.0f;
	for (const Vector3 &v : solver.get_velocities()) {
		fastest_sq = MAX(fastest_sq, v.length_squared());
	}
	if (disturbed || !can_sleep || !GodotPhysXProjectSettings::allow_sleep || fastest_sq >= threshold * threshold) {
		rest_time = 0.0f;
		return;
	}
	rest_time += (float)p_delta;
	if (rest_time >= (float)space->get_time_before_sleep()) {
		_fall_asleep();
	}
}

void GodotPhysXSoftBody3D::flush_gpu_changes() {
	if (using_gpu && volume) {
		volume->flush_changes();
	}
}

void GodotPhysXSoftBody3D::read_back(float p_dt) {
	if (!using_gpu || !volume) {
		return;
	}
	volume->read_back(p_dt);
	bounds = volume->get_bounds();
}

// Gauss-Seidel constraint ordering and the volume solve each leave a tiny,
// undamped rigid-body component in the velocities every step. A soft body has
// no angular damping to shed it, so a resting one slowly spins and wanders off.
// Split the motion into its rigid part (center-of-mass translation + rotation)
// and its deformation part, and bleed the rigid part -- hard when the body is
// nearly at rest, gently otherwise so a thrown blob can still tumble.
void GodotPhysXSoftBody3D::_damp_rigid_drift() {
	// Only meaningful when the body is resting on something -- an airborne body
	// falling or thrown IS rigid motion and must be left alone.
	if (contact_count == 0) {
		return;
	}
	LocalVector<Vector3> &pos = solver.positions_mut();
	LocalVector<Vector3> &vel = solver.velocities_mut();
	const int n = solver.vertex_count();
	if (n < 2) {
		return;
	}
	Vector3 com;
	Vector3 com_vel;
	int free_count = 0;
	for (int i = 0; i < n; i++) {
		if (solver.is_pinned(i)) {
			continue;
		}
		com += pos[i];
		com_vel += vel[i];
		free_count++;
	}
	if (free_count < 2) {
		return;
	}
	com /= (float)free_count;
	com_vel /= (float)free_count;

	Vector3 ang_mom;
	float inertia = 0.0f;
	for (int i = 0; i < n; i++) {
		if (solver.is_pinned(i)) {
			continue;
		}
		const Vector3 r = pos[i] - com;
		ang_mom += r.cross(vel[i] - com_vel);
		inertia += r.length_squared();
	}
	const Vector3 omega = inertia > 1.0e-6f ? ang_mom / inertia : Vector3();

	const float rigid_speed = com_vel.length() + omega.length();
	// Bleed ramps smoothly from a barely-there trickle while the body is still
	// travelling up to a strong pull as it comes to rest -- no braking of a
	// moving body, but resting creep/spin still dies.
	const float t = CLAMP((0.45f - rigid_speed) / 0.45f, 0.0f, 1.0f);
	const float damp = 0.004f + (0.55f - 0.004f) * t * t;
	for (int i = 0; i < n; i++) {
		if (solver.is_pinned(i)) {
			continue;
		}
		const Vector3 rigid_v = com_vel + omega.cross(pos[i] - com);
		vel[i] -= rigid_v * damp;
	}
}

void GodotPhysXSoftBody3D::update_rendering_server(PhysicsServer3DRenderingServerHandler *p_handler) {
	if (!mesh_ready || !p_handler) {
		return;
	}
	if (using_gpu && volume) {
		for (uint32_t i = 0; i < visual_vertex_count; i++) {
			const uint32_t v = map_visual_to_physics[i];
			p_handler->set_vertex(i, volume->get_vertex_position(v));
			p_handler->set_normal(i, volume->get_vertex_normal(v));
		}
		p_handler->set_aabb(volume->get_bounds());
		return;
	}
	const LocalVector<Vector3> &pos = solver.get_positions();
	for (uint32_t i = 0; i < visual_vertex_count; i++) {
		const uint32_t v = map_visual_to_physics[i];
		p_handler->set_vertex(i, pos[v]);
		p_handler->set_normal(i, normals[v]);
	}
	p_handler->set_aabb(bounds);
}
