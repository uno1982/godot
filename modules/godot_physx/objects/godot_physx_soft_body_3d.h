/**************************************************************************/
/*  godot_physx_soft_body_3d.h                                            */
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

#pragma once

#include "../cloth/xpbd_cloth_solver.h"
#include "../spaces/godot_physx_direct_state_3d.h"
#include "godot_physx_soft_volume_3d.h"

#include "core/math/aabb.h"
#include "core/math/plane.h"
#include "core/math/transform_3d.h"
#include "core/templates/hash_map.h"
#include "core/templates/hash_set.h"
#include "core/templates/local_vector.h"
#include "core/templates/rid.h"
#include "core/variant/array.h"

namespace physx {
class PxRigidActor;
class PxRigidDynamic;
} //namespace physx

class GodotPhysXSpace3D;
class PhysicsServer3DRenderingServerHandler;

// Soft body backing the stock SoftBody3D node on the PhysX backend. Resolves
// per body to one of two paths:
//   - GPU: a PhysX PxDeformableVolume (tetrahedral FEM on CUDA), when the mesh
//     tetrahedralizes and CUDA is available. Volumes also collide with each
//     other.
//   - CPU: the module's XPBD solver over the welded render mesh -- edge
//     constraints hold the shape, an optional volume constraint (pressure)
//     keeps it from collapsing, a per-vertex scene query pushes it out of
//     rigid bodies.
//     With the "physx_soft_solid" node metadata, or the
//     physics/physx_3d/soft_body/cpu_solid project setting, the body is filled with
//     tetrahedra instead, as on the GPU, and keeps its shape when squeezed.
// Mode is Auto by default; forced by the "physx_soft_mode" node metadata or the
// physics/physx_3d/soft_body/mode project setting.
class GodotPhysXSoftBody3D {
	RID self;
	ObjectID instance_id;
	GodotPhysXSpace3D *space = nullptr;

	XPBDClothSolver solver;
	GodotPhysXSoftVolume3D *volume = nullptr; // non-null == GPU path
	bool using_gpu = false;

	RID mesh;
	// The mesh's arrays, read from the RenderingServer on the main thread (see
	// _rebuild_from_mesh) and kept for later rebuilds of the same mesh.
	Array mesh_arrays;
	RID mesh_arrays_of;
	// A rebuild asked for off the main thread, waiting for build_pending().
	bool rebuild_pending = false;
	bool rebuild_keep_state = false;
	inline static HashSet<GodotPhysXSoftBody3D *> pending_rebuilds;
	LocalVector<uint32_t> map_visual_to_physics; // render vertex -> solver vertex
	uint32_t visual_vertex_count = 0;
	HashSet<int> pinned_render_points; // survives set_mesh, like the other backends
	HashMap<int, Vector3> pin_targets; // render index -> world hold pos (or NaN.x)
	LocalVector<Vector3> normals; // per solver vertex, world space
	AABB bounds;
	bool mesh_ready = false;

	Transform3D transform; // initial placement; sim then runs in world space
	bool placed = false; // set once the node hands us its world transform

	uint32_t collision_layer = 1;
	uint32_t collision_mask = 1;
	HashSet<RID> collision_exceptions;
	bool ray_pickable = true;

	// Stock SoftBody3D properties, kept as given and mapped onto the solver.
	int simulation_precision = 5;
	real_t total_mass = 1.0;
	real_t linear_stiffness = 0.5;
	real_t shrinking_factor = 0.0;
	real_t pressure_coefficient = 0.0;
	real_t damping_coefficient = 0.01;
	real_t drag_coefficient = 0.0;

	// Each vertex is a sphere this big against the world, as Jolt's soft_body_point_radius default.
	static constexpr float GPU_SUPPORT_REACH = 0.05f; // a resting volume's vertices sit 2 cm off the surface
	static constexpr float POINT_RADIUS = 0.01f;
	// Coulomb friction against the world, as Godot's Jolt soft bodies (which set 1).
	static constexpr float FRICTION = 1.0f;
	float contact_reach = 0.0f; // how far this frame's query looked (POINT_RADIUS + the fastest vertex's travel)
	LocalVector<Vector3> frame_start; // solver positions before the step, for the sweep
	int contact_count = 0; // vertices in contact after the last step
	LocalVector<physx::PxRigidActor *> contact_actors; // and whose surface that is
	// The rigid bodies of solver.contact_bodies, and their velocities before the step, for push_bodies().
	struct PushedBody {
		physx::PxRigidDynamic *body = nullptr;
		Vector3 linear_velocity;
		Vector3 angular_velocity;
	};
	LocalVector<PushedBody> pushed_bodies;
	bool moving = false; // a vertex was faster than the sleep threshold in the last step
	LocalVector<GodotPhysXDirectSpaceState3D::SurfaceMaterial> contact_materials; // and its friction and bounce
	LocalVector<Plane> contact_planes; // per vertex: the surface the last query found (zero normal: none)

	// Sleep: a body whose every vertex stayed slower than the space's sleep threshold for its time before sleep isn't
	// stepped until something wakes it.
	bool sleeping = false;
	bool can_sleep = true;
	float rest_time = 0.0f;
	Vector3 last_gravity;
	LocalVector<Plane> support; // contact_planes when it fell asleep
	bool disturbed = false; // a moving body is at this one
	bool check_support = false;

	void _apply_solver_settings();
	// p_keep_state carries the live CPU sim over when only the mesh handle
	// changed (the node's private-duplicate swap); false re-seeds from rest at
	// the current transform (initial build, placement, teleport, space change).
	void _rebuild_from_mesh(bool p_keep_state = false);
	bool _try_build_gpu(const PackedVector3Array &p_welded, const PackedInt32Array &p_indices);
	bool _try_build_solid(const PackedVector3Array &p_welded, const PackedInt32Array &p_indices);
	GodotPhysXSoftVolume3D::Params _gpu_params() const;
	void _sync_gpu_pins(); // push pinned_render_points / pin_targets to the volume
	void _find_contacts(float p_dt);
	int _contact_body_of(physx::PxRigidActor *p_actor);
	void _resolve_contacts(float p_dt);
	void _damp_rigid_drift();
	void _update_normals_and_bounds();
	void _fall_asleep();
	bool _support_changed(const LocalVector<Vector3> &p_positions) const;
	void _check_gpu_wake(const Vector3 &p_gravity, bool p_world_changed);
	bool gpu_support_known = false; // support holds the surfaces a sleeping volume rests against

public:
	// A rigid body that moved in this step, for waking the soft bodies near it.
	struct AwakeBody {
		RID self;
		AABB bounds; // swept over the step
		uint32_t collision_layer = 0;
	};

	GodotPhysXSoftBody3D() {}
	~GodotPhysXSoftBody3D();

	// Runs the rebuilds that had to wait for the main thread. Called from
	// flush_queries(), on the main thread while the physics thread is paused.
	static void build_pending();

	void set_self(const RID &p_self) { self = p_self; }
	RID get_self() const { return self; }

	void set_instance_id(ObjectID p_id) { instance_id = p_id; }
	ObjectID get_instance_id() const { return instance_id; }

	void set_space(GodotPhysXSpace3D *p_space);
	GodotPhysXSpace3D *get_space() const { return space; }

	void set_mesh(RID p_mesh);
	RID get_mesh() const { return mesh; }
	bool is_ready() const { return mesh_ready; }
	AABB get_bounds() const { return bounds; }

	void set_transform(const Transform3D &p_transform);

	void set_collision_layer(uint32_t p_layer) {
		collision_layer = p_layer;
		_apply_solver_settings();
	}
	uint32_t get_collision_layer() const { return collision_layer; }
	void set_collision_mask(uint32_t p_mask) {
		collision_mask = p_mask;
		_apply_solver_settings();
	}
	uint32_t get_collision_mask() const { return collision_mask; }
	void add_collision_exception(const RID &p_body) {
		collision_exceptions.insert(p_body);
		wake_up();
	}
	void remove_collision_exception(const RID &p_body) {
		collision_exceptions.erase(p_body);
		wake_up();
	}
	const HashSet<RID> &get_collision_exceptions() const { return collision_exceptions; }

	void set_ray_pickable(bool p_enable) { ray_pickable = p_enable; }

	void set_simulation_precision(int p_precision);
	int get_simulation_precision() const { return simulation_precision; }
	void set_total_mass(real_t p_mass);
	real_t get_total_mass() const { return total_mass; }
	void set_linear_stiffness(real_t p_stiffness);
	real_t get_linear_stiffness() const { return linear_stiffness; }
	void set_shrinking_factor(real_t p_factor);
	real_t get_shrinking_factor() const { return shrinking_factor; }
	void set_pressure_coefficient(real_t p_pressure);
	real_t get_pressure_coefficient() const { return pressure_coefficient; }
	void set_damping_coefficient(real_t p_damping);
	real_t get_damping_coefficient() const { return damping_coefficient; }
	void set_drag_coefficient(real_t p_drag);
	real_t get_drag_coefficient() const { return drag_coefficient; }

	// Point / pin operations, indexed by *render* vertex.
	void move_point(int p_point_index, const Vector3 &p_global_position);
	Vector3 get_point_global_position(int p_point_index) const;
	void pin_point(int p_point_index, bool p_pin);
	bool is_point_pinned(int p_point_index) const;
	void unpin_all();
	void apply_point_impulse(int p_point_index, const Vector3 &p_impulse);
	void apply_point_force(int p_point_index, const Vector3 &p_force, double p_delta);
	void apply_central_impulse(const Vector3 &p_impulse);
	void apply_central_force(const Vector3 &p_force, double p_delta);

	bool is_gpu() const { return using_gpu; }

	bool is_sleeping() const { return using_gpu && volume ? volume->is_sleeping() : sleeping; }
	void set_sleeping(bool p_sleeping);
	void wake_up() {
		sleeping = false;
		rest_time = 0.0f;
		if (using_gpu && volume) {
			volume->wake_up();
		}
	}
	bool is_sleep_allowed() const { return can_sleep; }
	void set_sleep_allowed(bool p_allowed);

	// Driven by the space each step: step() advances the CPU path (no-op on
	// GPU); read_back() pulls the GPU volume's deformed state after
	// fetchResults() (no-op on CPU).
	// Before the scene simulates: sends a GPU volume the changes made since the last step.
	void flush_gpu_changes();
	// Before step(): wakes the body if it has to, and returns whether it needs the step. p_world_changed: actors came,
	// went or (static ones) moved since the last one.
	bool prepare_step(double p_delta, const Vector3 &p_gravity, const LocalVector<AwakeBody> &p_awake_bodies, bool p_world_changed);
	// Several bodies step at once, on the worker threads: it only reads the scene.
	void step(double p_delta, const Vector3 &p_gravity);
	// After the steps, one body at a time: hands the rigid bodies the push they got from this one.
	void push_bodies();
	void read_back(float p_dt);
	// Feed deformed positions/normals to the render mesh.
	void update_rendering_server(PhysicsServer3DRenderingServerHandler *p_handler);
};
