/**************************************************************************/
/*  godot_physx_soft_volume_3d.h                                          */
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

#include "core/math/aabb.h"
#include "core/math/transform_3d.h"
#include "core/templates/local_vector.h"
#include "core/templates/vector.h"

namespace physx {
class PxDeformableVolume;
class PxDeformableVolumeMesh;
class PxDeformableVolumeMaterial;
class PxShape;
class PxCudaContextManager;
} //namespace physx

class GodotPhysXSpace3D;

// GPU soft body: a PhysX 5 PxDeformableVolume (tetrahedral FEM on CUDA). Built
// from the SoftBody3D render mesh via a conforming tet cook, so its collision
// mesh surface vertices line up with the render mesh and can be read straight
// back each step. GodotPhysXSoftBody3D owns one of these when the mesh cooks and
// CUDA is available; otherwise it falls back to the CPU XPBD solver.
class GodotPhysXSoftVolume3D {
public:
	struct Params {
		float youngs_modulus = 5.0e5f; // stiffness
		float poisson_ratio = 0.4f; // 0..0.49; near 0.5 == incompressible
		float damping = 0.05f;
		float dynamic_friction = 0.4f;
		float total_mass = 1.0f;
		int solver_iterations = 20;
		float max_speed = 25.0f;
		uint32_t collision_layer = 1;
		uint32_t collision_mask = 1;
		float sleep_speed = 0.1f; // m/s: asleep once every vertex stays slower
		float time_before_sleep = 0.5f; // for this long, s
	};

private:
	GodotPhysXSpace3D *space = nullptr;
	physx::PxCudaContextManager *cuda = nullptr;

	physx::PxDeformableVolume *volume = nullptr;
	physx::PxDeformableVolumeMesh *volume_mesh = nullptr;
	physx::PxDeformableVolumeMaterial *material = nullptr;
	physx::PxShape *shape = nullptr;

	uint32_t coll_vertex_count = 0; // collision tet mesh vertices (readback size)
	void *readback = nullptr; // pinned host PxVec4* : deformed collision positions
	bool simulated_once = false;
	float total_mass = 1.0f;
	LocalVector<float> base_inv_mass; // per sim vertex, from updateMass -- for unpin
	uint32_t collision_layer = 1;
	uint32_t collision_mask = 1;

	// Changes wait here for flush_changes(), which sends them with one round trip a step.
	LocalVector<uint8_t> pinned; // per sim vertex
	LocalVector<Vector3> pin_target; // NaN.x: held where it is
	bool masses_dirty = false; // pins or mass
	bool filter_dirty = false;
	bool impulse_pending = false;
	Vector3 pending_central; // N s
	Vector3 pending_points; // N s, the sum of the point impulses
	Vector3 pending_moment; // the point impulses' moment about the first vertex
	LocalVector<Vector3> pending_dent; // per sim vertex, m/s
	float sleep_speed = 0.1f; // 0: never sleeps
	float time_before_sleep = 0.5f;
	float rest_time = 0.0f; // how long every vertex has been slower than that, s
	bool resting = false; // PhysX was told to let it sleep
	LocalVector<Vector3> previous_positions; // the last step's
	LocalVector<Vector3> window_positions; // averaged over the two steps the current window began with
	float window_time = 0.0f;
	bool read_asleep = false; // asleep, and its resting shape already read back

	// render (welded) vertex -> nearest collision-mesh vertex, from rest state.
	LocalVector<uint32_t> welded_to_coll;
	LocalVector<Vector3> read_positions; // world space, coll-mesh order
	LocalVector<Vector3> read_normals; // per coll vertex
	LocalVector<int32_t> surface_indices; // welded triangle list, for normals
	AABB bounds;

	void _destroy();
	// A vertex of no tetrahedron has no mass, and an inverse mass of 0.
	float _vertex_mass(uint32_t p_index) const { return base_inv_mass[p_index] > 0.0f ? 1.0f / base_inv_mass[p_index] : 0.0f; }
	void _readd();
	void _set_resting(bool p_resting);
	void _update_rest(float p_dt);
	bool _awake_body_near() const;
	void _flush_impulses();
	void _recompute_normals_and_bounds();
	static double _estimate_mesh_volume(const Vector<Vector3> &p_verts, const Vector<int32_t> &p_indices, const Transform3D &p_xform);

public:
	// Returns false if the tet cook or GPU allocation fails -- the caller then
	// uses the CPU solver instead. `p_world_verts`/`p_indices` are the welded
	// render mesh; `p_xform` is the body's world placement.
	bool build(GodotPhysXSpace3D *p_space, const Vector<Vector3> &p_world_verts,
			const Vector<int32_t> &p_indices, const Transform3D &p_xform, const Params &p_params);
	void apply_params(const Params &p_params);
	bool is_valid() const { return volume != nullptr; }

	// Called by the space before simulate().
	void flush_changes();
	void wake_up();
	bool is_sleeping() const;
	const LocalVector<Vector3> &get_positions() const { return read_positions; }
	// Called by the space after fetchResults(): pull deformed positions off the GPU.
	void read_back(float p_dt);
	// Deformed world-space position for a welded render vertex.
	Vector3 get_vertex_position(uint32_t p_welded_index) const;
	uint32_t welded_vertex_count() const { return welded_to_coll.size(); }
	Vector3 get_vertex_normal(uint32_t p_welded_index) const;
	AABB get_bounds() const { return bounds; }

	// Pins, indexed by welded render vertex. `p_targets[i]` with a finite x is a
	// world position the pinned vertex is held at; NaN.x pins it wherever it is.
	void set_pins(const Vector<int> &p_welded_indices, const Vector<Vector3> &p_targets);
	void add_central_impulse(const Vector3 &p_impulse);
	void add_point_impulse(uint32_t p_welded_index, const Vector3 &p_impulse);

	GodotPhysXSoftVolume3D() {}
	~GodotPhysXSoftVolume3D();
};
