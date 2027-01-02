/**************************************************************************/
/*  godot_physx_cloth_3d.h                                                */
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

#include "core/math/transform_3d.h"
#include "core/math/vector3.h"
#include "core/os/mutex.h"
#include "core/templates/local_vector.h"
#include "core/templates/rid.h"
#include "core/templates/vector.h"

namespace physx {
class PxDeformableSurface;
class PxDeformableSurfaceMaterial;
class PxShape;
class PxTriangleMesh;
class PxCudaContextManager;
} //namespace physx

class GodotPhysXSpace3D;

// GPU cloth: a PhysX 5 PxDeformableSurface (FEM/XPBD, runs on CUDA). GPU-only;
// PhysXCloth3D falls back to its built-in CPU solver when this cannot be built.
// The surface simulates in world space; positions are read back to host each
// step for the node to draw as an ArrayMesh.
class GodotPhysXCloth3D {
	RID self;
	GodotPhysXSpace3D *space = nullptr;
	physx::PxCudaContextManager *cuda = nullptr;

	physx::PxDeformableSurface *surface = nullptr;
	physx::PxDeformableSurfaceMaterial *material = nullptr;
	physx::PxShape *shape = nullptr;
	physx::PxTriangleMesh *tri_mesh = nullptr;

	uint32_t vertex_count = 0;
	LocalVector<int32_t> indices; // cooked triangle list, for the node's mesh
	LocalVector<uint8_t> pinned; // 1 == pinned
	LocalVector<Vector3> pin_target; // world position, NAN.x == none

	void *host_pos = nullptr; // pinned host mirror (PxVec4*): pos.xyz + invMass.w
	void *host_vel = nullptr; // pinned host mirror (PxVec4*): velocity.xyz
	LocalVector<Vector3> aero_dv; // per-vertex drag change of one step, clamped before it is applied

	float thickness = 0.01f;
	float density = 0.2f; // kg/m^2
	float stretch_stiffness = 0.9f; // 0..1
	float bend_stiffness = 0.1f; // 0..1
	float damping = 0.03f;
	float max_speed = 50.0f; // m/s per vertex, 0 = no limit
	int iterations = 4; // solver position iterations per step (PhysX default)
	float friction = 0.5f; // dynamic friction
	uint32_t collision_mask = 1;
	bool simulating = true;

	mutable Mutex mesh_mutex;
	LocalVector<Vector3> read_positions; // world space, published to the node
	uint32_t mesh_version = 0;

	bool simulated_once = false; // device buffers only exist after the first simulate()

	void _destroy_surface();
	bool in_scene = false;
	bool needs_readd = false;
	bool read_asleep = false; // asleep, and its resting shape already read back
	void _apply_material();
	void _add_to_scene();
	void _remove_from_scene();
	void _upload();
	void _publish(); // the host mirror, to the node
	bool _cook_and_create(const Vector<Vector3> &p_positions, const Vector<int32_t> &p_indices);

public:
	void set_self(const RID &p_self) { self = p_self; }
	RID get_self() const { return self; }
	void set_space(GodotPhysXSpace3D *p_space);
	GodotPhysXSpace3D *get_space() const { return space; }

	bool is_ready() const { return surface != nullptr; }
	uint32_t get_vertex_count() const { return vertex_count; }

	void set_max_speed(float p_max_speed);
	void set_iterations(int p_iterations);
	void set_params(float p_thickness, float p_density, float p_stretch, float p_bend, float p_damping, float p_friction, uint32_t p_collision_mask);
	// Build (or rebuild) the surface from a world-space triangle mesh.
	void build(const Vector<Vector3> &p_positions, const Vector<int32_t> &p_indices, const Transform3D &p_xform);
	// Called by the space before simulate(): puts changes PhysX only takes when a surface enters the scene into effect.
	void flush_changes();
	void reset(const Vector<Vector3> &p_positions); // back to these, at rest
	void set_simulating(bool p_simulating);
	void set_pinned(const Vector<int32_t> &p_pinned_indices);
	void set_pin_targets(const Vector<Vector3> &p_world_targets); // NAN.x releases
	void apply_wind(const Vector3 &p_wind, float p_drag, float p_lift, float p_dt);
	void clear();

	// Called by the space after fetchResults().
	void read_back();
	// Thread-safe: copy the latest mesh. Returns the triangle count, or
	// UINT32_MAX if unchanged since p_have_version.
	uint32_t copy_mesh(LocalVector<Vector3> &r_positions, LocalVector<int32_t> &r_indices, uint32_t &p_have_version) const;

	GodotPhysXCloth3D() {}
	~GodotPhysXCloth3D();
};
