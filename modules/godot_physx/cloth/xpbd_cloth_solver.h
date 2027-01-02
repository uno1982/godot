/**************************************************************************/
/*  xpbd_cloth_solver.h                                                   */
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
#include "core/math/vector2.h"
#include "core/math/vector3.h"
#include "core/templates/local_vector.h"
#include "core/variant/variant.h"

// A small extended position-based-dynamics (XPBD) solver -- no PhysX and no
// scene dependency, so it runs on any platform. It is the CPU fallback for the
// PhysX GPU deformable-surface path (cloth) and also backs the module's
// SoftBody3D implementation: a closed triangle mesh whose edge constraints hold
// its shape and whose optional volume constraint (pressure > 0) stops it
// collapsing. (Named ...ClothSolver for historical reasons.)
//
// It uses the "small steps" formulation (Macklin et al. 2019): each frame is
// split into a number of substeps, and every substep does a single Gauss-Seidel
// pass over the constraints. Stiffness is expressed as XPBD compliance, so it
// stays consistent regardless of the substep count or frame rate.
class XPBDClothSolver {
public:
	struct Settings {
		int substeps = 12;
		// Compliance in m/N. 0 == rigid; larger == softer. Structural (stretch)
		// wants to stay near 0; shear and bending are softer by default.
		float stretch_compliance = 0.0f;
		float shear_compliance = 2.0e-4f;
		float bend_compliance = 1.0e-3f;
		float damping = 0.03f; // fraction of relative velocity removed per second
		float drag = 1.0f; // air drag normal to each triangle
		float lift = 0.2f; // sideways push from air flowing across a triangle
		float density = 0.2f; // kg/m^2, sets per-vertex mass
		bool bending = true; // build_mesh adds bend constraints across adjacent triangles
		// build_mesh adds the other diagonal of two triangles that form a flat quad, as Jolt's shear constraints (within
		// 8 degrees of flat and square), with the stretch compliance.
		bool quad_shear = false;
		// Closed-mesh volume preservation. `pressure` is the target enclosed
		// volume as a fraction of the rest volume: 0 disables the constraint
		// (plain cloth), 1 holds the rest shape, >1 inflates. `pressure_stiffness`
		// (0..1] is how hard it pulls back -- 1 is near-incompressible, small
		// values let it squish. Only meaningful for a watertight mesh.
		float pressure = 0.0f;
		float pressure_stiffness = 0.5f;
		float max_speed = 0.0f; // 0 = uncapped; else clamps per-vertex speed
		// Gas pressure as Jolt's soft bodies (n R T): each substep every face is pushed out by
		// gas_pressure / volume * its area. 0 = off (then `pressure` above may hold the volume instead).
		float gas_pressure = 0.0f;
		// A solid body (build_solid): its material, Pa. They replace the compliances and pressures above.
		float youngs_modulus = 1.0e5f;
		float bulk_modulus = 1.0e5f;
		float internal_damping = 0.0f; // s: how long it takes to give way; eats the bounce, not the fall or the roll
	};

	Settings settings;

	void clear();

	// Build an (p_cols x p_rows) vertex grid spanning a local-space rectangle of
	// p_size meters, centered on the origin in the XY plane (facing +Z).
	void build_grid(int p_cols, int p_rows, const Vector2 &p_size);
	// Build from an arbitrary triangle mesh. Structural constraints follow the
	// unique edges; bending constraints span the shared edge of adjacent tris.
	void build_mesh(const PackedVector3Array &p_positions, const PackedInt32Array &p_indices);

	// Build a body filled with tetrahedra: their edges hold its shape and each one keeps its volume. The first vertices
	// are those of the surface (p_indices), the rest are inside.
	void build_solid(const PackedVector3Array &p_positions, const PackedInt32Array &p_indices, const PackedInt32Array &p_tetrahedra);
	bool is_solid() const { return !tetrahedra.is_empty(); }

	// Place the rest shape into world space and seed the simulation there.
	void reset(const Transform3D &p_xform);

	bool is_built() const { return !rest_positions.is_empty(); }
	int vertex_count() const { return positions.size(); }
	int grid_cols() const { return cols; }
	int grid_rows() const { return rows; }

	// inv_mass 0 pins a vertex. pin_target, when finite, drags a pinned vertex to
	// a world position each step (for attachment to a moving anchor).
	void set_pinned(int p_vertex, bool p_pinned);
	bool is_pinned(int p_vertex) const;
	// 1 / the vertex's mass, pinning ignored.
	float get_inverse_mass(int p_vertex) const { return base_inv_mass[p_vertex]; }
	void set_pin_target(int p_vertex, const Vector3 &p_world_pos);
	void clear_pin_target(int p_vertex);

	// World contacts, found once per step by the caller and enforced in every substep, so a fast vertex is held
	// out of a surface instead of sinking in and being pushed back out afterwards (which flings its neighbors).
	void clear_contacts();
	// p_friction: times contact_friction. p_body: in contact_bodies, or -1 for a surface that doesn't move. p_bounce: the
	// share of its speed into the surface a vertex leaves with (contact_after_velocity only).
	void set_contact(int p_vertex, const Vector3 &p_point, const Vector3 &p_normal, float p_friction = 1.0f, int p_body = -1, float p_bounce = 0.0f);
	// The moving bodies among the contacts, filled by the caller. Each substep pushes those with a mass back, as Jolt's
	// soft bodies do; the caller hands the change of their velocities on.
	struct ContactBody {
		Vector3 center; // of mass
		Vector3 linear_velocity;
		Vector3 angular_velocity;
		float inv_mass = 0.0f; // 0: can't be pushed
		Basis inv_inertia = Basis(0, 0, 0, 0, 0, 0, 0, 0, 0); // world axes
		Vector3 velocity_at(const Vector3 &p_position) const { return linear_velocity + angular_velocity.cross(p_position - center); }
	};
	LocalVector<ContactBody> contact_bodies;
	bool has_contact(int p_vertex) const { return p_vertex >= 0 && p_vertex < (int)contact.size() && contact[p_vertex] != 0; }
	// True when the last step had to hold the vertex out of its contact surface (it is touching it).
	bool is_touching(int p_vertex) const { return p_vertex >= 0 && p_vertex < (int)contact.size() && contact[p_vertex] == 2; }
	const Vector3 &get_contact_normal(int p_vertex) const { return contact_normal[p_vertex]; }
	Vector3 get_contact_velocity(int p_vertex) const { return contact_body[p_vertex] < 0 ? Vector3() : contact_bodies[contact_body[p_vertex]].velocity_at(positions[p_vertex]); }
	const Vector3 &get_contact_point(int p_vertex) const { return contact_point[p_vertex]; }
	float contact_radius = 0.0f; // distance kept from a contact surface
	// Coulomb friction against contact surfaces, applied in each substep as Jolt's soft bodies do (Mueller et al.,
	// "Detailed Rigid Body Simulation with Extended Position Based Dynamics"): a vertex pushed out of its surface by d
	// loses up to contact_friction * d / dt of its sliding speed. 0 leaves friction to the caller.
	float contact_friction = 0.0f;
	// Jolt's order: each substep takes its velocities from the constrained motion first, then pushes vertices out of their
	// contact surfaces without turning the push into speed (the normal velocity is removed, bounce and friction applied). False:
	// push out first, so the push counts in the velocity.
	bool contact_after_velocity = false;

	// Advance the simulation. p_wind is a world-space air velocity.
	void step(float p_dt, const Vector3 &p_gravity, const Vector3 &p_wind);

	// Mutable access for the node's post-step world-collision pass.
	LocalVector<Vector3> &positions_mut() { return positions; }
	LocalVector<Vector3> &velocities_mut() { return velocities; }
	const LocalVector<Vector3> &get_positions() const { return positions; }
	const LocalVector<Vector3> &get_velocities() const { return velocities; }
	const LocalVector<int> &get_indices() const { return indices; }
	float vertex_radius() const { return thickness; }
	// Total rest surface area, for turning a target total mass into an areal density.
	float rest_surface_area() const;
	// Give the constraints already built the compliances in settings.
	void update_compliances();
	// Scale the vertex masses (by area, from build_mesh) to add up to this.
	void set_total_mass(float p_mass);
	// Scale every constraint's rest length (SoftBody3D shrinking_factor).
	void set_rest_length_scale(float p_scale);

private:
	struct DistanceConstraint {
		int a = 0;
		int b = 0;
		float rest = 0.0f;
		float compliance = 0.0f;
	};

	LocalVector<Vector3> rest_positions; // local space
	LocalVector<Vector3> positions; // world space, current
	LocalVector<Vector3> prev; // world space, start of substep
	LocalVector<Vector3> velocities;
	LocalVector<float> inv_mass;
	LocalVector<float> base_inv_mass; // inv_mass with pinning ignored
	LocalVector<int> pinned; // 1 == pinned
	LocalVector<Vector3> pin_target; // NaN component == no target
	LocalVector<Vector3> pin_from; // where each pinned vertex starts the step, to reach its target over the substeps
	LocalVector<Vector3> aero_dv; // per-vertex drag change of one step, clamped before it is applied
	LocalVector<uint8_t> contact; // 1 == contact plane set for this step
	LocalVector<Vector3> contact_point;
	LocalVector<Vector3> contact_normal;
	LocalVector<int> contact_body;
	LocalVector<float> contact_surface_friction;
	LocalVector<float> contact_surface_bounce;
	LocalVector<DistanceConstraint> constraints;
	enum ConstraintKind : uint8_t {
		KIND_STRETCH,
		KIND_SHEAR,
		KIND_BEND,
	};
	LocalVector<ConstraintKind> constraint_kinds; // apart from constraints, which the solver loop reads
	struct Tetrahedron {
		int v[4] = {};
		float rest = 0.0f; // 6 x its volume
	};
	LocalVector<Tetrahedron> tetrahedra;
	LocalVector<float> edge_stiffness; // of a solid body's constraints, for a Young's modulus of 1 Pa
	float _compliance_of(ConstraintKind p_kind) const;
	LocalVector<int> indices;

	int cols = 0;
	int rows = 0;
	float thickness = 0.01f; // half-spacing, used as the collision radius
	float rest_volume = 0.0f; // signed enclosed volume of the rest mesh
	float applied_rest_scale = 1.0f; // last shrinking_factor applied to constraint rest lengths

	void _add_constraint(int p_a, int p_b, ConstraintKind p_kind);
	void _finalize();
	void _apply_aero(float p_dt, const Vector3 &p_wind);
	void _solve_volume(float p_sdt);
	void _solve_tetrahedra(float p_sdt);
	void _solve_solid_edges(float p_sdt);
	void _solve_contact(int p_vertex, float p_inv_sdt, const Vector3 &p_arriving, float p_bounce_speed);
	void _apply_gas_pressure(float p_sdt);
	float _mesh_volume(const LocalVector<Vector3> &p_pos) const;
};
