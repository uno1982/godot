/**************************************************************************/
/*  physx_particle_fluid_3d.h                                             */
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

#include "core/templates/hash_map.h"
#include "core/templates/local_vector.h"
#include "core/variant/typed_array.h"
#include "scene/3d/visual_instance_3d.h"
#include "scene/resources/mesh.h"

class MPMFluidSolver;

// A GPU fluid volume. Two backends:
//   * PBD  -- PhysX 5 PxPBDParticleSystem, GPU (CUDA) only. Foam and a GPU
//             isosurface mesh are available on this path. Inert unless the 3D
//             physics engine is "PhysX", the build has GPU support
//             (physx_gpu=yes) and a CUDA device is present.
//   * MPM  -- a weakly-compressible MLS-MPM solver on plain compute shaders
//             (RenderingDevice, no CUDA), so it runs on any Vulkan/Metal/D3D12
//             device and needs no physics engine. Emission, analytic colliders
//             (mpm_colliders) and a GPU-marched isosurface; no foam yet.
// "Solver" picks one; Auto uses PBD when a CUDA device is available, else MPM.
class PhysXParticleFluid3D : public GeometryInstance3D {
	GDCLASS(PhysXParticleFluid3D, GeometryInstance3D);

public:
	enum SolverBackend {
		SOLVER_AUTO,
		SOLVER_PBD,
		SOLVER_MPM,
	};
	enum RenderMode {
		RENDER_MODE_PARTICLES, // a sphere per particle (MultiMesh)
		RENDER_MODE_ISOSURFACE, // a marched mesh
		RENDER_MODE_SCREEN_SPACE, // splatted, smoothed and shaded each frame (PhysXFluidRenderEffect)
	};
	enum ScreenSpaceResolution {
		SCREEN_SPACE_RESOLUTION_FULL,
		SCREEN_SPACE_RESOLUTION_HALF,
		SCREEN_SPACE_RESOLUTION_QUARTER,
	};

protected:
	// PhysXGranular3D overrides these to run the material as Drucker-Prager
	// grains instead of a liquid. Everything else -- emission, colliders,
	// domain, rendering, the RID lifecycle -- is shared.
	virtual bool _is_granular() const { return false; }
	virtual float _granular_friction_deg() const { return 35.0f; }
	virtual float _granular_hardness() const { return 150000.0f; }
	virtual float _granular_cohesion() const { return 0.0f; }
	virtual float _granular_density() const { return 1000.0f; }

private:
	RID fluid; // GodotPhysXServer3D particle-fluid RID
	RID multimesh;
	// World-space instance for the raw particle MultiMesh (see
	// array_mesh_instance/foam_instance below) -- the solver hands back
	// world-space positions, and this node itself can move every frame
	// (mounted on a camera/weapon), so drawing through this node's own live
	// transform stales the moment it moves between the physics-tick bake and
	// the next render.
	RID particle_instance;

	SolverBackend solver = SOLVER_AUTO;
	MPMFluidSolver *mpm = nullptr;

	// MPM-only tuning (ignored on the PBD path). Y also sets the implicit floor
	// height below spawn (see the property doc) -- too small a default and a
	// fluid dropped from any height freezes solid the moment it crosses that
	// plane instead of falling onto a real floor below it, which reads just
	// like a frozen/dead solver. 6m gives a normal drop room to actually reach
	// a collider before the implicit floor would catch it.
	Vector3 mpm_domain_size = Vector3(6, 6, 6);
	int mpm_grid_resolution = 0; // 0 = auto from particle_size (~2 cells per particle)
	int mpm_substeps = 5;
	float mpm_stiffness = 6000.0;
	// PhysicsBody3D nodes coupled to the MPM fluid as analytic shapes: they push
	// the fluid, and RigidBody3D entries get the reaction impulse back. Up to 32
	// total (see MAX_COLLIDERS), shared with auto-collected bodies and debris.
	TypedArray<NodePath> mpm_colliders;
	// When set, also collides against every non-static PhysicsBody3D overlapping
	// the domain each step -- so the fluid reacts to the player, thrown objects
	// etc. without listing them, the way the CUDA path does automatically.
	bool mpm_auto_colliders = false;
	RID _mpm_query_shape; // box shape reused for the auto-collider overlap query
	HashMap<ObjectID, Vector3> _mpm_prev_pos; // last frame's position, for velocity of non-rigid colliders
	// The bodies each MPM step was fed, by step serial: a step's reaction impulses come back a few frames later,
	// in that step's collider order, and must go to its bodies (the list is rebuilt and re-sorted every frame).
	struct MPMImpulseTarget {
		ObjectID node; // a RigidBody3D, or
		ObjectID chunk_emitter; // the emitter of a debris chunk
		RID chunk_body;
		float chunk_mass = 0.0f;
	};
	struct MPMStepTargets {
		uint64_t serial = 0;
		LocalVector<MPMImpulseTarget> targets;
	};
	void _mpm_apply_impulses(const LocalVector<Vector3> &p_impulses, const LocalVector<MPMImpulseTarget> *p_targets, double p_delta);
	LocalVector<MPMStepTargets> _mpm_in_flight;

	uint32_t _mpm_surface_tick = 0; // isosurface is re-marched + read back every Nth step, not every step
	double _mpm_accum = 0.0; // frame-delta accumulator so the MPM solve is capped at ~60 Hz

	SolverBackend _resolved_solver() const;

protected:
	bool _mpm_configured = false;
	bool _mpm_emit_mode = false;
	bool spawned = false;
	bool _mpm_path() const { return _resolved_solver() == SOLVER_MPM; }
	void _mpm_configure(bool p_prefill = true);

private:
	void _mpm_step(double p_delta);
	void _mpm_emit_step(double p_delta);
	int _mpm_resolved_grid_res() const;
	void _mpm_surface_params(float &r_iso, float &r_kernel, float &r_boost) const;
	void _mpm_apply_surface_params();
	Ref<Mesh> particle_mesh;

	// Foam/spray/bubble particles, drawn in their own MultiMesh + RS instance.
	RID foam_multimesh;
	RID foam_instance;
	Ref<Mesh> foam_mesh;

	int particle_count = 4096;
	float particle_size = 0.1;
	float viscosity = 0.01;
	float surface_tension = 0.006;
	float cohesion = 0.02;
	float vorticity = 8.0;
	float adhesion = 0.0; // PBD: how much the fluid sticks to the surfaces it touches (honey, blood on a wall)
	float surface_friction = 0.2; // PBD: friction against the surfaces it flows over
	float gravity_scale = 1.0; // gravity x (PBD material; MPM at configure time)
	Vector3 spawn_region_size = Vector3(1, 1, 1);
	bool spawn_on_ready = true;

	bool emitting = false;
	float emission_rate = 2000.0; // particles per second
	float emission_radius = 0.1; // spawn disc/sphere radius at the node origin
	Vector3 emission_velocity = Vector3(0, -3, 0); // local space; length is speed

	// When true, PhysX marching-cubes a smooth triangle mesh from the particles
	// (PxIsosurfaceExtractor) and this node draws it as an ArrayMesh.
	bool surface_mesh = false;
	// Opt-in: feed PhysX per-particle anisotropy to the isosurface extractor.
	// Crisper crests, but it needles fast particles, so keep it off while emitting.
	bool surface_anisotropy = false;
	// render_mode is one choice, kept as these two flags (surface_mesh is also the old property, still loaded):
	// screen_space -- the particles are splatted, smoothed and shaded each frame (PhysXFluidRenderEffect)
	// instead of an isosurface mesh being marched every step.
	bool screen_space = false;
	ScreenSpaceResolution screen_space_resolution = SCREEN_SPACE_RESOLUTION_HALF;
	float screen_space_radius = 1.5f; // splat radius, in particle_size
	float screen_space_smoothing = 3.0f; // depth smoothing radius, in particle_size
	float screen_space_refraction = 0.04f;
	Color screen_space_tint = Color(0.53, 0.85, 0.92); // what 10 cm of fluid lets through
	ObjectID screen_space_world;
	// The isosurface mesh is on (surface_mesh, unless screen_space draws the fluid instead).
	bool _iso() const { return surface_mesh && !screen_space; }
	void _mpm_sync_surface_mesh();
	void _screen_space_attach();
	void _screen_space_detach();
	void _screen_space_publish(const float *p_transforms, int p_count);
	void _set_screen_space(bool p_enabled);
	RID array_mesh;
	// Own world-space instance, like foam_mesh_instance below -- isosurface
	// vertices come back in world space, and the mesh is only re-marched every
	// Nth step (see _mpm_surface_tick), not every frame. Drawing it through
	// set_base() on this node would mean whatever local-space conversion was
	// baked in at the last mesh rebuild gets rendered through this node's
	// CURRENT transform every frame in between -- fine for a stationary node
	// (its transform never changes between rebuilds), but a node whose
	// transform changes every frame (mounted on a moving/aiming camera) would
	// show the whole mesh visibly swimming between rebuilds. A dedicated
	// always-identity instance sidesteps this by never needing the conversion
	// at all, the same way foam already avoids it.
	RID array_mesh_instance;
	Ref<Material> water_material;
	uint32_t surface_mesh_version = 0;

	// Foam isosurface layer: a coarser second mesh over the diffuse particles,
	// drawn only alongside surface_mesh. Its own world-space instance.
	RID foam_array_mesh;
	RID foam_mesh_instance;
	Ref<Material> foam_water_material;
	uint32_t foam_surface_mesh_version = 0;

	bool foam_enabled = false;
	int foam_particle_count = 16384;
	float foam_lifetime = 1.5;
	float foam_threshold = 300.0;
	float foam_buoyancy = 0.9;
	float foam_size = 0.0; // froth clump scale; 0 = follow particle_size
	float _effective_foam_size() const { return foam_size > 0.0f ? foam_size : particle_size; }

	double emit_accum = 0.0;

	// Editor-only: a cheap CPU particle animation (spawn -> gravity -> recycle)
	// so the emitter's motion reads in the viewport. Never runs at game time.
	RID preview_multimesh;
	Ref<Mesh> preview_mesh;
	LocalVector<Vector3> preview_pos;
	LocalVector<Vector3> preview_vel;
	LocalVector<float> preview_age;
	double preview_accum = 0.0;
	double preview_throttle = 0.0;
	void _editor_preview_enter();
	void _editor_preview_exit();
	void _editor_preview_step(double p_delta);

	void _make_fluid();
	void _free_fluid();
	void _apply_params();
	void _apply_foam();
	void _update_render();
	void _update_surface_mesh();
	void _commit_iso_mesh(RID p_mesh, PackedVector3Array &verts, PackedVector3Array &normals, PackedInt32Array &indices, const Ref<Material> &p_material, bool p_to_local, bool p_keep_largest_component, float p_feature_size);
	// array_mesh_instance/foam_instance/foam_mesh_instance are raw RenderingServer
	// instances, not this node's own -- GeometryInstance3D::set_gi_mode() (like
	// material_override) only ever touches get_instance(), so VoxelGI/baked-light
	// participation has to be reapplied to each of them by hand instead.
	void _apply_gi_mode(RID p_instance) const;
	void _emit_step(double p_delta);

protected:
	void _notification(int p_what);
	void _validate_property(PropertyInfo &p_property) const;
	static void _bind_methods();

public:
	void set_solver(SolverBackend p_solver);
	SolverBackend get_solver() const { return solver; }
	void set_mpm_domain_size(const Vector3 &p_size);
	Vector3 get_mpm_domain_size() const { return mpm_domain_size; }
	void set_mpm_grid_resolution(int p_res);
	int get_mpm_grid_resolution() const { return mpm_grid_resolution; }
	void set_mpm_substeps(int p_substeps);
	int get_mpm_substeps() const { return mpm_substeps; }
	void set_mpm_stiffness(float p_stiffness);
	float get_mpm_stiffness() const { return mpm_stiffness; }
	void set_mpm_colliders(const TypedArray<NodePath> &p_colliders);
	TypedArray<NodePath> get_mpm_colliders() const { return mpm_colliders; }
	void set_mpm_auto_colliders(bool p_enabled) { mpm_auto_colliders = p_enabled; }
	bool is_mpm_auto_colliders() const { return mpm_auto_colliders; }

	void set_particle_count(int p_count);
	int get_particle_count() const { return particle_count; }
	void set_particle_size(float p_size);
	float get_particle_size() const { return particle_size; }
	void set_viscosity(float p_v);
	float get_viscosity() const { return viscosity; }
	void set_surface_tension(float p_v);
	float get_surface_tension() const { return surface_tension; }
	void set_cohesion(float p_v);
	float get_cohesion() const { return cohesion; }
	void set_vorticity(float p_v);
	float get_vorticity() const { return vorticity; }
	void set_adhesion(float p_v);
	float get_adhesion() const { return adhesion; }
	void set_surface_friction(float p_v);
	float get_surface_friction() const { return surface_friction; }
	void set_gravity_scale(float p_v);
	float get_gravity_scale() const { return gravity_scale; }
	void set_spawn_region_size(const Vector3 &p_size);
	Vector3 get_spawn_region_size() const { return spawn_region_size; }
	void set_spawn_on_ready(bool p_enable);
	bool get_spawn_on_ready() const { return spawn_on_ready; }

	void set_emitting(bool p_emitting);
	bool is_emitting() const { return emitting; }
	void set_emission_rate(float p_rate);
	float get_emission_rate() const { return emission_rate; }
	void set_emission_radius(float p_radius);
	float get_emission_radius() const { return emission_radius; }
	void set_emission_velocity(const Vector3 &p_velocity);
	Vector3 get_emission_velocity() const { return emission_velocity; }

	void set_surface_mesh(bool p_enabled);
	bool is_surface_mesh() const { return surface_mesh; }
	void set_surface_anisotropy(bool p_enabled);
	bool is_surface_anisotropy() const { return surface_anisotropy; }
	void set_render_mode(RenderMode p_mode);
	RenderMode get_render_mode() const { return screen_space ? RENDER_MODE_SCREEN_SPACE : (surface_mesh ? RENDER_MODE_ISOSURFACE : RENDER_MODE_PARTICLES); }
	void set_screen_space_resolution(ScreenSpaceResolution p_resolution) { screen_space_resolution = p_resolution; }
	ScreenSpaceResolution get_screen_space_resolution() const { return screen_space_resolution; }
	void set_screen_space_radius(float p_radius) { screen_space_radius = MAX(p_radius, 0.05f); }
	float get_screen_space_radius() const { return screen_space_radius; }
	void set_screen_space_smoothing(float p_smoothing) { screen_space_smoothing = MAX(p_smoothing, 0.0f); }
	float get_screen_space_smoothing() const { return screen_space_smoothing; }
	void set_screen_space_refraction(float p_refraction) { screen_space_refraction = p_refraction; }
	float get_screen_space_refraction() const { return screen_space_refraction; }
	void set_screen_space_tint(const Color &p_tint) { screen_space_tint = p_tint; }
	Color get_screen_space_tint() const { return screen_space_tint; }

	void set_foam_enabled(bool p_enabled);
	bool is_foam_enabled() const { return foam_enabled; }
	void set_foam_particle_count(int p_count);
	int get_foam_particle_count() const { return foam_particle_count; }
	void set_foam_lifetime(float p_v);
	float get_foam_lifetime() const { return foam_lifetime; }
	void set_foam_threshold(float p_v);
	float get_foam_threshold() const { return foam_threshold; }
	void set_foam_buoyancy(float p_v);
	float get_foam_buoyancy() const { return foam_buoyancy; }
	void set_foam_size(float p_v);
	float get_foam_size() const { return foam_size; }
	int get_live_foam_count() const;

	// Fill the region (centered on this node) with a jittered grid of particles.
	void spawn();
	// Remove all particles.
	void clear();
	int get_live_particle_count() const;
	// GPU cost of the last MPM solver step (submit+sync), ms. 0 on the PBD path.
	double get_mpm_step_msec() const;

	PackedVector3Array get_particle_positions() const;
	// At most p_max particle positions (world space), every Nth particle so they spread over the whole fluid. On the
	// MPM path it reads the render buffer the solver already reads back each step: no GPU wait, a frame or two behind
	// (get_particle_positions() waits for the GPU). For feeds that run every step, like PhysXFlowPointEmitter3D.
	void sample_particle_positions(int p_max, PackedVector3Array &r_out) const;

	// 0..1 fraction of the world-space box currently filled with fluid.
	float get_submersion(const AABB &p_world_aabb) const;

	AABB get_aabb() const override;
	PackedStringArray get_configuration_warnings() const override;

	PhysXParticleFluid3D();
	~PhysXParticleFluid3D();
};

VARIANT_ENUM_CAST(PhysXParticleFluid3D::SolverBackend);
VARIANT_ENUM_CAST(PhysXParticleFluid3D::ScreenSpaceResolution);
VARIANT_ENUM_CAST(PhysXParticleFluid3D::RenderMode);
