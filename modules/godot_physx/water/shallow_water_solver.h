/**************************************************************************/
/*  shallow_water_solver.h                                                */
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

#include "core/math/vector2.h"
#include "core/object/ref_counted.h"
#include "core/os/mutex.h"
#include "core/templates/rid.h"
#include "core/templates/safe_refcount.h"
#include "core/variant/variant.h"

class RenderingDevice;

// PhysXFlowingWater3D's solver (shallow_water.glsl: water flowing over terrain, the shallow water equations). Same
// shape as WaterSolver: ShallowWaterSolverGPU does the GPU work on the render thread (or, with no main device, on a
// private local device driven synchronously); ShallowWaterSolver is the front the node calls.
class ShallowWaterSolverGPU : public RefCounted {
	GDSOFTCLASS(ShallowWaterSolverGPU, RefCounted);

public:
	RenderingDevice *rd = nullptr;
	bool local = false;
	SafeFlag built;

	static constexpr int MAX_SOURCES = 64;
	static constexpr int PARAMS_BYTES = 80;

	RID shader, pipeline;
	RID buf_params, buf_sources, buf_readback;
	RID tex_bed; // R32F ground height
	RID tex_state; // RGBA32F surface height, depth, velocity x, z
	RID tex_flow; // RGBA32F outflows -x, +x, -z, +z
	RID tex_velocity[2]; // RG32F face velocities (+x face, +z face), ping-pong between sub-steps
	RID tex_wet; // R32F how wet the ground is: 1 under water, fading after it leaves
	RID tex_foam; // R32F foam on the water, carried along by it (0..1)
	RID tex_foam_tmp; // scratch for the foam's advection
	RID uniform_sets[2]; // [i] reads tex_velocity[i], writes tex_velocity[1 - i]
	int velocity_current = 0; // the one the last sub-step wrote
	int n = 0;

	// The ripples (flowing_ripple.glsl): a finer window of cells around the camera.
	static constexpr int MAX_BODIES = 96;
	static constexpr int MAX_HULLS = 4;
	static constexpr int BODY_FLOATS = 8;
	static constexpr int HULL_FLOATS = 16;
	static constexpr int RIPPLE_PARAMS_BYTES = 64;
	static constexpr int MAX_RIPPLE_LEVELS = 6;
	RID ripple_shader, ripple_pipeline;
	RID tex_ripple; // RGBA32F ripple height now, a sub-step ago, foam from hulls, from propellers
	RID tex_ripple_tmp;
	RID buf_ripple_params, buf_bodies, buf_hulls;
	RID ripple_uniform_set;
	// The pyramid for dispersion: R32F heights and accelerations per level, each half the last one's cells a side.
	int ripple_levels = 0;
	int ripple_level_n[MAX_RIPPLE_LEVELS] = {};
	RID tex_ripple_level[MAX_RIPPLE_LEVELS], tex_ripple_accel[MAX_RIPPLE_LEVELS];
	RID ripple_set_waves; // the carry's and the waves'
	RID ripple_set_reduce[MAX_RIPPLE_LEVELS], ripple_set_accel[MAX_RIPPLE_LEVELS];
	int ripple_n = 0; // the window built
	int ripple_requested = 0; // the window to build with the flow

	// The caustics (flowing_caustics_map.glsl): a light-space map drawn from a grid over a window around the camera.
	static constexpr int CAUSTICS_PARAMS_BYTES = 128;
	static constexpr int CAUSTICS_MAP_SIZE = 2048;
	RID caustics_shader, caustics_pipeline;
	int64_t caustics_vertex_format = -1;
	RID caustics_vertex_buffer, caustics_index_buffer, caustics_vertex_array, caustics_index_array;
	RID tex_caustics; // RGBA16F: R the light gathered, G came through water, B the surface's height
	RID caustics_framebuffer, buf_caustics_params, caustics_uniform_set;
	RID caustics_bound[3]; // the textures caustics_uniform_set was made with
	RID sampler_clamp, sampler_repeat;
	int caustics_grid = 0;

	// The last readback: per cell the depth (float bits) and the velocity (two halves). Guarded by cache_mtx.
	Mutex cache_mtx;
	Vector<uint32_t> cache;
	uint64_t cache_serial = 0;

	void rt_compile(Ref<ShallowWaterSolverGPU> p_self);
	// p_bed and p_depth: n * n floats, row-major by z then x.
	// p_velocity: each cell's velocity (x, z pairs, n * n * 2 floats), or empty to start still.
	void rt_build(Ref<ShallowWaterSolverGPU> p_self, int p_n, PackedFloat32Array p_bed, PackedFloat32Array p_depth, PackedFloat32Array p_velocity);
	void rt_set_bed(Ref<ShallowWaterSolverGPU> p_self, PackedFloat32Array p_bed);
	// p_params: the shader's Params block for one sub-step; p_sources: 4 floats each (see shallow_water.glsl).
	// p_readback: read the depths and velocities back for the CPU after the step.
	void rt_step(Ref<ShallowWaterSolverGPU> p_self, PackedByteArray p_params, PackedFloat32Array p_sources, int p_substeps, bool p_readback);
	void rt_on_readback(const PackedByteArray &p_data, Ref<ShallowWaterSolverGPU> p_self);
	// A ripple window of p_n cells a side (0: none), still; needs the flow built.
	void rt_build_ripples(Ref<ShallowWaterSolverGPU> p_self, int p_n);
	// p_params: flowing_ripple.glsl's Params; p_shift: cells the window moved since the last step.
	void rt_step_ripples(Ref<ShallowWaterSolverGPU> p_self, PackedByteArray p_params, PackedFloat32Array p_bodies, PackedFloat32Array p_hulls, Vector2i p_shift, int p_substeps, bool p_dispersion);
	// A grid of p_grid vertices a side, p_extent meters across, and the map (0: none). Kept across flow rebuilds.
	void rt_build_caustics(Ref<ShallowWaterSolverGPU> p_self, int p_grid, float p_extent);
	// p_params: flowing_caustics_map.glsl's Params; p_wind_slope: the wind sea's slopes (or invalid: none).
	void rt_render_caustics(Ref<ShallowWaterSolverGPU> p_self, PackedByteArray p_params, RID p_wind_slope);
	void rt_free(Ref<ShallowWaterSolverGPU> p_self);

	~ShallowWaterSolverGPU();

private:
	void _rt_free_buffers();
	void _rt_free_ripples();
	void _rt_free_caustics();
	void _rt_make_ripples(int p_n);
	void _rt_store(const uint8_t *p_data, int64_t p_size);
};

class ShallowWaterSolver {
public:
	enum EdgeMode {
		EDGE_WALL,
		EDGE_WATER_LEVEL,
		EDGE_OPEN,
	};
	struct StepSettings {
		float gravity = 9.81f;
		float cell_size = 0.5f;
		float friction = 0.01f; // the bed's friction coefficient (drag = friction * speed^2 / depth)
		float damping = 0.02f; // the flows lose this fraction a second besides (exponential): calms still water
		EdgeMode edge_mode = EDGE_WALL;
		float edge_level = 0.0f;
		float fill_level = -1e30f; // raises every cell's water to at least this level, this step
		int substeps = 4;
		float dry_time = 12.0f; // seconds wet ground takes to dry (to about a third)
		float foam_amount = 0.3f; // how fast churning water foams (per second, to full)
		float foam_lifetime = 4.0f; // seconds foam takes to fade (to about a third)
	};

	ShallowWaterSolver();
	~ShallowWaterSolver();

	bool has_device() const { return gpu.is_valid() && gpu->rd != nullptr; }
	bool is_available() const { return has_device() && gpu->built.is_set(); }

	// A new grid: p_n cells a side, the ground and the water's depth (n * n each, row-major by z then x).
	// p_velocity: each cell's velocity as x, z pairs (n * n * 2 floats), or empty for still water.
	void build(int p_n, const PackedFloat32Array &p_bed, const PackedFloat32Array &p_depth, const PackedFloat32Array &p_velocity = PackedFloat32Array());
	// New ground heights for the same grid; every cell keeps its depth.
	void set_bed(const PackedFloat32Array &p_bed);
	// One physics tick of p_delta seconds, in p_settings.substeps sub-steps. p_sources: 4 floats each (center x, z
	// and radius in cells, depth per second in m/s), at most MAX_SOURCES. p_readback: read the result back for
	// get_state() (n * n * 8 bytes).
	void step(double p_delta, const StepSettings &p_settings, const PackedFloat32Array &p_sources, bool p_readback = true);

	// RGBA32F (surface height, depth, velocity x, z) for a Texture2DRD; valid once is_available().
	RID get_state_texture() const;
	RID get_wet_texture() const;
	RID get_foam_texture() const;

	struct RippleSettings {
		Vector2 origin; // world x, z of the window's cell (0, 0) corner
		float cell_size = 0.1f;
		Vector2i shift; // cells the window moved since the last step
		Vector2 flow_origin; // world x, z of the flow grid's cell (0, 0) corner
		float flow_cell_size = 0.5f;
		float gravity = 9.81f;
		float damping = 1.2f; // per second
		float amplitude = 0.7f; // a body's dimple, times its radius
		bool dispersion = true; // each wave length at its own speed, as on real water (else all at the longest's)
		float foam_lifetime = 4.0f; // seconds foam from hulls takes to fade (to about a third)
	};
	// A ripple window of p_n cells a side around the camera (0: none). Rebuilt (still) with the flow by build().
	void build_ripples(int p_n);
	// One physics tick of the ripples, after step(). p_bodies: BODY_FLOATS each, at most MAX_BODIES; p_hulls: HULL_FLOATS
	// each, at most MAX_HULLS (both as flowing_ripple.glsl has them).
	void step_ripples(double p_delta, const RippleSettings &p_settings, const PackedFloat32Array &p_bodies, const PackedFloat32Array &p_hulls);
	// RGBA32F (ripple height, the same a sub-step ago, foam from hulls and from propellers), for a Texture2DRD; invalid
	// with no window.
	RID get_ripple_texture() const;
	static constexpr int MAX_BODIES = ShallowWaterSolverGPU::MAX_BODIES;
	static constexpr int MAX_HULLS = ShallowWaterSolverGPU::MAX_HULLS;
	static constexpr int MAX_RIPPLE_LEVELS = ShallowWaterSolverGPU::MAX_RIPPLE_LEVELS;
	static constexpr int BODY_FLOATS = ShallowWaterSolverGPU::BODY_FLOATS;
	static constexpr int HULL_FLOATS = ShallowWaterSolverGPU::HULL_FLOATS;
	struct CausticsSettings {
		Vector3 center; // world: the window's center, at about the water's height
		Vector3 sun_direction = Vector3(-0.35f, -1.0f, -0.25f);
		float reference_depth = 2.5f;
		float ior = 1.333f;
		Vector2 flow_origin; // world x, z of the flow grid's cell (0, 0) corner
		float flow_cell_size = 0.5f;
		Vector2 ripple_origin; // world x, z of the ripple window's corner
		float ripple_size = 0.0f; // 0: no ripples
		float ripple_cell_size = 0.1f;
		RID wind_slope; // the wind sea's slope texture (WaterSolver's ocean derivatives; invalid: none)
		float wind_tile_size = 16.0f;
		float wind_strength = 1.0f;
		float wind_calm_depth = 0.3f;
		float ripple_min_speed = 0.5f;
		float ripple_speed = 2.0f;
	};
	// Caustics over a window p_extent meters across, p_grid vertices a side (0: none). Kept across build().
	void build_caustics(int p_grid, float p_extent);
	// Draws the map (after step_ripples()). Its light-space basis is kept for the getters below.
	void render_caustics(const CausticsSettings &p_settings);
	// RGBA16F, for a Texture2DRD; invalid with no caustics.
	RID get_caustics_texture() const;
	Vector3 get_caustics_light_right() const { return caustics_light_right; }
	Vector3 get_caustics_light_up() const { return caustics_light_up; }
	Vector3 get_caustics_origin() const { return caustics_origin; }
	float get_caustics_half_extent() const { return caustics_half_extent; }

	// The last readback (a frame or two old): depth and velocity per cell; false if none has landed yet.
	bool get_state(Vector<float> &r_depth, Vector<Vector2> &r_velocity, uint64_t *r_serial = nullptr) const;
	// Which readback get_state() would give (0: none yet): cheap, to skip unpacking one already had.
	uint64_t get_state_serial() const;
	// Waits for the render thread (tests).
	void sync_now() const;

	static constexpr int MAX_SOURCES = ShallowWaterSolverGPU::MAX_SOURCES;

private:
	Ref<ShallowWaterSolverGPU> gpu;
	int n = 0;
	int ripple_n = 0;
	float caustics_extent = 0.0f;
	Vector3 caustics_light_right = Vector3(1, 0, 0);
	Vector3 caustics_light_up = Vector3(0, 0, 1);
	Vector3 caustics_origin;
	float caustics_half_extent = 1.0f;
	void _dispatch(const Callable &p_call) const;
};
