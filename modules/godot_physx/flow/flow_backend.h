/**************************************************************************/
/*  flow_backend.h                                                        */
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

// The only file that talks to NVIDIA Flow's libraries. Flow's loader pulls
// in <windows.h>, so this boundary keeps Flow (and Windows) headers out of
// everything that includes Godot's own: plain types only, in and out.
//
// nvflow.dll / nvflowext.dll are opened at run time -- a build with Flow
// support still runs without them, Flow nodes just stay inert. Grids run on
// Godot's RenderingDevice (see flow_context_rd.h); their temperature and
// smoke can optionally come back to the CPU as NanoVDB grids.
//
// Units: Flow's tuned defaults assume about 10 units per meter (its gravity
// is -100, its default cell 0.5) -- everything here is in meters and
// converted with UNITS_PER_METER at this boundary.

#include <cstdint>
#include <vector>

class RenderingDevice;

namespace FlowBackend {

constexpr float UNITS_PER_METER = 10.0f;

struct Grid;

struct Emitter {
	enum Shape {
		SHAPE_SPHERE,
		SHAPE_BOX,
	};
	Shape shape = SHAPE_SPHERE;
	// Godot Transform3D: basis columns, then origin (meters).
	float basis[3][3] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
	float origin[3] = { 0, 0, 0 };
	float radius = 0.5f; // sphere, local meters
	float half_size[3] = { 0.5f, 0.5f, 0.5f }; // box, local meters
	float velocity[3] = { 0, 0, 0 }; // local m/s
	float temperature = 1.0f;
	float fuel = 0.0f;
	float burn = 0.0f;
	float smoke = 1.0f;
	float divergence = 0.0f;
	float couple_rate = 2.0f;
	// A solid for the gas: zero smoke/heat inside, the gas takes on
	// body_velocity there. Allocates no grid of its own.
	bool collision = false;
	float body_velocity[3] = { 0, 0, 0 }; // world m/s
	// False: acts only where there's gas already, growing no grid (a wind zone).
	bool allocate = true;
};

// A cloud of points (NvFlowEmitterPointParams): each point writes its values into the voxels around it (trilinear,
// 8 voxels), moving along its velocity over the step's substeps. Owns copies of its arrays: one is gathered on the
// main thread and simulated on the render thread. A per-point array shorter than `positions` (or empty) leaves the
// rest of the points at the defaults below.
struct PointEmitter {
	// Godot Transform3D of the points' space: basis columns, then origin (meters).
	float basis[3][3] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
	float origin[3] = { 0, 0, 0 };
	std::vector<float> positions; // xyz per point, local meters
	std::vector<float> velocities; // xyz per point, local m/s
	std::vector<float> temperatures;
	std::vector<float> fuels;
	std::vector<float> smokes;
	float velocity[3] = { 0, 0, 0 }; // local m/s
	float temperature = 1.0f;
	float fuel = 0.0f;
	float burn = 0.0f;
	float smoke = 1.0f;
	float divergence = 0.0f;
	float couple_rate = 200.0f;
	uint32_t substeps = 1;
	bool allocate = true;
	// Unique and stable per emitter (the node's instance ID): the SDK keys each cloud's upload buffer and block
	// allocation by it, so clouds sharing one overwrite each other.
	uint64_t luid = 0;
};

struct Settings {
	float cell_size = 0.05f; // meters
	// A solid moving slower than this (m/s) clears the gas inside it: a cell per physics tick, as bodies move once a
	// tick whatever the frame rate. Faster ones only push.
	float solid_clear_speed = 3.0f;
	float gravity[3] = { 0, -9.81f, 0 }; // m/s^2, sets "up" for buoyancy
	float buoyancy = 2.0f; // per unit temperature
	float cooling_rate = 1.5f;
	float smoke_fade = 0.65f;
	float vorticity = 0.6f;
	float ignition_temperature = 0.05f;
	bool combustion = true;
	// NvFlowAdvectionCombustionParams' other terms (the SDK's defaults); see PhysXFlow3D.
	float burn_per_temperature = 4.0f;
	float fuel_per_burn = 0.25f;
	float temperature_per_burn = 5.0f;
	float smoke_per_burn = 3.0f;
	float divergence_per_burn = 0.0f;
	float buoyancy_per_smoke = 0.0f;
	// Copy temperature and smoke back to the CPU this step.
	bool readback = false;

	// Flow's renderer. The colormap maps temperature (0..temperature_range)
	// to linear RGB; opacity comes from smoke. Light direction points toward
	// the light.
	static constexpr int COLORMAP_POINTS = 32;
	float colormap_rgb[COLORMAP_POINTS][3] = {};
	float temperature_range = 2.0f;
	float attenuation = 4.0f; // per meter, per unit smoke
	float light_direction[3] = { 0, 1, 0 };
	float shadow_min_intensity = 0.125f;
	int shadow_steps = 48;
	float ray_march_step_scale = 0.75f; // the ray march's step, in cells
};

// Loads Flow's libraries on first use (shared by every grid); false, with
// the reason in r_error, if they aren't there.
bool acquire_library(char *r_error, int p_error_size);
void release_library();

// A grid on Godot's RenderingDevice. Must be called -- like every grid_*
// call -- on the device's (render) thread. The first one compiles Flow's
// pipelines (cached in Godot's shader cache folder afterwards).
// p_max_blocks: the sparse block budget; Flow allocates for all of it up front.
Grid *grid_create_rd(RenderingDevice *p_rd, uint32_t p_max_blocks);
// What the light scattering pass (flow_scatter_rd) needs to read the gas Flow
// just drew: the density atlas (rgba: temperature, -, sun light, smoke) and its
// sparse table, both RenderingDevice RID ids valid until grid_render_rd_finish,
// and the table's level parameters (Flow's NvFlowSparseLevelParams, 40 words).
// Lengths in Flow units (UNITS_PER_METER per meter).
struct ScatterSource {
	bool valid = false;
	uint64_t density_rid = 0;
	uint64_t table_rid = 0;
	uint32_t level[40] = {};
	float block_size_world[3] = {};
	int layer_and_level = 0;
	float world_min[3] = {};
	float world_max[3] = {};
};

// Draws a grid on RenderingDevice into Godot's frame with Flow's own ray
// marcher: depth / color are Godot's scene textures (RenderingDevice RID
// ids, width x height), view / projection are row-vector 4x4 matrices from
// Flow's world (its units) to Godot's clip space. Returns the RID id of the
// texture holding the scene color with the gas composited in (to copy back
// before the next Flow call), or 0.
// With r_scatter, also fills in what the scattering pass reads.
// p_offscreen: run Flow's view-independent lighting pass first. Several views
// in one Flow frame (an XR camera's eyes) run it for the first one only.
uint64_t grid_render_rd(Grid *p_grid, const float p_view[16], const float p_projection[16], uint32_t p_width, uint32_t p_height, uint64_t p_depth_rid, uint32_t p_depth_width, uint32_t p_depth_height, uint64_t p_color_rid, ScatterSource *r_scatter = nullptr, bool p_offscreen = true);
// Ends the render's Flow frame; call after the result has been copied (after
// the last view's).
// Flow's per-frame work before drawing (what the first grid_render_rd of a frame does with p_offscreen) without drawing:
// the volume, for a march of our own. The grid_render_rd calls after it in the frame pass p_offscreen false.
bool grid_prepare_rd(Grid *p_grid, ScatterSource *r_scatter);
void grid_render_rd_finish(Grid *p_grid);

// Diagnostics.
// Sparse blocks in use (of the grid's max_blocks).
uint32_t grid_active_blocks(Grid *p_grid);
bool grid_rd_stats(Grid *p_grid, int &r_pipelines, int &r_pipeline_failures, int &r_passes, int &r_buffers, int &r_textures, uint64_t &r_frame, uint64_t &r_completed);
void grid_destroy(Grid *p_grid);
// One simulation step. Emitter order must stay stable between steps (Flow
// tracks each emitter's previous transform by index, for motion blur and
// moving-collider velocity). False if skipped (the libraries are busy on
// another thread). p_points is taken (swapped into the grid, which keeps its arrays alive until the next step).
bool grid_step(Grid *p_grid, double p_time, float p_delta, const Settings &p_settings, const Emitter *p_emitters, int p_emitter_count, std::vector<PointEmitter> &p_points);
// The newest completed readback; false until the first one lands. The
// pointers stay valid until the next grid_step.
bool grid_get_readback(Grid *p_grid, const uint8_t **r_temperature, uint64_t *r_temperature_size, const uint8_t **r_smoke, uint64_t *r_smoke_size);

// World-space bounds (meters) of a NanoVDB grid's active region; false if
// it's empty.
bool nanovdb_bounds(const uint8_t *p_nanovdb, uint64_t p_size, float r_min[3], float r_max[3]);

// Samples a NanoVDB float grid at the centers of a dense dims[0..2] box of
// cells (x fastest) whose min corner is p_origin (meters), p_cell meters
// apart -- only z slices [p_z_begin, p_z_end). Values land p_stride floats
// apart in r_out (indexed over the whole box, not the slice range).
void sample_dense(const uint8_t *p_nanovdb, uint64_t p_size, const float p_origin[3], float p_cell, const int p_dims[3], int p_z_begin, int p_z_end, float *r_out, int p_stride);

} // namespace FlowBackend
