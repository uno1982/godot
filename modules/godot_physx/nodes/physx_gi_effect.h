/**************************************************************************/
/*  physx_gi_effect.h                                                     */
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

#include "core/math/projection.h"
#include "core/math/transform_3d.h"
#include "core/os/mutex.h"
#include "core/templates/hash_map.h"
#include "core/templates/local_vector.h"
#include "scene/resources/compositor.h"
#include "servers/rendering/renderer_rd/storage_rd/render_buffer_custom_data_rd.h"
#include "servers/rendering/rendering_device.h"

#include <atomic>

class Camera3D;
class World3D;
class RenderData;

// One viewport's GI targets and history, kept on its render buffers (and freed with them): each viewport of the world
// (a minimap, a camera feed, split screen) keeps its own, rather than all of them sharing one and wiping it.
class PhysXGIView : public RenderBufferCustomDataRD {
	GDCLASS(PhysXGIView, RenderBufferCustomDataRD);

public:
	RID trace; // trace size: this frame's rays (premultiplied light, hit fraction)
	// The direction of that light (turned_light in the shaders): how its brightness and the hit fraction change as the
	// surface turns, accumulated and filtered, all trace size; from this frame's emissive samples and rays (how bright
	// each was).
	RID light_slope_trace;
	RID rays_trace;
	RID light_slope[2];
	RID hit_slope[2];
	RID light_slope_filtered[2];
	RID hit_slope_filtered[2];
	RID accum[2]; // trace size: accumulated over frames, ping-ponged
	RID accum_depth[2]; // trace size: the linear depth each accumulated texel was for
	RID moments[2]; // trace size: brightness mean, its square's mean, and how many frames the history holds
	RID change[2]; // trace size: how far the last few frames' average is from the history
	RID variance; // trace size: how noisy each accumulated texel still is
	RID filtered[2]; // trace size: the edge-aware filter's passes, ping-ponged
	RID filtered_variance[2];
	RID reflect_trace; // half size: this frame's reflection rays (light, found)
	RID reflect_accum[2]; // half size: accumulated, ping-ponged
	RID reflect_depth[2];
	RID reflect_filtered[2]; // half size: the accumulated reflections after each filter pass (for the resolve only)
	// Full size: the frame as it was before its transparent geometry, copied by PhysXGICaptureEffect; next frame's rays
	// take the light at their hits from it. Godot's own image by then holds the transparent pass and what's drawn after
	// it (a rain-on-the-lens overlay, lens dirt), which aren't in the depth the rays march: they'd be painted onto
	// whatever is behind them.
	RID opaque_image;
	bool have_opaque_image = false; // copied since the targets were (re)made
	Size2i reflect_size;
	Size2i trace_size;
	Size2i targets_for;
	int current = 0;
	bool have_history = false;
	bool have_reflect_history = false; // false while reflection_mode is 0: its passes don't run
	uint32_t history_serial = 0; // PXTGI3D::reset_history's count when this view last dropped its history
	Transform3D prev_cam_transform;
	Projection prev_projection;
	uint64_t prev_time_usec = 0; // when the last frame was drawn, for the camera's speed

	void ensure(RenderingDevice *p_rd, const Size2i &p_frame);
	void configure(RenderSceneBuffersRD *p_render_buffers) override {}
	void free_data() override;
	~PhysXGIView() { free_data(); }
};

// PXTGI's GPU side, computed before the opaque pass (PRE_OPAQUE) and written into Godot's per-pixel GI buffer, which
// every Forward+ surface shader multiplies by its albedo (PXTGI3D stops Godot's own GI step from overwriting it). Rays
// from the visible surfaces are marched against the depth buffer, a hit taking the light last frame's image showed
// there; rays that leave the screen continue against the collision shapes, lit from a radiance cache. Accumulated over
// frames, filtered along depth and normals, upsampled; plus traced reflections and directly sampled emissives.
class PhysXGIEffect : public CompositorEffect {
	GDCLASS(PhysXGIEffect, CompositorEffect);

public:
	// One collision shape the off-screen rays are traced against: world-to-local rows, the shape (x: 0 box, 1 sphere,
	// 2 capsule, 3 cylinder along local y, 4 convex hull, 5 triangle mesh; yzw: half extents; the radius; the radius
	// and half the height; for a hull its first plane and plane count, for a mesh its first tree node and first
	// triangle, in the geometry buffer, as int bits), its body's albedo, the light it emits, and where on it that light
	// is (a box in its local frame, min with w 1 when set, then max; unset: all of it).
	static constexpr int PRIMITIVE_FLOATS = 32;

	// A bounding volume tree over the primitives, two vec4 per node: min (w: the right child for an inner node, the
	// first primitive for a leaf), max (w: 0 for an inner node, the leaf's primitive count); ints stored as float bits.
	// An inner node's left child follows it.
	static constexpr int NODE_FLOATS = 8;

	struct Snapshot {
		ObjectID world; // the World3D the node is in: only that world's effect draws it
		Vector<float> primitives;
		int primitive_count = 0;
		uint64_t primitives_version = 0; // primitives and nodes: uploaded only when this changes
		Vector<float> nodes;
		int node_count = 0;
		// Hull planes and mesh trees and triangles (vec4s), shared by the primitives that point into it; uploaded when
		// the version changes.
		Vector<float> geometry;
		uint64_t geometry_version = 0;
		// The traced skinned meshes' trees and triangles, placed right after the geometry and rewritten every frame (only
		// this part is uploaded when only this version changes).
		Vector<float> dynamic_geometry;
		uint64_t dynamic_version = 0;
		Vector3 sun_direction; // toward the sun, world space
		Color sun_color; // linear, times energy; black for none
		// Omni lights: position and 1 / range; linear color times energy, and the attenuation exponent.
		static constexpr int MAX_OMNIS = 8;
		int omni_count = 0;
		Vector3 omni_position[MAX_OMNIS];
		float omni_inv_range[MAX_OMNIS] = {};
		Color omni_color[MAX_OMNIS];
		float omni_attenuation[MAX_OMNIS] = {};
		// Spot lights: as the omni lights, plus the direction they point, the cosine of their cone's half angle and the
		// cone's edge falloff (1 / spot attenuation, as Godot's shader takes it).
		static constexpr int MAX_SPOTS = 8;
		int spot_count = 0;
		Vector3 spot_position[MAX_SPOTS];
		float spot_inv_range[MAX_SPOTS] = {};
		Vector3 spot_direction[MAX_SPOTS];
		float spot_cos_angle[MAX_SPOTS] = {};
		Color spot_color[MAX_SPOTS];
		float spot_attenuation[MAX_SPOTS] = {};
		float spot_cone_attenuation[MAX_SPOTS] = {};
		float intensity = 1.0f;
		float max_distance = 8.0f;
		float world_distance = 30.0f; // how far a GI ray goes against the collision shapes
		int rays_per_texel = 4;
		float light_update_speed = 1.0f; // divides how many frames the bounce light history holds (PASS_TEMPORAL)
		int emissive_candidates = 6; // weighed by a texel for its one emissive shadow ray
		// Emissive shapes sampled directly by every texel (the nearest to the camera): an oriented box each (center and
		// three half axes, world space) and the light its surface gives off.
		static constexpr int MAX_EMISSIVES = 64;
		int emissive_count = 0;
		Vector3 emissive_center[MAX_EMISSIVES];
		Vector3 emissive_axis[MAX_EMISSIVES][3];
		Color emissive_color[MAX_EMISSIVES];
		float emissive_strength[MAX_EMISSIVES]; // how much of its box's surface glows
		Vector3 emissive_facing[MAX_EMISSIVES]; // the way a one-sided glow faces; zero: it glows all round
		float emissive_pick[MAX_EMISSIVES]; // how often each is picked (the shares add up to 1)
		int emissive_slot[MAX_EMISSIVES]; // its shape's slot in the tree's records (-1: none)
		bool multi_bounce = true; // off-screen hits light from the radiance cache
		bool light_changed = false; // the light sources just changed: the radiance cache follows quickly
		int reflection_mode = 2; // 0: Godot's own, 1: screen space, 2: screen space then the collision shapes, 3: and the probes
		float reflection_cutoff = 0.5f; // rougher surfaces keep Godot's reflection (probes, sky)
		float reflection_distance = 60.0f; // how far a reflection ray goes against the collision shapes
		// Reflection probes that override the GI buffers inside their box (Godot's scene shader replaces them there):
		// world-to-local, the inner half extents where the override is whole, what they override (1 ambient, 2
		// reflections).
		static constexpr int MAX_PROBES = 8;
		// Traced skinned meshes' world bounds (grown a little): reflections don't take the screen's view inside them.
		static constexpr int MAX_TRACED = 8;
		int traced_count = 0;
		Vector3 traced_lo[MAX_TRACED];
		Vector3 traced_hi[MAX_TRACED];
		// The world bounds of the see-through surfaces that glow, all together: reflections look for them apart.
		bool has_clear_glow = false;
		AABB clear_glow;
		int probe_count = 0;
		Transform3D probe_to_local[MAX_PROBES];
		Vector3 probe_core[MAX_PROBES];
		int probe_overrides[MAX_PROBES] = {};
		int debug = 0; // 0: GI, 1: last frame's image at the reprojected pixel, 2: reconstruct / project round trip error
		// The shapes include triangle meshes: the tree has leaves of one shape, and the tracing passes walk it and the
		// meshes' trees in one loop.
		bool mesh_walk = false;
		// The debug views drawn in the scene (PXTGI3D::debug_view): 0 off, 1 the rays of the texel at debug_point (a
		// fraction of the screen), 2 the radiance cache's cells around the camera.
		int debug_view = 0;
		Vector2 debug_point = Vector2(0.5f, 0.5f);
		// Bumped by PXTGI3D::reset_history (a camera cut): every view drops its history; cache_reset also empties the
		// radiance cache.
		uint32_t history_serial = 0;
		bool cache_reset = false;
	};

	// What the debug views draw. A ray of the texel at the debug point: where it started and ended (world space), how it
	// ended, and the light it brought back (as the GI buffer holds it, before the albedo).
	enum DebugRayKind {
		DEBUG_RAY_SCREEN, // hit a surface on screen
		DEBUG_RAY_WORLD, // hit a collision shape
		DEBUG_RAY_ESCAPED, // hit nothing and left the scene: Godot's ambient light takes its share
		DEBUG_RAY_LOST, // hit nothing within reach, still inside the scene: Godot's ambient light takes its share too
	};
	struct DebugRay {
		Vector3 from;
		Vector3 to;
		int kind = DEBUG_RAY_SCREEN;
		Color light;
	};
	// A radiance cache cell in use: where it is and faces, the light leaving it, and how many frames since a ray used it.
	struct DebugCell {
		Vector3 position;
		Vector3 normal;
		Color light;
		uint32_t idle = 0;
	};
	// The latest of each (serial: bumped each time they're read back).
	static uint64_t get_debug_rays(LocalVector<DebugRay> &r_rays);
	// The stats view (debug_view 3): the frame's counters, as PXTGI3D::get_debug_stats lists them.
	static constexpr int STAT_COUNT = 16;
	static uint64_t get_debug_stats(uint32_t r_stats[STAT_COUNT]);
	static uint64_t get_debug_cells(LocalVector<DebugCell> &r_cells);

private:
	static Mutex mutex;
	static std::atomic<int> settle; // frames still to draw before the GI has converged (the editor draws lazily)
	static HashMap<ObjectID, Snapshot> settings; // per node
	static HashMap<ObjectID, int> worlds; // nodes per world
	static LocalVector<DebugRay> debug_rays;
	static uint64_t debug_ray_serial;
	static LocalVector<DebugCell> debug_cells;
	static uint64_t debug_cell_serial;
	static uint32_t debug_stats[STAT_COUNT];
	static uint64_t debug_stat_serial;

	enum Pass {
		PASS_TRACE,
		PASS_TEMPORAL,
		PASS_ATROUS,
		PASS_REFLECT,
		PASS_REFLECT_TEMPORAL,
		PASS_CACHE,
		PASS_RESOLVE,
		PASS_REFLECT_FILTER,
		PASS_CLEAR,
		PASS_COUNT,
	};
	RID shaders[PASS_COUNT];
	RID pipelines[PASS_COUNT];
	// The tracing passes again, built to walk the shapes and the meshes in one loop (Snapshot::mesh_walk).
	RID mesh_walk_shaders[PASS_COUNT];
	RID mesh_walk_pipelines[PASS_COUNT];
	bool mesh_walk = false; // this frame's
	RID linear_sampler;
	RID mip_sampler;
	RID nearest_sampler;
	RID data_buffer; // the frame's matrices
	RID primitive_buffer;
	int primitive_capacity = 0;
	uint64_t primitives_uploaded = UINT64_MAX;
	RID node_buffer;
	int node_capacity = 0;
	RID geometry_buffer;
	uint64_t geometry_uploaded = UINT64_MAX;
	uint64_t dynamic_uploaded = UINT64_MAX;
	int geometry_static_floats = 0; // where the dynamic part starts in the buffer
	int geometry_dynamic_floats = 0;
	bool failed = false;
	ObjectID world; // the World3D this effect draws for (each has its own, with its own cache); under the mutex
	// Counts the takeovers by another world (under the mutex); the render thread starts the cache and uploads over when
	// it sees a new count, and only then marks it seen (a frame that returns early leaves it for the next).
	uint32_t reassigned = 0;
	uint32_t reassigned_seen = 0;
	bool warned_orthogonal = false;

	// The radiance cache: surface patches the off-screen rays hit, hashed by position (cells growing with distance from
	// the camera) and facing; each holds the light leaving it, bounce light included, refined a ray per frame.
	static constexpr int CACHE_SLOTS = 1 << 17;
	static constexpr int CACHE_ROW = 512; // the update pass walks the slots as a CACHE_ROW wide grid
	RID cache_keys;
	RID cache_cells;
	uint32_t frame = 0;
	RID debug_buffer; // the debug point's rays (always bound to the trace pass; read back only for the ray view)
	RID stats_buffer; // the stats view's counters (always bound; cleared, filled and read back only for that view)
	uint32_t debug_cells_read = 0; // the frame the cache view last read the cells back
	uint32_t history_serial = 0; // the last PXTGI3D::reset_history seen

	void _read_debug_rays(RenderingDevice *p_rd, const Transform3D &p_cam);
	void _read_debug_cells(RenderingDevice *p_rd, const Vector3 &p_camera);

	bool _ensure(RenderingDevice *p_rd);
	void _dispatch(RenderingDevice *p_rd, int p_pass, const Vector<RD::Uniform> &p_uniforms, const Size2i &p_size, const void *p_push, uint32_t p_push_size);
	void _render(int p_callback_type, const RenderData *p_render_data);

protected:
	static void _bind_methods() {}

public:
	static void set_settings(const ObjectID &p_node, const Snapshot &p_snapshot);

	// The editor only draws when something changes, but the GI converges over frames: after the camera moves or the
	// scene changes it asks for this many more frames (unsettle), which the node draws while settling() is true.
	static void unsettle(int p_frames = 90) { settle.store(p_frames); }
	static bool settling() { return settle.fetch_sub(1) > 0; }
	static void remove_settings(const ObjectID &p_node);

	static void attach_world(World3D *p_world);
	// Whether a PXTGI3D delivers GI in this world (a scene capture of it can be lit by PXTGI too).
	static bool has_world(const ObjectID &p_world) { return worlds.has(p_world); }
	static void detach_world(const ObjectID &p_world);
	static void install(World3D *p_world, Camera3D *p_camera);

	static Ref<PhysXGIEffect> get_shared(const ObjectID &p_world);
	// Installed with the shared effect, wherever it goes.
	static Ref<CompositorEffect> get_shared_capture();
	static void free_shared();

	PhysXGIEffect();
	~PhysXGIEffect();
};

// Copies a PXTGI viewport's image before its transparent pass (PhysXGIView::opaque_image), after every effect that draws
// over opaque geometry (the sky's, the fluid, hair, Flow's gas in the scene).
class PhysXGICaptureEffect : public CompositorEffect {
	GDCLASS(PhysXGICaptureEffect, CompositorEffect);

	void _render(int p_callback_type, const RenderData *p_render_data);

protected:
	static void _bind_methods() {}

public:
	PhysXGICaptureEffect();
};
