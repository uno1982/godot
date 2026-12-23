/**************************************************************************/
/*  physx_groom_render_effect.h                                           */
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
#include "core/os/mutex.h"
#include "core/templates/hash_map.h"
#include "core/templates/local_vector.h"
#include "scene/resources/compositor.h"
#include "servers/rendering/rendering_device.h"

class Camera3D;
class QuadMesh;
class RenderData;
class Shader;
class ShaderMaterial;
class Texture2DArrayRD;
class Texture2DRD;
class World3D;

// PhysXGroom3D's screen-space render mode. Compute passes before the transparent pass draw every groom's strands, each
// segment a band of its own width with its exact share of each pixel, and add up how much of each pixel the hair covers
// (Indiana Jones and the Great Circle's coverage, SIGGRAPH 2025); the two nearest strands at each pixel leave their
// direction, place along the strand and self-shadowing. Two quads over the screen in Godot's transparent pass (the
// screen-space fluid's proxy, PhysXFluidRenderEffect) shade those with the hair lighting (groom_shading.h), lit by the
// scene's lights and shadows: the second strand over what the hair covers beyond the first, then the first over its own
// share of the pixel, so a strand's highlight covers what the strand does. Smooth, thin hair with or without MSAA, not
// dithered.
// Under an XR camera each eye gets its own hair: each pass is one dispatch over both eyes (gl_GlobalInvocationID.z),
// into 2D arrays with a layer per eye, read by a LAYERED build of the proxies' shader
// (VIEW_INDEX); the hair's depth goes into each eye's depth. A mono camera keeps plain 2D textures.
class PhysXGroomRenderEffect : public CompositorEffect {
	GDCLASS(PhysXGroomRenderEffect, CompositorEffect);

public:
	struct Look {
		Color root_color;
		Color tip_color;
		float self_shadow = 0.6f;
		float roughness = 0.35f;
		int shading_model = 0;
	};

	// The strands, in the groom's space, 12 floats a point: position and radius; place along the strand (0 root, 1 tip),
	// place in the groom's random strand order (0-1), 1 on a strand's last point; the baked self-shadowing (zeros
	// without). Sent when they change (p_version), not every frame.
	static void set_points(const ObjectID &p_groom, uint64_t p_version, const PackedFloat32Array &p_points);
	// Every frame: where the groom is, its LOD and its look, and its simulated points (GroomSim's texture, world space,
	// p_sim_width texels a row; an invalid RID when it isn't simulated).
	// p_world: the World3D it's in (drawn only there).
	static void set_state(const ObjectID &p_groom, const ObjectID &p_world, const Transform3D &p_transform, float p_strand_fraction, float p_width_scale, const Look &p_look, const RID &p_sim_points = RID(), int p_sim_width = 0);
	static void remove_groom(const ObjectID &p_groom);

	static void attach_world(World3D *p_world);
	static void detach_world(const ObjectID &p_world);
	static void install(World3D *p_world, Camera3D *p_camera);
	// The effect of world p_world (one per world with screen-space grooms; made by attach_world).
	static Ref<PhysXGroomRenderEffect> get_shared(const ObjectID &p_world);
	static void free_shared();

	PhysXGroomRenderEffect();
	~PhysXGroomRenderEffect();

private:
	struct Groom {
		uint64_t version = 0;
		PackedFloat32Array points;
		Transform3D transform;
		float strand_fraction = 1.0f;
		float width_scale = 1.0f;
		Look look;
		RID sim_points;
		int sim_width = 0;
		ObjectID world;
	};
	static Mutex mutex;
	static HashMap<ObjectID, Groom> grooms;

	static HashMap<ObjectID, int> worlds; // screen-space grooms, per world
	static constexpr int LAYERS = 2;
	static constexpr int TEXTURES = 7;
	static Ref<Shader> proxy_shader, proxy_shader_layered;
	// Each world with screen-space grooms: its effect (which draws that world's grooms only) and the two proxy quads
	// that shade what it drew, the strand behind, then the strand in front (main thread).
	struct WorldHair {
		Ref<PhysXGroomRenderEffect> effect;
		RID proxies[LAYERS];
		Ref<QuadMesh> proxy_meshes[LAYERS];
		Ref<ShaderMaterial> proxy_materials[LAYERS];
		Ref<Texture2DRD> hair_textures[TEXTURES];
		Ref<Texture2DArrayRD> hair_layers[TEXTURES];
		bool proxy_layered = false;
		bool textures_hooked = false;
		bool proxies_shown = false;
		uint64_t ready_since = UINT64_MAX;
	};
	static HashMap<ObjectID, WorldHair> world_hair;
	static void _update_proxy(const ObjectID &p_world);

	ObjectID world; // the World3D this one draws
	// This effect's targets, for its world's proxies (under the mutex).
	RID published[TEXTURES];
	uint32_t published_views = 1;

	// GPU state (render thread only).
	enum Pass {
		PASS_CLEAR,
		PASS_RASTER,
		PASS_COMPOSITE,
		PASS_COUNT,
	};
	struct GpuGroom {
		uint64_t version = 0;
		RID buffer;
		uint32_t point_count = 0;
	};
	static constexpr uint32_t MAX_VIEWS = 2;
	bool failed[2] = {};
	// [0] mono (2D images), [1] stereo (2D arrays, a layer per eye: gl_GlobalInvocationID.z).
	RID shaders[2][PASS_COUNT];
	RID pipelines[2][PASS_COUNT];
	RID point_sampler;
	RID params_buffer;
	// Bound for the simulated points when a groom isn't simulated.
	RID no_sim_points;
	HashMap<ObjectID, GpuGroom> gpu_grooms;
	Size2i frame_size;
	uint32_t frame_views = 0;
	RID coverage_u, depth_u, depth2_u, front_cover;
	// a: view-space strand direction, place along it; b: eye depth, coverage, the front strand's share, the second
	// strand's eye depth; c: self-shadowing, view space, times the groom's strength; d: the groom's color at that place
	// along the strand, roughness + 2 * shading model; a2, c2, d2: a, c and d of the second strand.
	RID hair[TEXTURES];
	RID hair_b_layer[MAX_VIEWS]; // hair[1] per eye, for the depth write (hair[1] itself when mono)
	struct Retired {
		RID rid;
		uint64_t frame = 0;
	};
	LocalVector<Retired> retired;
	// The hair's depth into the scene's (see _write_depth), one pipeline per depth format.
	RID depth_shader;
	HashMap<int64_t, RID> depth_pipelines;

	bool _ensure(RenderingDevice *p_rd, bool p_layered);
	void _ensure_targets(RenderingDevice *p_rd, const Size2i &p_frame, uint32_t p_views);
	void _free_targets(RenderingDevice *p_rd, bool p_now);
	void _dispatch(RenderingDevice *p_rd, bool p_layered, int p_pass, const Vector<RD::Uniform> &p_uniforms, uint32_t p_x, uint32_t p_y, uint32_t p_z, const void *p_push, uint32_t p_push_size);
	void _render(int p_callback_type, const RenderData *p_render_data);
	void _write_depth(RenderingDevice *p_rd, const RID &p_depth, uint32_t p_view, const RD::Uniform &p_params);

protected:
	static void _bind_methods() {}
};
