/**************************************************************************/
/*  physx_cloud_scene_effect.cpp                                          */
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

#include "physx_cloud_scene_effect.h"

#include "../godot_physx_render_thread.h"
#include "../godot_physx_shader_parse.h"
#include "physx_sky_clouds_glsl.h"

#include "core/object/callable_mp.h"
#include "servers/rendering/renderer_rd/framebuffer_cache_rd.h"
#include "servers/rendering/renderer_rd/renderer_scene_render_rd.h"
#include "servers/rendering/renderer_rd/storage_rd/render_scene_buffers_rd.h"
#include "servers/rendering/renderer_rd/storage_rd/render_scene_data_rd.h"
#include "servers/rendering/rendering_device_binds.h"
#include "servers/rendering/rendering_server.h"
#include "servers/rendering/rendering_server_globals.h"
#include "servers/rendering/storage/camera_attributes_storage.h"
#include "servers/rendering/storage/render_data.h"

namespace {

// This frame's march blended with the last frame's result where the same surface was (reprojected by world position):
// the history is dropped where it ended elsewhere (disocclusion) and clamped to this frame's neighborhood.
const char *TEMPORAL_SHADER = R"(
#[compute]
#version 450
layout(local_size_x = 8, local_size_y = 8) in;
layout(set = 0, binding = 0) uniform sampler2D current;
layout(set = 0, binding = 1) uniform sampler2D position;
layout(set = 0, binding = 2) uniform sampler2D history;
layout(set = 0, binding = 3) uniform sampler2D history_position;
layout(set = 0, binding = 4, rgba16f) uniform restrict writeonly image2D out_result;
layout(push_constant, std430) uniform Push {
	mat4 prev_view_proj; // world -> last frame's clip space
	vec4 prev_camera; // w: 1 when there is a history
} P;

// Rays that stop counting cloud at about the same distance (km): loose, as neighboring rays to the horizon or through a
// cloud end far apart (a tight test left the march's raw noise unfiltered there: flickering bands); it only has to
// tell a near object from what's behind it.
bool same_surface(float a, float b) {
	return b >= 0.0 && abs(a - b) < 0.25 * max(a, b) + 0.01;
}

void main() {
	ivec2 px = ivec2(gl_GlobalInvocationID.xy);
	ivec2 size = imageSize(out_result);
	if (any(greaterThanEqual(px, size))) {
		return;
	}
	vec4 pos = texelFetch(position, px, 0);
	if (pos.w < 0.0) {
		imageStore(out_result, px, vec4(0.0, 0.0, 0.0, 1.0));
		return;
	}
	// The march's jitter averages out over a small neighborhood (interleaved gradient noise): a 3x3 weighted average
	// (1 2 1) over the texels that saw the same surface, and the box the history is clamped to.
	vec4 cur = vec4(0.0);
	float weight = 0.0;
	vec4 lo = vec4(1e9);
	vec4 hi = vec4(-1e9);
	for (int y = -1; y <= 1; y++) {
		for (int x = -1; x <= 1; x++) {
			ivec2 c = clamp(px + ivec2(x, y), ivec2(0), size - 1);
			if (!same_surface(pos.w, texelFetch(position, c, 0).w)) {
				continue;
			}
			vec4 n = texelFetch(current, c, 0);
			float w = (x == 0 ? 2.0 : 1.0) * (y == 0 ? 2.0 : 1.0);
			cur += n * w;
			weight += w;
			lo = min(lo, n);
			hi = max(hi, n);
		}
	}
	cur /= max(weight, 1e-6);
	vec4 result = cur;
	if (P.prev_camera.w > 0.0) {
		vec4 clip = P.prev_view_proj * vec4(pos.xyz, 1.0);
		if (clip.w > 0.0) {
			vec2 uv = clip.xy / clip.w * 0.5 + 0.5;
			if (all(greaterThan(uv, vec2(0.0))) && all(lessThan(uv, vec2(1.0)))) {
				// Bilinear over the history texels that saw the same surface only: a plain filtered fetch mixed the
				// sky's empty texels (no cloud) into an object's edge, a dark line along its silhouette in a cloud.
				vec2 f = uv * vec2(size) - 0.5;
				ivec2 base = ivec2(floor(f));
				vec2 fr = f - floor(f);
				vec4 prev = vec4(0.0);
				float pw = 0.0;
				for (int y = 0; y <= 1; y++) {
					for (int x = 0; x <= 1; x++) {
						ivec2 c = clamp(base + ivec2(x, y), ivec2(0), size - 1);
						if (!same_surface(pos.w, texelFetch(history_position, c, 0).w)) {
							continue;
						}
						float w = (x == 1 ? fr.x : 1.0 - fr.x) * (y == 1 ? fr.y : 1.0 - fr.y);
						prev += texelFetch(history, c, 0) * w;
						pw += w;
					}
				}
				if (pw > 1e-3) {
					result = mix(cur, clamp(prev / pw, lo, hi), 0.9);
				}
			}
		}
	}
	imageStore(out_result, px, result);
}
)";

// Lays the clouds over the frame's geometry: frame * transmittance + light. A surface beyond the cloud layer's far side
// takes the sky's clouds for its direction (the sky's own trace: the same on both sides of the horizon); one inside the
// layer's reach takes the nearby texels that marched to about its own distance (a nearby object's texels don't bleed
// onto what's behind it). The sky's pixels are the sky's.
const char *COMPOSITE_SHADER = R"(
#[vertex]
#version 450
void main() {
	vec2 p = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2);
	gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
#[fragment]
#version 450
layout(set = 0, binding = 0) uniform sampler2D depth_tex;
layout(set = 0, binding = 1) uniform sampler2D clouds;
layout(set = 0, binding = 2) uniform sampler2D position;
layout(set = 0, binding = 3) uniform sampler2D sky_clouds;
layout(set = 0, binding = 4, std140) uniform Params {
	mat4 inv_view_proj; // clip -> world (meters)
	mat4 sky_clouds_vp; // a world direction -> the sky's cloud texture's clip space
	vec4 camera; // xyz: the camera (world meters), w: the scale on the clouds' light (the sky's)
	vec4 origin; // xyz: the sky node (sea level, world meters), w: the ground's radius (km)
	vec4 layer; // x: the cloud layer's bottom radius, y: its top radius, z: the farthest march (km), w: 1 if sky_clouds
} P;
layout(location = 0) out vec4 frag;

vec2 ray_sphere(vec3 o, vec3 d, float r) {
	float b = dot(o, d);
	float c = dot(o, o) - r * r;
	float disc = b * b - c;
	if (disc < 0.0) {
		return vec2(-1.0);
	}
	float s = sqrt(disc);
	return vec2(-b - s, -b + s);
}

// The stretch of the ray inside the cloud layer (as the march's layer_span, p_ground false: a ray through the bottom
// that misses the ground comes back up into the layer; a camera on a boundary as there).
vec2 layer_span(vec3 o, vec3 d) {
	vec2 t_top = ray_sphere(o, d, P.layer.y);
	vec2 t_bottom = ray_sphere(o, d, P.layer.x);
	float r = length(o);
	float t0;
	float t1;
	bool into_ground = t_bottom.y > 0.0 && ray_sphere(o, d, P.origin.w).x > 0.0;
	if (r < P.layer.x) {
		t0 = max(t_bottom.y, 0.0);
		t1 = t_top.y;
	} else if (r < P.layer.y) {
		t0 = 0.0;
		t1 = into_ground ? max(t_bottom.x, 0.0) : t_top.y;
	} else {
		t0 = max(t_top.x, 0.0);
		if (t_top.y < t0 + 1e-3) {
			return vec2(0.0);
		}
		t1 = into_ground ? t_bottom.x : t_top.y;
	}
	return vec2(t0, min(t1, t0 + P.layer.z));
}

void main() {
	ivec2 q = ivec2(gl_FragCoord.xy);
	ivec2 full = textureSize(depth_tex, 0);
	float z = texelFetch(depth_tex, q, 0).r;
	// Reverse Z: 0 is the far plane (the sky, which the sky shader drew with its clouds).
	if (z <= 0.0) {
		frag = vec4(0.0, 0.0, 0.0, 1.0);
		return;
	}
	vec2 ndc = (vec2(q) + 0.5) / vec2(full) * 2.0 - 1.0;
	vec4 w = P.inv_view_proj * vec4(ndc, z, 1.0);
	vec3 rel = (w.xyz / w.w - P.camera.xyz) * 0.001;
	float dist = length(rel);
	vec3 d = rel / max(dist, 1e-9);
	vec3 o = (P.camera.xyz - P.origin.xyz) * 0.001 + vec3(0.0, P.origin.w, 0.0);
	vec2 t = layer_span(o, d);
	if (t.y <= t.x || dist <= t.x) {
		frag = vec4(0.0, 0.0, 0.0, 1.0); // no cloud before the surface
		return;
	}
	// The sky's clouds in this direction (as the sky shader looks them up).
	vec4 sky = vec4(0.0, 0.0, 0.0, 1.0);
	if (P.layer.w > 0.0) {
		vec4 clip = P.sky_clouds_vp * vec4(d, 1.0);
		if (clip.w > 0.0) {
			vec2 n = clip.xy / clip.w;
			if (all(lessThan(abs(n), vec2(1.0)))) {
				sky = textureLod(sky_clouds, n * 0.5 + 0.5, 0.0);
			}
		}
	}
	vec4 c = sky;
	if (dist < t.y) {
		// Inside the layer's reach: the texels that marched to about this distance (km).
		ivec2 low = textureSize(clouds, 0);
		vec2 f = (vec2(q) + 0.5) / vec2(full) * vec2(low) - 0.5;
		ivec2 base = ivec2(floor(f));
		vec2 fr = f - floor(f);
		vec4 sum = vec4(0.0);
		float weight = 0.0;
		vec4 nearest = sky;
		float nearest_diff = 1e9;
		for (int y = 0; y <= 1; y++) {
			for (int x = 0; x <= 1; x++) {
				ivec2 cc = clamp(base + ivec2(x, y), ivec2(0), low - 1);
				float e = texelFetch(position, cc, 0).w;
				if (e <= 0.0) {
					continue;
				}
				vec4 v = texelFetch(clouds, cc, 0);
				float diff = abs(e - dist);
				if (diff < nearest_diff) {
					nearest_diff = diff;
					nearest = v;
				}
				float bw = (x == 1 ? fr.x : 1.0 - fr.x) * (y == 1 ? fr.y : 1.0 - fr.y);
				float dw = exp(-diff / (0.1 * dist + 0.005));
				sum += v * bw * dw;
				weight += bw * dw;
			}
		}
		c = weight > 1e-4 ? sum / weight : nearest;
		// Toward the layer's far side the march's cloud and the sky's become the same stretch: crossfade, so no line
		// shows where a surface passes from one to the other.
		c = mix(c, sky, smoothstep(0.8, 1.0, (dist - t.x) / max(t.y - t.x, 1e-6)));
	}
	frag = vec4(c.rgb * P.camera.w, c.a);
}
)";

void put_matrix(float *r_dst, const Projection &p_m) {
	for (int c = 0; c < 4; c++) {
		for (int r = 0; r < 4; r++) {
			r_dst[c * 4 + r] = (float)p_m.columns[c][r];
		}
	}
}

RID compile_compute(RenderingDevice *p_rd, const String &p_source, const char *p_name) {
	Ref<RDShaderFile> file;
	file.instantiate();
	ERR_FAIL_COND_V_MSG(physx_parse_shader(file, p_source) != OK, RID(), vformat("PhysXSkyAtmosphere3D: the %s shader failed to parse.", p_name));
	Ref<RDShaderSPIRV> spirv = file->get_spirv();
	ERR_FAIL_COND_V(spirv.is_null(), RID());
	const String err = spirv->get_stage_compile_error(RD::SHADER_STAGE_COMPUTE);
	ERR_FAIL_COND_V_MSG(!err.is_empty(), RID(), vformat("PhysXSkyAtmosphere3D: the %s shader: %s", p_name, err));
	return p_rd->shader_create_from_spirv(file->get_spirv_stages());
}

} // namespace

void PhysXCloudSceneEffect::set_params(const Params &p_params) {
	MutexLock lock(mutex);
	params = p_params;
}

PhysXCloudSceneEffect::PhysXCloudSceneEffect() {
	// Before the transparent pass, as the aerial perspective: only opaque geometry has its distance in the depth
	// buffer (after it, a window was clouded as whatever was behind it).
	set_effect_callback_type(EFFECT_CALLBACK_TYPE_PRE_TRANSPARENT);
	set_access_resolved_depth(true);
	RenderingServer::get_singleton()->compositor_effect_set_callback(get_rid(), RSE::COMPOSITOR_EFFECT_CALLBACK_TYPE_PRE_TRANSPARENT, callable_mp(this, &PhysXCloudSceneEffect::_render));
}

PhysXCloudSceneEffect::~PhysXCloudSceneEffect() {
	LocalVector<RID> rids;
	for (const KeyValue<int64_t, RID> &kv : composite_pipelines) {
		rids.push_back(kv.value);
	}
	for (View &v : views) {
		for (RID r : { v.current, v.position, v.history, v.history_position, v.result, v.composite_params }) {
			if (r.is_valid()) {
				rids.push_back(r);
			}
		}
	}
	// Pipelines before their shaders.
	for (RID r : { march_pipeline, march_shader, temporal_pipeline, temporal_shader, composite_shader, linear_sampler, repeat_sampler, nearest_sampler }) {
		if (r.is_valid()) {
			rids.push_back(r);
		}
	}
	godot_physx_run_on_render_thread([rids]() {
		RenderingDevice *rd = RenderingServer::get_singleton() ? RenderingServer::get_singleton()->get_rendering_device() : nullptr;
		if (rd == nullptr) {
			return;
		}
		for (const RID &r : rids) {
			rd->free_rid(r);
		}
	});
}

bool PhysXCloudSceneEffect::_ensure(RenderingDevice *p_rd) {
	if (composite_shader.is_valid()) {
		return true;
	}
	if (failed) {
		return false;
	}
	failed = true;
	march_shader = compile_compute(p_rd, String("#[compute]\n") + physx_sky_clouds::CLOUD_COMMON + physx_sky_clouds::CLOUD_SHAPE + String(physx_sky_clouds::CLOUD_MARCH).replace("@AERIAL_LOOKUP@", physx_sky_clouds::AERIAL_LOOKUP) + physx_sky_clouds::CLOUD_SCENE, "cloud scene");
	ERR_FAIL_COND_V(!march_shader.is_valid(), false);
	march_pipeline = p_rd->compute_pipeline_create(march_shader);
	temporal_shader = compile_compute(p_rd, TEMPORAL_SHADER, "cloud scene temporal");
	ERR_FAIL_COND_V(!temporal_shader.is_valid(), false);
	temporal_pipeline = p_rd->compute_pipeline_create(temporal_shader);

	Ref<RDShaderFile> file;
	file.instantiate();
	ERR_FAIL_COND_V_MSG(physx_parse_shader(file, COMPOSITE_SHADER) != OK, false, "PhysXSkyAtmosphere3D: the cloud composite shader failed to parse.");
	Ref<RDShaderSPIRV> spirv = file->get_spirv();
	ERR_FAIL_COND_V(spirv.is_null(), false);
	for (RD::ShaderStage stage : { RD::SHADER_STAGE_VERTEX, RD::SHADER_STAGE_FRAGMENT }) {
		const String err = spirv->get_stage_compile_error(stage);
		ERR_FAIL_COND_V_MSG(!err.is_empty(), false, vformat("PhysXSkyAtmosphere3D: the cloud composite shader: %s", err));
	}
	RD::SamplerState ss;
	ss.mag_filter = RD::SAMPLER_FILTER_LINEAR;
	ss.min_filter = RD::SAMPLER_FILTER_LINEAR;
	ss.repeat_u = RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE;
	ss.repeat_v = RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE;
	linear_sampler = p_rd->sampler_create(ss);
	ss.repeat_u = RD::SAMPLER_REPEAT_MODE_REPEAT;
	ss.repeat_v = RD::SAMPLER_REPEAT_MODE_REPEAT;
	ss.repeat_w = RD::SAMPLER_REPEAT_MODE_REPEAT;
	repeat_sampler = p_rd->sampler_create(ss);
	nearest_sampler = p_rd->sampler_create(RD::SamplerState());
	composite_shader = p_rd->shader_create_from_spirv(file->get_spirv_stages());
	ERR_FAIL_COND_V(!composite_shader.is_valid(), false);
	failed = false;
	return true;
}

void PhysXCloudSceneEffect::_free_view(RenderingDevice *p_rd, View &r_view) {
	for (RID *r : { &r_view.current, &r_view.position, &r_view.history, &r_view.history_position, &r_view.result }) {
		if (r->is_valid()) {
			p_rd->free_rid(*r);
			*r = RID();
		}
	}
	r_view.valid = false;
}

void PhysXCloudSceneEffect::_ensure_view(RenderingDevice *p_rd, View &r_view, const Size2i &p_size) {
	if (r_view.current.is_valid() && r_view.size == p_size) {
		return;
	}
	_free_view(p_rd, r_view);
	r_view.size = p_size;
	RD::TextureFormat tf;
	tf.width = p_size.x;
	tf.height = p_size.y;
	tf.usage_bits = RD::TEXTURE_USAGE_STORAGE_BIT | RD::TEXTURE_USAGE_SAMPLING_BIT | RD::TEXTURE_USAGE_CAN_COPY_TO_BIT | RD::TEXTURE_USAGE_CAN_COPY_FROM_BIT;
	tf.format = RD::DATA_FORMAT_R16G16B16A16_SFLOAT;
	r_view.current = p_rd->texture_create(tf, RD::TextureView());
	r_view.history = p_rd->texture_create(tf, RD::TextureView());
	r_view.result = p_rd->texture_create(tf, RD::TextureView());
	tf.format = RD::DATA_FORMAT_R32G32B32A32_SFLOAT;
	r_view.position = p_rd->texture_create(tf, RD::TextureView());
	r_view.history_position = p_rd->texture_create(tf, RD::TextureView());
}

void PhysXCloudSceneEffect::_render(int p_callback_type, const RenderData *p_render_data) {
	Params pm;
	{
		MutexLock lock(mutex);
		pm = params;
	}
	if (!pm.enabled || p_render_data == nullptr) {
		return;
	}
	RenderSceneBuffersRD *buffers = Object::cast_to<RenderSceneBuffersRD>(p_render_data->get_render_scene_buffers().ptr());
	RenderSceneDataRD *scene = Object::cast_to<RenderSceneDataRD>(p_render_data->get_render_scene_data());
	RenderingDevice *rd = RenderingServer::get_singleton()->get_rendering_device();
	if (buffers == nullptr || scene == nullptr || rd == nullptr || !_ensure(rd)) {
		return;
	}
	for (RID r : { pm.base_noise, pm.detail_noise, pm.weather, pm.transmittance, pm.sky_view, pm.aerial }) {
		if (!rd->texture_is_valid(r)) {
			return;
		}
	}
	if (!pm.cloud_params.is_valid() || scene->get_cam_projection().is_orthogonal()) {
		return;
	}
	// What the sky's pixels get: the sky shader's scale, the environment's background energy, the camera's exposure and
	// the color buffer's own (the Mobile renderer's is halved).
	float scale = pm.sky_intensity / MAX(buffers->get_luminance_multiplier(), 1e-6f);
	const RID env = p_render_data->get_environment();
	RendererSceneRenderRD *scene_render = RendererSceneRenderRD::get_singleton();
	if (scene_render != nullptr && scene_render->is_environment(env)) {
		scale *= scene_render->environment_get_bg_energy_multiplier(env) * scene_render->environment_get_bg_intensity(env);
	}
	const RID attributes = p_render_data->get_camera_attributes();
	if (attributes.is_valid()) {
		scale *= RSG::camera_attributes->camera_attributes_get_exposure_normalization_factor(attributes);
	}

	if (pm.epoch != epoch) {
		epoch = pm.epoch;
		for (View &v : views) {
			v.valid = false;
		}
	}

	const Transform3D cam = scene->get_cam_transform();
	const uint32_t view_count = MAX(buffers->get_view_count(), 1u);
	const bool stereo = view_count > 1;
	const bool msaa = buffers->get_msaa_3d() != RSE::VIEWPORT_MSAA_DISABLED && buffers->has_texture(RB_SCOPE_BUFFERS, RB_TEX_COLOR_MSAA);
	for (uint32_t v = 0; v < MIN(view_count, 2u); v++) {
		RID color = stereo ? buffers->get_internal_texture(v) : buffers->get_internal_texture();
		if (msaa) {
			// The transparent pass draws into the multisampled buffer and its resolve replaces the internal one.
			color = stereo ? buffers->get_color_msaa(v) : buffers->get_color_msaa();
		}
		const RID depth = stereo ? buffers->get_depth_texture(v) : buffers->get_depth_texture();
		if (!color.is_valid() || !depth.is_valid()) {
			continue;
		}
		View &view = views[v];
		const RD::TextureFormat depth_format = rd->texture_get_format(depth);
		const Size2i full(depth_format.width, depth_format.height);
		const Size2i low(MAX(1, (int)Math::ceil(full.x * pm.resolution)), MAX(1, (int)Math::ceil(full.y * pm.resolution)));
		_ensure_view(rd, view, low);

		// Each eye's projection carries its offset from the shared camera transform.
		const Projection proj = stereo ? scene->get_view_projection(v) : scene->get_cam_projection();
		const Projection inv_view_proj = Projection(cam) * proj.inverse();
		const Projection view_proj = proj * Projection(cam.affine_inverse());

		// The march, at the low size.
		float march_push[24] = {};
		put_matrix(march_push, inv_view_proj);
		march_push[16] = cam.origin.x;
		march_push[17] = cam.origin.y;
		march_push[18] = cam.origin.z;
		march_push[20] = pm.origin.x;
		march_push[21] = pm.origin.y;
		march_push[22] = pm.origin.z;
		{
			Vector<RD::Uniform> u;
			u.push_back(RD::Uniform(RD::UNIFORM_TYPE_UNIFORM_BUFFER, 0, pm.cloud_params));
			u.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 1, Vector<RID>({ repeat_sampler, pm.base_noise })));
			u.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 2, Vector<RID>({ repeat_sampler, pm.detail_noise })));
			u.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 3, Vector<RID>({ repeat_sampler, pm.weather })));
			u.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 4, Vector<RID>({ linear_sampler, pm.transmittance })));
			u.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 5, Vector<RID>({ linear_sampler, pm.sky_view })));
			u.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 8, Vector<RID>({ nearest_sampler, depth })));
			u.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 11, Vector<RID>({ linear_sampler, pm.aerial })));
			u.push_back(RD::Uniform(RD::UNIFORM_TYPE_IMAGE, 9, view.current));
			u.push_back(RD::Uniform(RD::UNIFORM_TYPE_IMAGE, 10, view.position));
			const RID set = rd->uniform_set_create(u, march_shader, 0);
			ERR_FAIL_COND(!set.is_valid());
			const RD::ComputeListID list = rd->compute_list_begin();
			rd->compute_list_bind_compute_pipeline(list, march_pipeline);
			rd->compute_list_bind_uniform_set(list, set, 0);
			rd->compute_list_set_push_constant(list, march_push, sizeof(march_push));
			rd->compute_list_dispatch(list, (low.x + 7) / 8, (low.y + 7) / 8, 1);
			rd->compute_list_end();
			rd->free_rid(set);
		}

		// The temporal blend.
		float temporal_push[20] = {};
		put_matrix(temporal_push, view.prev_view_proj);
		temporal_push[16] = view.prev_camera.x;
		temporal_push[17] = view.prev_camera.y;
		temporal_push[18] = view.prev_camera.z;
		temporal_push[19] = view.valid ? 1.0f : 0.0f;
		{
			Vector<RD::Uniform> u;
			u.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 0, Vector<RID>({ nearest_sampler, view.current })));
			u.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 1, Vector<RID>({ nearest_sampler, view.position })));
			u.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 2, Vector<RID>({ linear_sampler, view.history })));
			u.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 3, Vector<RID>({ nearest_sampler, view.history_position })));
			u.push_back(RD::Uniform(RD::UNIFORM_TYPE_IMAGE, 4, view.result));
			const RID set = rd->uniform_set_create(u, temporal_shader, 0);
			ERR_FAIL_COND(!set.is_valid());
			const RD::ComputeListID list = rd->compute_list_begin();
			rd->compute_list_bind_compute_pipeline(list, temporal_pipeline);
			rd->compute_list_bind_uniform_set(list, set, 0);
			rd->compute_list_set_push_constant(list, temporal_push, sizeof(temporal_push));
			rd->compute_list_dispatch(list, (low.x + 7) / 8, (low.y + 7) / 8, 1);
			rd->compute_list_end();
			rd->free_rid(set);
		}
		rd->texture_copy(view.result, view.history, Vector3(), Vector3(), Vector3(low.x, low.y, 1), 0, 0, 0, 0);
		rd->texture_copy(view.position, view.history_position, Vector3(), Vector3(), Vector3(low.x, low.y, 1), 0, 0, 0, 0);
		view.prev_view_proj = view_proj;
		view.prev_camera = cam.origin;
		view.valid = true;

		// Over the frame.
		const RID framebuffer = FramebufferCacheRD::get_singleton()->get_cache(color);
		ERR_FAIL_COND(!framebuffer.is_valid());
		const RD::FramebufferFormatID format = rd->framebuffer_get_format(framebuffer);
		RID *pipeline = composite_pipelines.getptr(format);
		if (pipeline == nullptr) {
			// frame * transmittance + light.
			RD::PipelineColorBlendState blend;
			RD::PipelineColorBlendState::Attachment attachment;
			attachment.enable_blend = true;
			attachment.src_color_blend_factor = RD::BLEND_FACTOR_ONE;
			attachment.dst_color_blend_factor = RD::BLEND_FACTOR_SRC_ALPHA;
			attachment.color_blend_op = RD::BLEND_OP_ADD;
			attachment.src_alpha_blend_factor = RD::BLEND_FACTOR_ZERO;
			attachment.dst_alpha_blend_factor = RD::BLEND_FACTOR_ONE;
			attachment.alpha_blend_op = RD::BLEND_OP_ADD;
			blend.attachments.push_back(attachment);
			RD::PipelineMultisampleState multisample;
			multisample.sample_count = rd->framebuffer_format_get_texture_samples(format);
			const RID created = rd->render_pipeline_create(composite_shader, format, RD::INVALID_ID, RD::RENDER_PRIMITIVE_TRIANGLES, RD::PipelineRasterizationState(), multisample, RD::PipelineDepthStencilState(), blend);
			ERR_FAIL_COND(!created.is_valid());
			pipeline = &composite_pipelines.insert(format, created)->value;
		}
		const bool sky_clouds = pm.sky_clouds.is_valid() && rd->texture_is_valid(pm.sky_clouds);
		float cp[44] = {};
		put_matrix(cp, inv_view_proj);
		put_matrix(cp + 16, pm.sky_clouds_vp);
		cp[32] = cam.origin.x;
		cp[33] = cam.origin.y;
		cp[34] = cam.origin.z;
		cp[35] = scale;
		cp[36] = pm.origin.x;
		cp[37] = pm.origin.y;
		cp[38] = pm.origin.z;
		cp[39] = pm.ground_radius;
		cp[40] = pm.layer_bottom;
		cp[41] = pm.layer_top;
		cp[42] = pm.max_march;
		cp[43] = sky_clouds ? 1.0f : 0.0f;
		if (!view.composite_params.is_valid()) {
			view.composite_params = rd->uniform_buffer_create(sizeof(cp));
		}
		rd->buffer_update(view.composite_params, 0, sizeof(cp), cp);
		Vector<RD::Uniform> u;
		u.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 0, Vector<RID>({ nearest_sampler, depth })));
		u.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 1, Vector<RID>({ nearest_sampler, view.result })));
		u.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 2, Vector<RID>({ nearest_sampler, view.position })));
		u.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 3, Vector<RID>({ linear_sampler, sky_clouds ? pm.sky_clouds : view.result })));
		u.push_back(RD::Uniform(RD::UNIFORM_TYPE_UNIFORM_BUFFER, 4, view.composite_params));
		const RID set = rd->uniform_set_create(u, composite_shader, 0);
		ERR_FAIL_COND(!set.is_valid());
		const RD::DrawListID list = rd->draw_list_begin(framebuffer, RD::DRAW_DEFAULT_ALL);
		rd->draw_list_bind_render_pipeline(list, *pipeline);
		rd->draw_list_bind_uniform_set(list, set, 0);
		rd->draw_list_draw(list, false, 1, 3);
		rd->draw_list_end();
		rd->free_rid(set);
	}
}
