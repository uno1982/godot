/**************************************************************************/
/*  physx_aerial_perspective_effect.cpp                                   */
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

#include "physx_aerial_perspective_effect.h"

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

const char *AERIAL_SHADER = R"(
#[vertex]
#version 450
void main() {
	vec2 p = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2);
	gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
#[fragment]
#version 450
layout(set = 0, binding = 0) uniform sampler2D depth_tex;
layout(set = 0, binding = 1) uniform sampler3D aerial_lut;
layout(push_constant, std430) uniform Push {
	mat4 inv_view_proj; // clip -> world (meters)
	vec4 camera; // xyz: the camera (world meters), w: the scale on the table's light (the sky's)
	vec4 view; // xyz: the camera, km from the planet's center
	vec4 ap; // x: the table's depth (km), y: its start (km), z: the distance scale, w: the planet's radius (km)
	vec4 night; // rgb: the night sky's glow
} p;
layout(location = 0) out vec4 frag;
@AERIAL_LOOKUP@
void main() {
	ivec2 q = ivec2(gl_FragCoord.xy);
	float z = texelFetch(depth_tex, q, 0).r;
	// Reverse Z: 0 is the far plane (the sky, which has its own air).
	if (z <= 0.0) {
		frag = vec4(0.0, 0.0, 0.0, 1.0);
		return;
	}
	vec2 ndc = (vec2(q) + 0.5) / vec2(textureSize(depth_tex, 0)) * 2.0 - 1.0;
	vec4 w = p.inv_view_proj * vec4(ndc, z, 1.0);
	vec3 rel = (w.xyz / w.w - p.camera.xyz) * 0.001;
	float dist = length(rel);
	vec4 a = aerial_at(rel / max(dist, 1e-9), length(p.view.xyz), dist, p.ap);
	// frame * transmittance + the air's light.
	frag = vec4((a.rgb + p.night.rgb * (1.0 - a.a)) * p.camera.w, a.a);
}
)";

void put_matrix(float *r_dst, const Projection &p_m) {
	for (int c = 0; c < 4; c++) {
		for (int r = 0; r < 4; r++) {
			r_dst[c * 4 + r] = (float)p_m.columns[c][r];
		}
	}
}

} // namespace

void PhysXAerialPerspectiveEffect::set_params(const Params &p_params) {
	MutexLock lock(mutex);
	params = p_params;
}

PhysXAerialPerspectiveEffect::PhysXAerialPerspectiveEffect() {
	// Before the transparent pass: only opaque geometry has its distance in the depth buffer.
	set_effect_callback_type(EFFECT_CALLBACK_TYPE_PRE_TRANSPARENT);
	set_access_resolved_depth(true);
	RenderingServer::get_singleton()->compositor_effect_set_callback(get_rid(), RSE::COMPOSITOR_EFFECT_CALLBACK_TYPE_PRE_TRANSPARENT, callable_mp(this, &PhysXAerialPerspectiveEffect::_render));
}

PhysXAerialPerspectiveEffect::~PhysXAerialPerspectiveEffect() {
	const RID s = shader;
	const RID smp = sampler;
	LocalVector<RID> pipes;
	for (const KeyValue<int64_t, RID> &kv : pipelines) {
		pipes.push_back(kv.value);
	}
	godot_physx_run_on_render_thread([s, smp, pipes]() {
		RenderingDevice *rd = RenderingServer::get_singleton() ? RenderingServer::get_singleton()->get_rendering_device() : nullptr;
		if (rd == nullptr) {
			return;
		}
		for (const RID &r : pipes) {
			rd->free_rid(r);
		}
		if (s.is_valid()) {
			rd->free_rid(s);
		}
		if (smp.is_valid()) {
			rd->free_rid(smp);
		}
	});
}

bool PhysXAerialPerspectiveEffect::_ensure(RenderingDevice *p_rd) {
	if (shader.is_valid()) {
		return true;
	}
	if (failed) {
		return false;
	}
	failed = true;
	Ref<RDShaderFile> file;
	file.instantiate();
	const String source = String(AERIAL_SHADER).replace("@AERIAL_LOOKUP@", physx_sky_clouds::AERIAL_LOOKUP);
	ERR_FAIL_COND_V_MSG(physx_parse_shader(file, source) != OK, false, "PhysXSkyAtmosphere3D: the aerial perspective shader failed to parse.");
	Ref<RDShaderSPIRV> spirv = file->get_spirv();
	ERR_FAIL_COND_V(spirv.is_null(), false);
	for (RD::ShaderStage stage : { RD::SHADER_STAGE_VERTEX, RD::SHADER_STAGE_FRAGMENT }) {
		const String err = spirv->get_stage_compile_error(stage);
		ERR_FAIL_COND_V_MSG(!err.is_empty(), false, vformat("PhysXSkyAtmosphere3D: the aerial perspective shader: %s", err));
	}
	shader = p_rd->shader_create_from_spirv(file->get_spirv_stages());
	ERR_FAIL_COND_V(!shader.is_valid(), false);
	RD::SamplerState ss;
	ss.mag_filter = RD::SAMPLER_FILTER_LINEAR;
	ss.min_filter = RD::SAMPLER_FILTER_LINEAR;
	ss.repeat_u = RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE;
	ss.repeat_v = RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE;
	ss.repeat_w = RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE;
	sampler = p_rd->sampler_create(ss);
	failed = false;
	return true;
}

void PhysXAerialPerspectiveEffect::_render(int p_callback_type, const RenderData *p_render_data) {
	Params pm;
	{
		MutexLock lock(mutex);
		pm = params;
	}
	if (pm.distance_scale <= 0.0f || !pm.aerial.is_valid() || p_render_data == nullptr) {
		return;
	}
	RenderSceneBuffersRD *buffers = Object::cast_to<RenderSceneBuffersRD>(p_render_data->get_render_scene_buffers().ptr());
	RenderSceneDataRD *scene = Object::cast_to<RenderSceneDataRD>(p_render_data->get_render_scene_data());
	RenderingDevice *rd = RenderingServer::get_singleton()->get_rendering_device();
	if (buffers == nullptr || scene == nullptr || rd == nullptr || !rd->texture_is_valid(pm.aerial) || !_ensure(rd)) {
		return;
	}
	if (scene->get_cam_projection().is_orthogonal()) {
		return;
	}
	// The sky's pixels' scale: the sky shader's, the environment's background energy, the camera's exposure and the
	// color buffer's own (the Mobile renderer's is halved).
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
	const Transform3D cam = scene->get_cam_transform();
	float push[32] = {};
	push[16] = cam.origin.x;
	push[17] = cam.origin.y;
	push[18] = cam.origin.z;
	push[19] = scale;
	const Vector3 view = (cam.origin - pm.origin) * 0.001f + Vector3(0.0f, pm.planet_radius, 0.0f);
	push[20] = view.x;
	push[21] = MAX(view.y, pm.planet_radius + 0.001f);
	push[22] = view.z;
	push[24] = pm.depth_km;
	push[25] = pm.start_km;
	push[26] = pm.distance_scale;
	push[27] = pm.planet_radius;
	push[28] = pm.night.r;
	push[29] = pm.night.g;
	push[30] = pm.night.b;

	const uint32_t view_count = MAX(buffers->get_view_count(), 1u);
	const bool stereo = view_count > 1;
	// With MSAA the transparent pass draws into the multisampled buffer and its resolve replaces the internal one:
	// draw into the multisampled buffer.
	const bool msaa = buffers->get_msaa_3d() != RSE::VIEWPORT_MSAA_DISABLED && buffers->has_texture(RB_SCOPE_BUFFERS, RB_TEX_COLOR_MSAA);
	for (uint32_t v = 0; v < MIN(view_count, 2u); v++) {
		RID color = stereo ? buffers->get_internal_texture(v) : buffers->get_internal_texture();
		if (msaa) {
			color = stereo ? buffers->get_color_msaa(v) : buffers->get_color_msaa();
		}
		const RID depth = stereo ? buffers->get_depth_texture(v) : buffers->get_depth_texture();
		if (!color.is_valid() || !depth.is_valid()) {
			continue;
		}
		// Each eye's projection carries its offset from the shared camera transform.
		const Projection proj = stereo ? scene->get_view_projection(v) : scene->get_cam_projection();
		put_matrix(push, Projection(cam) * proj.inverse());

		const RID framebuffer = FramebufferCacheRD::get_singleton()->get_cache(color);
		ERR_FAIL_COND(!framebuffer.is_valid());
		const RD::FramebufferFormatID format = rd->framebuffer_get_format(framebuffer);
		RID *pipeline = pipelines.getptr(format);
		if (pipeline == nullptr) {
			// frame * transmittance + the air's light.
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
			const RID created = rd->render_pipeline_create(shader, format, RD::INVALID_ID, RD::RENDER_PRIMITIVE_TRIANGLES, RD::PipelineRasterizationState(), multisample, RD::PipelineDepthStencilState(), blend);
			ERR_FAIL_COND(!created.is_valid());
			pipeline = &pipelines.insert(format, created)->value;
		}
		Vector<RD::Uniform> uniforms;
		uniforms.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 0, Vector<RID>({ sampler, depth })));
		uniforms.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 1, Vector<RID>({ sampler, pm.aerial })));
		const RID set = rd->uniform_set_create(uniforms, shader, 0);
		ERR_FAIL_COND(!set.is_valid());
		const RD::DrawListID list = rd->draw_list_begin(framebuffer, RD::DRAW_DEFAULT_ALL);
		rd->draw_list_bind_render_pipeline(list, *pipeline);
		rd->draw_list_bind_uniform_set(list, set, 0);
		rd->draw_list_set_push_constant(list, push, sizeof(push));
		rd->draw_list_draw(list, false, 1, 3);
		rd->draw_list_end();
		rd->free_rid(set);
	}
}
