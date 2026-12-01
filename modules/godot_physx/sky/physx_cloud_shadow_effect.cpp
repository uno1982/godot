/**************************************************************************/
/*  physx_cloud_shadow_effect.cpp                                         */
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

#include "physx_cloud_shadow_effect.h"

#include "../godot_physx_render_thread.h"

#include "core/object/callable_mp.h"
#include "servers/rendering/renderer_rd/framebuffer_cache_rd.h"
#include "servers/rendering/renderer_rd/storage_rd/render_scene_buffers_rd.h"
#include "servers/rendering/renderer_rd/storage_rd/render_scene_data_rd.h"
#include "servers/rendering/rendering_device_binds.h"
#include "servers/rendering/rendering_server.h"
#include "servers/rendering/storage/render_data.h"

namespace {

const char *SHADOW_SHADER = R"(
#[vertex]
#version 450
void main() {
	vec2 p = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2);
	gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
#[fragment]
#version 450
layout(push_constant, std430) uniform Params {
	mat4 inv_view_proj; // clip -> world (meters)
	vec4 sun; // xyz: toward the sun, w: strength
	vec4 map; // xy: the map's center (km from the origin over x, z), z: its half width (km), w: the layer's bottom (km)
	vec4 origin; // xyz: sea level's origin (world meters), w: the clouds' transmittance at the camera
} p;
layout(set = 0, binding = 0) uniform sampler2D depth_tex;
layout(set = 0, binding = 1) uniform sampler2D shadow_map;
layout(location = 0) out vec4 frag;
void main() {
	ivec2 q = ivec2(gl_FragCoord.xy);
	float z = texelFetch(depth_tex, q, 0).r;
	// Reverse Z: 0 is the far plane (the sky, which isn't shadowed).
	if (z <= 0.0) {
		frag = vec4(0.0, 0.0, 0.0, 1.0);
		return;
	}
	vec2 ndc = (vec2(q) + 0.5) / vec2(textureSize(depth_tex, 0)) * 2.0 - 1.0;
	vec4 w = p.inv_view_proj * vec4(ndc, z, 1.0);
	vec3 rel = (w.xyz / w.w - p.origin.xyz) * 0.001;
	// Where the way to the sun crosses the layer's bottom.
	float up = p.map.w - rel.y;
	float shade = 1.0;
	if (up > 0.0) {
		vec3 sun = normalize(vec3(p.sun.x, max(p.sun.y, 0.05), p.sun.z));
		vec2 at = rel.xz + sun.xz / sun.y * up;
		vec2 uv = (at - p.map.xy) / (2.0 * p.map.z) + 0.5;
		// Fades out toward the map's edge.
		vec2 e = min(uv, 1.0 - uv);
		float edge = clamp(min(e.x, e.y) * 10.0, 0.0, 1.0);
		float T = mix(1.0, exp(-textureLod(shadow_map, uv, 0.0).r), edge);
		// The sun light is already dimmed by the cloud over the camera: only what's more shadowed than that darkens.
		float here = mix(1.0, T, p.sun.w);
		float at_camera = mix(1.0, p.origin.w, p.sun.w);
		shade = min(here / max(at_camera, 1e-3), 1.0);
	}
	frag = vec4(0.0, 0.0, 0.0, shade);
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

void PhysXCloudShadowEffect::set_params(const Params &p_params) {
	MutexLock lock(mutex);
	params = p_params;
}

PhysXCloudShadowEffect::PhysXCloudShadowEffect() {
	// After the transparent pass (after Godot's MSAA resolve, so the darkening stays), before Flow and the shafts.
	set_effect_callback_type(EFFECT_CALLBACK_TYPE_POST_TRANSPARENT);
	set_access_resolved_color(true);
	set_access_resolved_depth(true);
	RenderingServer::get_singleton()->compositor_effect_set_callback(get_rid(), RSE::COMPOSITOR_EFFECT_CALLBACK_TYPE_POST_TRANSPARENT, callable_mp(this, &PhysXCloudShadowEffect::_render));
}

PhysXCloudShadowEffect::~PhysXCloudShadowEffect() {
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

bool PhysXCloudShadowEffect::_ensure(RenderingDevice *p_rd) {
	if (shader.is_valid()) {
		return true;
	}
	if (failed) {
		return false;
	}
	failed = true;
	Ref<RDShaderFile> file;
	file.instantiate();
	ERR_FAIL_COND_V_MSG(file->parse_versions_from_text(SHADOW_SHADER) != OK, false, "PhysXSkyAtmosphere3D: the cloud shadow shader failed to parse.");
	Ref<RDShaderSPIRV> spirv = file->get_spirv();
	ERR_FAIL_COND_V(spirv.is_null(), false);
	for (RD::ShaderStage stage : { RD::SHADER_STAGE_VERTEX, RD::SHADER_STAGE_FRAGMENT }) {
		const String err = spirv->get_stage_compile_error(stage);
		ERR_FAIL_COND_V_MSG(!err.is_empty(), false, vformat("PhysXSkyAtmosphere3D: the cloud shadow shader: %s", err));
	}
	shader = p_rd->shader_create_from_spirv(file->get_spirv_stages());
	ERR_FAIL_COND_V(!shader.is_valid(), false);
	RD::SamplerState ss;
	ss.mag_filter = RD::SAMPLER_FILTER_LINEAR;
	ss.min_filter = RD::SAMPLER_FILTER_LINEAR;
	ss.repeat_u = RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE;
	ss.repeat_v = RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE;
	sampler = p_rd->sampler_create(ss);
	failed = false;
	return true;
}

void PhysXCloudShadowEffect::_render(int p_callback_type, const RenderData *p_render_data) {
	Params pm;
	{
		MutexLock lock(mutex);
		pm = params;
	}
	if (pm.strength <= 0.0f || !pm.shadow_map.is_valid() || p_render_data == nullptr) {
		return;
	}
	RenderSceneBuffersRD *buffers = Object::cast_to<RenderSceneBuffersRD>(p_render_data->get_render_scene_buffers().ptr());
	RenderSceneDataRD *scene = Object::cast_to<RenderSceneDataRD>(p_render_data->get_render_scene_data());
	RenderingDevice *rd = RenderingServer::get_singleton()->get_rendering_device();
	if (buffers == nullptr || scene == nullptr || rd == nullptr || !rd->texture_is_valid(pm.shadow_map) || !_ensure(rd)) {
		return;
	}
	if (scene->get_cam_projection().is_orthogonal()) {
		return;
	}
	float push[28] = {};
	push[16] = pm.to_sun.x;
	push[17] = pm.to_sun.y;
	push[18] = pm.to_sun.z;
	push[19] = pm.strength;
	push[20] = pm.center_km.x;
	push[21] = pm.center_km.y;
	push[22] = pm.half_extent_km;
	push[23] = pm.bottom_km;
	push[24] = pm.origin.x;
	push[25] = pm.origin.y;
	push[26] = pm.origin.z;
	push[27] = pm.camera_transmittance;

	const uint32_t view_count = MAX(buffers->get_view_count(), 1u);
	const bool stereo = view_count > 1;
	for (uint32_t v = 0; v < MIN(view_count, 2u); v++) {
		const RID color = stereo ? buffers->get_internal_texture(v) : buffers->get_internal_texture();
		const RID depth = stereo ? buffers->get_depth_texture(v) : buffers->get_depth_texture();
		if (!color.is_valid() || !depth.is_valid()) {
			continue;
		}
		// Each eye's projection carries its offset from the shared camera transform.
		const Projection proj = stereo ? scene->get_view_projection(v) : scene->get_cam_projection();
		put_matrix(push, Projection(scene->get_cam_transform()) * proj.inverse());

		const RID framebuffer = FramebufferCacheRD::get_singleton()->get_cache(color);
		ERR_FAIL_COND(!framebuffer.is_valid());
		const RD::FramebufferFormatID format = rd->framebuffer_get_format(framebuffer);
		RID *pipeline = pipelines.getptr(format);
		if (pipeline == nullptr) {
			// frame * shade: the shadow only darkens.
			RD::PipelineColorBlendState blend;
			RD::PipelineColorBlendState::Attachment attachment;
			attachment.enable_blend = true;
			attachment.src_color_blend_factor = RD::BLEND_FACTOR_ZERO;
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
		uniforms.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 1, Vector<RID>({ sampler, pm.shadow_map })));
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
