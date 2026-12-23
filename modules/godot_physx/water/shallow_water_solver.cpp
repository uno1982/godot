/**************************************************************************/
/*  shallow_water_solver.cpp                                              */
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

#include "shallow_water_solver.h"

#include "../godot_physx_shader_parse.h"
#include "flowing_caustics_map.glsl.gen.h"
#include "flowing_ripple.glsl.gen.h"
#include "shallow_water.glsl.gen.h"

#include "core/math/math_funcs.h"
#include "core/object/callable_mp.h"
#include "servers/display/display_server.h"
#include "servers/rendering/rendering_device.h"
#include "servers/rendering/rendering_device_binds.h"
#include "servers/rendering/rendering_server.h"

namespace {
constexpr uint32_t GROUP = 8; // shallow_water.glsl's local size

uint32_t groups_for(int p_count) {
	return (uint32_t)((p_count + (int)GROUP - 1) / (int)GROUP);
}
} // namespace

ShallowWaterSolverGPU::~ShallowWaterSolverGPU() {
#ifdef DEV_ENABLED
	DEV_ASSERT(shader.is_null() && pipeline.is_null());
#endif
}

void ShallowWaterSolverGPU::rt_compile(Ref<ShallowWaterSolverGPU> p_self) {
	if (rd == nullptr) {
		return;
	}
	Ref<RDShaderFile> sf;
	sf.instantiate();
	if (physx_parse_shader(sf, shallow_water_shader_glsl) != OK) {
		ERR_PRINT("PhysXFlowingWater3D: the solver's shader failed to parse.");
		return;
	}
	Ref<RDShaderSPIRV> spirv = sf->get_spirv();
	if (spirv.is_valid() && !spirv->get_stage_compile_error(RD::SHADER_STAGE_COMPUTE).is_empty()) {
		ERR_PRINT("PhysXFlowingWater3D: the solver's shader failed to compile: " + spirv->get_stage_compile_error(RD::SHADER_STAGE_COMPUTE));
		return;
	}
	shader = rd->shader_create_from_spirv(sf->get_spirv_stages());
	ERR_FAIL_COND(shader.is_null());
	pipeline = rd->compute_pipeline_create(shader);
	ERR_FAIL_COND(pipeline.is_null());

	Ref<RDShaderFile> rf;
	rf.instantiate();
	if (physx_parse_shader(rf, flowing_ripple_shader_glsl) != OK) {
		ERR_PRINT("PhysXFlowingWater3D: the ripples' shader failed to parse.");
		return;
	}
	Ref<RDShaderSPIRV> rspirv = rf->get_spirv();
	if (rspirv.is_valid() && !rspirv->get_stage_compile_error(RD::SHADER_STAGE_COMPUTE).is_empty()) {
		ERR_PRINT("PhysXFlowingWater3D: the ripples' shader failed to compile: " + rspirv->get_stage_compile_error(RD::SHADER_STAGE_COMPUTE));
		return;
	}
	ripple_shader = rd->shader_create_from_spirv(rf->get_spirv_stages());
	ERR_FAIL_COND(ripple_shader.is_null());
	ripple_pipeline = rd->compute_pipeline_create(ripple_shader);

	// The caustics: a draw pass (water_caustics_map.glsl's), into a map the receivers sample. Only on the main device:
	// a local one has no one to show it to.
	if (local) {
		return;
	}
	Ref<RDShaderFile> cf;
	cf.instantiate();
	if (physx_parse_shader(cf, flowing_caustics_map_shader_glsl) != OK) {
		ERR_PRINT("PhysXFlowingWater3D: the caustics' shader failed to parse.");
		return;
	}
	Ref<RDShaderSPIRV> cspirv = cf->get_spirv();
	if (cspirv.is_valid()) {
		for (RD::ShaderStage stage : { RD::SHADER_STAGE_VERTEX, RD::SHADER_STAGE_FRAGMENT }) {
			if (!cspirv->get_stage_compile_error(stage).is_empty()) {
				ERR_PRINT("PhysXFlowingWater3D: the caustics' shader failed to compile: " + cspirv->get_stage_compile_error(stage));
				return;
			}
		}
	}
	caustics_shader = rd->shader_create_from_spirv(cf->get_spirv_stages());
	ERR_FAIL_COND(caustics_shader.is_null());
	Vector<RD::VertexAttribute> attrs;
	RD::VertexAttribute attr;
	attr.location = 0;
	attr.format = RD::DATA_FORMAT_R32G32_SFLOAT;
	attr.stride = sizeof(float) * 2;
	attrs.push_back(attr);
	caustics_vertex_format = rd->vertex_format_create(attrs);
	Vector<RD::AttachmentFormat> afs;
	RD::AttachmentFormat af;
	af.format = RD::DATA_FORMAT_R16G16B16A16_SFLOAT;
	af.usage_flags = RD::TEXTURE_USAGE_COLOR_ATTACHMENT_BIT | RD::TEXTURE_USAGE_SAMPLING_BIT;
	afs.push_back(af);
	const RD::FramebufferFormatID fb_format = rd->framebuffer_format_create(afs);
	// Added up: light landing in one spot from several places adds, and the two instances write separate channels.
	RD::PipelineColorBlendState blend;
	RD::PipelineColorBlendState::Attachment ba;
	ba.enable_blend = true;
	ba.src_color_blend_factor = RD::BLEND_FACTOR_ONE;
	ba.dst_color_blend_factor = RD::BLEND_FACTOR_ONE;
	ba.color_blend_op = RD::BLEND_OP_ADD;
	ba.src_alpha_blend_factor = RD::BLEND_FACTOR_ONE;
	ba.dst_alpha_blend_factor = RD::BLEND_FACTOR_ONE;
	ba.alpha_blend_op = RD::BLEND_OP_ADD;
	blend.attachments.push_back(ba);
	caustics_pipeline = rd->render_pipeline_create(caustics_shader, fb_format, caustics_vertex_format, RD::RENDER_PRIMITIVE_TRIANGLES, RD::PipelineRasterizationState(), RD::PipelineMultisampleState(), RD::PipelineDepthStencilState(), blend, 0);
	ERR_FAIL_COND(caustics_pipeline.is_null());
	RD::SamplerState ss;
	ss.min_filter = RD::SAMPLER_FILTER_LINEAR;
	ss.mag_filter = RD::SAMPLER_FILTER_LINEAR;
	ss.repeat_u = RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE;
	ss.repeat_v = RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE;
	sampler_clamp = rd->sampler_create(ss);
	ss.repeat_u = RD::SAMPLER_REPEAT_MODE_REPEAT;
	ss.repeat_v = RD::SAMPLER_REPEAT_MODE_REPEAT;
	sampler_repeat = rd->sampler_create(ss);
}

void ShallowWaterSolverGPU::_rt_free_caustics() {
	// Freed with the textures it used, when the flow or the ripples were rebuilt.
	if (caustics_uniform_set.is_valid() && rd->uniform_set_is_valid(caustics_uniform_set)) {
		rd->free_rid(caustics_uniform_set);
	}
	caustics_uniform_set = RID();
	RID *rids[] = { &caustics_framebuffer, &tex_caustics, &buf_caustics_params, &caustics_vertex_array, &caustics_index_array, &caustics_vertex_buffer, &caustics_index_buffer };
	for (RID *r : rids) {
		if (r->is_valid()) {
			rd->free_rid(*r);
			*r = RID();
		}
	}
	for (RID &r : caustics_bound) {
		r = RID();
	}
	caustics_grid = 0;
}

void ShallowWaterSolverGPU::rt_build_caustics(Ref<ShallowWaterSolverGPU> p_self, int p_grid, float p_extent) {
	if (rd == nullptr) {
		return;
	}
	_rt_free_caustics();
	if (p_grid < 2 || caustics_pipeline.is_null()) {
		return;
	}
	const int g = p_grid;
	Vector<float> vertices;
	vertices.resize(g * g * 2);
	for (int z = 0; z < g; z++) {
		for (int x = 0; x < g; x++) {
			vertices.write[(z * g + x) * 2] = ((float)x / (g - 1) - 0.5f) * p_extent;
			vertices.write[(z * g + x) * 2 + 1] = ((float)z / (g - 1) - 0.5f) * p_extent;
		}
	}
	caustics_vertex_buffer = rd->vertex_buffer_create(vertices.size() * sizeof(float), vertices.span().reinterpret<uint8_t>());
	Vector<uint32_t> indices;
	indices.resize((g - 1) * (g - 1) * 6);
	int k = 0;
	for (int z = 0; z < g - 1; z++) {
		for (int x = 0; x < g - 1; x++) {
			const uint32_t a = z * g + x;
			const uint32_t b = a + 1;
			const uint32_t c = a + g;
			const uint32_t d = c + 1;
			indices.write[k++] = a;
			indices.write[k++] = c;
			indices.write[k++] = b;
			indices.write[k++] = b;
			indices.write[k++] = c;
			indices.write[k++] = d;
		}
	}
	caustics_index_buffer = rd->index_buffer_create(indices.size(), RD::INDEX_BUFFER_FORMAT_UINT32, indices.span().reinterpret<uint8_t>());
	caustics_index_array = rd->index_array_create(caustics_index_buffer, 0, indices.size());
	Vector<RID> buffers;
	buffers.push_back(caustics_vertex_buffer);
	caustics_vertex_array = rd->vertex_array_create(g * g, caustics_vertex_format, buffers);

	RD::TextureFormat tf;
	tf.format = RD::DATA_FORMAT_R16G16B16A16_SFLOAT;
	tf.width = CAUSTICS_MAP_SIZE;
	tf.height = CAUSTICS_MAP_SIZE;
	tf.usage_bits = RD::TEXTURE_USAGE_COLOR_ATTACHMENT_BIT | RD::TEXTURE_USAGE_SAMPLING_BIT | RD::TEXTURE_USAGE_CAN_COPY_FROM_BIT; // read back by the tests
	tex_caustics = rd->texture_create(tf, RD::TextureView());
	Vector<RID> attachments;
	attachments.push_back(tex_caustics);
	caustics_framebuffer = rd->framebuffer_create(attachments);
	buf_caustics_params = rd->uniform_buffer_create(CAUSTICS_PARAMS_BYTES);
	caustics_grid = g;
}

void ShallowWaterSolverGPU::rt_render_caustics(Ref<ShallowWaterSolverGPU> p_self, PackedByteArray p_params, RID p_wind_slope) {
	if (rd == nullptr || caustics_grid < 2 || tex_state.is_null() || p_params.size() != CAUSTICS_PARAMS_BYTES) {
		return;
	}
	// Textures that aren't there (no ripples, no wind) are stood in for by the flow's; the params switch them off.
	const RID ripple = tex_ripple.is_valid() ? tex_ripple : tex_state;
	const RID wind = p_wind_slope.is_valid() && rd->texture_is_valid(p_wind_slope) ? p_wind_slope : tex_state;
	if (caustics_uniform_set.is_null() || !rd->uniform_set_is_valid(caustics_uniform_set) || caustics_bound[0] != tex_state || caustics_bound[1] != ripple || caustics_bound[2] != wind) {
		if (caustics_uniform_set.is_valid() && rd->uniform_set_is_valid(caustics_uniform_set)) {
			rd->free_rid(caustics_uniform_set);
		}
		Vector<RD::Uniform> uniforms;
		RD::Uniform params;
		params.uniform_type = RD::UNIFORM_TYPE_UNIFORM_BUFFER;
		params.binding = 0;
		params.append_id(buf_caustics_params);
		uniforms.push_back(params);
		const RID textures[3] = { tex_state, ripple, wind };
		for (int i = 0; i < 3; i++) {
			RD::Uniform u;
			u.uniform_type = RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE;
			u.binding = i + 1;
			u.append_id(i == 2 ? sampler_repeat : sampler_clamp);
			u.append_id(textures[i]);
			uniforms.push_back(u);
			caustics_bound[i] = textures[i];
		}
		caustics_uniform_set = rd->uniform_set_create(uniforms, caustics_shader, 0);
	}
	rd->buffer_update(buf_caustics_params, 0, CAUSTICS_PARAMS_BYTES, p_params.ptr());
	Vector<Color> clear;
	clear.push_back(Color(0, 0, 0, 0));
	RD::DrawListID dl = rd->draw_list_begin(caustics_framebuffer, RD::DRAW_CLEAR_COLOR_0, clear);
	rd->draw_list_set_viewport(dl, Rect2(0, 0, CAUSTICS_MAP_SIZE, CAUSTICS_MAP_SIZE));
	rd->draw_list_bind_render_pipeline(dl, caustics_pipeline);
	rd->draw_list_bind_uniform_set(dl, caustics_uniform_set, 0);
	rd->draw_list_bind_vertex_array(dl, caustics_vertex_array);
	rd->draw_list_bind_index_array(dl, caustics_index_array);
	// Instance 0: the light (R); instance 1: the water mask and its height (G, B).
	rd->draw_list_draw(dl, true, 2);
	rd->draw_list_end();
}

void ShallowWaterSolverGPU::_rt_free_ripples() {
	auto free_set = [&](RID &r_set) {
		// A set is freed with the first of its textures that is.
		if (r_set.is_valid() && rd->uniform_set_is_valid(r_set)) {
			rd->free_rid(r_set);
		}
		r_set = RID();
	};
	auto free_one = [&](RID &r_rid) {
		if (r_rid.is_valid()) {
			rd->free_rid(r_rid);
			r_rid = RID();
		}
	};
	free_set(ripple_uniform_set);
	free_set(ripple_set_waves);
	for (int l = 0; l < MAX_RIPPLE_LEVELS; l++) {
		free_set(ripple_set_reduce[l]);
		free_set(ripple_set_accel[l]);
	}
	for (int l = 0; l < MAX_RIPPLE_LEVELS; l++) {
		free_one(tex_ripple_level[l]);
		free_one(tex_ripple_accel[l]);
	}
	free_one(tex_ripple);
	free_one(tex_ripple_tmp);
	free_one(buf_ripple_params);
	free_one(buf_bodies);
	free_one(buf_hulls);
	ripple_levels = 0;
	ripple_n = 0;
}

void ShallowWaterSolverGPU::_rt_make_ripples(int p_n) {
	_rt_free_ripples();
	if (p_n < 16 || ripple_pipeline.is_null() || tex_state.is_null()) {
		return;
	}
	RD::TextureFormat tf;
	tf.format = RD::DATA_FORMAT_R32G32B32A32_SFLOAT;
	tf.width = p_n;
	tf.height = p_n;
	tf.usage_bits = RD::TEXTURE_USAGE_STORAGE_BIT | RD::TEXTURE_USAGE_SAMPLING_BIT | RD::TEXTURE_USAGE_CAN_COPY_FROM_BIT; // read back by the tests
	Vector<uint8_t> zero;
	zero.resize(p_n * p_n * 4 * sizeof(float));
	memset(zero.ptrw(), 0, zero.size());
	tex_ripple = rd->texture_create(tf, RD::TextureView(), { zero });
	tex_ripple_tmp = rd->texture_create(tf, RD::TextureView(), { zero });
	buf_ripple_params = rd->uniform_buffer_create(RIPPLE_PARAMS_BYTES);
	buf_bodies = rd->storage_buffer_create(MAX_BODIES * BODY_FLOATS * sizeof(float));
	buf_hulls = rd->storage_buffer_create(MAX_HULLS * HULL_FLOATS * sizeof(float));
	// Down to a few cells a side (at least two levels: the sets below need that many).
	tf.format = RD::DATA_FORMAT_R32_SFLOAT;
	tf.usage_bits = RD::TEXTURE_USAGE_STORAGE_BIT;
	for (int l = 0, size = p_n; l < MAX_RIPPLE_LEVELS && size >= 8; l++, size = (size + 1) / 2) {
		tf.width = size;
		tf.height = size;
		tex_ripple_level[l] = rd->texture_create(tf, RD::TextureView());
		tex_ripple_accel[l] = rd->texture_create(tf, RD::TextureView());
		ripple_level_n[l] = size;
		ripple_levels = l + 1;
	}

	Vector<RD::Uniform> uniforms;
	auto add = [&](RD::UniformType p_type, int p_binding, RID p_rid) {
		RD::Uniform u;
		u.uniform_type = p_type;
		u.binding = p_binding;
		u.append_id(p_rid);
		uniforms.push_back(u);
	};
	add(RD::UNIFORM_TYPE_UNIFORM_BUFFER, 0, buf_ripple_params);
	add(RD::UNIFORM_TYPE_IMAGE, 1, tex_state);
	add(RD::UNIFORM_TYPE_IMAGE, 2, tex_ripple);
	add(RD::UNIFORM_TYPE_IMAGE, 3, tex_ripple_tmp);
	add(RD::UNIFORM_TYPE_STORAGE_BUFFER, 4, buf_bodies);
	add(RD::UNIFORM_TYPE_STORAGE_BUFFER, 5, buf_hulls);
	ripple_uniform_set = rd->uniform_set_create(uniforms, ripple_shader, 0);
	ERR_FAIL_COND(ripple_uniform_set.is_null());
	// What each pass of the pyramid reads and writes (one that doesn't use a binding still needs something in it).
	auto make_set = [&](RID p_in, RID p_coarser, RID p_out) {
		uniforms.clear();
		add(RD::UNIFORM_TYPE_IMAGE, 0, p_in);
		add(RD::UNIFORM_TYPE_IMAGE, 1, p_coarser);
		add(RD::UNIFORM_TYPE_IMAGE, 2, p_out);
		return rd->uniform_set_create(uniforms, ripple_shader, 1);
	};
	ripple_set_waves = make_set(tex_ripple_accel[0], tex_ripple_accel[1], tex_ripple_level[0]);
	for (int l = 0; l < ripple_levels; l++) {
		if (l > 0) {
			ripple_set_reduce[l] = make_set(tex_ripple_level[l - 1], tex_ripple_accel[0], tex_ripple_level[l]);
		}
		ripple_set_accel[l] = make_set(tex_ripple_level[l], tex_ripple_accel[l + 1 < ripple_levels ? l + 1 : 0], tex_ripple_accel[l]);
	}
	ripple_n = p_n;
}

void ShallowWaterSolverGPU::rt_build_ripples(Ref<ShallowWaterSolverGPU> p_self, int p_n) {
	if (rd == nullptr) {
		return;
	}
	ripple_requested = p_n;
	if (built.is_set()) {
		_rt_make_ripples(p_n);
	}
}

void ShallowWaterSolverGPU::rt_step_ripples(Ref<ShallowWaterSolverGPU> p_self, PackedByteArray p_params, PackedFloat32Array p_bodies, PackedFloat32Array p_hulls, Vector2i p_shift, int p_substeps, bool p_dispersion) {
	if (rd == nullptr || !built.is_set() || ripple_uniform_set.is_null()) {
		return;
	}
	ERR_FAIL_COND(p_params.size() != RIPPLE_PARAMS_BYTES);
	rd->buffer_update(buf_ripple_params, 0, RIPPLE_PARAMS_BYTES, p_params.ptr());
	if (!p_bodies.is_empty()) {
		rd->buffer_update(buf_bodies, 0, MIN((int)p_bodies.size(), MAX_BODIES * BODY_FLOATS) * sizeof(float), p_bodies.ptr());
	}
	if (!p_hulls.is_empty()) {
		rd->buffer_update(buf_hulls, 0, MIN((int)p_hulls.size(), MAX_HULLS * HULL_FLOATS) * sizeof(float), p_hulls.ptr());
	}
	RD::ComputeListID cl = rd->compute_list_begin();
	rd->compute_list_bind_compute_pipeline(cl, ripple_pipeline);
	rd->compute_list_bind_uniform_set(cl, ripple_uniform_set, 0);
	const int levels = p_dispersion ? ripple_levels : 0;
	auto run = [&](int p_pass, RID p_set, int p_level, int p_source, Vector2i p_moved) {
		const int32_t push[8] = { p_pass, p_moved.x, p_moved.y, 0, p_level, levels, ripple_level_n[p_level], ripple_level_n[p_source] };
		rd->compute_list_bind_uniform_set(cl, p_set, 1);
		rd->compute_list_set_push_constant(cl, push, sizeof(push));
		rd->compute_list_dispatch(cl, groups_for(ripple_level_n[p_level]), groups_for(ripple_level_n[p_level]), 1);
		rd->compute_list_add_barrier(cl);
	};
	for (int s = 0; s < p_substeps; s++) {
		// The window moved once, before the first sub-step.
		run(0, ripple_set_waves, 0, 0, s == 0 ? p_shift : Vector2i());
		for (int l = 1; l < levels; l++) {
			run(2, ripple_set_reduce[l], l, l - 1, Vector2i());
		}
		for (int l = levels - 1; l >= 0; l--) {
			run(3, ripple_set_accel[l], l, l, Vector2i());
		}
		run(1, ripple_set_waves, 0, 0, Vector2i());
	}
	rd->compute_list_end();
	if (local) {
		rd->submit();
		rd->sync();
	}
}

void ShallowWaterSolverGPU::_rt_free_buffers() {
	_rt_free_ripples();
	built.clear();
	RID *rids[] = { &uniform_sets[0], &uniform_sets[1], &tex_bed, &tex_state, &tex_flow, &tex_velocity[0], &tex_velocity[1], &tex_wet, &tex_foam, &tex_foam_tmp, &buf_params, &buf_sources, &buf_readback };
	for (RID *r : rids) {
		if (r->is_valid()) {
			rd->free_rid(*r);
			*r = RID();
		}
	}
	n = 0;
}

void ShallowWaterSolverGPU::rt_build(Ref<ShallowWaterSolverGPU> p_self, int p_n, PackedFloat32Array p_bed, PackedFloat32Array p_depth, PackedFloat32Array p_velocity) {
	if (rd == nullptr || pipeline.is_null()) {
		return;
	}
	_rt_free_buffers();
	ERR_FAIL_COND(p_n < 2 || p_bed.size() != p_n * p_n || p_depth.size() != p_n * p_n);
	n = p_n;
	const int cells = n * n;
	const bool moving = p_velocity.size() == cells * 2;

	RD::TextureFormat tf;
	tf.format = RD::DATA_FORMAT_R32_SFLOAT;
	tf.width = n;
	tf.height = n;
	tf.usage_bits = RD::TEXTURE_USAGE_STORAGE_BIT | RD::TEXTURE_USAGE_SAMPLING_BIT | RD::TEXTURE_USAGE_CAN_UPDATE_BIT;
	Vector<uint8_t> bed_bytes;
	bed_bytes.resize(cells * sizeof(float));
	memcpy(bed_bytes.ptrw(), p_bed.ptr(), bed_bytes.size());
	tex_bed = rd->texture_create(tf, RD::TextureView(), { bed_bytes });

	tf.format = RD::DATA_FORMAT_R32G32B32A32_SFLOAT;
	Vector<uint8_t> state_bytes;
	state_bytes.resize(cells * 4 * sizeof(float));
	float *sw = (float *)state_bytes.ptrw();
	for (int i = 0; i < cells; i++) {
		const float d = MAX(p_depth[i], 0.0f);
		sw[i * 4 + 0] = p_bed[i] + d;
		sw[i * 4 + 1] = d;
		sw[i * 4 + 2] = moving && d > 1e-3f ? p_velocity[i * 2 + 0] : 0.0f;
		sw[i * 4 + 3] = moving && d > 1e-3f ? p_velocity[i * 2 + 1] : 0.0f;
	}
	tex_state = rd->texture_create(tf, RD::TextureView(), { state_bytes });
	Vector<uint8_t> zero;
	zero.resize(cells * 4 * sizeof(float));
	memset(zero.ptrw(), 0, zero.size());
	tex_flow = rd->texture_create(tf, RD::TextureView(), { zero });
	tf.format = RD::DATA_FORMAT_R32G32_SFLOAT;
	// The faces' velocities (each cell's +x and +z face): from the cells' either side of each face, the mean of
	// those with water.
	Vector<uint8_t> face_bytes;
	face_bytes.resize(cells * 2 * sizeof(float));
	memset(face_bytes.ptrw(), 0, face_bytes.size());
	if (moving) {
		float *fw = (float *)face_bytes.ptrw();
		auto face = [&](int p_a, int p_b, int p_axis) -> float {
			const bool wa = p_depth[p_a] > 1e-3f;
			const bool wb = p_depth[p_b] > 1e-3f;
			const float va = p_velocity[p_a * 2 + p_axis];
			const float vb = p_velocity[p_b * 2 + p_axis];
			return wa && wb ? 0.5f * (va + vb) : (wa ? va : (wb ? vb : 0.0f));
		};
		for (int z = 0; z < n; z++) {
			for (int x = 0; x < n; x++) {
				const int i = z * n + x;
				fw[i * 2 + 0] = x < n - 1 ? face(i, i + 1, 0) : 0.0f;
				fw[i * 2 + 1] = z < n - 1 ? face(i, i + n, 1) : 0.0f;
			}
		}
	}
	for (int i = 0; i < 2; i++) {
		tex_velocity[i] = rd->texture_create(tf, RD::TextureView(), { face_bytes });
	}
	velocity_current = 0;
	tf.format = RD::DATA_FORMAT_R32_SFLOAT;
	Vector<uint8_t> wet_bytes;
	wet_bytes.resize(cells * sizeof(float));
	float *ww = (float *)wet_bytes.ptrw();
	for (int i = 0; i < cells; i++) {
		ww[i] = p_depth[i] > 1e-3f ? 1.0f : 0.0f;
	}
	tex_wet = rd->texture_create(tf, RD::TextureView(), { wet_bytes });
	memset(wet_bytes.ptrw(), 0, wet_bytes.size());
	tex_foam = rd->texture_create(tf, RD::TextureView(), { wet_bytes });
	tex_foam_tmp = rd->texture_create(tf, RD::TextureView(), { wet_bytes });

	buf_params = rd->uniform_buffer_create(PARAMS_BYTES);
	buf_sources = rd->storage_buffer_create(MAX_SOURCES * 4 * sizeof(float));
	buf_readback = rd->storage_buffer_create(cells * 2 * sizeof(uint32_t));

	for (int i = 0; i < 2; i++) {
		Vector<RD::Uniform> uniforms;
		auto add = [&](RD::UniformType p_type, int p_binding, RID p_rid) {
			RD::Uniform u;
			u.uniform_type = p_type;
			u.binding = p_binding;
			u.append_id(p_rid);
			uniforms.push_back(u);
		};
		add(RD::UNIFORM_TYPE_UNIFORM_BUFFER, 0, buf_params);
		add(RD::UNIFORM_TYPE_IMAGE, 1, tex_bed);
		add(RD::UNIFORM_TYPE_IMAGE, 2, tex_state);
		add(RD::UNIFORM_TYPE_IMAGE, 3, tex_flow);
		add(RD::UNIFORM_TYPE_STORAGE_BUFFER, 4, buf_sources);
		add(RD::UNIFORM_TYPE_STORAGE_BUFFER, 5, buf_readback);
		add(RD::UNIFORM_TYPE_IMAGE, 6, tex_velocity[i]);
		add(RD::UNIFORM_TYPE_IMAGE, 7, tex_velocity[1 - i]);
		add(RD::UNIFORM_TYPE_IMAGE, 8, tex_wet);
		add(RD::UNIFORM_TYPE_IMAGE, 9, tex_foam);
		add(RD::UNIFORM_TYPE_IMAGE, 10, tex_foam_tmp);
		uniform_sets[i] = rd->uniform_set_create(uniforms, shader, 0);
		ERR_FAIL_COND(uniform_sets[i].is_null());
	}

	{
		MutexLock lock(cache_mtx);
		cache.clear();
	}
	// Before built: the node binds the ripples' texture once the solver is available.
	_rt_make_ripples(ripple_requested);
	built.set();
}

void ShallowWaterSolverGPU::rt_set_bed(Ref<ShallowWaterSolverGPU> p_self, PackedFloat32Array p_bed) {
	if (rd == nullptr || !built.is_set() || p_bed.size() != n * n) {
		return;
	}
	Vector<uint8_t> bytes;
	bytes.resize(n * n * sizeof(float));
	memcpy(bytes.ptrw(), p_bed.ptr(), bytes.size());
	rd->texture_update(tex_bed, 0, bytes);
}

void ShallowWaterSolverGPU::rt_step(Ref<ShallowWaterSolverGPU> p_self, PackedByteArray p_params, PackedFloat32Array p_sources, int p_substeps, bool p_readback) {
	if (rd == nullptr || !built.is_set()) {
		return;
	}
	ERR_FAIL_COND(p_params.size() != PARAMS_BYTES);
	rd->buffer_update(buf_params, 0, PARAMS_BYTES, p_params.ptr());
	if (!p_sources.is_empty()) {
		const int count = MIN((int)p_sources.size() / 4, MAX_SOURCES);
		rd->buffer_update(buf_sources, 0, count * 4 * sizeof(float), p_sources.ptr());
	}
	if (!local) {
		rd->capture_timestamp("PhysXFlowingWater step begin");
	}
	RD::ComputeListID cl = rd->compute_list_begin();
	rd->compute_list_bind_compute_pipeline(cl, pipeline);
	for (int s = 0; s < p_substeps; s++) {
		// Reads the velocities the last sub-step wrote, writes the other set.
		rd->compute_list_bind_uniform_set(cl, uniform_sets[velocity_current], 0);
		velocity_current = 1 - velocity_current;
		for (int pass = 0; pass < 3; pass++) {
			const int32_t push[4] = { pass, 0, 0, 0 };
			rd->compute_list_set_push_constant(cl, push, sizeof(push));
			rd->compute_list_dispatch(cl, groups_for(n), groups_for(n), 1);
			rd->compute_list_add_barrier(cl);
		}
	}
	// The foam, once a step: carried and made (3), then copied back (4).
	for (int pass = 3; pass < 5; pass++) {
		const int32_t push[4] = { pass, 0, 0, 0 };
		rd->compute_list_set_push_constant(cl, push, sizeof(push));
		rd->compute_list_dispatch(cl, groups_for(n), groups_for(n), 1);
		rd->compute_list_add_barrier(cl);
	}
	rd->compute_list_end();
	if (!local) {
		rd->capture_timestamp("PhysXFlowingWater step end");
	}

	const uint32_t bytes = n * n * 2 * sizeof(uint32_t);
	if (local) {
		rd->submit();
		rd->sync();
		if (!p_readback) {
			return;
		}
		const Vector<uint8_t> raw = rd->buffer_get_data(buf_readback, 0, bytes);
		_rt_store(raw.ptr(), raw.size());
		return;
	}
	if (!p_readback) {
		return;
	}
	rd->buffer_get_data_async(buf_readback, callable_mp(this, &ShallowWaterSolverGPU::rt_on_readback).bind(p_self), 0, bytes);
}

void ShallowWaterSolverGPU::_rt_store(const uint8_t *p_data, int64_t p_size) {
	MutexLock lock(cache_mtx);
	if (p_size != (int64_t)n * n * 2 * (int64_t)sizeof(uint32_t)) {
		return;
	}
	cache.resize(n * n * 2);
	memcpy(cache.ptrw(), p_data, p_size);
	cache_serial++;
}

void ShallowWaterSolverGPU::rt_on_readback(const PackedByteArray &p_data, Ref<ShallowWaterSolverGPU> p_self) {
	_rt_store(p_data.ptr(), p_data.size());
}

void ShallowWaterSolverGPU::rt_free(Ref<ShallowWaterSolverGPU> p_self) {
	if (rd == nullptr) {
		return;
	}
	if (local) {
		rd->sync();
	}
	_rt_free_buffers();
	_rt_free_caustics();
	RID *pipelines[] = { &caustics_pipeline, &caustics_shader, &sampler_clamp, &sampler_repeat, &ripple_pipeline, &ripple_shader, &pipeline, &shader };
	for (RID *r : pipelines) {
		if (r->is_valid()) {
			rd->free_rid(*r);
			*r = RID();
		}
	}
}

ShallowWaterSolver::ShallowWaterSolver() {
	RenderingServer *rs = RenderingServer::get_singleton();
	if (rs == nullptr) {
		return;
	}
	gpu.instantiate();
	gpu->rd = rs->get_rendering_device();
	if (gpu->rd == nullptr) {
		if (!DisplayServer::can_create_rendering_device()) {
			gpu.unref();
			return;
		}
		gpu->rd = rs->create_local_rendering_device();
		if (gpu->rd == nullptr) {
			gpu.unref();
			return;
		}
		gpu->local = true;
	}
	_dispatch(callable_mp(gpu.ptr(), &ShallowWaterSolverGPU::rt_compile).bind(gpu));
}

ShallowWaterSolver::~ShallowWaterSolver() {
	if (gpu.is_valid() && gpu->rd != nullptr) {
		if (gpu->local) {
			gpu->rt_free(gpu);
			memdelete(gpu->rd);
			gpu->rd = nullptr;
		} else {
			RenderingServer *rs = RenderingServer::get_singleton();
			rs->call_on_render_thread(callable_mp(gpu.ptr(), &ShallowWaterSolverGPU::rt_free).bind(gpu));
			rs->sync();
		}
	}
	gpu.unref();
}

void ShallowWaterSolver::_dispatch(const Callable &p_call) const {
	if (gpu.is_null()) {
		return;
	}
	if (gpu->local) {
		p_call.call();
	} else {
		RenderingServer::get_singleton()->call_on_render_thread(p_call);
	}
}

void ShallowWaterSolver::build(int p_n, const PackedFloat32Array &p_bed, const PackedFloat32Array &p_depth, const PackedFloat32Array &p_velocity) {
	n = p_n;
	_dispatch(callable_mp(gpu.ptr(), &ShallowWaterSolverGPU::rt_build).bind(gpu, p_n, p_bed, p_depth, p_velocity));
}

void ShallowWaterSolver::set_bed(const PackedFloat32Array &p_bed) {
	_dispatch(callable_mp(gpu.ptr(), &ShallowWaterSolverGPU::rt_set_bed).bind(gpu, p_bed));
}

void ShallowWaterSolver::step(double p_delta, const StepSettings &p_settings, const PackedFloat32Array &p_sources, bool p_readback) {
	if (!is_available() || p_delta <= 0.0) {
		return;
	}
	const int substeps = MAX(p_settings.substeps, 1);
	const float dt = (float)(p_delta / substeps);
	const float dx = MAX(p_settings.cell_size, 1e-3f);
	const float g = MAX(p_settings.gravity, 1e-3f);
	PackedByteArray params;
	params.resize(ShallowWaterSolverGPU::PARAMS_BYTES);
	float *f = (float *)params.ptrw();
	f[0] = dt;
	f[1] = g;
	f[2] = dx;
	f[3] = Math::exp(-MAX(p_settings.damping, 0.0f) * dt);
	// A wave in water h deep runs at sqrt(g h): the deepest pipe keeps it within half a cell a sub-step.
	f[4] = 0.25f * (dx / dt) * (dx / dt) / g;
	f[5] = p_settings.edge_level;
	f[6] = p_settings.fill_level;
	f[7] = 1e-3f;
	f[8] = MAX(p_settings.friction, 0.0f);
	f[9] = Math::exp(-dt / MAX(p_settings.dry_time, 1e-3f));
	f[10] = 0.0f;
	f[11] = 0.0f;
	f[12] = (float)p_delta;
	f[13] = Math::exp(-(float)p_delta / MAX(p_settings.foam_lifetime, 1e-3f));
	f[14] = MAX(p_settings.foam_amount, 0.0f);
	f[15] = 0.0f;
	int32_t *iv = (int32_t *)(f + 16);
	iv[0] = n;
	iv[1] = (int32_t)p_settings.edge_mode;
	iv[2] = MIN((int)p_sources.size() / 4, MAX_SOURCES);
	iv[3] = 0;
	_dispatch(callable_mp(gpu.ptr(), &ShallowWaterSolverGPU::rt_step).bind(gpu, params, p_sources, substeps, p_readback));
}

RID ShallowWaterSolver::get_state_texture() const {
	return gpu.is_valid() ? gpu->tex_state : RID();
}

RID ShallowWaterSolver::get_wet_texture() const {
	return gpu.is_valid() ? gpu->tex_wet : RID();
}

RID ShallowWaterSolver::get_foam_texture() const {
	return gpu.is_valid() ? gpu->tex_foam : RID();
}

bool ShallowWaterSolver::get_state(Vector<float> &r_depth, Vector<Vector2> &r_velocity, uint64_t *r_serial) const {
	if (gpu.is_null()) {
		return false;
	}
	MutexLock lock(gpu->cache_mtx);
	const int cells = n * n;
	if (gpu->cache.size() != cells * 2) {
		return false;
	}
	r_depth.resize(cells);
	r_velocity.resize(cells);
	const uint32_t *c = gpu->cache.ptr();
	float *dw = r_depth.ptrw();
	Vector2 *vw = r_velocity.ptrw();
	for (int i = 0; i < cells; i++) {
		uint32_t bits = c[i * 2];
		memcpy(&dw[i], &bits, sizeof(float));
		const uint32_t h = c[i * 2 + 1];
		vw[i] = Vector2(Math::half_to_float(h & 0xffff), Math::half_to_float(h >> 16));
	}
	if (r_serial != nullptr) {
		*r_serial = gpu->cache_serial;
	}
	return true;
}

uint64_t ShallowWaterSolver::get_state_serial() const {
	if (gpu.is_null()) {
		return 0;
	}
	MutexLock lock(gpu->cache_mtx);
	return gpu->cache.size() == n * n * 2 ? gpu->cache_serial : 0;
}

void ShallowWaterSolver::build_ripples(int p_n) {
	ripple_n = p_n;
	_dispatch(callable_mp(gpu.ptr(), &ShallowWaterSolverGPU::rt_build_ripples).bind(gpu, p_n));
}

void ShallowWaterSolver::step_ripples(double p_delta, const RippleSettings &p_settings, const PackedFloat32Array &p_bodies, const PackedFloat32Array &p_hulls) {
	if (!is_available() || ripple_n < 2 || p_delta <= 0.0) {
		return;
	}
	// With dispersion the short waves are slow: one step a tick is stable.
	const int substeps = p_settings.dispersion ? 1 : 2;
	PackedByteArray params;
	params.resize(ShallowWaterSolverGPU::RIPPLE_PARAMS_BYTES);
	float *f = (float *)params.ptrw();
	f[0] = p_settings.origin.x;
	f[1] = p_settings.origin.y;
	f[2] = MAX(p_settings.cell_size, 1e-3f);
	f[3] = (float)(p_delta / substeps);
	f[4] = p_settings.flow_origin.x;
	f[5] = p_settings.flow_origin.y;
	f[6] = MAX(p_settings.flow_cell_size, 1e-3f);
	f[7] = MAX(p_settings.gravity, 1e-3f);
	f[8] = MAX(p_settings.damping, 0.0f);
	f[9] = p_settings.amplitude;
	f[10] = 0.005f; // the least depth with ripples
	f[11] = Math::exp(-f[3] / MAX(p_settings.foam_lifetime, 1e-3f));
	int32_t *iv = (int32_t *)(f + 12);
	iv[0] = ripple_n;
	iv[1] = n;
	iv[2] = MIN((int)p_bodies.size() / BODY_FLOATS, MAX_BODIES);
	iv[3] = MIN((int)p_hulls.size() / HULL_FLOATS, MAX_HULLS);
	_dispatch(callable_mp(gpu.ptr(), &ShallowWaterSolverGPU::rt_step_ripples).bind(gpu, params, p_bodies, p_hulls, p_settings.shift, substeps, p_settings.dispersion));
}

void ShallowWaterSolver::build_caustics(int p_grid, float p_extent) {
	caustics_extent = p_extent;
	_dispatch(callable_mp(gpu.ptr(), &ShallowWaterSolverGPU::rt_build_caustics).bind(gpu, p_grid, p_extent));
}

void ShallowWaterSolver::render_caustics(const CausticsSettings &p_settings) {
	if (!is_available() || caustics_extent <= 0.0f) {
		return;
	}
	// The light-space basis, as WaterSolver::render_caustics() makes it.
	Vector3 sun = p_settings.sun_direction.normalized();
	if (sun.is_zero_approx()) {
		sun = Vector3(0, -1, 0);
	}
	const Vector3 reference = Math::abs(sun.dot(Vector3(0, 1, 0))) < 0.95f ? Vector3(0, 1, 0) : Vector3(0, 0, 1);
	caustics_light_right = sun.cross(reference).normalized();
	caustics_light_up = caustics_light_right.cross(sun).normalized();
	caustics_origin = p_settings.center;
	const float depth = MAX(p_settings.reference_depth, 0.05f);
	caustics_half_extent = caustics_extent * 0.5f + depth * 0.75f;

	PackedByteArray params;
	params.resize(ShallowWaterSolverGPU::CAUSTICS_PARAMS_BYTES);
	float *f = (float *)params.ptrw();
	auto put = [&](int p_at, const Vector3 &p_v, float p_w) {
		f[p_at] = p_v.x;
		f[p_at + 1] = p_v.y;
		f[p_at + 2] = p_v.z;
		f[p_at + 3] = p_w;
	};
	put(0, sun, MAX(p_settings.ior, 1.001f));
	put(4, caustics_light_right, caustics_half_extent);
	put(8, caustics_light_up, depth);
	put(12, caustics_origin, 0.0f);
	f[16] = p_settings.flow_origin.x;
	f[17] = p_settings.flow_origin.y;
	f[18] = MAX(p_settings.flow_cell_size, 1e-3f);
	f[19] = n;
	f[20] = p_settings.ripple_origin.x;
	f[21] = p_settings.ripple_origin.y;
	f[22] = ripple_n > 0 ? p_settings.ripple_size : 0.0f;
	f[23] = MAX(p_settings.ripple_cell_size, 1e-3f);
	const bool wind = p_settings.wind_slope.is_valid();
	f[24] = wind ? MAX(p_settings.wind_tile_size, 0.1f) : 0.0f;
	f[25] = MAX(p_settings.wind_calm_depth, 1e-3f);
	f[26] = p_settings.ripple_min_speed;
	f[27] = p_settings.ripple_speed;
	f[28] = p_settings.wind_strength;
	f[29] = f[30] = f[31] = 0.0f;
	_dispatch(callable_mp(gpu.ptr(), &ShallowWaterSolverGPU::rt_render_caustics).bind(gpu, params, p_settings.wind_slope));
}

RID ShallowWaterSolver::get_caustics_texture() const {
	return gpu.is_valid() ? gpu->tex_caustics : RID();
}

RID ShallowWaterSolver::get_ripple_texture() const {
	return gpu.is_valid() ? gpu->tex_ripple : RID();
}

void ShallowWaterSolver::sync_now() const {
	if (gpu.is_valid() && !gpu->local) {
		RenderingServer::get_singleton()->sync();
	}
}
