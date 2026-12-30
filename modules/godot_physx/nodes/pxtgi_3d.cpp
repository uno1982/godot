/**************************************************************************/
/*  pxtgi_3d.cpp                                                          */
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

#include "pxtgi_3d.h"

#include "../godot_physx_render_thread.h"
#include "../godot_physx_server_3d.h"
#include "../godot_physx_shader_parse.h"
#include "../objects/godot_physx_body_3d.h"
#include "../spaces/godot_physx_space_3d.h"
#include "physx_gi_effect.h"

#include "core/config/engine.h"
#include "core/config/project_settings.h"
#include "core/math/convex_hull.h"
#include "core/math/geometry_3d.h"
#include "core/math/triangle_mesh.h"
#include "core/object/callable_mp.h"
#include "core/templates/hashfuncs.h"
#include "scene/3d/camera_3d.h"
#include "scene/3d/light_3d.h"
#include "scene/3d/mesh_instance_3d.h"
#include "scene/3d/physics/animatable_body_3d.h"
#include "scene/3d/physics/area_3d.h"
#include "scene/3d/physics/collision_object_3d.h"
#include "scene/3d/physics/collision_shape_3d.h"
#include "scene/3d/physics/physical_bone_3d.h"
#include "scene/3d/reflection_probe.h"
#include "scene/3d/skeleton_3d.h"
#include "scene/main/scene_tree.h"
#include "scene/main/viewport.h"
#include "scene/main/window.h"
#include "scene/resources/3d/box_shape_3d.h"
#include "scene/resources/3d/capsule_shape_3d.h"
#include "scene/resources/3d/concave_polygon_shape_3d.h"
#include "scene/resources/3d/convex_polygon_shape_3d.h"
#include "scene/resources/3d/cylinder_shape_3d.h"
#include "scene/resources/3d/height_map_shape_3d.h"
#include "scene/resources/3d/sphere_shape_3d.h"
#include "scene/resources/3d/world_3d.h"
#include "scene/resources/material.h"
#include "scene/resources/world_2d.h"

#ifdef TOOLS_ENABLED
#include "editor/scene/3d/node_3d_editor_plugin.h"
#include "editor/scene/3d/node_3d_editor_viewport.h"
#include "main/main.h"
#endif
#include "servers/rendering/renderer_rd/environment/gi.h"
#include "servers/rendering/renderer_rd/renderer_scene_render_rd.h"
#include "servers/rendering/rendering_device_binds.h"
#include "servers/rendering/rendering_server.h"

#include <algorithm>
#include <cfloat>

int PXTGI3D::users = 0;
uint64_t PXTGI3D::versions = 0;

namespace {

RID hook_shader;

// The binding layout of Godot's gi.glsl, declared exactly (every binding used, so none is stripped), so the uniform
// sets process_gi builds for its own shader bind to this one too. @VRS@ is replaced with the VRS image binding when the
// GPU supports VRS: Godot then builds its uniform set against the VRS variant.
const char *HOOK_SHADER = R"(
#[compute]
#version 450

layout(local_size_x = 8, local_size_y = 8, local_size_z = 1) in;

layout(constant_id = 0) const bool sc_half_res = false;
layout(constant_id = 1) const bool sc_use_full_projection_matrix = false;
layout(constant_id = 2) const bool sc_use_vrs = false;

layout(set = 0, binding = 1) uniform texture3D sdf_cascades[8];
layout(set = 0, binding = 2) uniform texture3D light_cascades[8];
layout(set = 0, binding = 3) uniform texture3D aniso0_cascades[8];
layout(set = 0, binding = 4) uniform texture3D aniso1_cascades[8];
layout(set = 0, binding = 5) uniform texture3D occlusion_texture;
layout(set = 0, binding = 6) uniform sampler linear_sampler;
layout(set = 0, binding = 7) uniform sampler linear_sampler_with_mipmaps;
layout(rgba16f, set = 0, binding = 9) uniform restrict writeonly image2D ambient_buffer;
layout(rgba16f, set = 0, binding = 10) uniform restrict writeonly image2D reflection_buffer;
layout(set = 0, binding = 11) uniform texture2DArray lightprobe_texture;
layout(set = 0, binding = 12) uniform texture2D depth_buffer;
layout(set = 0, binding = 13) uniform texture2D normal_roughness_buffer;
layout(set = 0, binding = 14) uniform utexture2D voxel_gi_buffer;
struct ProbeCascadeData {
	vec3 position;
	float to_probe;
	ivec3 probe_world_offset;
	float to_cell;
	vec3 pad;
	float exposure_normalization;
};
layout(set = 0, binding = 15, std140) uniform SDFGI {
	vec3 grid_size;
	uint max_cascades;
	bool use_occlusion;
	int probe_axis_size;
	float probe_to_uvw;
	float normal_bias;
	vec3 lightprobe_tex_pixel_size;
	float energy;
	vec3 lightprobe_uv_offset;
	float y_mult;
	vec3 occlusion_clamp;
	uint pad3;
	vec3 occlusion_renormalize;
	uint pad4;
	vec3 cascade_probe_size;
	uint pad5;
	ProbeCascadeData cascades[8];
}
sdfgi;
struct VoxelGIData {
	mat4 xform;
	vec3 bounds;
	float dynamic_range;
	float bias;
	float normal_bias;
	bool blend_ambient;
	uint mipmaps;
	vec3 pad;
	float exposure_normalization;
};
layout(set = 0, binding = 16, std140) uniform VoxelGIs {
	VoxelGIData data[8];
}
voxel_gi_instances;
layout(set = 0, binding = 17) uniform texture3D voxel_gi_textures[8];
layout(set = 0, binding = 18, std140) uniform SceneData {
	mat4x4 inv_projection[2];
	mat4x4 cam_transform;
	vec4 eye_offset[2];
	ivec2 screen_size;
	float pad1;
	float pad2;
}
scene_data;
@VRS@

layout(push_constant, std430) uniform Params {
	uint max_voxel_gi_instances;
	bool high_quality_vct;
	bool orthogonal;
	uint view_index;
	vec4 proj_info;
	float z_near;
	float z_far;
	float pad2;
	float pad3;
}
params;

vec3 view_position(ivec2 screen_pos) {
	float depth = texelFetch(sampler2D(depth_buffer, linear_sampler), screen_pos, 0).r;
	if (sc_use_full_projection_matrix) {
		vec4 pos = vec4((2.0 * vec2(screen_pos) / vec2(scene_data.screen_size)) - 1.0, depth, 1.0);
		pos = scene_data.inv_projection[params.view_index] * pos;
		return pos.xyz / pos.w;
	}
	vec3 pos;
	pos.z = depth * 2.0 - 1.0;
	if (params.orthogonal) {
		pos.z = -(pos.z * (params.z_far - params.z_near) - (params.z_far + params.z_near)) / 2.0;
	} else {
		pos.z = 2.0 * params.z_near * params.z_far / (params.z_far + params.z_near + pos.z * (params.z_far - params.z_near));
	}
	pos.z = -pos.z;
	pos.xy = vec2(screen_pos) * params.proj_info.xy + params.proj_info.zw;
	if (!params.orthogonal) {
		pos.xy *= pos.z;
	}
	pos.y = -pos.y;
	return pos;
}

// Never true (Godot's view index is 0 or 1): keeps every binding in the compiled shader so the layout matches.
void keep_bindings(ivec2 pos) {
	if (params.view_index == 0xFFFFFFFFu) {
		vec4 k = texture(sampler3D(sdf_cascades[0], linear_sampler), vec3(0.0)) + texture(sampler3D(light_cascades[0], linear_sampler), vec3(0.0)) +
				texture(sampler3D(aniso0_cascades[0], linear_sampler), vec3(0.0)) + texture(sampler3D(aniso1_cascades[0], linear_sampler), vec3(0.0)) +
				texture(sampler3D(occlusion_texture, linear_sampler_with_mipmaps), vec3(0.0)) + texture(sampler2DArray(lightprobe_texture, linear_sampler), vec3(0.0)) +
				texture(sampler2D(normal_roughness_buffer, linear_sampler), vec2(0.0)) + vec4(texelFetch(usampler2D(voxel_gi_buffer, linear_sampler), ivec2(0), 0)) +
				vec4(sdfgi.grid_size, sdfgi.energy) + voxel_gi_instances.data[0].xform[0] + texture(sampler3D(voxel_gi_textures[0], linear_sampler), vec3(0.0)) + scene_data.eye_offset[0] @VRS_USE@;
		imageStore(reflection_buffer, pos, k);
	}
}

void main() {
	ivec2 pos = ivec2(gl_GlobalInvocationID.xy);
	if (sc_half_res) {
		pos <<= 1;
	}
	if (any(greaterThanEqual(pos, scene_data.screen_size))) {
		return;
	}
	keep_bindings(pos);
	// Nothing else: the module's PhysXGIEffect already wrote this frame's GI into these buffers, before the opaque
	// pass; this step only has to leave them alone.
}
)";

Vector<RD::PipelineSpecializationConstant> specialization(int p_variation) {
	Vector<RD::PipelineSpecializationConstant> constants;
	for (int i = 0; i < 3; i++) {
		RD::PipelineSpecializationConstant sc;
		sc.type = RD::PIPELINE_SPECIALIZATION_CONSTANT_TYPE_BOOL;
		sc.constant_id = i;
		sc.bool_value = (p_variation & (1 << i)) != 0;
		constants.push_back(sc);
	}
	return constants;
}

} // namespace

// On the render thread.
void PXTGI3D::_install() {
	RendererSceneRenderRD *scene_render = RendererSceneRenderRD::get_singleton();
	RenderingDevice *rd = RenderingDevice::get_singleton();
	ERR_FAIL_COND(scene_render == nullptr || rd == nullptr);
	RendererRD::GI *gi = scene_render->get_gi();
	if (hook_shader.is_null()) {
		const bool vrs = scene_render->is_vrs_supported();
		String source = String(HOOK_SHADER)
								.replace("@VRS@", vrs ? "layout(r8ui, set = 0, binding = 19) uniform restrict readonly uimage2D vrs_buffer;" : "")
								.replace("@VRS_USE@", vrs ? "+ vec4(imageLoad(vrs_buffer, ivec2(0)))" : "");
		Ref<RDShaderFile> file;
		file.instantiate();
		ERR_FAIL_COND_MSG(physx_parse_shader(file, source) != OK, "PXTGI3D: the hook shader failed to parse.");
		Ref<RDShaderSPIRV> spirv = file->get_spirv();
		ERR_FAIL_COND(spirv.is_null());
		const String err = spirv->get_stage_compile_error(RD::SHADER_STAGE_COMPUTE);
		ERR_FAIL_COND_MSG(!err.is_empty(), "PXTGI3D: " + err);
		hook_shader = rd->shader_create_from_spirv(file->get_spirv_stages());
		ERR_FAIL_COND(hook_shader.is_null());
	}
	for (int v = 0; v < RendererRD::GI::SHADER_SPECIALIZATION_VARIATIONS; v++) {
		for (int mode : { RendererRD::GI::MODE_SDFGI, RendererRD::GI::MODE_COMBINED, RendererRD::GI::MODE_COMBINED_WITHOUT_SAMPLER }) {
			gi->pipelines[v][mode].create_compute_pipeline(hook_shader, specialization(v));
		}
	}
	print_verbose("PXTGI3D: GI step hooked.");
}

// On the render thread: Godot's own pipelines back, exactly as GI::init builds them.
void PXTGI3D::_uninstall() {
	RendererSceneRenderRD *scene_render = RendererSceneRenderRD::get_singleton();
	if (scene_render == nullptr) {
		return;
	}
	RendererRD::GI *gi = scene_render->get_gi();
	const int variant_base = scene_render->is_vrs_supported() ? RendererRD::GI::MODE_MAX : 0;
	for (int v = 0; v < RendererRD::GI::SHADER_SPECIALIZATION_VARIATIONS; v++) {
		for (int mode : { RendererRD::GI::MODE_SDFGI, RendererRD::GI::MODE_COMBINED, RendererRD::GI::MODE_COMBINED_WITHOUT_SAMPLER }) {
			gi->pipelines[v][mode].create_compute_pipeline(gi->shader.version_get_shader(gi->shader_version, variant_base + mode), specialization(v));
		}
	}
	print_verbose("PXTGI3D: GI step restored.");
}

// At shutdown: the do-nothing shader (Godot's own GI step is back by then).
void PXTGI3D::free_shared() {
	godot_physx_run_on_render_thread([]() {
		RenderingDevice *rd = RenderingDevice::get_singleton();
		if (hook_shader.is_valid() && rd) {
			rd->free_rid(hook_shader);
		}
		hook_shader = RID();
	});
}

void PXTGI3D::_attach() {
	if (attached_world.is_valid() || !is_inside_world()) {
		return;
	}
	World3D *world = get_world_3d().ptr();
	if (world == nullptr) {
		return;
	}
	PhysXGIEffect::attach_world(world);
	attached_world = world->get_instance_id();
}

// In the world and visible: deliver the GI (the first such node hooks Godot's GI step).
void PXTGI3D::_activate() {
	if (active) {
		return;
	}
	active = true;
	_attach();
	if (users++ == 0) {
		RenderingServer::get_singleton()->environment_set_sdfgi_ray_count(RSE::ENV_SDFGI_RAY_COUNT_4);
		RenderingServer::get_singleton()->environment_set_sdfgi_frames_to_update_light(RSE::ENV_SDFGI_UPDATE_LIGHT_IN_16_FRAMES);
		RenderingServer::get_singleton()->call_on_render_thread(callable_mp_static(&PXTGI3D::_install));
	}
	// What's tracked is found by one walk on the first update, then kept up to date from the tree's signals.
	tracked_root = ObjectID();
	get_tree()->connect("node_added", callable_mp(this, &PXTGI3D::_node_added));
	get_tree()->connect("node_removed", callable_mp(this, &PXTGI3D::_node_removed));
	set_process_internal(true);
	set_physics_process_internal(true);
}

// Out of the world or hidden: Godot's own GI back (the last such node restores its GI step).
void PXTGI3D::_deactivate() {
	if (!active) {
		return;
	}
	active = false;
	_clear_debug();
	set_process_internal(false);
	set_physics_process_internal(false);
	moved_poses.clear();
	get_tree()->disconnect("node_added", callable_mp(this, &PXTGI3D::_node_added));
	get_tree()->disconnect("node_removed", callable_mp(this, &PXTGI3D::_node_removed));
	tracked.clear();
	looks.clear();
	tracked_root = ObjectID();
	_detach();
	if (--users == 0) {
		RenderingServer::get_singleton()->call_on_render_thread(callable_mp_static(&PXTGI3D::_uninstall));
		// SDFGI's probe ray count and light update rate are global: the project's own back (as Godot reads them at
		// start), or a scene using SDFGI after PXTGI would keep the cheapest ones set above.
		RenderingServer::get_singleton()->environment_set_sdfgi_ray_count(RSE::EnvironmentSDFGIRayCount(CLAMP(int(GLOBAL_GET("rendering/global_illumination/sdfgi/probe_ray_count")), 0, int(RSE::ENV_SDFGI_RAY_COUNT_MAX) - 1)));
		RenderingServer::get_singleton()->environment_set_sdfgi_frames_to_update_light(RSE::EnvironmentSDFGIFramesToUpdateLight(CLAMP(int(GLOBAL_GET("rendering/global_illumination/sdfgi/frames_to_update_lights")), 0, int(RSE::ENV_SDFGI_UPDATE_LIGHT_MAX) - 1)));
	}
}

void PXTGI3D::_detach() {
	PhysXGIEffect::remove_settings(get_instance_id());
	// The environment's own SDFGI settings back (setting a property re-sends them all).
	if (environment.is_valid()) {
		environment->set_sdfgi_enabled(environment->is_sdfgi_enabled());
		environment.unref();
	}
	if (attached_world.is_valid()) {
		PhysXGIEffect::detach_world(attached_world);
		attached_world = ObjectID();
	}
}

namespace {

// A surface that stops less of the light than this is see-through: the GI's rays pass it.
constexpr float SEE_THROUGH_OPACITY = 0.5f;

// Textures' average colors, worked out once each (forgotten whenever the GI walks the scene again, so the map
// doesn't keep growing with textures long gone).
HashMap<ObjectID, Color> texture_averages;

// A texture's average color (linear): a masked emission's overall glow.
Color texture_average(const Ref<Texture2D> &p_texture) {
	HashMap<ObjectID, Color> &known = texture_averages;
	if (const Color *c = known.getptr(p_texture->get_instance_id())) {
		return *c;
	}
	Color average(1, 1, 1);
	Ref<Image> image = p_texture->get_image();
	if (image.is_valid() && !image->is_empty()) {
		image = image->duplicate();
		if (image->is_compressed()) {
			image->decompress();
		}
		const int w = image->get_width();
		const int h = image->get_height();
		Color sum(0, 0, 0, 0);
		int n = 0;
		for (int y = 0; y < 32; y++) {
			for (int x = 0; x < 32; x++) {
				sum += image->get_pixel((x * 2 + 1) * w / 64, (y * 2 + 1) * h / 64).srgb_to_linear();
				n++;
			}
		}
		average = sum / float(n);
	}
	known.insert(p_texture->get_instance_id(), average);
	return average;
}

// The metadata names, made once: a StringName from a string looks the name up in the global table each time, and the
// looks are read again a slice every frame.
const StringName &meta_traced() {
	static const StringName name = "pxtgi_traced";
	return name;
}

// Whether a mesh asked to be traced as its triangles: a skinned one with "pxtgi_traced" in its metadata, true (about
// 3000 triangles) or the number of triangles to trace it with.
bool wants_traced(const MeshInstance3D *p_mesh) {
	return p_mesh->has_meta(meta_traced()) && bool(p_mesh->get_meta(meta_traced())) && p_mesh->get_mesh().is_valid() && p_mesh->get_skin_reference().is_valid();
}

int traced_budget(const MeshInstance3D *p_mesh) {
	const Variant value = p_mesh->get_meta(meta_traced(), true);
	return value.get_type() == Variant::INT && int(value) > 1 ? int(value) : 3000;
}

const StringName &meta_albedo() {
	static const StringName name = "pxtgi_albedo";
	return name;
}

const StringName &meta_emission() {
	static const StringName name = "pxtgi_emission";
	return name;
}

// The light a material gives off (linear; emission times its energy, in the units Godot adds it to the frame; an
// emission texture by its average). A material Godot can't read the glow of (a ShaderMaterial) can say it with a
// "pxtgi_emission" Color in its metadata.
Color material_glow(const Ref<Material> &p_material) {
	if (p_material.is_null()) {
		return Color(0, 0, 0);
	}
	if (p_material->has_meta(meta_emission())) {
		Color glow = Color(p_material->get_meta(meta_emission())).srgb_to_linear();
		glow.a = 1.0f;
		return glow;
	}
	Ref<BaseMaterial3D> material = p_material;
	if (material.is_null() || !material->get_feature(BaseMaterial3D::FEATURE_EMISSION)) {
		return Color(0, 0, 0);
	}
	const Color base = material->get_emission().srgb_to_linear();
	Ref<Texture2D> texture = material->get_texture(BaseMaterial3D::TEXTURE_EMISSION);
	Color glow = base;
	if (texture.is_valid()) {
		const Color average = texture_average(texture);
		glow = material->get_emission_operator() == BaseMaterial3D::EMISSION_OP_ADD ? base + average : base * average;
	}
	glow.a = 1.0f;
	// With physical light units Godot also scales it by the material's intensity in nits.
	const bool physical = GLOBAL_GET_CACHED(bool, "rendering/lights_and_shadows/use_physical_light_units");
	return glow * material->get_emission_energy_multiplier() * (physical ? material->get_emission_intensity() : 1.0f);
}

// A light's color times its strength, in the trace's units: Godot's light energy over pi (Godot scales a light by pi
// without physical light units). With them, Godot scales it by its intensity instead: lux for the sun, lumens over 4 pi
// for an omni light and over pi for a spot.
Color light_strength(const Light3D *p_light) {
	Color color = p_light->get_color().srgb_to_linear();
	float strength = p_light->get_param(Light3D::PARAM_ENERGY);
	if (GLOBAL_GET_CACHED(bool, "rendering/lights_and_shadows/use_physical_light_units")) {
		const float intensity = p_light->get_param(Light3D::PARAM_INTENSITY);
		if (Object::cast_to<DirectionalLight3D>(p_light)) {
			strength *= intensity / Math::PI;
		} else if (Object::cast_to<OmniLight3D>(p_light)) {
			strength *= intensity / (4.0f * Math::PI * Math::PI);
		} else {
			strength *= intensity / (Math::PI * Math::PI);
		}
		// Their temperature colors them as well, on top of the light's own color.
		color *= p_light->get_correlated_color().srgb_to_linear();
	}
	return color * strength;
}

// The material a mesh's surface is drawn with, as MeshInstance3D::get_active_material() gives it but without its error
// when the mesh has gained surfaces the MeshInstance3D hasn't caught up with yet (a mesh being reloaded in the editor).
Ref<Material> surface_material(const MeshInstance3D *p_mesh, int p_surface) {
	if (p_mesh->get_material_override().is_valid()) {
		return p_mesh->get_material_override();
	}
	if (p_surface < p_mesh->get_surface_override_material_count() && p_mesh->get_surface_override_material(p_surface).is_valid()) {
		return p_mesh->get_surface_override_material(p_surface);
	}
	const Ref<Mesh> mesh = p_mesh->get_mesh();
	return mesh.is_valid() && p_surface < mesh->get_surface_count() ? mesh->surface_get_material(p_surface) : Ref<Material>();
}

// The area of each of a mesh's surfaces, worked out once each (reading a mesh's triangles back is slow; forgotten
// whenever the GI walks the scene again, like the texture averages).
HashMap<ObjectID, Vector<float>> surface_areas;

const Vector<float> &mesh_surface_areas(const Ref<Mesh> &p_mesh) {
	if (const Vector<float> *areas = surface_areas.getptr(p_mesh->get_instance_id())) {
		if (areas->size() == p_mesh->get_surface_count()) {
			return *areas;
		}
	}
	Vector<float> areas;
	for (int s = 0; s < p_mesh->get_surface_count(); s++) {
		float area = 0.0f;
		if (p_mesh->surface_get_primitive_type(s) == Mesh::PRIMITIVE_TRIANGLES) {
			const Array arrays = p_mesh->surface_get_arrays(s);
			const PackedVector3Array vertices = arrays[Mesh::ARRAY_VERTEX];
			const PackedInt32Array indices = arrays[Mesh::ARRAY_INDEX];
			const Vector3 *v = vertices.ptr();
			const int n = vertices.size();
			if (indices.is_empty()) {
				for (int i = 0; i + 2 < n; i += 3) {
					area += (v[i + 1] - v[i]).cross(v[i + 2] - v[i]).length();
				}
			} else {
				const int *idx = indices.ptr();
				for (int i = 0; i + 2 < indices.size(); i += 3) {
					if (idx[i] < n && idx[i + 1] < n && idx[i + 2] < n) {
						area += (v[idx[i + 1]] - v[idx[i]]).cross(v[idx[i + 2]] - v[idx[i]]).length();
					}
				}
			}
		}
		areas.push_back(area * 0.5f);
	}
	return surface_areas.insert(p_mesh->get_instance_id(), areas)->value;
}

// Where a mesh's surface gives off light, when it glows: the boxes around its separate parts (a string of bulbs: a box
// each, not one the length of the string).
struct GlowBox {
	AABB box;
	float area = 0.0f; // its triangles'
	Vector3 facing; // their mean normal, weighted by area: its length says how much of it faces that way

	float box_area() const {
		return 2.0f * (box.size.x * box.size.y + box.size.y * box.size.z + box.size.z * box.size.x);
	}
	// How bright the box is against the surface itself, so that it gives off as much light as what glows inside it: 1
	// for what fills at least half of it (a panel, a tube, a bulb), less for a few bulbs in a large box.
	float strength() const {
		const float half = 0.5f * box_area();
		return area > 0.0f && half > 0.0f ? MIN(area / half, 1.0f) : 1.0f;
	}
};

struct GlowSurface {
	int vertices = -1; // the surface's counts when it was read: others mean it was edited
	int indices = -1;
	GlowBox whole;
	LocalVector<GlowBox> parts; // empty: one box fits it
};

// The glowing surfaces read so far, by mesh and surface (forgotten with the surface areas).
HashMap<ObjectID, HashMap<int, GlowSurface>> glow_surfaces;

constexpr int MAX_GLOW_PARTS = 16; // a surface

// Reads a surface's triangles and boxes its glow: the box with the most empty space is cut in two where that leaves the
// least box, until each is at least half filled or there are MAX_GLOW_PARTS.
void build_glow(const Ref<Mesh> &p_mesh, int p_surface, GlowSurface &r_glow) {
	const Array arrays = p_mesh->surface_get_arrays(p_surface);
	const PackedVector3Array vertices = arrays[Mesh::ARRAY_VERTEX];
	const PackedVector3Array normals = arrays[Mesh::ARRAY_NORMAL];
	const PackedInt32Array indices = arrays[Mesh::ARRAY_INDEX];
	const int count = vertices.size();
	if (count == 0) {
		return;
	}
	const Vector3 *v = vertices.ptr();
	r_glow.whole.box.position = v[0];
	for (int i = 1; i < count; i++) {
		r_glow.whole.box.expand_to(v[i]);
	}
	if (p_mesh->surface_get_primitive_type(p_surface) != Mesh::PRIMITIVE_TRIANGLES) {
		return;
	}
	struct Triangle {
		AABB box;
		Vector3 center;
		Vector3 facing; // times its area
		float area;
	};
	LocalVector<Triangle> triangles;
	const int corners = indices.is_empty() ? count : indices.size();
	const int *index = indices.ptr();
	for (int t = 0; t + 2 < corners; t += 3) {
		const int a = index ? index[t] : t;
		const int b = index ? index[t + 1] : t + 1;
		const int c = index ? index[t + 2] : t + 2;
		if (a >= count || b >= count || c >= count) {
			continue;
		}
		Triangle triangle;
		triangle.area = (v[b] - v[a]).cross(v[c] - v[a]).length() * 0.5f;
		if (triangle.area <= 0.0f) {
			continue;
		}
		triangle.box.position = v[a];
		triangle.box.expand_to(v[b]);
		triangle.box.expand_to(v[c]);
		triangle.center = triangle.box.get_center();
		if (normals.size() == count) {
			triangle.facing = (normals[a] + normals[b] + normals[c]).normalized() * triangle.area;
		}
		triangles.push_back(triangle);
	}
	if (triangles.is_empty()) {
		return;
	}
	struct Range {
		GlowBox glow;
		uint32_t from;
		uint32_t to;
		bool done = false; // can't be cut
	};
	auto measure = [&](Range &r_range) {
		r_range.glow = GlowBox();
		r_range.glow.box = triangles[r_range.from].box;
		for (uint32_t i = r_range.from; i < r_range.to; i++) {
			r_range.glow.box.merge_with(triangles[i].box);
			r_range.glow.area += triangles[i].area;
			r_range.glow.facing += triangles[i].facing;
		}
		r_range.glow.facing /= r_range.glow.area;
	};
	LocalVector<Range> ranges;
	Range all;
	all.from = 0;
	all.to = triangles.size();
	measure(all);
	r_glow.whole.area = all.glow.area;
	r_glow.whole.facing = all.glow.facing;
	ranges.push_back(all);
	while (ranges.size() < (uint32_t)MAX_GLOW_PARTS) {
		int widest = -1;
		float most_empty = 0.0f;
		for (uint32_t i = 0; i < ranges.size(); i++) {
			const float empty = 0.5f * ranges[i].glow.box_area() - ranges[i].glow.area;
			if (!ranges[i].done && empty > most_empty) {
				most_empty = empty;
				widest = i;
			}
		}
		if (widest < 0) {
			break;
		}
		const Range range = ranges[widest];
		constexpr int BINS = 32;
		float least = FLT_MAX;
		int cut_axis = -1;
		int cut_at = 0;
		for (int axis = 0; axis < 3; axis++) {
			const float low = range.glow.box.position[axis];
			const float size = range.glow.box.size[axis];
			if (size <= 0.0f) {
				continue;
			}
			AABB boxes[BINS];
			bool used[BINS] = {};
			for (uint32_t i = range.from; i < range.to; i++) {
				const int bin = CLAMP(int((triangles[i].center[axis] - low) / size * BINS), 0, BINS - 1);
				boxes[bin] = used[bin] ? boxes[bin].merge(triangles[i].box) : triangles[i].box;
				used[bin] = true;
			}
			// The box areas of everything above each cut, then those below it.
			float above[BINS];
			GlowBox side;
			bool any = false;
			for (int bin = BINS - 1; bin > 0; bin--) {
				if (used[bin]) {
					side.box = any ? side.box.merge(boxes[bin]) : boxes[bin];
					any = true;
				}
				above[bin] = any ? side.box_area() : -1.0f;
			}
			any = false;
			for (int bin = 1; bin < BINS; bin++) {
				if (used[bin - 1]) {
					side.box = any ? side.box.merge(boxes[bin - 1]) : boxes[bin - 1];
					any = true;
				}
				if (any && above[bin] >= 0.0f && side.box_area() + above[bin] < least) {
					least = side.box_area() + above[bin];
					cut_axis = axis;
					cut_at = bin;
				}
			}
		}
		if (cut_axis < 0) {
			ranges[widest].done = true;
			continue;
		}
		const float low = range.glow.box.position[cut_axis];
		const float size = range.glow.box.size[cut_axis];
		uint32_t middle = range.from;
		for (uint32_t i = range.from; i < range.to; i++) {
			if (CLAMP(int((triangles[i].center[cut_axis] - low) / size * BINS), 0, BINS - 1) < cut_at) {
				SWAP(triangles[i], triangles[middle]);
				middle++;
			}
		}
		Range below;
		below.from = range.from;
		below.to = middle;
		measure(below);
		Range rest;
		rest.from = middle;
		rest.to = range.to;
		measure(rest);
		ranges[widest] = below;
		ranges.push_back(rest);
	}
	// Only worth more boxes when they fit it clearly better than one (a coarse ball's don't).
	float total = 0.0f;
	for (const Range &range : ranges) {
		total += range.glow.box_area();
	}
	if (ranges.size() > 1 && total < 0.7f * r_glow.whole.box_area()) {
		for (const Range &range : ranges) {
			r_glow.parts.push_back(range.glow);
		}
	}
}

const GlowSurface &glow_surface(const Ref<Mesh> &p_mesh, int p_surface) {
	HashMap<int, GlowSurface> &surfaces = glow_surfaces[p_mesh->get_instance_id()];
	const int vertices = p_mesh->surface_get_array_len(p_surface);
	const int indices = p_mesh->surface_get_array_index_len(p_surface);
	GlowSurface *known = surfaces.getptr(p_surface);
	if (known == nullptr || known->vertices != vertices || known->indices != indices) {
		GlowSurface fresh;
		fresh.vertices = vertices;
		fresh.indices = indices;
		build_glow(p_mesh, p_surface, fresh);
		known = &surfaces.insert(p_surface, fresh)->value;
	}
	return *known;
}

// How much of the light a surface stops: 1 unless it's drawn see-through, then its albedo's alpha (its texture's average
// included). A "pxtgi_albedo" tag's alpha says it for a material Godot can't read (a ShaderMaterial's glass). Cut-out
// surfaces (alpha scissor or hash: leaves, fences) count as solid.
float material_opacity(const Ref<Material> &p_material) {
	if (p_material.is_null()) {
		return 1.0f;
	}
	const float tag = p_material->has_meta(meta_albedo()) ? Color(p_material->get_meta(meta_albedo())).a : 1.0f;
	const Ref<BaseMaterial3D> base = p_material;
	if (base.is_null()) {
		return tag;
	}
	const BaseMaterial3D::BlendMode blend = base->get_blend_mode();
	if (blend == BaseMaterial3D::BLEND_MODE_ADD || blend == BaseMaterial3D::BLEND_MODE_SUB || blend == BaseMaterial3D::BLEND_MODE_MUL) {
		return 0.0f; // only changes what is behind it
	}
	const BaseMaterial3D::Transparency transparency = base->get_transparency();
	if (transparency != BaseMaterial3D::TRANSPARENCY_ALPHA && transparency != BaseMaterial3D::TRANSPARENCY_ALPHA_DEPTH_PRE_PASS) {
		return tag;
	}
	float opacity = tag * base->get_albedo().a;
	const Ref<Texture2D> texture = base->get_texture(BaseMaterial3D::TEXTURE_ALBEDO);
	if (opacity >= SEE_THROUGH_OPACITY && texture.is_valid()) {
		opacity *= texture_average(texture).a;
	}
	return opacity;
}

// A mesh's opacity: its surfaces' (material_opacity) averaged by their areas, so a pane in a thin frame is see-through.
float mesh_opacity(const MeshInstance3D *p_mesh) {
	const Ref<Mesh> mesh = p_mesh->get_mesh();
	const int surfaces = mesh.is_valid() ? mesh->get_surface_count() : 0;
	if (surfaces <= 1) {
		return material_opacity(surface_material(p_mesh, 0));
	}
	LocalVector<float> opacities;
	bool solid = true;
	for (int i = 0; i < surfaces; i++) {
		opacities.push_back(material_opacity(surface_material(p_mesh, i)));
		solid = solid && opacities[i] >= 1.0f;
	}
	if (solid) {
		return 1.0f; // no need of the areas
	}
	const Vector<float> &areas = mesh_surface_areas(mesh);
	float sum = 0.0f;
	float area_sum = 0.0f;
	for (int i = 0; i < surfaces; i++) {
		sum += opacities[i] * areas[i];
		area_sum += areas[i];
	}
	return area_sum > 0.0f ? sum / area_sum : 1.0f;
}

// A mesh's albedo (the colors of the surfaces Godot can read the color of, or that say it with a "pxtgi_albedo"
// Color in their metadata, averaged by their areas: a wall's thin trim colors it only as much as it covers) and the
// light it gives off (its brightest surface: a lamp's housing and bulb are often one mesh). A "pxtgi_emission" Color
// in the MeshInstance3D's own metadata stands for the whole mesh. The albedo's alpha is the mesh's opacity.
void mesh_look(MeshInstance3D *p_mesh, Color &r_albedo, Color &r_emission) {
	r_albedo = Color(0.5, 0.5, 0.5);
	r_emission = Color(0, 0, 0);
	const Ref<Mesh> mesh = p_mesh->get_mesh();
	const int surfaces = mesh.is_valid() ? mesh->get_surface_count() : 0;
	Color albedo_sum(0, 0, 0, 0);
	float area_sum = 0.0f;
	Color first_albedo;
	bool have_albedo = false;
	for (int i = 0; i < MAX(surfaces, 1); i++) {
		const Ref<Material> material = surface_material(p_mesh, i);
		const Ref<BaseMaterial3D> base = material;
		bool known = true;
		Color albedo;
		if (material.is_valid() && material->has_meta(meta_albedo())) {
			albedo = Color(material->get_meta(meta_albedo())).srgb_to_linear();
		} else if (base.is_valid()) {
			albedo = base->get_albedo().srgb_to_linear();
		} else {
			known = false;
		}
		if (known) {
			if (!have_albedo) {
				first_albedo = albedo;
				have_albedo = true;
			}
			// A mesh of one surface needs no areas.
			const float area = surfaces > 1 ? mesh_surface_areas(mesh)[i] : 1.0f;
			albedo_sum += albedo * area;
			area_sum += area;
		}
		const Color glow = material_glow(material);
		if (glow.get_luminance() > r_emission.get_luminance()) {
			r_emission = glow;
		}
	}
	if (area_sum > 0.0f) {
		r_albedo = albedo_sum / area_sum;
	} else if (have_albedo) {
		r_albedo = first_albedo; // surfaces with no triangles to measure
	}
	r_albedo.a = mesh_opacity(p_mesh);
	if (p_mesh->has_meta(meta_emission())) {
		r_emission = Color(p_mesh->get_meta(meta_emission())).srgb_to_linear();
		r_emission.a = 1.0f;
	}
}

// A mesh's glowing surface (the brightest, as its look takes); -1 when none glows or the glow is given in metadata on the
// MeshInstance3D.
int glowing_surface(const MeshInstance3D *p_mesh) {
	const Ref<Mesh> mesh = p_mesh->get_mesh();
	if (mesh.is_null() || p_mesh->has_meta(meta_emission())) {
		return -1;
	}
	int surface = -1;
	float brightest = 0.0f;
	for (int i = 0; i < mesh->get_surface_count(); i++) {
		const float glow = material_glow(surface_material(p_mesh, i)).get_luminance();
		if (glow > brightest) {
			brightest = glow;
			surface = i;
		}
	}
	return surface;
}

// Whether a mesh's glow is spread over separate parts worth a box each: not those of a lamp under half a meter.
bool glow_in_parts(const MeshInstance3D *p_mesh, const GlowSurface &p_glow) {
	return !p_glow.parts.is_empty() && p_mesh->get_global_transform().xform(p_glow.whole.box).get_longest_axis_size() > 0.5f;
}

// The first MeshInstance3D among p_node's children.
MeshInstance3D *first_mesh_child(const Node *p_node) {
	for (int i = 0; i < p_node->get_child_count(); i++) {
		if (MeshInstance3D *mesh = Object::cast_to<MeshInstance3D>(p_node->get_child(i))) {
			return mesh;
		}
	}
	return nullptr;
}

// The mesh a body belongs to: the first mesh under it, else the mesh it sits under (a model with its collision body as
// a child), else the first mesh beside it (in a group of up to 8), else none.
MeshInstance3D *body_mesh(Node *p_body) {
	MeshInstance3D *mesh = first_mesh_child(p_body);
	if (mesh == nullptr) {
		mesh = Object::cast_to<MeshInstance3D>(p_body->get_parent());
	}
	// A mesh beside it only in a small group (a model node holding its mesh and its body), not among the thousands of
	// bodies a spawner keeps under one node.
	if (mesh == nullptr && p_body->get_parent() && p_body->get_parent()->get_child_count() <= 8) {
		mesh = first_mesh_child(p_body->get_parent());
	}
	return mesh;
}

// Whether body p_node has a collision shape that is traced (not a trigger volume, not hidden or disabled).
bool body_has_traced_shape(const Node *p_node) {
	if (!Object::cast_to<CollisionObject3D>(p_node) || Object::cast_to<Area3D>(p_node)) {
		return false;
	}
	for (int i = 0; i < p_node->get_child_count(); i++) {
		const CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(p_node->get_child(i));
		if (cs != nullptr && !cs->is_disabled() && cs->is_visible_in_tree() && cs->get_shape().is_valid()) {
			return true;
		}
	}
	return false;
}

// Whether a mesh has its own collision: a body under it, or one beside it that takes it as its mesh (body_mesh). Its
// shapes then block the light and carry its glow, so it needs no box of its own, which would shadow by its bounds.
bool mesh_has_collision(MeshInstance3D *p_mesh) {
	for (int i = 0; i < p_mesh->get_child_count(); i++) {
		if (body_has_traced_shape(p_mesh->get_child(i))) {
			return true;
		}
	}
	Node *parent = p_mesh->get_parent();
	if (parent != nullptr && parent->get_child_count() <= 8) {
		for (int i = 0; i < parent->get_child_count(); i++) {
			Node *sibling = parent->get_child(i);
			if (sibling != p_mesh && body_has_traced_shape(sibling) && body_mesh(sibling) == p_mesh) {
				return true;
			}
		}
	}
	return false;
}

// The visible meshes at p_node and under it (not in another body).
void collect_meshes(Node *p_node, LocalVector<MeshInstance3D *> &r_meshes) {
	MeshInstance3D *mesh = Object::cast_to<MeshInstance3D>(p_node);
	if (mesh != nullptr && mesh->is_visible_in_tree() && mesh->get_mesh().is_valid()) {
		r_meshes.push_back(mesh);
	}
	for (int i = 0; i < p_node->get_child_count(); i++) {
		Node *child = p_node->get_child(i);
		if (!Object::cast_to<CollisionObject3D>(child)) {
			collect_meshes(child, r_meshes);
		}
	}
}

// Everything drawn for a body whose mesh (body_mesh) is p_mesh: the meshes under it, and the mesh it sits under, or
// those beside it in its small group.
LocalVector<MeshInstance3D *> body_meshes(Node *p_body, MeshInstance3D *p_mesh) {
	LocalVector<MeshInstance3D *> meshes;
	collect_meshes(p_body, meshes);
	Node *parent = p_body->get_parent();
	if (p_mesh == parent) {
		if (p_mesh->is_visible_in_tree() && p_mesh->get_mesh().is_valid()) {
			meshes.push_back(p_mesh);
		}
	} else if (p_mesh->get_parent() == parent) {
		for (int i = 0; i < parent->get_child_count(); i++) {
			if (Object::cast_to<MeshInstance3D>(parent->get_child(i))) {
				collect_meshes(parent->get_child(i), meshes);
			}
		}
	}
	return meshes;
}

// A see-through surface of a mesh drawn for a body.
struct GlassSurface {
	MeshInstance3D *mesh;
	int surface;
};

// The see-through surfaces drawn for a body (a door's pane), but not those that glow: their shape is where their light
// comes from. None for a body whose own tag says it's see-through as a whole.
LocalVector<GlassSurface> body_glass(Node *p_body) {
	LocalVector<GlassSurface> glass;
	MeshInstance3D *mesh = body_mesh(p_body);
	if (mesh == nullptr || (p_body->has_meta(meta_albedo()) && Color(p_body->get_meta(meta_albedo())).a < SEE_THROUGH_OPACITY)) {
		return glass;
	}
	for (MeshInstance3D *drawn : body_meshes(p_body, mesh)) {
		if (drawn->has_meta(meta_emission())) {
			continue;
		}
		for (int i = 0; i < drawn->get_mesh()->get_surface_count(); i++) {
			const Ref<Material> material = surface_material(drawn, i);
			if (material_opacity(material) < SEE_THROUGH_OPACITY && material_glow(material).get_luminance() <= 0.0f) {
				glass.push_back({ drawn, i });
			}
		}
	}
	return glass;
}

// Which surfaces they are, to tell when one turns solid or clear (0: none).
uint32_t glass_signature(const LocalVector<GlassSurface> &p_glass) {
	uint32_t signature = 0;
	for (const GlassSurface &g : p_glass) {
		signature = hash_murmur3_one_64(uint64_t(g.mesh->get_instance_id()), signature);
		signature = hash_murmur3_one_64(uint64_t(g.mesh->get_mesh()->get_instance_id()), signature);
		signature = hash_murmur3_one_32(g.surface, signature);
	}
	return signature;
}

// Takes out of a collision mesh's triangles (in the frame p_to_shape takes the world to) those lying on glass: where
// a triangle's middle and a point near each corner are all within a millimeter of a see-through surface. The collision
// is usually made from the drawn mesh; one much simpler than it (one face across a frame and its pane) stays whole.
void cut_glass(Vector<Vector3> &r_corners, const LocalVector<GlassSurface> &p_glass, const Transform3D &p_to_shape) {
	Vector<Vector3> faces;
	for (const GlassSurface &g : p_glass) {
		const Ref<Mesh> mesh = g.mesh->get_mesh();
		if (mesh->surface_get_primitive_type(g.surface) != Mesh::PRIMITIVE_TRIANGLES) {
			continue;
		}
		const Transform3D to_shape = p_to_shape * g.mesh->get_global_transform();
		const Array arrays = mesh->surface_get_arrays(g.surface);
		const PackedVector3Array vertices = arrays[Mesh::ARRAY_VERTEX];
		const PackedInt32Array indices = arrays[Mesh::ARRAY_INDEX];
		const int count = indices.is_empty() ? vertices.size() : indices.size();
		for (int i = 0; i + 2 < count; i += 3) {
			Vector3 v[3];
			bool valid = true;
			for (int c = 0; c < 3; c++) {
				const int at = indices.is_empty() ? i + c : indices[i + c];
				valid = valid && at >= 0 && at < vertices.size();
				v[c] = valid ? to_shape.xform(vertices[at]) : Vector3();
			}
			if (valid) {
				faces.push_back(v[0]);
				faces.push_back(v[1]);
				faces.push_back(v[2]);
			}
		}
	}
	if (faces.is_empty()) {
		return;
	}
	Ref<TriangleMesh> glass;
	glass.instantiate();
	glass->create(faces);
	Vector<Vector3> kept;
	kept.reserve(r_corners.size());
	for (int i = 0; i + 2 < r_corners.size(); i += 3) {
		const Vector3 v[3] = { r_corners[i], r_corners[i + 1], r_corners[i + 2] };
		const Vector3 middle = (v[0] + v[1] + v[2]) / 3.0f;
		const Vector3 reach = (v[1] - v[0]).cross(v[2] - v[0]).normalized() * 0.001f;
		bool on_glass = reach != Vector3();
		for (int c = 0; c < 4 && on_glass; c++) {
			const Vector3 at = c == 3 ? middle : v[c].lerp(middle, 0.1f);
			Vector3 point;
			Vector3 normal;
			on_glass = glass->intersect_segment(at - reach, at + reach, point, normal);
		}
		if (!on_glass) {
			kept.push_back(v[0]);
			kept.push_back(v[1]);
			kept.push_back(v[2]);
		}
	}
	r_corners = kept;
}

// Whether light passes a body or mesh of this look: it's see-through, and doesn't glow (a glowing pane is kept, as its
// shape is where its light comes from).
bool lets_light_through(const Pair<Color, Color> &p_look) {
	return p_look.first.a < SEE_THROUGH_OPACITY && p_look.second.get_luminance() <= 0.0f;
}

// The look of the mesh a body belongs to (body_mesh), else a neutral gray. A "pxtgi_albedo" or "pxtgi_emission" Color
// in the body's own metadata says it outright. The albedo's alpha is the body's opacity: see-through only if everything
// drawn for it is (a car isn't, though its first mesh may be its windscreen).
void body_look(Node *p_body, Color &r_albedo, Color &r_emission) {
	r_albedo = Color(0.5, 0.5, 0.5);
	r_emission = Color(0, 0, 0);
	MeshInstance3D *mesh = body_mesh(p_body);
	if (mesh) {
		mesh_look(mesh, r_albedo, r_emission);
		if (r_albedo.a < SEE_THROUGH_OPACITY) {
			for (const MeshInstance3D *drawn : body_meshes(p_body, mesh)) {
				if (mesh_opacity(drawn) >= SEE_THROUGH_OPACITY) {
					r_albedo.a = 1.0f;
					break;
				}
			}
		}
	}
	if (p_body->has_meta(meta_albedo())) {
		const float opacity = r_albedo.a;
		r_albedo = Color(p_body->get_meta(meta_albedo())).srgb_to_linear();
		r_albedo.a *= opacity;
	}
	if (p_body->has_meta(meta_emission())) {
		r_emission = Color(p_body->get_meta(meta_emission())).srgb_to_linear();
		r_emission.a = 1.0f;
	}
}

// Whether the GI keeps track of a node: a light (which ones it uses is chosen each frame, as lights are often hidden
// and shown rather than added and removed), a reflection probe, a collision shape of a body (an Area3D's are trigger
// volumes, not surfaces: they neither block nor bounce light) or a mesh outside any body (which gives off light as its
// bounding box when it's emissive).
bool is_tracked(const Node *p_node) {
	if (Object::cast_to<Light3D>(p_node) || Object::cast_to<ReflectionProbe>(p_node)) {
		return true;
	}
	if (Object::cast_to<CollisionShape3D>(p_node)) {
		return Object::cast_to<CollisionObject3D>(p_node->get_parent()) && !Object::cast_to<Area3D>(p_node->get_parent());
	}
	return Object::cast_to<MeshInstance3D>(p_node) && !Object::cast_to<CollisionObject3D>(p_node->get_parent());
}

// Whether a node is drawn in this world (a SubViewport with a world of its own holds another scene).
bool in_world(const Node *p_node, const World3D *p_world) {
	const Viewport *vp = Object::cast_to<Viewport>(p_node) ? Object::cast_to<Viewport>(p_node) : p_node->get_viewport();
	return vp != nullptr && vp->find_world_3d().ptr() == p_world;
}

void collect(Node *p_node, HashSet<ObjectID> &r_tracked, const World3D *p_world, bool p_in_world) {
	if (const Viewport *vp = Object::cast_to<Viewport>(p_node)) {
		p_in_world = vp->find_world_3d().ptr() == p_world;
	}
	if (p_in_world && is_tracked(p_node)) {
		r_tracked.insert(p_node->get_instance_id());
	}
	for (int i = 0; i < p_node->get_child_count(); i++) {
		collect(p_node->get_child(i), r_tracked, p_world, p_in_world);
	}
}

// How much of a light Godot draws for a camera at p_eye: none when hidden, off or out of the tree (one deleted in the
// editor lives on for undo, and still counts as visible), and with distance fade on, fading out past its begin
// distance as Godot's renderer does.
float light_presence(const Light3D *p_light, const Vector3 &p_eye) {
	if (p_light == nullptr || !p_light->is_inside_tree() || !p_light->is_visible_in_tree() || p_light->get_param(Light3D::PARAM_ENERGY) <= 0.0f) {
		return 0.0f;
	}
	if (!p_light->is_distance_fade_enabled()) {
		return 1.0f;
	}
	const float distance = p_light->get_global_position().distance_to(p_eye);
	const float begin = p_light->get_distance_fade_begin();
	if (distance <= begin) {
		return 1.0f;
	}
	return Math::smoothstep(0.0f, 1.0f, 1.0f - (distance - begin) / MAX(float(p_light->get_distance_fade_length()), 0.001f));
}

// Up to p_max of the lights Godot draws, those whose reach (distance less range) comes nearest p_eye first, each with
// how much of it is drawn.
LocalVector<Pair<Light3D *, float>> nearest_lights(const LocalVector<ObjectID> &p_lights, const Vector3 &p_eye, int p_max) {
	LocalVector<Pair<float, Pair<Light3D *, float>>> found;
	for (const ObjectID &id : p_lights) {
		Light3D *light = ObjectDB::get_instance<Light3D>(id);
		const float presence = light_presence(light, p_eye);
		if (presence <= 0.0f) {
			continue;
		}
		const float gap = MAX(light->get_global_position().distance_to(p_eye) - float(light->get_param(Light3D::PARAM_RANGE)), 0.0f);
		found.push_back(Pair<float, Pair<Light3D *, float>>(gap, Pair<Light3D *, float>(light, presence)));
	}
	if (found.size() > uint32_t(p_max)) {
		found.sort_custom<PairSort<float, Pair<Light3D *, float>>>();
		found.resize(p_max);
	}
	LocalVector<Pair<Light3D *, float>> chosen;
	for (const Pair<float, Pair<Light3D *, float>> &f : found) {
		chosen.push_back(f.second);
	}
	return chosen;
}

struct BuildItem {
	AABB bounds;
	Vector3 center;
	int index = 0;
	Vector3 lo; // the bounds' corners, for the SAH binning's plain min / max
	Vector3 hi;
};

// The binned SAH split of p_items[p_from, p_to): 12 bins per axis over the centers, the split that minimizes both
// sides' surface area times shape count; returns the split point (items partitioned), or p_from when the centers all
// fall in one bin.
uint32_t sah_split(LocalVector<BuildItem> &p_items, uint32_t p_from, uint32_t p_to, const AABB &p_centers) {
	constexpr int BINS = 12;
	auto area = [](const float *lo, const float *hi) {
		const float x = hi[0] - lo[0];
		const float y = hi[1] - lo[1];
		const float z = hi[2] - lo[2];
		return 2.0f * (x * y + y * z + z * x);
	};
	const float inf = Math::INF;
	float best_cost = inf;
	int best_axis = -1;
	int best_bin = 0;
	for (int axis = 0; axis < 3; axis++) {
		const float lo = p_centers.position[axis];
		const float extent = p_centers.size[axis];
		if (extent <= 1e-6f) {
			continue;
		}
		const float scale = BINS / extent;
		float bin_lo[BINS][3];
		float bin_hi[BINS][3];
		uint32_t bin_count[BINS] = {};
		for (int b = 0; b < BINS; b++) {
			for (int k = 0; k < 3; k++) {
				bin_lo[b][k] = inf;
				bin_hi[b][k] = -inf;
			}
		}
		for (uint32_t i = p_from; i < p_to; i++) {
			const BuildItem &it = p_items[i];
			const int b = MIN(int((it.center[axis] - lo) * scale), BINS - 1);
			bin_count[b]++;
			for (int k = 0; k < 3; k++) {
				bin_lo[b][k] = MIN(bin_lo[b][k], it.lo[k]);
				bin_hi[b][k] = MAX(bin_hi[b][k], it.hi[k]);
			}
		}
		// Sweep: the left side's area x count for each split, then the right side's.
		float left_cost[BINS - 1];
		float acc_lo[3] = { inf, inf, inf };
		float acc_hi[3] = { -inf, -inf, -inf };
		uint32_t n = 0;
		for (int b = 0; b < BINS - 1; b++) {
			if (bin_count[b]) {
				for (int k = 0; k < 3; k++) {
					acc_lo[k] = MIN(acc_lo[k], bin_lo[b][k]);
					acc_hi[k] = MAX(acc_hi[k], bin_hi[b][k]);
				}
				n += bin_count[b];
			}
			left_cost[b] = n ? area(acc_lo, acc_hi) * n : 0.0f;
		}
		for (int k = 0; k < 3; k++) {
			acc_lo[k] = inf;
			acc_hi[k] = -inf;
		}
		n = 0;
		for (int b = BINS - 1; b > 0; b--) {
			if (bin_count[b]) {
				for (int k = 0; k < 3; k++) {
					acc_lo[k] = MIN(acc_lo[k], bin_lo[b][k]);
					acc_hi[k] = MAX(acc_hi[k], bin_hi[b][k]);
				}
				n += bin_count[b];
			}
			const uint32_t left_n = (p_to - p_from) - n;
			if (n == 0 || left_n == 0) {
				continue;
			}
			const float cost = left_cost[b - 1] + area(acc_lo, acc_hi) * n;
			if (cost < best_cost) {
				best_cost = cost;
				best_axis = axis;
				best_bin = b;
			}
		}
	}
	if (best_axis < 0) {
		return p_from;
	}
	const float lo = p_centers.position[best_axis];
	const float scale = BINS / p_centers.size[best_axis];
	BuildItem *mid = std::partition(p_items.ptr() + p_from, p_items.ptr() + p_to, [&](const BuildItem &it) {
		return MIN(int((it.center[best_axis] - lo) * scale), BINS - 1) < best_bin;
	});
	return uint32_t(mid - p_items.ptr());
}

// The tree: binned SAH splits (median where SAH finds none), leaves of up to p_max_leaf, depth first (an inner node's
// left child right after it), the primitives in leaf order. Never deeper than 15 levels (the shader's walk keeps a
// 16-entry stack): a node that deep is a leaf.
int build_bvh(LocalVector<BuildItem> &p_items, uint32_t p_from, uint32_t p_to, const float *p_source, LocalVector<float> &r_nodes, LocalVector<float> &r_primitives, LocalVector<int> &r_order, uint32_t p_max_leaf, int p_depth = 0) {
	// The node's bounds and its shapes' centers' bounds, by plain min / max.
	Vector3 lo = p_items[p_from].lo;
	Vector3 hi = p_items[p_from].hi;
	Vector3 c_lo = p_items[p_from].center;
	Vector3 c_hi = c_lo;
	for (uint32_t i = p_from + 1; i < p_to; i++) {
		const BuildItem &it = p_items[i];
		lo = lo.min(it.lo);
		hi = hi.max(it.hi);
		c_lo = c_lo.min(it.center);
		c_hi = c_hi.max(it.center);
	}
	const AABB centers(c_lo, c_hi - c_lo);
	const int node = r_nodes.size() / PhysXGIEffect::NODE_FLOATS;
	r_nodes.resize(r_nodes.size() + PhysXGIEffect::NODE_FLOATS);
	float *out = &r_nodes[node * PhysXGIEffect::NODE_FLOATS];
	out[0] = lo.x;
	out[1] = lo.y;
	out[2] = lo.z;
	out[4] = hi.x;
	out[5] = hi.y;
	out[6] = hi.z;
	const uint32_t count = p_to - p_from;
	uint32_t mid = p_from;
	if (count > p_max_leaf && p_depth < 15) {
		mid = sah_split(p_items, p_from, p_to, centers);
		if (mid == p_from || mid == p_to) {
			const int axis = centers.get_longest_axis_index();
			mid = p_from + count / 2;
			std::nth_element(p_items.ptr() + p_from, p_items.ptr() + mid, p_items.ptr() + p_to, [axis](const BuildItem &a, const BuildItem &b) {
				return a.center[axis] < b.center[axis];
			});
		}
	}
	if (mid == p_from) {
		const int first = r_primitives.size() / PhysXGIEffect::PRIMITIVE_FLOATS;
		for (uint32_t i = p_from; i < p_to; i++) {
			const float *src = p_source + p_items[i].index * PhysXGIEffect::PRIMITIVE_FLOATS;
			r_order.push_back(p_items[i].index);
			for (int k = 0; k < PhysXGIEffect::PRIMITIVE_FLOATS; k++) {
				r_primitives.push_back(src[k]);
			}
		}
		memcpy(&out[3], &first, sizeof(int));
		const int leaf_count = count;
		memcpy(&out[7], &leaf_count, sizeof(int));
		return node;
	}
	build_bvh(p_items, p_from, mid, p_source, r_nodes, r_primitives, r_order, p_max_leaf, p_depth + 1);
	const int right = build_bvh(p_items, mid, p_to, p_source, r_nodes, r_primitives, r_order, p_max_leaf, p_depth + 1);
	out = &r_nodes[node * PhysXGIEffect::NODE_FLOATS];
	memcpy(&out[3], &right, sizeof(int));
	const int zero = 0;
	memcpy(&out[7], &zero, sizeof(int));
	return node;
}

// A mesh's triangles are split like the scene's shapes (binned SAH).
using TriangleItem = BuildItem;

void store_int(float *r_at, int p_value) {
	memcpy(r_at, &p_value, sizeof(int));
}

// A mesh's tree over its triangles (binned SAH splits, median where SAH finds none, leaves of up to four), in the scene
// tree's node layout; the triangles reordered to its leaves. Never deeper than 23 levels (the shader's mesh walk keeps
// a 24-entry stack).
int build_triangle_tree(LocalVector<TriangleItem> &p_items, uint32_t p_from, uint32_t p_to, const Vector<Vector3> &p_corners, Vector<float> &r_nodes, Vector<float> &r_triangles, int p_depth = 0) {
	AABB bounds = p_items[p_from].bounds;
	AABB centers(p_items[p_from].center, Vector3());
	for (uint32_t i = p_from + 1; i < p_to; i++) {
		bounds.merge_with(p_items[i].bounds);
		centers.expand_to(p_items[i].center);
	}
	const int node = r_nodes.size() / 8;
	r_nodes.resize(r_nodes.size() + 8);
	float *out = r_nodes.ptrw() + node * 8;
	const Vector3 lo = bounds.position;
	const Vector3 hi = bounds.position + bounds.size;
	out[0] = lo.x;
	out[1] = lo.y;
	out[2] = lo.z;
	out[4] = hi.x;
	out[5] = hi.y;
	out[6] = hi.z;
	const uint32_t count = p_to - p_from;
	uint32_t mid = p_from;
	if (count > 4 && p_depth < 23) {
		mid = sah_split(p_items, p_from, p_to, centers);
		if (mid == p_from || mid == p_to) {
			const int axis = centers.get_longest_axis_index();
			mid = p_from + count / 2;
			std::nth_element(p_items.ptr() + p_from, p_items.ptr() + mid, p_items.ptr() + p_to, [axis](const TriangleItem &a, const TriangleItem &b) {
				return a.center[axis] < b.center[axis];
			});
		}
	}
	if (mid == p_from) {
		store_int(&out[3], r_triangles.size() / 12);
		store_int(&out[7], count);
		for (uint32_t i = p_from; i < p_to; i++) {
			for (int c = 0; c < 3; c++) {
				const Vector3 v = p_corners[p_items[i].index * 3 + c];
				r_triangles.push_back(v.x);
				r_triangles.push_back(v.y);
				r_triangles.push_back(v.z);
				r_triangles.push_back(0.0f);
			}
		}
		return node;
	}
	build_triangle_tree(p_items, p_from, mid, p_corners, r_nodes, r_triangles, p_depth + 1);
	const int right = build_triangle_tree(p_items, mid, p_to, p_corners, r_nodes, r_triangles, p_depth + 1);
	out = r_nodes.ptrw() + node * 8;
	store_int(&out[3], right);
	store_int(&out[7], 0);
	return node;
}

} // namespace

// The planes of a convex hull, or a triangle mesh's (or height map's) tree and triangles, in the shape's local space;
// built the first time the shape is seen. A triangle mesh leaves out its body's glass (unless p_whole): the same mesh
// under bodies with different glass has a block for each (r_key, what tells them apart).
const PXTGI3D::GeometryBlock *PXTGI3D::_geometry_for(const CollisionShape3D *p_node, uint64_t &r_key, bool p_whole) {
	const Ref<Shape3D> shape = p_node->get_shape();
	r_key = uint64_t(shape->get_instance_id());
	LocalVector<GlassSurface> glass;
	Transform3D to_shape;
	if (!p_whole && Object::cast_to<ConcavePolygonShape3D>(shape.ptr())) {
		glass = body_glass(p_node->get_parent());
		if (!glass.is_empty()) {
			to_shape = p_node->get_global_transform().affine_inverse();
			uint32_t low = hash_murmur3_one_64(r_key, 1);
			uint32_t high = hash_murmur3_one_64(r_key, 2);
			for (const GlassSurface &g : glass) {
				const uint64_t mesh = uint64_t(g.mesh->get_mesh()->get_instance_id()) + g.surface;
				low = hash_murmur3_one_64(mesh, low);
				high = hash_murmur3_one_64(mesh, high);
				// Where the mesh is on the shape, to a centimeter (it wobbles as a body far from the origin moves).
				const Transform3D at = to_shape * g.mesh->get_global_transform();
				for (const Vector3 &v : { at.origin, at.basis.rows[0], at.basis.rows[1], at.basis.rows[2] }) {
					for (int a = 0; a < 3; a++) {
						const int32_t step = int32_t(Math::round(v[a] * 100.0f));
						low = hash_murmur3_one_32(uint32_t(step), low);
						high = hash_murmur3_one_32(uint32_t(step), high);
					}
				}
			}
			r_key = (uint64_t(high) << 32) | low;
		}
	}
	if (const GeometryBlock *known = geometry_blocks.getptr(r_key)) {
		return known->type ? known : nullptr;
	}
	GeometryBlock block;
	Vector<Vector3> corners;
	if (Ref<ConvexPolygonShape3D> convex = shape; convex.is_valid()) {
		const Vector<Vector3> points = convex->get_points();
		Geometry3D::MeshData hull;
		if (points.size() >= 4 && ConvexHullComputer::convex_hull(points, hull) == OK && hull.faces.size() >= 4) {
			block.type = 4;
			for (const Geometry3D::MeshData::Face &face : hull.faces) {
				block.planes.push_back(face.plane.normal.x);
				block.planes.push_back(face.plane.normal.y);
				block.planes.push_back(face.plane.normal.z);
				block.planes.push_back(face.plane.d);
			}
			block.bounds = AABB(points[0], Vector3());
			for (const Vector3 &v : points) {
				block.bounds.expand_to(v);
			}
		}
	} else if (Ref<ConcavePolygonShape3D> concave = shape; concave.is_valid()) {
		corners = concave->get_faces();
		if (!glass.is_empty()) {
			const int whole = corners.size();
			cut_glass(corners, glass, to_shape);
			block.cut = corners.size() < whole;
		}
	} else if (Ref<HeightMapShape3D> height = shape; height.is_valid()) {
		// Godot's height map: a grid one unit apart, centered on the shape's origin.
		const int w = height->get_map_width();
		const int d = height->get_map_depth();
		const Vector<real_t> heights = height->get_map_data();
		if (w >= 2 && d >= 2 && heights.size() >= w * d) {
			auto corner = [&](int x, int z) {
				return Vector3(x - (w - 1) * 0.5f, heights[z * w + x], z - (d - 1) * 0.5f);
			};
			// A triangle with a NaN corner is a hole in the collision too.
			corners.reserve((w - 1) * (d - 1) * 6);
			auto triangle = [&](const Vector3 &p_a, const Vector3 &p_b, const Vector3 &p_c) {
				if (!Math::is_nan(p_a.y) && !Math::is_nan(p_b.y) && !Math::is_nan(p_c.y)) {
					corners.push_back(p_a);
					corners.push_back(p_b);
					corners.push_back(p_c);
				}
			};
			for (int z = 0; z < d - 1; z++) {
				for (int x = 0; x < w - 1; x++) {
					triangle(corner(x, z), corner(x + 1, z), corner(x, z + 1));
					triangle(corner(x + 1, z), corner(x + 1, z + 1), corner(x, z + 1));
				}
			}
		}
	}
	if (corners.size() >= 3) {
		LocalVector<TriangleItem> items;
		items.resize(corners.size() / 3);
		for (uint32_t i = 0; i < items.size(); i++) {
			AABB b(corners[i * 3], Vector3());
			b.expand_to(corners[i * 3 + 1]);
			b.expand_to(corners[i * 3 + 2]);
			items[i] = { b, b.get_center(), int(i), b.position, b.position + b.size };
		}
		build_triangle_tree(items, 0, items.size(), corners, block.nodes, block.triangles);
		block.type = 5;
		block.bounds = AABB(corners[0], Vector3());
		for (const Vector3 &v : corners) {
			block.bounds.expand_to(v);
		}
	}
	geometry_blocks.insert(r_key, block);
	const GeometryBlock *stored = geometry_blocks.getptr(r_key);
	return stored->type ? stored : nullptr;
}

// A traced skinned mesh, read once: per surface the coarsest of its LODs that keeps its share of the triangle budget
// (a mirror's view of a character needs its shape, not its detail), the vertices those use with their bone influences,
// each triangle's color, and a tree over them at rest.
bool PXTGI3D::_build_traced(MeshInstance3D *p_mesh, TracedMesh &r_traced) {
	const Ref<Mesh> mesh = p_mesh->get_mesh();
	const Ref<SkinReference> skin_ref = p_mesh->get_skin_reference();
	if (mesh.is_null() || skin_ref.is_null() || skin_ref->get_skin().is_null()) {
		return false;
	}
	r_traced.mesh = p_mesh->get_instance_id();
	r_traced.mesh_resource = mesh->get_instance_id();
	r_traced.budget = traced_budget(p_mesh);
	struct SurfaceRead {
		Array arrays;
		PackedInt32Array indices;
		int surface = 0;
	};
	LocalVector<SurfaceRead> surfaces;
	int total = 0;
	for (int s = 0; s < mesh->get_surface_count(); s++) {
		if (mesh->surface_get_primitive_type(s) != Mesh::PRIMITIVE_TRIANGLES) {
			continue;
		}
		SurfaceRead read;
		read.arrays = mesh->surface_get_arrays(s);
		const PackedVector3Array vertices = read.arrays[Mesh::ARRAY_VERTEX];
		const PackedInt32Array bones = read.arrays[Mesh::ARRAY_BONES];
		if (vertices.is_empty() || bones.size() < vertices.size()) {
			continue;
		}
		read.indices = read.arrays[Mesh::ARRAY_INDEX];
		if (read.indices.is_empty()) {
			for (int k = 0; k < vertices.size(); k++) {
				read.indices.push_back(k);
			}
		}
		read.surface = s;
		total += read.indices.size() / 3;
		surfaces.push_back(read);
	}
	if (total == 0) {
		return false;
	}
	HashMap<ObjectID, Ref<Image>> images;
	Vector<Vector3> corner_positions;
	LocalVector<int> corner_vertices;
	LocalVector<Color> colors; // per triangle, alpha 0: none
	for (const SurfaceRead &read : surfaces) {
		const int surface = read.surface;
		const PackedVector3Array vertices = read.arrays[Mesh::ARRAY_VERTEX];
		const PackedInt32Array bones = read.arrays[Mesh::ARRAY_BONES];
		const PackedFloat32Array weights = read.arrays[Mesh::ARRAY_WEIGHTS];
		const PackedVector2Array uvs = read.arrays[Mesh::ARRAY_TEX_UV];
		const int influences = bones.size() / vertices.size();
		r_traced.influences = influences;
		// The coarsest LOD keeping this surface's share of the budget.
		PackedInt32Array indices = read.indices;
		const int wanted = MAX(64, int(int64_t(r_traced.budget) * (read.indices.size() / 3) / total));
		const Dictionary lods = mesh->surface_get_lods(surface);
		for (const Variant &key : lods.keys()) {
			const PackedInt32Array lod = lods[key];
			if (lod.size() / 3 >= wanted && lod.size() < indices.size()) {
				indices = lod;
			}
		}
		// The surface's color: a "pxtgi_albedo" tag, else a BaseMaterial3D's albedo, by its texture at each triangle.
		const Ref<Material> material = surface_material(p_mesh, surface);
		const Ref<BaseMaterial3D> base = material;
		bool has_color = false;
		Color tint;
		Ref<Image> image;
		Vector2 uv_scale(1, 1);
		Vector2 uv_offset;
		if (material.is_valid() && material->has_meta(meta_albedo())) {
			tint = Color(material->get_meta(meta_albedo())).srgb_to_linear();
			has_color = true;
		} else if (base.is_valid()) {
			tint = base->get_albedo().srgb_to_linear();
			has_color = true;
			const Ref<Texture2D> texture = base->get_texture(BaseMaterial3D::TEXTURE_ALBEDO);
			if (texture.is_valid() && uvs.size() == vertices.size()) {
				if (const Ref<Image> *known = images.getptr(texture->get_instance_id())) {
					image = *known;
				} else {
					image = texture->get_image();
					if (image.is_valid() && !image->is_empty()) {
						image = image->duplicate();
						if (image->is_compressed()) {
							image->decompress();
						}
					}
					images.insert(texture->get_instance_id(), image);
				}
				uv_scale = Vector2(base->get_uv1_scale().x, base->get_uv1_scale().y);
				uv_offset = Vector2(base->get_uv1_offset().x, base->get_uv1_offset().y);
			}
		}
		HashMap<int, int> remap; // surface vertex -> traced vertex
		for (int t = 0; t + 2 < indices.size(); t += 3) {
			for (int c = 0; c < 3; c++) {
				const int v = indices[t + c];
				ERR_FAIL_INDEX_V(v, vertices.size(), false);
				const int *known = remap.getptr(v);
				int at;
				if (known) {
					at = *known;
				} else {
					at = r_traced.rest.size();
					remap.insert(v, at);
					r_traced.rest.push_back(vertices[v]);
					for (int k = 0; k < influences; k++) {
						r_traced.bones.push_back(bones[v * influences + k]);
						r_traced.weights.push_back(v * influences + k < weights.size() ? weights[v * influences + k] : 0.0f);
					}
				}
				corner_vertices.push_back(at);
				corner_positions.push_back(vertices[v]);
			}
			Color color = tint;
			if (image.is_valid() && !image->is_empty()) {
				const Vector2 uv = ((uvs[indices[t]] + uvs[indices[t + 1]] + uvs[indices[t + 2]]) / 3.0f) * uv_scale + uv_offset;
				const int w = image->get_width();
				const int h = image->get_height();
				const int x = CLAMP(int(Math::fposmod(uv.x, 1.0f) * w), 0, w - 1);
				const int y = CLAMP(int(Math::fposmod(uv.y, 1.0f) * h), 0, h - 1);
				color = color * image->get_pixel(x, y).srgb_to_linear();
			}
			color.a = has_color ? 1.0f : 0.0f;
			colors.push_back(color);
		}
	}
	if (colors.is_empty()) {
		return false;
	}
	LocalVector<TriangleItem> items;
	items.resize(colors.size());
	for (uint32_t i = 0; i < items.size(); i++) {
		AABB b(corner_positions[i * 3], Vector3());
		b.expand_to(corner_positions[i * 3 + 1]);
		b.expand_to(corner_positions[i * 3 + 2]);
		items[i] = { b, b.get_center(), int(i), b.position, b.position + b.size };
	}
	build_triangle_tree(items, 0, items.size(), corner_positions, r_traced.nodes, r_traced.triangles);
	// The leaves take the triangles in the items' final order: their corners and colors follow it.
	r_traced.corners.resize(items.size() * 3);
	float *tris = r_traced.triangles.ptrw();
	for (uint32_t k = 0; k < items.size(); k++) {
		const int t = items[k].index;
		for (int c = 0; c < 3; c++) {
			r_traced.corners[k * 3 + c] = corner_vertices[t * 3 + c];
		}
		const Color &color = colors[t];
		const bool has = color.a > 0.5f;
		tris[k * 12 + 3] = has ? color.r + 1.0f : 0.0f;
		tris[k * 12 + 7] = has ? color.g + 1.0f : 0.0f;
		tris[k * 12 + 11] = has ? color.b + 1.0f : 0.0f;
	}
	return true;
}

// A traced mesh in this frame's pose: its triangles skinned into world space (as Godot skins it: each vertex by its
// bones' global poses times their bind poses, then the mesh's transform), its tree refit around them. False when it
// isn't drawn (gone, hidden, no skeleton).
bool PXTGI3D::_skin_traced(TracedMesh &r_traced, float *r_nodes, float *r_triangles) {
	MeshInstance3D *mesh = ObjectDB::get_instance<MeshInstance3D>(r_traced.mesh);
	if (mesh == nullptr || !mesh->is_inside_tree() || !mesh->is_visible_in_tree() || mesh->get_skin_reference().is_null()) {
		return false;
	}
	Skeleton3D *skeleton = Object::cast_to<Skeleton3D>(mesh->get_node_or_null(mesh->get_skeleton_path()));
	const Ref<Skin> skin = mesh->get_skin_reference()->get_skin();
	if (skeleton == nullptr || skin.is_null()) {
		return false;
	}
	const Transform3D to_world = mesh->get_global_transform();
	LocalVector<Transform3D> binds;
	binds.resize(skin->get_bind_count());
	for (int i = 0; i < skin->get_bind_count(); i++) {
		int bone = skin->get_bind_bone(i);
		if (bone < 0) {
			bone = skeleton->find_bone(skin->get_bind_name(i));
		}
		binds[i] = to_world * (bone >= 0 && bone < skeleton->get_bone_count() ? skeleton->get_bone_global_pose(bone) * skin->get_bind_pose(i) : Transform3D());
	}
	LocalVector<Vector3> posed;
	posed.resize(r_traced.rest.size());
	const int influences = r_traced.influences;
	for (uint32_t v = 0; v < r_traced.rest.size(); v++) {
		Vector3 p;
		float total = 0.0f;
		for (int k = 0; k < influences; k++) {
			const float w = r_traced.weights[v * influences + k];
			const int b = r_traced.bones[v * influences + k];
			if (w > 0.0f && b >= 0 && b < int(binds.size())) {
				p += binds[b].xform(r_traced.rest[v]) * w;
				total += w;
			}
		}
		posed[v] = total > 0.0f ? p / total : to_world.xform(r_traced.rest[v]);
	}
	const int triangle_count = r_traced.corners.size() / 3;
	for (int k = 0; k < triangle_count; k++) {
		for (int c = 0; c < 3; c++) {
			const Vector3 &p = posed[r_traced.corners[k * 3 + c]];
			float *out = r_triangles + k * 12 + c * 4;
			out[0] = p.x;
			out[1] = p.y;
			out[2] = p.z;
		}
	}
	// Refit: a leaf's box from its triangles, an inner node's from its children (they come after it).
	const int node_count = r_traced.nodes.size() / 8;
	for (int node = node_count - 1; node >= 0; node--) {
		float *o = r_nodes + node * 8;
		int a;
		int count;
		memcpy(&a, &o[3], sizeof(int));
		memcpy(&count, &o[7], sizeof(int));
		Vector3 lo(1e30, 1e30, 1e30);
		Vector3 hi(-1e30, -1e30, -1e30);
		if (count > 0) {
			for (int k = a; k < a + count; k++) {
				for (int c = 0; c < 3; c++) {
					const float *p = r_triangles + k * 12 + c * 4;
					lo = lo.min(Vector3(p[0], p[1], p[2]));
					hi = hi.max(Vector3(p[0], p[1], p[2]));
				}
			}
		} else {
			const float *l = r_nodes + (node + 1) * 8;
			const float *r = r_nodes + a * 8;
			lo = Vector3(MIN(l[0], r[0]), MIN(l[1], r[1]), MIN(l[2], r[2]));
			hi = Vector3(MAX(l[4], r[4]), MAX(l[5], r[5]), MAX(l[6], r[6]));
		}
		o[0] = lo.x;
		o[1] = lo.y;
		o[2] = lo.z;
		o[4] = hi.x;
		o[5] = hi.y;
		o[6] = hi.z;
	}
	r_traced.bounds = AABB(Vector3(r_nodes[0], r_nodes[1], r_nodes[2]), Vector3(r_nodes[4] - r_nodes[0], r_nodes[5] - r_nodes[1], r_nodes[6] - r_nodes[2]));
	return true;
}

// What the GI looks at: the scene (in the editor, the scene being edited, not the editor's own nodes).
Node *PXTGI3D::_scan_root() const {
	if (Engine::get_singleton()->is_editor_hint() && get_tree()->get_edited_scene_root()) {
		return get_tree()->get_edited_scene_root();
	}
	return get_tree()->get_root();
}

void PXTGI3D::_track_all(Node *p_root) {
	tracked.clear();
	looks.clear();
	texture_averages.clear();
	surface_areas.clear();
	glow_surfaces.clear();
	const World3D *world = get_world_3d().ptr();
	collect(p_root, tracked, world, in_world(p_root, world));
	tracked_root = p_root->get_instance_id();
	tracked_changed = true;
}

void PXTGI3D::_node_added(Node *p_node) {
	if (tracked_root.is_null() || !is_tracked(p_node)) {
		return;
	}
	const Node *root = ObjectDB::get_instance<Node>(tracked_root);
	if (root == nullptr || (root != get_tree()->get_root() && !root->is_ancestor_of(p_node)) || !in_world(p_node, get_world_3d().ptr())) {
		return;
	}
	tracked.insert(p_node->get_instance_id());
	tracked_changed = true;
}

void PXTGI3D::_node_removed(Node *p_node) {
	if (tracked.erase(p_node->get_instance_id())) {
		looks.erase(p_node->get_instance_id());
		tracked_changed = true;
	}
}

// A tracked shape's look (its body's mesh) or a mesh's own: albedo, emission.
Pair<Color, Color> PXTGI3D::_look_of(Node *p_node) const {
	Pair<Color, Color> look;
	if (MeshInstance3D *mesh = Object::cast_to<MeshInstance3D>(p_node)) {
		mesh_look(mesh, look.first, look.second);
	} else {
		body_look(p_node->get_parent(), look.first, look.second);
	}
	return look;
}

// The looks of a slice of the tracked shapes and meshes, worked out again: a shape whose look changed is rewritten
// (r_changed); one that starts or stops giving off light or letting it through, or a collision shape given another
// Shape3D, means finding the shapes again.
void PXTGI3D::_restyle_slice(LocalVector<int> &r_changed) {
	const uint32_t count = look_order.size();
	for (uint32_t k = 0; k < count / 60 + 1 && count > 0; k++) {
		const ObjectID id = look_order[look_cursor++ % count];
		Node *node = ObjectDB::get_instance<Node>(id);
		Pair<Color, Color> *known = looks.getptr(id);
		if (node == nullptr || known == nullptr) {
			continue;
		}
		// A mesh asking to be traced, or no longer: find the shapes again.
		if (const MeshInstance3D *mesh = Object::cast_to<MeshInstance3D>(node)) {
			if (wants_traced(mesh) != traced_nodes.has(id)) {
				tracked_changed = true;
			}
		}
		const Pair<Color, Color> look = _look_of(node);
		const int *index = entry_of.getptr(id);
		const CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(node);
		if (cs && Object::cast_to<ConcavePolygonShape3D>(cs->get_shape().ptr())) {
			const uint32_t *glass = glass_of.getptr(id);
			if (glass_signature(body_glass(cs->get_parent())) != (glass ? *glass : 0)) {
				tracked_changed = true; // a pane turned solid or clear
			}
		}
		if (index) {
			if (cs && (cs->get_shape().is_valid() ? cs->get_shape()->get_instance_id() : ObjectID()) != shapes[*index].shape_resource) {
				tracked_changed = true;
			}
		}
		if (look.first == known->first && look.second == known->second) {
			continue;
		}
		if ((look.second.get_luminance() > 0.0f) != (known->second.get_luminance() > 0.0f) || lets_light_through(look) != lets_light_through(*known)) {
			tracked_changed = true;
		}
		*known = look;
		if (index) {
			// A mesh whose glow is in parts has a shape for each, one after another.
			for (uint32_t i = *index; i < shapes.size() && shapes[i].shape_node == id; i++) {
				shapes[i].albedo = look.first;
				shapes[i].emission = shapes[i].traced >= 0 ? Color(0, 0, 0) : look.second;
				r_changed.push_back(i);
			}
		}
	}
}

// The mesh drawing an emissive shape and its glowing surface; null when the glow isn't a surface's (given in metadata on
// the node, or no mesh).
MeshInstance3D *PXTGI3D::_emissive_mesh(int p_index, int &r_surface) const {
	const ShapeEntry &entry = shapes[p_index];
	Node *node = ObjectDB::get_instance<Node>(entry.shape_node);
	if (node == nullptr) {
		return nullptr;
	}
	MeshInstance3D *mesh = nullptr;
	if (entry.mesh_proxy) {
		mesh = Object::cast_to<MeshInstance3D>(node);
	} else if (node->get_parent() != nullptr && !node->get_parent()->has_meta(meta_emission())) {
		mesh = body_mesh(node->get_parent());
	}
	r_surface = mesh != nullptr ? glowing_surface(mesh) : -1;
	return r_surface < 0 ? nullptr : mesh;
}

// The emissives to sample: one for each shape that gives off light, or one for each part of its glow. Their boxes are
// their meshes' glowing surfaces', not the whole shapes': a door frame with a thin strip of light otherwise shines from
// a slab the size of the door, around whatever stands by it, which can't shadow it from inside that slab. An emissive
// whose glow isn't a surface's takes the shape's own box.
void PXTGI3D::_find_emissives() {
	emissives.clear();
	for (int i : emissive_entries) {
		ShapeEntry &entry = shapes[i];
		Emissive emissive;
		emissive.entry = i;
		int surface = -1;
		MeshInstance3D *mesh = _emissive_mesh(i, surface);
		if (mesh == nullptr) {
			emissives.push_back(emissive);
			continue;
		}
		const GlowSurface &glow = glow_surface(mesh->get_mesh(), surface);
		emissive.mesh = glow.vertices > 0 ? mesh->get_instance_id() : ObjectID();
		emissive.surface = surface;
		const bool in_parts = mesh->is_inside_tree() && glow_in_parts(mesh, glow);
		for (int k = 0; k < (in_parts ? (int)glow.parts.size() : 1); k++) {
			if (entry.glow_part >= 0 && entry.glow_part != k) {
				continue;
			}
			const GlowBox &box = in_parts ? glow.parts[k] : glow.whole;
			emissive.bounds = box.box;
			emissive.facing = box.facing;
			emissive.strength = box.strength();
			emissives.push_back(emissive);
		}
		if (entry.glow_part >= 0) {
			entry.glow_strength = emissive.strength;
			continue; // its box is its glow
		}
		// Where the glow is on the shape: the glowing surface's box in the shape's frame (the mesh and the shape move
		// together, so it holds as the body moves), grown 5 cm so that a hit on the collision face over a strip set a
		// little into the mesh counts.
		Transform3D shape_frame;
		float type;
		Vector3 extents;
		if (emissive.mesh.is_null() || !mesh->is_inside_tree() || !_shape_frame(i, shape_frame, type, extents)) {
			continue;
		}
		AABB region = (shape_frame.affine_inverse() * mesh->get_global_transform()).xform(glow.whole.box);
		Vector3 grow;
		for (int a = 0; a < 3; a++) {
			grow[a] = 0.05f / MAX(shape_frame.basis.get_column(a).length(), 1e-4f);
		}
		region.position -= grow;
		region.size += grow * 2.0f;
		entry.glow_region = region;
		entry.glow_region_set = true;
		entry.glow_strength = glow.whole.strength();
	}
}

// Where an emissive gives off light: its box and that box's frame; false when its shape can't be traced (gone, hidden).
bool PXTGI3D::_emissive_frame(const Emissive &p_emissive, Transform3D &r_to_world, AABB &r_local) const {
	const MeshInstance3D *mesh = ObjectDB::get_instance<MeshInstance3D>(p_emissive.mesh);
	if (mesh != nullptr && mesh->is_inside_tree()) {
		// Its frame is the mesh's: the shape only says whether it's there (read every frame for every emissive, so not
		// placed and packed as _entry_frame would).
		if (!_shape_present(p_emissive.entry)) {
			return false;
		}
		r_to_world = mesh->get_global_transform();
		r_local = p_emissive.bounds;
		return true;
	}
	return _entry_frame(p_emissive.entry, r_to_world, r_local);
}

// Which way an emissive's glow faces, in the world, when it mostly faces one way and is drawn one-sided; zero when it
// glows all round (a bulb, a double-sided material, a glow given in metadata).
Vector3 PXTGI3D::_emissive_facing(const Emissive &p_emissive) const {
	const MeshInstance3D *mesh = ObjectDB::get_instance<MeshInstance3D>(p_emissive.mesh);
	// One-sided when its front is at least half of it (a panel with its rim: about 0.8; a bulb: 0.1).
	if (mesh == nullptr || !mesh->is_inside_tree() || p_emissive.facing.length() < 0.5f) {
		return Vector3();
	}
	const Ref<Material> material = surface_material(mesh, p_emissive.surface);
	const Ref<BaseMaterial3D> base = material;
	if (base.is_valid() && base->get_cull_mode() == BaseMaterial3D::CULL_DISABLED) {
		return Vector3();
	}
	const Ref<ShaderMaterial> shader_material = material;
	if (shader_material.is_valid() && shader_material->get_shader().is_valid() && shader_material->get_shader()->get_code().contains("cull_disabled")) {
		return Vector3();
	}
	return mesh->get_global_basis().inverse().transposed().xform(p_emissive.facing).normalized();
}

void PXTGI3D::_rescan() {
	Node *root = _scan_root();
	if (root->get_instance_id() != tracked_root) {
		_track_all(root);
	}
	tracked_changed = false;
	frames_since_rescan = 0;
	chosen_emissives.clear();
	shapes.clear();
	suns.clear();
	omnis.clear();
	spots.clear();
	probes.clear();
	look_order.clear();
	entry_of.clear();
	traced_meshes.clear();
	traced_nodes.clear();
	glass_of.clear();
	glass_wholes.clear();
	// The skeletons of the meshes traced as their triangles: their physical bones' capsules are left out (the mesh
	// stands for the character; the capsules would poke through it).
	HashSet<ObjectID> traced_skeletons;
	for (const ObjectID &id : tracked) {
		MeshInstance3D *mesh = ObjectDB::get_instance<MeshInstance3D>(id);
		if (mesh != nullptr && wants_traced(mesh)) {
			if (Skeleton3D *skeleton = Object::cast_to<Skeleton3D>(mesh->get_node_or_null(mesh->get_skeleton_path()))) {
				traced_skeletons.insert(skeleton->get_instance_id());
			}
		}
	}
	for (const ObjectID &id : tracked) {
		Node *n = ObjectDB::get_instance<Node>(id);
		if (n == nullptr) {
			continue;
		}
		if (Object::cast_to<DirectionalLight3D>(n)) {
			suns.push_back(id);
			continue;
		} else if (Object::cast_to<OmniLight3D>(n)) {
			omnis.push_back(id);
			continue;
		} else if (Object::cast_to<SpotLight3D>(n)) {
			spots.push_back(id);
			continue;
		} else if (Object::cast_to<ReflectionProbe>(n)) {
			probes.push_back(id);
			continue;
		} else if (Object::cast_to<Light3D>(n)) {
			continue;
		}
		const Pair<Color, Color> *look = looks.getptr(id);
		if (look == nullptr) {
			look = &looks.insert(id, _look_of(n))->value;
		}
		look_order.push_back(id);
		ShapeEntry entry;
		entry.shape_node = id;
		entry.albedo = look->first;
		entry.emission = look->second;
		if (MeshInstance3D *mesh = Object::cast_to<MeshInstance3D>(n)) {
			if (wants_traced(mesh)) {
				// A skinned mesh traced as its triangles (its glow, if any, isn't: it lights nothing).
				TracedMesh *built = traced_built.getptr(id);
				if (built == nullptr || built->mesh_resource != mesh->get_mesh()->get_instance_id() || built->budget != traced_budget(mesh)) {
					TracedMesh fresh;
					if (!_build_traced(mesh, fresh)) {
						continue;
					}
					built = &traced_built.insert(id, fresh)->value;
				}
				traced_nodes.insert(id);
				entry.traced = traced_meshes.size();
				traced_meshes.push_back(*built);
				entry.geometry_type = 5;
				entry.emission = Color(0, 0, 0);
				entry_of.insert(id, shapes.size());
				shapes.push_back(entry);
				continue;
			}
			// A mesh outside any body only counts while it gives off light (and not when it's kept out of GI, as
			// Godot's own GI leaves it out).
			if (mesh->get_mesh().is_null() || entry.emission.get_luminance() <= 0.0f || mesh->get_gi_mode() == GeometryInstance3D::GI_MODE_DISABLED || mesh_has_collision(mesh)) {
				continue;
			}
			entry.mesh_proxy = true;
			// A shape for each separate part of its glow: a box around them all would block the light between them.
			const int surface = glowing_surface(mesh);
			if (surface >= 0 && mesh->is_inside_tree()) {
				const GlowSurface &glow = glow_surface(mesh->get_mesh(), surface);
				if (glow_in_parts(mesh, glow)) {
					entry_of.insert(id, shapes.size());
					for (uint32_t k = 0; k < glow.parts.size(); k++) {
						entry.glow_part = k;
						entry.local_bounds = glow.parts[k].box;
						shapes.push_back(entry);
					}
					continue;
				}
			}
		} else {
			CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(n);
			if (const PhysicalBone3D *bone = Object::cast_to<PhysicalBone3D>(cs->get_parent())) {
				const Skeleton3D *skeleton = bone->get_skeleton();
				if (skeleton != nullptr && traced_skeletons.has(skeleton->get_instance_id())) {
					continue;
				}
			}
			entry.fixed = Object::cast_to<StaticBody3D>(cs->get_parent()) && !Object::cast_to<AnimatableBody3D>(cs->get_parent());
			bool cut = false;
			if (cs->get_shape().is_valid()) {
				if (Object::cast_to<ConcavePolygonShape3D>(cs->get_shape().ptr())) {
					if (const uint32_t signature = glass_signature(body_glass(cs->get_parent()))) {
						glass_of.insert(id, signature);
						uint64_t whole;
						if (_geometry_for(cs, whole, true)) {
							glass_wholes.push_back(whole);
						}
					}
				}
				entry.shape_resource = cs->get_shape()->get_instance_id();
				if (const GeometryBlock *block = _geometry_for(cs, entry.geometry_key)) {
					entry.geometry_type = block->type;
					entry.local_bounds = block->bounds;
					cut = block->cut;
				}
			}
			// Glass: the light goes through, as it does in the image (its look is still followed, as it can turn
			// solid). Of a mesh whose glass is cut out, the rest (the frame) stays.
			if (lets_light_through(*look) && !cut) {
				continue;
			}
		}
		entry_of.insert(id, shapes.size());
		shapes.push_back(entry);
	}
	body_entries.clear();
	body_poses.clear();
	proxy_entries.clear();
	emissive_entries.clear();
	for (uint32_t i = 0; i < shapes.size(); i++) {
		if (shapes[i].emission.get_luminance() > 0.0f) {
			emissive_entries.push_back(i);
		}
	}
	_find_emissives();
	shape_signature = 0;
	for (uint32_t i = 0; i < shapes.size(); i++) {
		Object *node = ObjectDB::get_instance(shapes[i].shape_node);
		shape_signature = hash_murmur3_one_64(uint64_t(shapes[i].shape_node), shape_signature);
		shape_signature = hash_murmur3_one_64(uint64_t(shapes[i].glow_part + 1), shape_signature);
		if (shapes[i].mesh_proxy || shapes[i].traced >= 0) {
			proxy_entries.push_back(i);
		} else if (CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(node)) {
			body_entries[cs->get_parent()->get_instance_id()].push_back(i);
			shape_signature = hash_murmur3_one_64(cs->get_shape().is_valid() ? uint64_t(cs->get_shape()->get_instance_id()) : 0, shape_signature);
			shape_signature = hash_murmur3_one_64(shapes[i].geometry_key, shape_signature);
		}
	}
	mesh_shapes = false;
	for (const ShapeEntry &entry : shapes) {
		mesh_shapes = mesh_shapes || entry.geometry_type == 5;
	}
	// The geometry buffer: each hull's planes, each mesh's tree and triangles, laid end to end (in vec4s). Kept as it is
	// while it holds every shape's, as a new one is uploaded whole: laid out again when one is missing, or when most of
	// it is no longer used. The meshes with glass are in it whole too, so a pane turning solid or clear finds its other
	// version there.
	HashSet<uint64_t> wanted;
	int64_t wanted_size = 0;
	bool rebuild = false;
	auto want = [&](uint64_t p_key) {
		if (wanted.has(p_key)) {
			return;
		}
		wanted.insert(p_key);
		const GeometryBlock &block = geometry_blocks[p_key];
		wanted_size += block.planes.size() + block.nodes.size() + block.triangles.size();
	};
	for (const ShapeEntry &entry : shapes) {
		if (entry.geometry_type && entry.traced < 0) {
			want(entry.geometry_key);
			rebuild = rebuild || !geometry_placed.has(entry.geometry_key);
		}
	}
	for (uint64_t key : glass_wholes) {
		want(key);
	}
	if (rebuild || wanted_size * 3 < geometry.size()) {
		geometry.clear();
		geometry_placed.clear();
		for (uint64_t key : wanted) {
			const GeometryBlock &block = geometry_blocks[key];
			const int base = geometry.size() / 4;
			// The mesh's node and triangle indices are relative: the shader adds these bases.
			geometry_placed.insert(key, Vector2i(base, block.type == 4 ? block.planes.size() / 4 : base + block.nodes.size() / 4));
			geometry.append_array(block.planes);
			geometry.append_array(block.nodes);
			geometry.append_array(block.triangles);
		}
		geometry_version = ++versions;
	}
	for (ShapeEntry &entry : shapes) {
		if (entry.geometry_type && entry.traced < 0) {
			const Vector2i &at = geometry_placed[entry.geometry_key];
			entry.geometry_a = at.x;
			entry.geometry_b = at.y;
		}
	}
	// The traced meshes' trees and triangles, after the static geometry (rewritten in place every frame).
	dynamic_geometry.clear();
	for (ShapeEntry &entry : shapes) {
		if (entry.traced < 0) {
			continue;
		}
		TracedMesh &traced = traced_meshes[entry.traced];
		traced.at = dynamic_geometry.size();
		const int base = (geometry.size() + traced.at) / 4;
		entry.geometry_a = base;
		entry.geometry_b = base + traced.nodes.size() / 4;
		dynamic_geometry.append_array(traced.nodes);
		dynamic_geometry.append_array(traced.triangles);
	}
	dynamic_version = ++versions;
}

// Where shape p_index is and its local bounds (an emissive's box); false when it can't be traced.
bool PXTGI3D::_entry_frame(int p_index, Transform3D &r_to_world, AABB &r_local) const {
	float record[PhysXGIEffect::PRIMITIVE_FLOATS];
	AABB world;
	if (!_write_entry(p_index, record, world)) {
		return false;
	}
	// The record holds world-to-local rows: their inverse is the shape's frame; its local box from the world one.
	Transform3D to_local;
	for (int r = 0; r < 3; r++) {
		to_local.basis.rows[r] = Vector3(record[r * 4 + 0], record[r * 4 + 1], record[r * 4 + 2]);
		to_local.origin[r] = record[r * 4 + 3];
	}
	r_to_world = to_local.affine_inverse();
	r_local = to_local.xform(world);
	const ShapeEntry &entry = shapes[p_index];
	if (entry.geometry_type) {
		r_local = entry.local_bounds;
	} else {
		const float type = record[12];
		const Vector3 e(record[13], record[14], record[15]);
		r_local = type == 1.0f ? AABB(-Vector3(e.x, e.x, e.x), Vector3(2, 2, 2) * e.x) : AABB(-e, e * 2.0f);
	}
	return true;
}

// Whether _shape_frame finds the shape (the same tests), without placing it.
bool PXTGI3D::_shape_present(int p_index) const {
	const ShapeEntry &entry = shapes[p_index];
	if (entry.traced >= 0 || entry.mesh_proxy) {
		const MeshInstance3D *mesh = ObjectDB::get_instance<MeshInstance3D>(entry.shape_node);
		return mesh != nullptr && mesh->is_inside_tree() && mesh->is_visible_in_tree() && (entry.traced >= 0 || mesh->get_mesh().is_valid());
	}
	const CollisionShape3D *cs = ObjectDB::get_instance<CollisionShape3D>(entry.shape_node);
	if (cs == nullptr || cs->is_disabled() || !cs->is_inside_tree() || !cs->is_visible_in_tree() || cs->get_shape().is_null()) {
		return false;
	}
	const Ref<Shape3D> shape = cs->get_shape();
	return entry.geometry_type || Object::cast_to<BoxShape3D>(shape.ptr()) || Object::cast_to<SphereShape3D>(shape.ptr()) || Object::cast_to<CapsuleShape3D>(shape.ptr()) || Object::cast_to<CylinderShape3D>(shape.ptr());
}

// Where shape p_index is and what it is (type, extents), from its node; false when it can't be traced (gone, hidden,
// disabled). Its tests are _shape_present's: change both together.
bool PXTGI3D::_shape_frame(int p_index, Transform3D &r_to_world, float &r_type, Vector3 &r_extents) const {
	const ShapeEntry &entry = shapes[p_index];
	float type = 0.0f;
	Vector3 extents;
	Transform3D to_world;
	if (entry.traced >= 0) {
		// Its triangles are skinned into world space: its frame is the world's.
		MeshInstance3D *mesh = ObjectDB::get_instance<MeshInstance3D>(entry.shape_node);
		if (mesh == nullptr || !mesh->is_inside_tree() || !mesh->is_visible_in_tree()) {
			return false;
		}
		type = 5.0f;
	} else if (entry.mesh_proxy) {
		MeshInstance3D *mesh = ObjectDB::get_instance<MeshInstance3D>(entry.shape_node);
		if (mesh == nullptr || !mesh->is_inside_tree() || !mesh->is_visible_in_tree() || mesh->get_mesh().is_null()) {
			return false;
		}
		const AABB bounds = entry.glow_part >= 0 ? entry.local_bounds : mesh->get_aabb();
		extents = bounds.size * 0.5f;
		to_world = mesh->get_global_transform() * Transform3D(Basis(), bounds.get_center());
	} else {
		CollisionShape3D *cs = ObjectDB::get_instance<CollisionShape3D>(entry.shape_node);
		if (cs == nullptr || cs->is_disabled() || !cs->is_inside_tree() || !cs->is_visible_in_tree() || cs->get_shape().is_null()) {
			return false;
		}
		to_world = cs->get_global_transform();
		Ref<Shape3D> shape = cs->get_shape();
		if (entry.geometry_type) {
			type = float(entry.geometry_type);
		} else if (Ref<BoxShape3D> box = shape; box.is_valid()) {
			extents = box->get_size() * 0.5f;
		} else if (Ref<SphereShape3D> sphere = shape; sphere.is_valid()) {
			type = 1.0f;
			extents = Vector3(sphere->get_radius(), 0, 0);
		} else if (Ref<CapsuleShape3D> capsule = shape; capsule.is_valid()) {
			type = 2.0f;
			extents = Vector3(capsule->get_radius(), capsule->get_height() * 0.5f, capsule->get_radius());
		} else if (Ref<CylinderShape3D> cylinder = shape; cylinder.is_valid()) {
			type = 3.0f;
			extents = Vector3(cylinder->get_radius(), cylinder->get_height() * 0.5f, cylinder->get_radius());
		} else {
			return false;
		}
	}
	r_to_world = to_world;
	r_type = type;
	r_extents = extents;
	return true;
}

// Shape p_index's GPU record and world bounds, placed at p_to_world.
void PXTGI3D::_pack_entry(int p_index, const Transform3D &p_to_world, float p_type, const Vector3 &p_extents, float *r_out, AABB &r_bounds) const {
	const ShapeEntry &entry = shapes[p_index];
	const float type = p_type;
	const Vector3 extents = p_extents;
	const Transform3D to_local = p_to_world.affine_inverse();
	const AABB local_bounds = entry.geometry_type ? entry.local_bounds : (type == 1.0f ? AABB(-Vector3(extents.x, extents.x, extents.x), Vector3(2, 2, 2) * extents.x) : AABB(-extents, extents * 2.0f));
	r_bounds = p_to_world.xform(local_bounds);
	float *p = r_out;
	for (int r = 0; r < 3; r++) {
		p[r * 4 + 0] = to_local.basis.rows[r].x;
		p[r * 4 + 1] = to_local.basis.rows[r].y;
		p[r * 4 + 2] = to_local.basis.rows[r].z;
		p[r * 4 + 3] = to_local.origin[r];
	}
	p[12] = type;
	p[13] = extents.x;
	p[14] = extents.y;
	p[15] = extents.z;
	if (entry.geometry_type) {
		store_int(&p[13], entry.geometry_a);
		store_int(&p[14], entry.geometry_b);
	}
	p[16] = entry.albedo.r;
	p[17] = entry.albedo.g;
	p[18] = entry.albedo.b;
	p[19] = entry.emission.get_luminance() > 0.0f ? entry.albedo.a : 1.0f; // what doesn't glow stops the light
	p[20] = entry.emission.r * entry.glow_strength;
	p[21] = entry.emission.g * entry.glow_strength;
	p[22] = entry.emission.b * entry.glow_strength;
	p[23] = entry.fixed ? 1.0f : 0.0f;
	const Vector3 lo = entry.glow_region.position;
	const Vector3 hi = entry.glow_region.get_end();
	p[24] = lo.x;
	p[25] = lo.y;
	p[26] = lo.z;
	p[27] = entry.glow_region_set ? 1.0f : 0.0f;
	p[28] = hi.x;
	p[29] = hi.y;
	p[30] = hi.z;
	p[31] = entry.traced >= 0 ? 1.0f : 0.0f; // a traced mesh: its hits never take the screen's light
}

// Shape p_index's GPU record and world bounds, from its node; false when it can't be traced.
bool PXTGI3D::_write_entry(int p_index, float *r_out, AABB &r_bounds) const {
	Transform3D to_world;
	float type;
	Vector3 extents;
	if (!_shape_frame(p_index, to_world, type, extents)) {
		return false;
	}
	_pack_entry(p_index, to_world, type, extents, r_out, r_bounds);
	return true;
}

// As _write_entry, also noting where the shape sits on its body, for the frames its body moves.
bool PXTGI3D::_refresh_entry(int p_index, float *r_out, AABB &r_bounds) {
	ShapeEntry &entry = shapes[p_index];
	entry.posed = false;
	if (!_shape_frame(p_index, entry.in_body, entry.type, entry.extents)) {
		return false;
	}
	const Transform3D to_world = entry.in_body;
	_pack_entry(p_index, to_world, entry.type, entry.extents, r_out, r_bounds);
	if (!entry.mesh_proxy && entry.traced < 0) {
		const Node3D *body = ObjectDB::get_instance<CollisionShape3D>(entry.shape_node)->get_parent_node_3d();
		if (body) {
			entry.in_body = body->get_global_transform().affine_inverse() * to_world;
			entry.posed = true;
		}
	}
	return true;
}

// The bodies PhysX reported moving in the last step: only their shapes are rewritten (null when the world isn't
// simulated by PhysX: then every shape is checked).
static GodotPhysXSpace3D *physx_space(Node3D *p_node) {
	GodotPhysXServer3D *server = GodotPhysXServer3D::get_singleton();
	if (server == nullptr || !p_node->is_inside_world()) {
		return nullptr;
	}
	return server->get_space(p_node->get_world_3d()->get_space());
}

// The shapes' records and their tree, refreshed for what changed: a rescan that finds different shapes rebuilds the
// tree; otherwise only the shapes on bodies PhysX moved are rewritten, placed from the bodies' poses (and a slice of
// every shape each frame from its node, to catch bodies moved outside the simulation and shapes edited, hidden or
// disabled) and the tree is refit around them, rebuilt after a while of motion to stay tight.
void PXTGI3D::_update_primitives(PhysXGIEffect::Snapshot &r_snapshot) {
	constexpr int PF = PhysXGIEffect::PRIMITIVE_FLOATS;
	bool rebuild = false;
	// The shapes found again when tracked nodes came or went, at most every 10 frames (a stream of spawned debris
	// doesn't rebuild the tree every frame).
	if (tracked_root.is_null() || (tracked_changed && ++frames_since_rescan >= 10)) {
		const uint32_t before = shape_signature;
		_rescan();
		rebuild = shape_signature != before;
	}
	// The traced meshes in this frame's pose, in place in their part of the geometry (its own upload); a mesh not drawn
	// keeps its last pose, and its shape goes untraced.
	bool skinned = false;
	for (ShapeEntry &entry : shapes) {
		if (entry.traced < 0) {
			continue;
		}
		TracedMesh &traced = traced_meshes[entry.traced];
		float *nodes = dynamic_geometry.ptrw() + traced.at;
		if (_skin_traced(traced, nodes, nodes + traced.nodes.size())) {
			entry.local_bounds = traced.bounds;
			skinned = true;
		}
	}
	if (skinned) {
		dynamic_version = ++versions;
	}
	const int n = shapes.size();
	LocalVector<int> changed;
	if (rebuild || entry_floats.size() != uint32_t(n * PF)) {
		entry_floats.resize(n * PF);
		entry_bounds.resize(n);
		entry_valid.resize(n);
		for (int i = 0; i < n; i++) {
			entry_valid[i] = _refresh_entry(i, &entry_floats[i * PF], entry_bounds[i]);
		}
		rebuild = true;
	} else {
		// Each candidate with the pose of the PhysX body that moved it (its shapes placed from it), or none (read from
		// its node).
		LocalVector<Pair<int, const Transform3D *>> candidates;
		GodotPhysXSpace3D *space = physx_space(this);
		LocalVector<int> restyled;
		_restyle_slice(restyled);
		for (int i : restyled) {
			candidates.push_back({ i, nullptr });
		}
		if (space == nullptr) {
			// Not on PhysX: no list of the bodies that moved; each body's transform against last frame's tells.
			for (const KeyValue<ObjectID, LocalVector<int>> &E : body_entries) {
				const Node3D *body = ObjectDB::get_instance<Node3D>(E.key);
				if (body == nullptr || !body->is_inside_tree()) {
					continue;
				}
				const Transform3D pose = body->get_global_transform();
				Transform3D *last = body_poses.getptr(E.key);
				if (last == nullptr || *last != pose) {
					body_poses[E.key] = pose;
					moved_poses[E.key] = pose;
				}
			}
		}
		{
			for (const KeyValue<ObjectID, Transform3D> &E : moved_poses) {
				if (const LocalVector<int> *list = body_entries.getptr(E.key)) {
					for (int i : *list) {
						candidates.push_back({ i, &E.value });
					}
				}
			}
			for (int i : proxy_entries) {
				candidates.push_back({ i, nullptr });
			}
			// And a slice of every shape read from its node (all in half a second), for bodies moved outside the
			// simulation and shapes edited, hidden or disabled.
			for (int k = 0; k < n / 30 + 1 && n > 0; k++) {
				candidates.push_back({ int(verify_cursor++ % uint32_t(n)), nullptr });
			}
		}
		float scratch[PF];
		AABB bounds;
		for (const Pair<int, const Transform3D *> &c : candidates) {
			const int i = c.first;
			const ShapeEntry &entry = shapes[i];
			bool valid;
			if (c.second && entry.posed && entry_valid[i]) {
				_pack_entry(i, *c.second * entry.in_body, entry.type, entry.extents, scratch, bounds);
				valid = true;
			} else {
				valid = _refresh_entry(i, scratch, bounds);
			}
			if (valid != bool(entry_valid[i])) {
				rebuild = true;
			}
			entry_valid[i] = valid;
			if (valid && memcmp(scratch, &entry_floats[i * PF], sizeof(scratch)) != 0) {
				memcpy(&entry_floats[i * PF], scratch, sizeof(scratch));
				entry_bounds[i] = bounds;
				changed.push_back(i);
			}
		}
		if (rebuild) {
			for (int i = 0; i < n; i++) {
				entry_valid[i] = _refresh_entry(i, &entry_floats[i * PF], entry_bounds[i]);
			}
		}
	}
	// A traced mesh's record stays the same as it moves (its triangles are in world space): only its bounds change.
	for (int i = 0; i < n; i++) {
		if (shapes[i].traced >= 0 && entry_valid[i] && entry_bounds[i] != shapes[i].local_bounds) {
			entry_bounds[i] = shapes[i].local_bounds;
			changed.push_back(i);
		}
	}
	// A refit keeps the grouping of the last build: as a pile tumbles, its boxes loosen and overlap and every ray walks
	// more of the tree (a collapsing pile doubled the trace). Rebuilt every quarter second of motion.
	if (!changed.is_empty() && ++moves_since_build > 15) {
		rebuild = true;
	}

	if (rebuild) {
		LocalVector<BuildItem> items;
		for (int i = 0; i < n; i++) {
			if (entry_valid[i]) {
				const AABB &b = entry_bounds[i];
				items.push_back({ b, b.get_center(), i, b.position, b.position + b.size });
			}
		}
		ordered_floats.clear();
		tree_nodes.clear();
		leaf_order.clear();
		// With triangle meshes, leaves of one shape (the walk enters a mesh straight from its leaf).
		tree_mesh_walk = mesh_shapes;
		if (!items.is_empty()) {
			build_bvh(items, 0, items.size(), entry_floats.ptr(), tree_nodes, ordered_floats, leaf_order, tree_mesh_walk ? 1 : 4);
		}
		entry_slot.resize(n);
		for (int i = 0; i < n; i++) {
			entry_slot[i] = -1;
		}
		for (uint32_t k = 0; k < leaf_order.size(); k++) {
			entry_slot[leaf_order[k]] = k;
		}
		moves_since_build = 0;
	} else if (!changed.is_empty()) {
		// Refit: the moved records into their leaf slots, then every node's box from its children, bottom up (a
		// node's children come after it).
		for (int i : changed) {
			if (entry_slot[i] >= 0) {
				memcpy(&ordered_floats[entry_slot[i] * PF], &entry_floats[i * PF], PF * sizeof(float));
			}
		}
		auto node_box = [&](int p_node) {
			const float *o = &tree_nodes[p_node * PhysXGIEffect::NODE_FLOATS];
			return AABB(Vector3(o[0], o[1], o[2]), Vector3(o[4] - o[0], o[5] - o[1], o[6] - o[2]));
		};
		for (int node = int(tree_nodes.size() / PhysXGIEffect::NODE_FLOATS) - 1; node >= 0; node--) {
			float *o = &tree_nodes[node * PhysXGIEffect::NODE_FLOATS];
			int a;
			int count;
			memcpy(&a, &o[3], sizeof(int));
			memcpy(&count, &o[7], sizeof(int));
			AABB box;
			if (count > 0) {
				box = entry_bounds[leaf_order[a]];
				for (int k = 1; k < count; k++) {
					box.merge_with(entry_bounds[leaf_order[a + k]]);
				}
			} else {
				box = node_box(node + 1).merge(node_box(a));
			}
			o[0] = box.position.x;
			o[1] = box.position.y;
			o[2] = box.position.z;
			o[4] = box.position.x + box.size.x;
			o[5] = box.position.y + box.size.y;
			o[6] = box.position.z + box.size.z;
		}
	}

	if (rebuild || !changed.is_empty()) {
		published_primitives.resize(ordered_floats.size());
		if (ordered_floats.size()) {
			memcpy(published_primitives.ptrw(), ordered_floats.ptr(), ordered_floats.size() * sizeof(float));
		}
		published_nodes.resize(tree_nodes.size());
		if (tree_nodes.size()) {
			memcpy(published_nodes.ptrw(), tree_nodes.ptr(), tree_nodes.size() * sizeof(float));
		}
		published_count = leaf_order.size();
		primitives_version = ++versions;
	}
	r_snapshot.primitives = published_primitives;
	r_snapshot.primitive_count = published_count;
	r_snapshot.nodes = published_nodes;
	r_snapshot.node_count = published_nodes.size() / PhysXGIEffect::NODE_FLOATS;
	r_snapshot.primitives_version = primitives_version;
	r_snapshot.mesh_walk = tree_mesh_walk;
	moved_poses.clear();
}

void PXTGI3D::_publish() {
	if (!is_visible_in_tree()) {
		PhysXGIEffect::remove_settings(get_instance_id());
		return;
	}
	PhysXGIEffect::Snapshot s;
	s.intensity = intensity;
	s.max_distance = max_distance;
	s.world_distance = world_ray_distance;
	s.debug = debug;
	s.debug_view = debug_view;
	s.debug_point = debug_point;
	s.history_serial = history_serial;
	s.cache_reset = cache_reset;
	s.multi_bounce = multi_bounce;
	s.rays_per_texel = rays_per_texel;
	s.light_update_speed = light_update_speed;
	s.emissive_candidates = emissive_candidates;
	s.reflection_mode = reflection_mode;
	s.reflection_cutoff = reflection_cutoff;
	s.reflection_distance = reflection_distance;

	_update_primitives(s);
	const Camera3D *camera = get_viewport() ? get_viewport()->get_camera_3d() : nullptr;
	// Where the lights and emissives are chosen around (and lights faded from, as Godot fades them with distance): the
	// camera drawing the scene; in the editor, the 3D view last looked through, not a camera in the edited scene.
	Vector3 eye = camera ? camera->get_global_position() : get_global_position();
	Vector3 eye_forward = camera ? -camera->get_global_basis().get_column(2).normalized() : Vector3(0, 0, -1);
#ifdef TOOLS_ENABLED
	if (Engine::get_singleton()->is_editor_hint() && Node3DEditor::get_singleton() != nullptr) {
		Node3DEditorViewport *view = Node3DEditor::get_singleton()->get_last_used_viewport();
		if (view != nullptr && view->get_camera_3d() != nullptr) {
			eye = view->get_camera_3d()->get_global_position();
			eye_forward = -view->get_camera_3d()->get_global_basis().get_column(2).normalized();
		}
	}
#endif
	{
		// The emissives sampled directly (up to MAX_EMISSIVES), and how often each is picked: by the light each could give
		// what the camera sees -- its glow times its largest face over the squared distance to the view (the first
		// meters straight ahead of the camera) -- so a big bright panel a room away beats a dim strip at the camera's
		// feet. Those chosen last frame get a head start, so the set changes gradually as the camera moves.
		const Vector3 view_end = eye + eye_forward * 3.0f;
		LocalVector<Pair<float, int>> scored;
		for (int i = 0; i < (int)emissives.size(); i++) {
			Transform3D frame;
			AABB local;
			if (!_emissive_frame(emissives[i], frame, local)) {
				continue;
			}
			const Vector3 center = frame.xform(local.get_center());
			const float sx = (frame.basis.get_column(0) * local.size.x).length();
			const float sy = (frame.basis.get_column(1) * local.size.y).length();
			const float sz = (frame.basis.get_column(2) * local.size.z).length();
			const float face = MAX(MAX(sx * sy, sy * sz), sx * sz);
			const Vector3 nearest = Geometry3D::get_closest_point_to_segment(center, eye, view_end);
			float score = shapes[emissives[i].entry].emission.get_luminance() * emissives[i].strength * face / MAX(center.distance_squared_to(nearest), 1.0f);
			if (chosen_emissives.has(i)) {
				score *= 2.0f;
			}
			if (score > 0.0f) {
				scored.push_back(Pair<float, int>(-score, i));
			}
		}
		scored.sort_custom<PairSort<float, int>>();
		const int count = MIN((int)scored.size(), PhysXGIEffect::Snapshot::MAX_EMISSIVES);
		float total = 0.0f;
		for (int k = 0; k < count; k++) {
			total += -scored[k].first;
		}
		chosen_emissives.clear();
		s.emissive_count = 0;
		for (int k = 0; k < count; k++) {
			const Emissive &emissive = emissives[scored[k].second];
			const int e = emissive.entry;
			Transform3D frame;
			AABB local;
			_emissive_frame(emissive, frame, local);
			s.emissive_count++;
			const Vector3 half = local.size * 0.5f;
			s.emissive_center[k] = frame.xform(local.get_center());
			for (int a = 0; a < 3; a++) {
				Vector3 axis;
				axis[a] = half[a];
				s.emissive_axis[k][a] = frame.basis.xform(axis);
			}
			s.emissive_color[k] = shapes[e].emission;
			s.emissive_strength[k] = emissive.strength;
			s.emissive_facing[k] = _emissive_facing(emissive);
			// Three quarters by the light it gives, a quarter evenly: none goes unpicked for long.
			s.emissive_pick[k] = 0.75f * (-scored[k].first) / MAX(total, 1e-12f) + 0.25f / count;
			s.emissive_slot[k] = e < (int)entry_slot.size() ? entry_slot[e] : -1;
			chosen_emissives.insert(scored[k].second);
		}
	}
	s.geometry = geometry;
	s.geometry_version = geometry_version;
	s.dynamic_geometry = dynamic_geometry;
	s.dynamic_version = dynamic_version;
	// The traced meshes' bounds, grown so a screen pixel on their skin counts as inside.
	s.traced_count = 0;
	for (uint32_t i = 0; i < shapes.size() && s.traced_count < PhysXGIEffect::Snapshot::MAX_TRACED; i++) {
		if (shapes[i].traced >= 0 && i < entry_valid.size() && entry_valid[i]) {
			const AABB box = shapes[i].local_bounds.grow(0.05f);
			s.traced_lo[s.traced_count] = box.position;
			s.traced_hi[s.traced_count] = box.get_end();
			s.traced_count++;
		}
	}

	for (int i : emissive_entries) {
		if (shapes[i].albedo.a < SEE_THROUGH_OPACITY && i < (int)entry_valid.size() && entry_valid[i]) {
			const AABB box = entry_bounds[i].grow(0.02f);
			s.clear_glow = s.has_clear_glow ? s.clear_glow.merge(box) : box;
			s.has_clear_glow = true;
		}
	}

	// The sun: the brightest directional light Godot draws on surfaces (a hidden one, or a sky-only moon, isn't).
	s.sun_color = Color(0, 0, 0);
	for (const ObjectID &id : suns) {
		DirectionalLight3D *light = ObjectDB::get_instance<DirectionalLight3D>(id);
		if (light_presence(light, eye) <= 0.0f || light->get_sky_mode() == DirectionalLight3D::SKY_MODE_SKY_ONLY) {
			continue;
		}
		const Color color = light_strength(light);
		if (color.get_luminance() > s.sun_color.get_luminance()) {
			s.sun_direction = light->get_global_transform().basis.get_column(2).normalized();
			s.sun_color = color;
		}
	}
	s.omni_count = 0;
	for (const Pair<Light3D *, float> &l : nearest_lights(omnis, eye, PhysXGIEffect::Snapshot::MAX_OMNIS)) {
		const OmniLight3D *omni = static_cast<OmniLight3D *>(l.first);
		const int i = s.omni_count++;
		s.omni_position[i] = omni->get_global_position();
		s.omni_inv_range[i] = 1.0f / MAX(omni->get_param(Light3D::PARAM_RANGE), 0.001f);
		s.omni_color[i] = light_strength(omni) * l.second;
		s.omni_attenuation[i] = omni->get_param(Light3D::PARAM_ATTENUATION);
	}
	s.spot_count = 0;
	for (const Pair<Light3D *, float> &l : nearest_lights(spots, eye, PhysXGIEffect::Snapshot::MAX_SPOTS)) {
		const SpotLight3D *spot = static_cast<SpotLight3D *>(l.first);
		const int i = s.spot_count++;
		const Transform3D xf = spot->get_global_transform();
		s.spot_position[i] = xf.origin;
		s.spot_inv_range[i] = 1.0f / MAX(spot->get_param(Light3D::PARAM_RANGE), 0.001f);
		s.spot_direction[i] = -xf.basis.get_column(2).normalized();
		s.spot_cos_angle[i] = Math::cos(Math::deg_to_rad(spot->get_param(Light3D::PARAM_SPOT_ANGLE)));
		s.spot_color[i] = light_strength(spot) * l.second;
		s.spot_attenuation[i] = spot->get_param(Light3D::PARAM_ATTENUATION);
		s.spot_cone_attenuation[i] = 1.0f / MAX(spot->get_param(Light3D::PARAM_SPOT_ATTENUATION), 0.001f);
	}
	// Reflection probes: inside their box Godot's scene shader replaces the GI buffers' ambient (ambient mode other
	// than Disabled) and reflections (intensity above 0) with the probe's, so those pixels needn't be traced. Only
	// where the override is whole -- inside the blend distance, less a margin for the filters' neighbors -- and only
	// for probes reaching every layer (the trace can't tell a pixel's layers).
	s.probe_count = 0;
	for (const ObjectID &id : probes) {
		ReflectionProbe *probe = ObjectDB::get_instance<ReflectionProbe>(id);
		if (probe == nullptr || !probe->is_inside_tree() || !probe->is_visible_in_tree() || (probe->get_reflection_mask() & 0xFFFFF) != 0xFFFFF) {
			continue;
		}
		const int overrides = (probe->get_ambient_mode() != ReflectionProbe::AMBIENT_DISABLED ? 1 : 0) | (probe->get_intensity() > 0.0f ? 2 : 0);
		const Vector3 core = probe->get_size() * 0.5f - Vector3(1, 1, 1) * (probe->get_blend_distance() + 0.25f);
		if (overrides == 0 || core.x <= 0.0f || core.y <= 0.0f || core.z <= 0.0f || s.probe_count == PhysXGIEffect::Snapshot::MAX_PROBES) {
			continue;
		}
		Transform3D xf = probe->get_global_transform();
		xf.basis.orthonormalize();
		const int i = s.probe_count++;
		s.probe_to_local[i] = xf.affine_inverse();
		s.probe_core[i] = core;
		s.probe_overrides[i] = overrides;
	}
	s.light_changed = fresh_frames > 0;
	s.world = get_world_3d()->get_instance_id();
	PhysXGIEffect::set_settings(get_instance_id(), s);
	// SDFGI is the switch that makes surfaces read the GI buffer, and what lights those that can't: alpha-blended ones
	// (and volumetric fog) take its probes' light instead. Two cascades, with the sky and a bounce; the cells are small
	// because larger ones let the sky into closed rooms.
	Ref<Environment> env = camera && camera->get_environment().is_valid() ? camera->get_environment() : get_world_3d()->get_environment();
	if (environment.is_valid() && environment != env) {
		environment->set_sdfgi_enabled(environment->is_sdfgi_enabled());
	}
	environment = env;
	if (env.is_valid()) {
		RenderingServer::get_singleton()->environment_set_sdfgi(env->get_rid(), true, 2, 0.2f, RSE::ENV_SDFGI_Y_SCALE_100_PERCENT, false, 0.5f, true, 1.0f, 1.1f, 1.1f);
	}

	// Anything that changes the light (shapes moved, lights, settings) means converging again.
	uint32_t h = hash_murmur3_one_64(s.primitives_version);
	h = hash_murmur3_one_float(s.intensity, h);
	h = hash_murmur3_one_float(s.max_distance, h);
	h = hash_murmur3_one_float(s.world_distance, h);
	h = hash_murmur3_one_32(s.debug | (s.reflection_mode << 4) | (s.multi_bounce ? 256 : 0) | (s.rays_per_texel << 10), h);
	h = hash_murmur3_one_float(s.sun_direction.x + s.sun_direction.y * 3.1f + s.sun_direction.z * 7.3f + s.sun_color.get_luminance(), h);
	for (int i = 0; i < s.spot_count; i++) {
		h = hash_murmur3_one_float(s.spot_position[i].x + s.spot_direction[i].y * 3.1f + s.spot_direction[i].z * 7.3f + s.spot_color[i].get_luminance(), h);
	}
	for (int i = 0; i < s.omni_count; i++) {
		h = hash_murmur3_one_float(s.omni_position[i].x + s.omni_position[i].y * 3.1f + s.omni_position[i].z * 7.3f + s.omni_color[i].get_luminance(), h);
	}
	if (h != last_hash) {
		last_hash = h;
		PhysXGIEffect::unsettle();
	}
	// The light sources themselves (which and how bright): a lamp switched off or an emitter gone shouldn't glow on in
	// the radiance cache for seconds. Published from the next frame, for 60 frames.
	// Every light and emissive of the scene, not the ones chosen for the camera: walking about changes which are
	// chosen, not the light.
	uint32_t sources = hash_murmur3_one_32(omnis.size() | (spots.size() << 10) | (emissive_entries.size() << 20));
	sources = hash_murmur3_one_float(s.sun_color.r + s.sun_color.g * 3.1f + s.sun_color.b * 7.3f, sources);
	for (const LocalVector<ObjectID> *list : { &omnis, &spots }) {
		for (const ObjectID &id : *list) {
			const Light3D *light = ObjectDB::get_instance<Light3D>(id);
			const Color c = light != nullptr && light->is_inside_tree() && light->is_visible_in_tree() ? light_strength(light) : Color(0, 0, 0);
			sources = hash_murmur3_one_float(c.r + c.g * 3.1f + c.b * 7.3f, sources);
		}
	}
	for (int i : emissive_entries) {
		const Color &c = shapes[i].emission;
		sources = hash_murmur3_one_float(c.r + c.g * 3.1f + c.b * 7.3f, sources);
	}
	if (sources != last_sources_hash) {
		last_sources_hash = sources;
		fresh_frames = 60;
	} else if (fresh_frames > 0) {
		fresh_frames--;
	}
}

void PXTGI3D::_notification(int p_what) {
	if (RenderingServer::get_singleton()->get_current_rendering_method() != "forward_plus") {
		return;
	}
	switch (p_what) {
		case NOTIFICATION_ENTER_WORLD: {
			if (is_visible_in_tree()) {
				_activate();
			}
		} break;
		case NOTIFICATION_EXIT_WORLD: {
			_deactivate();
		} break;
		case NOTIFICATION_VISIBILITY_CHANGED: {
			// Hidden, the node steps aside entirely, as if it had left the world: Godot's own GI is back.
			if (is_visible_in_tree() && is_inside_world()) {
				_activate();
			} else {
				_deactivate();
			}
		} break;
		case NOTIFICATION_INTERNAL_PHYSICS_PROCESS: {
			// The physics thread is parked here: the bodies PhysX moved are read now, placed in the next frame.
			if (GodotPhysXSpace3D *space = physx_space(this)) {
				for (const GodotPhysXBody3D *body : space->get_awake_bodies()) {
					moved_poses[body->get_instance_id()] = body->get_transform();
				}
			}
		} break;
		case NOTIFICATION_INTERNAL_PROCESS: {
			if (!attached_world.is_valid()) {
				return;
			}
			_publish();
			PhysXGIEffect::install(get_world_3d().ptr(), get_viewport() ? get_viewport()->get_camera_3d() : nullptr);
			if (debug_view != 0) {
				_draw_debug();
			}
#ifdef TOOLS_ENABLED
			// The editor draws only when something changes: keep it drawing until the GI has converged (and while a debug
			// view is on, which follows every frame).
			if (Engine::get_singleton()->is_editor_hint() && (PhysXGIEffect::settling() || debug_view != 0)) {
				Main::force_redraw();
			}
#endif
		} break;
	}
}

PackedStringArray PXTGI3D::get_configuration_warnings() const {
	PackedStringArray warnings = Node3D::get_configuration_warnings();
	if (RenderingServer::get_singleton()->get_current_rendering_method() != "forward_plus") {
		warnings.push_back(RTR("PXTGI3D only works with the Forward+ renderer: with Mobile or Compatibility it does nothing."));
	}
	// Reflection probes set so that Godot's shading takes over from PXTGI inside their box (found only here, when the
	// warnings are asked for).
	if (is_inside_tree()) {
		PackedStringArray ambient;
		PackedStringArray drawn_by_godot;
		PackedStringArray unshadowed;
		const TypedArray<Node> found = _scan_root()->find_children("*", "ReflectionProbe", true, false);
		for (const Variant &v : found) {
			const ReflectionProbe *probe = Object::cast_to<ReflectionProbe>(v);
			if (probe == nullptr || !probe->is_visible_in_tree()) {
				continue;
			}
			if (probe->get_ambient_mode() != ReflectionProbe::AMBIENT_DISABLED) {
				ambient.push_back(probe->get_name());
			}
			if (reflection_mode == 3) {
				if (probe->get_intensity() > 0.0f) {
					drawn_by_godot.push_back(probe->get_name());
				} else if (!probe->are_shadows_enabled()) {
					unshadowed.push_back(probe->get_name());
				}
			}
		}
		auto names = [](const PackedStringArray &p_names) {
			String list;
			for (int i = 0; i < MIN(p_names.size(), 3); i++) {
				list += (i > 0 ? ", \"" : "\"") + p_names[i] + "\"";
			}
			return p_names.size() > 3 ? vformat(RTR("%s and %d more"), list, p_names.size() - 3) : list;
		};
		if (!ambient.is_empty()) {
			warnings.push_back(vformat(RTR("ReflectionProbe %s: its ambient mode isn't Disabled, so inside its box Godot replaces PXTGI's bounce light with the probe's ambient light."), names(ambient)));
		}
		if (!drawn_by_godot.is_empty()) {
			warnings.push_back(vformat(RTR("Reflection mode is Traced + Probes, but ReflectionProbe %s has an intensity above 0: inside its box Godot draws the probe's reflection instead of PXTGI's. Set its intensity to 0 to let PXTGI use it."), names(drawn_by_godot)));
		}
		if (!unshadowed.is_empty()) {
			warnings.push_back(vformat(RTR("Reflection mode is Traced + Probes, but ReflectionProbe %s has shadows off: its capture has no shadows, so what lies in shadow is reflected as if lit. Turn on its Enable Shadows."), names(unshadowed)));
		}
	}
	return warnings;
}

void PXTGI3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_intensity", "intensity"), &PXTGI3D::set_intensity);
	ClassDB::bind_method(D_METHOD("get_intensity"), &PXTGI3D::get_intensity);
	ClassDB::bind_method(D_METHOD("set_max_distance", "distance"), &PXTGI3D::set_max_distance);
	ClassDB::bind_method(D_METHOD("get_max_distance"), &PXTGI3D::get_max_distance);
	ClassDB::bind_method(D_METHOD("set_world_ray_distance", "distance"), &PXTGI3D::set_world_ray_distance);
	ClassDB::bind_method(D_METHOD("get_world_ray_distance"), &PXTGI3D::get_world_ray_distance);
	ClassDB::bind_method(D_METHOD("set_rays_per_texel", "rays"), &PXTGI3D::set_rays_per_texel);
	ClassDB::bind_method(D_METHOD("get_rays_per_texel"), &PXTGI3D::get_rays_per_texel);
	ClassDB::bind_method(D_METHOD("set_light_update_speed", "speed"), &PXTGI3D::set_light_update_speed);
	ClassDB::bind_method(D_METHOD("get_light_update_speed"), &PXTGI3D::get_light_update_speed);
	ClassDB::bind_method(D_METHOD("set_emissive_candidates", "candidates"), &PXTGI3D::set_emissive_candidates);
	ClassDB::bind_method(D_METHOD("get_emissive_candidates"), &PXTGI3D::get_emissive_candidates);
	ClassDB::bind_method(D_METHOD("set_multi_bounce", "enabled"), &PXTGI3D::set_multi_bounce);
	ClassDB::bind_method(D_METHOD("get_multi_bounce"), &PXTGI3D::get_multi_bounce);
	ClassDB::bind_method(D_METHOD("set_reflection_mode", "mode"), &PXTGI3D::set_reflection_mode);
	ClassDB::bind_method(D_METHOD("get_reflection_mode"), &PXTGI3D::get_reflection_mode);
	ClassDB::bind_method(D_METHOD("set_reflection_roughness_cutoff", "roughness"), &PXTGI3D::set_reflection_roughness_cutoff);
	ClassDB::bind_method(D_METHOD("get_reflection_roughness_cutoff"), &PXTGI3D::get_reflection_roughness_cutoff);
	ClassDB::bind_method(D_METHOD("set_reflection_distance", "distance"), &PXTGI3D::set_reflection_distance);
	ClassDB::bind_method(D_METHOD("get_reflection_distance"), &PXTGI3D::get_reflection_distance);
	ClassDB::bind_method(D_METHOD("set_debug", "mode"), &PXTGI3D::set_debug);
	ClassDB::bind_method(D_METHOD("get_debug"), &PXTGI3D::get_debug);
	ClassDB::bind_method(D_METHOD("set_debug_view", "view"), &PXTGI3D::set_debug_view);
	ClassDB::bind_method(D_METHOD("get_debug_view"), &PXTGI3D::get_debug_view);
	ClassDB::bind_method(D_METHOD("set_debug_point", "point"), &PXTGI3D::set_debug_point);
	ClassDB::bind_method(D_METHOD("get_debug_point"), &PXTGI3D::get_debug_point);
	ClassDB::bind_method(D_METHOD("get_debug_rays"), &PXTGI3D::get_debug_rays);
	ClassDB::bind_method(D_METHOD("reset_history", "cache"), &PXTGI3D::reset_history, DEFVAL(false));
	ClassDB::bind_method(D_METHOD("get_debug_stats"), &PXTGI3D::get_debug_stats);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "intensity", PROPERTY_HINT_RANGE, "0,4,0.01,or_greater"), "set_intensity", "get_intensity");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_distance", PROPERTY_HINT_RANGE, "0.1,20,0.1,or_greater"), "set_max_distance", "get_max_distance");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "world_ray_distance", PROPERTY_HINT_RANGE, "1,100,0.5,or_greater,suffix:m"), "set_world_ray_distance", "get_world_ray_distance");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "rays_per_texel", PROPERTY_HINT_RANGE, "1,4,1"), "set_rays_per_texel", "get_rays_per_texel");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "light_update_speed", PROPERTY_HINT_RANGE, "0.5,4,0.05"), "set_light_update_speed", "get_light_update_speed");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "emissive_candidates", PROPERTY_HINT_RANGE, "1,16,1"), "set_emissive_candidates", "get_emissive_candidates");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "multi_bounce"), "set_multi_bounce", "get_multi_bounce");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "reflection_mode", PROPERTY_HINT_ENUM, "Godot,Screen Space,Traced,Traced + Probes"), "set_reflection_mode", "get_reflection_mode");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "reflection_roughness_cutoff", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_reflection_roughness_cutoff", "get_reflection_roughness_cutoff");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "reflection_distance", PROPERTY_HINT_RANGE, "1,200,0.5,or_greater,suffix:m"), "set_reflection_distance", "get_reflection_distance");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "debug", PROPERTY_HINT_ENUM, "Off,Last Frame,Round Trip,World Only,World Hits,World Position"), "set_debug", "get_debug");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "debug_view", PROPERTY_HINT_ENUM, "Off,Rays,Cache,Stats"), "set_debug_view", "get_debug_view");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR2, "debug_point"), "set_debug_point", "get_debug_point");
}

Dictionary PXTGI3D::get_debug_stats() const {
	uint32_t c[PhysXGIEffect::STAT_COUNT];
	const uint64_t serial = PhysXGIEffect::get_debug_stats(c);
	Dictionary d;
	d["frame"] = (int64_t)serial;
	d["rays"] = c[0];
	d["ray_hit_fraction"] = c[0] > 0 ? double(c[1]) / c[0] : 0.0;
	d["nan_texels"] = c[2];
	d["texels"] = c[3];
	d["fresh_hit_fraction"] = c[3] > 0 ? c[4] / (10000.0 * c[3]) : 0.0;
	d["accum_hit_fraction"] = c[3] > 0 ? c[5] / (10000.0 * c[3]) : 0.0;
	d["history_texels"] = c[6];
	d["history_hit_fraction"] = c[6] > 0 ? c[7] / (10000.0 * c[6]) : 0.0;
	d["fresh_light"] = c[3] > 0 ? c[8] / (10000.0 * c[3]) : 0.0;
	d["accum_light"] = c[3] > 0 ? c[9] / (10000.0 * c[3]) : 0.0;
	d["fresh_texels_missing"] = c[10];
	d["accum_texels_missing"] = c[11];
	d["pixels"] = c[12];
	d["resolved_hit_fraction"] = c[12] > 0 ? c[13] / (1000.0 * c[12]) : 0.0;
	d["resolved_pixels_missing"] = c[14];
	return d;
}

void PXTGI3D::reset_history(bool p_cache) {
	history_serial++;
	cache_reset = p_cache;
}

TypedArray<Dictionary> PXTGI3D::get_debug_rays() const {
	LocalVector<PhysXGIEffect::DebugRay> rays;
	PhysXGIEffect::get_debug_rays(rays);
	TypedArray<Dictionary> out;
	for (const PhysXGIEffect::DebugRay &ray : rays) {
		Dictionary d;
		d["from"] = ray.from;
		d["to"] = ray.to;
		d["kind"] = ray.kind;
		d["light"] = ray.light;
		out.push_back(d);
	}
	return out;
}

void PXTGI3D::set_debug_view(int p_value) {
	debug_view = CLAMP(p_value, 0, 3);
	debug_ray_history.clear();
	if (debug_view == 0) {
		_clear_debug();
	}
}

void PXTGI3D::_clear_debug() {
	if (debug_mesh != nullptr) {
		debug_mesh->queue_free();
		debug_mesh = nullptr;
	}
	debug_lines.unref();
	if (debug_canvas_item.is_valid()) {
		RenderingServer::get_singleton()->free_rid(debug_canvas_item);
		debug_canvas_item = RID();
	}
	debug_ray_history.clear();
}

// The debug views, drawn over everything (walls too, so a ray that goes through one shows). Rays: each of the debug
// point's texel's rays over the last 16 frames, from its start to where it ended, colored by how it ended (green: hit a
// surface on screen, yellow: hit a collision shape, cyan: left the scene, red: hit nothing within reach), its last fifth
// in the light it brought back. Cache: each cell in use within 40 m, a small square facing its normal, in the light
// leaving it; cells no ray has used for a second are drawn dim. In a running game they're drawn on the viewport's canvas
// (exposure and glow would wash 3D lines out in a dark place); in the editor, as lines in the scene.
void PXTGI3D::_draw_debug() {
	struct Segment {
		Vector3 a, b;
		Color color;
	};
	struct Quad {
		Vector3 q[4];
		Color color;
	};
	LocalVector<Segment> segments;
	LocalVector<Quad> quads;
	auto tone = [](const Color &p_light) {
		return Color(p_light.r / (1.0f + p_light.r), p_light.g / (1.0f + p_light.g), p_light.b / (1.0f + p_light.b));
	};
	if (debug_view == 3) {
		// The stats view draws nothing (get_debug_stats() reads it).
		if (debug_lines.is_valid()) {
			debug_lines->clear_surfaces();
		}
		if (debug_canvas_item.is_valid()) {
			RenderingServer::get_singleton()->canvas_item_clear(debug_canvas_item);
		}
		return;
	}
	if (debug_view == 1) {
		LocalVector<PhysXGIEffect::DebugRay> rays;
		const uint64_t serial = PhysXGIEffect::get_debug_rays(rays);
		if (serial != debug_serial) {
			debug_serial = serial;
			for (const PhysXGIEffect::DebugRay &ray : rays) {
				debug_ray_history.push_back(ray);
			}
			while (debug_ray_history.size() > 64) {
				debug_ray_history.remove_at(0);
			}
		}
		static const Color kinds[4] = { Color(0.2f, 1.0f, 0.2f), Color(1.0f, 0.9f, 0.1f), Color(0.1f, 0.9f, 1.0f), Color(1.0f, 0.15f, 0.1f) };
		for (const PhysXGIEffect::DebugRay &ray : debug_ray_history) {
			const Vector3 tail = ray.from.lerp(ray.to, 0.8f);
			segments.push_back({ ray.from, tail, kinds[CLAMP(ray.kind, 0, 3)] });
			segments.push_back({ tail, ray.to, tone(ray.light) });
		}
		if (!debug_ray_history.is_empty()) {
			// The texel's surface point: a small white cross.
			const Vector3 o = debug_ray_history[debug_ray_history.size() - 1].from;
			for (int a = 0; a < 3; a++) {
				Vector3 d;
				d[a] = 0.05f;
				segments.push_back({ o - d, o + d, Color(1, 1, 1) });
			}
		}
	} else if (debug_view == 2) {
		LocalVector<PhysXGIEffect::DebugCell> cells;
		PhysXGIEffect::get_debug_cells(cells);
		// Scaled so the brightest cells (the 95th percentile) are white: what matters is where light is, relative to the rest.
		LocalVector<float> lums;
		for (const PhysXGIEffect::DebugCell &cell : cells) {
			lums.push_back(cell.light.get_luminance());
		}
		lums.sort();
		const float bright = lums.is_empty() ? 1.0f : MAX(lums[uint32_t(lums.size() * 0.95f)], 1e-6f);
		for (const PhysXGIEffect::DebugCell &cell : cells) {
			const Vector3 n = cell.normal.normalized();
			const Vector3 t = n.cross(Math::abs(n.y) < 0.99f ? Vector3(0, 1, 0) : Vector3(1, 0, 0)).normalized() * 0.02f;
			const Vector3 b = n.cross(t);
			const Vector3 c = cell.position + n * 0.01f;
			Color color = (cell.light / bright).clamp();
			if (cell.idle > 60) {
				color = color * 0.3f;
			}
			color.a = 1.0f;
			quads.push_back({ { c - t - b, c + t - b, c + t + b, c - t + b }, color });
		}
	}

	RenderingServer *rs = RenderingServer::get_singleton();
	Camera3D *camera = get_viewport() ? get_viewport()->get_camera_3d() : nullptr;
	if (!Engine::get_singleton()->is_editor_hint() && camera != nullptr) {
		if (!debug_canvas_item.is_valid()) {
			debug_canvas_item = rs->canvas_item_create();
			rs->canvas_item_set_parent(debug_canvas_item, get_viewport()->find_world_2d()->get_canvas());
			rs->canvas_item_set_z_index(debug_canvas_item, RSE::CANVAS_ITEM_Z_MAX);
		}
		rs->canvas_item_clear(debug_canvas_item);
		// A point's place on the screen; a segment reaching behind the camera is cut at its near plane.
		const Transform3D to_view = camera->get_camera_transform().affine_inverse();
		const float near_z = -camera->get_near() - 0.01f;
		auto clip = [&](Vector3 &r_a, Vector3 &r_b) {
			const float za = to_view.xform(r_a).z;
			const float zb = to_view.xform(r_b).z;
			if (za > near_z && zb > near_z) {
				return false;
			}
			if (za > near_z) {
				r_a = r_a.lerp(r_b, (za - near_z) / (za - zb));
			} else if (zb > near_z) {
				r_b = r_b.lerp(r_a, (zb - near_z) / (zb - za));
			}
			return true;
		};
		for (Segment &seg : segments) {
			if (clip(seg.a, seg.b)) {
				rs->canvas_item_add_line(debug_canvas_item, camera->unproject_position(seg.a), camera->unproject_position(seg.b), seg.color, 2.0f);
			}
		}
		// Cells as 4 pixel dots at their centers (squares their real size cover the view).
		for (const Quad &quad : quads) {
			const Vector3 center = (quad.q[0] + quad.q[2]) * 0.5f;
			if (!camera->is_position_behind(center)) {
				rs->canvas_item_add_rect(debug_canvas_item, Rect2(camera->unproject_position(center) - Vector2(2, 2), Vector2(4, 4)), quad.color);
			}
		}
		return;
	}
	if (debug_mesh == nullptr) {
		debug_lines.instantiate();
		debug_mesh = memnew(MeshInstance3D);
		debug_mesh->set_mesh(debug_lines);
		debug_mesh->set_as_top_level(true);
		debug_mesh->set_cast_shadows_setting(GeometryInstance3D::SHADOW_CASTING_SETTING_OFF);
		Ref<StandardMaterial3D> material;
		material.instantiate();
		material->set_shading_mode(BaseMaterial3D::SHADING_MODE_UNSHADED);
		material->set_flag(BaseMaterial3D::FLAG_ALBEDO_FROM_VERTEX_COLOR, true);
		material->set_flag(BaseMaterial3D::FLAG_DISABLE_DEPTH_TEST, true);
		material->set_cull_mode(BaseMaterial3D::CULL_DISABLED);
		debug_mesh->set_material_override(material);
		add_child(debug_mesh, false, INTERNAL_MODE_BACK);
		debug_mesh->set_global_transform(Transform3D());
	}
	debug_lines->clear_surfaces();
	if (!segments.is_empty()) {
		debug_lines->surface_begin(Mesh::PRIMITIVE_LINES);
		for (const Segment &seg : segments) {
			debug_lines->surface_set_color(seg.color);
			debug_lines->surface_add_vertex(seg.a);
			debug_lines->surface_add_vertex(seg.b);
		}
		debug_lines->surface_end();
	}
	if (!quads.is_empty()) {
		debug_lines->surface_begin(Mesh::PRIMITIVE_TRIANGLES);
		for (const Quad &quad : quads) {
			debug_lines->surface_set_color(quad.color);
			for (int i : { 0, 1, 2, 0, 2, 3 }) {
				debug_lines->surface_add_vertex(quad.q[i]);
			}
		}
		debug_lines->surface_end();
	}
}
