/**************************************************************************/
/*  flow_scatter_rd.cpp                                                   */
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

#include "flow_scatter_rd.h"

#include "../godot_physx_shader_parse.h"

#include "servers/rendering/renderer_rd/framebuffer_cache_rd.h"
#include "servers/rendering/renderer_rd/storage_rd/texture_storage.h"
#include "servers/rendering/rendering_device.h"
#include "servers/rendering/rendering_device_binds.h"

namespace {

// Shared by both passes (binding 5 in each), spliced in where a pass has @PARAMS_BLOCK@. A plain string, not a
// macro: a raw string literal can't span lines inside a #define on GCC / Clang (MSVC took it).
const char *PARAMS_BLOCK = R"(
layout(set = 0, binding = 5, std140) uniform Params {
	mat4 inv_view_projection; // clip -> world meters
	mat4 view_projection; // world meters -> clip
	vec4 camera; // xyz meters; w: units per meter
	uvec4 level[10]; // NvFlowSparseLevelParams
	vec4 block_size; // Flow units; w: step scale (cells)
	ivec4 counts; // x: layerAndLevel, y: lights, z: shadow steps, w: max steps
	vec4 world_min; // Flow units
	vec4 world_max;
	vec4 albedo; // rgb; w: strength
	vec4 misc; // x: sigma per meter per unit smoke, y: anisotropy, z: shadow reach (m), w: 1 = sample light shadows
	ivec4 size; // xy: the frame; zw: the scattering texture (the frame / res.x)
	ivec4 res; // x: frame pixels per scattering texel, each way; y: the gas depth pass's output (0: depth, 1: transmittance);
	           // z: the gas depth's transmittance, in thousandths
} p;

// The world distance (meters) to what a frame pixel shows (reverse Z: 0 is the far plane).
float scene_distance(ivec2 frame_px, float depth) {
	if (depth <= 1e-7) {
		return 1e6;
	}
	vec2 uv = (vec2(frame_px) + 0.5) / vec2(p.size.xy);
	vec4 h = p.inv_view_projection * vec4(uv * 2.0 - 1.0, depth, 1.0);
	return length(h.xyz / h.w - p.camera.xyz);
}
)";

// Flow's sparse density (bindings 0 and 1 in each pass that marches it), spliced in where a pass has @SPARSE_DECLS@,
// and its lookups (after the params block), where it has @SPARSE_LOOKUP@.
const char *SPARSE_DECLS = R"(
// Flow's density atlas (r: temperature, b: sun light, a: smoke) and its
// sparse table; see NvFlowShader.hlsli for the lookups ported below.
layout(set = 0, binding = 0) uniform sampler3D density_tex;
layout(set = 0, binding = 1, std430) restrict readonly buffer Table {
	uint table_data[];
};
)";

const char *SPARSE_LOOKUP = R"(
#define BLOCK_DIM_BITS (p.level[1].xyz)
#define TABLE_DIM_LESS_ONE (p.level[2].xyz)
#define TABLE_DIM_BITS_X (p.level[3].x)
#define TABLE_DIM_BITS_XY (p.level[3].y)
#define LOCATION_OFFSET (p.level[3].w)
#define BLOCK_LEVEL_OFFSET_GLOBAL (p.level[4].z)
#define DIM_INV (uintBitsToFloat(p.level[7].xyz))

const uint NO_BLOCK = 0xFFFFFFFFu;

uint location_to_block(ivec4 loc) {
	uvec3 bucket = uvec3(loc.xyz) & TABLE_DIM_LESS_ONE;
	uint bucket1d = (bucket.z << TABLE_DIM_BITS_XY) | (bucket.y << TABLE_DIM_BITS_X) | bucket.x;
	uint range_begin = table_data[(bucket1d << 1u) + 0u];
	uint range_end = table_data[(bucket1d << 1u) + 1u];
	for (uint b = range_begin; b < range_end; b++) {
		uint i = (b << 2u) + LOCATION_OFFSET;
		if (int(table_data[i + 0u]) == loc.x && int(table_data[i + 1u]) == loc.y && int(table_data[i + 2u]) == loc.z && int(table_data[i + 3u]) == loc.w) {
			return b;
		}
	}
	return NO_BLOCK;
}

// One block lookup remembered (consecutive samples mostly share a block).
struct Accessor {
	ivec4 location;
	ivec3 offset; // virtual cell -> atlas texel
	bool valid;
};

void accessor_update(inout Accessor a, ivec4 loc) {
	if (loc == a.location) {
		return;
	}
	a.location = loc;
	uint b = location_to_block(loc);
	a.valid = false;
	if (b != NO_BLOCK) {
		uint v = table_data[b + BLOCK_LEVEL_OFFSET_GLOBAL];
		a.valid = (v >> 31u) != 0u;
		ivec3 base = ivec3(int((v << 1u) | 1u) & 0xFFF, int((v >> 10u) | 1u) & 0x7FF, int((v >> 20u) | 1u) & 0x7FF);
		a.offset = base - (loc.xyz << ivec3(BLOCK_DIM_BITS));
	}
}

// Smoke at a point (Flow units); false where no block holds gas.
bool smoke_at(vec3 pos, vec3 cell_inv, inout Accessor a, out float r_smoke) {
	vec3 vidxf = pos * cell_inv;
	ivec4 loc = ivec4(ivec3(floor(vidxf)) >> ivec3(BLOCK_DIM_BITS), p.counts.x);
	accessor_update(a, loc);
	if (!a.valid) {
		r_smoke = 0.0;
		return false;
	}
	r_smoke = textureLod(density_tex, (vidxf + vec3(a.offset)) * DIM_INV, 0.0).a;
	return true;
}

bool intersect_box(vec3 ro, vec3 rd_inv, vec3 bmin, vec3 bmax, out float t0, out float t1) {
	vec3 a = (bmin - ro) * rd_inv;
	vec3 b = (bmax - ro) * rd_inv;
	vec3 lo = min(a, b);
	vec3 hi = max(a, b);
	t0 = max(max(lo.x, lo.y), lo.z);
	t1 = min(min(hi.x, hi.y), hi.z);
	return t1 > max(t0, 0.0);
}

)";

const char *SCATTER_SHADER = R"(
#[compute]
#version 450

layout(local_size_x = 8, local_size_y = 8, local_size_z = 1) in;
@PARAMS_BLOCK@

@SPARSE_DECLS@
layout(set = 0, binding = 2) uniform sampler2D depth_tex;
// The scattered light (rgb) and the scene distance its texel stands for (a,
// meters), at the scattering resolution; the upsample pass adds it to the frame.
layout(set = 0, binding = 3, rgba16f) uniform restrict writeonly image2D scatter_img;

struct Light {
	vec4 position_range;
	vec4 color_decay;
	vec4 direction_cutoff;
	vec4 spot;
	mat4 shadow_matrix;
	vec4 atlas_rect;
	vec4 shadow; // x: opacity, y: bias, zw: omni flip offset
};
layout(set = 0, binding = 4, std430) restrict readonly buffer Lights {
	Light lights[];
};

// Godot's shadow atlas (omni: dual paraboloid; spot: projected).
layout(set = 0, binding = 6) uniform sampler2D shadow_atlas;

@SPARSE_LOOKUP@
// Soft edge of a shadow in the gas, as Godot's volumetric fog (INV_FOG_FADE).
const float SHADOW_FADE = 10.0;

// How much of a light reaches pos_m (meters) past scene objects: its shadow, read
// from Godot's shadow atlas like volumetric_fog_process.glsl does.
float light_shadow(Light L, vec3 pos_m) {
	float opacity = L.shadow.x;
	if (opacity <= 0.001) {
		return 1.0;
	}
	float inv_range = 1.0 / L.position_range.w;
	if (L.direction_cutoff.w < -1.5) {
		// Omni: dual paraboloid.
		vec4 uv_rect = L.atlas_rect;
		vec3 local = (L.shadow_matrix * vec4(pos_m, 1.0)).xyz;
		float shadow_len = length(local);
		vec3 dir = shadow_len > 0.0 ? local / shadow_len : vec3(0.0, 0.0, 1.0);
		if (dir.z >= 0.0) {
			uv_rect.xy += L.shadow.zw;
		}
		dir.z = 1.0 + abs(dir.z);
		vec3 pos = vec3(dir.xy / dir.z, shadow_len - L.shadow.y);
		pos.z = 1.0 - pos.z * inv_range;
		pos.xy = uv_rect.xy + (pos.xy * 0.5 + 0.5) * uv_rect.zw;
		float depth = textureLod(shadow_atlas, pos.xy, 0.0).r;
		return mix(1.0 - opacity, 1.0, exp(min(0.0, pos.z - depth) / inv_range * SHADOW_FADE));
	}
	// Spot: projected.
	vec4 splane = L.shadow_matrix * vec4(pos_m, 1.0);
	splane.z -= L.shadow.y;
	float w = abs(splane.w) > 1e-6 ? splane.w : (splane.w >= 0.0 ? 1e-6 : -1e-6);
	splane /= w;
	vec2 uv = splane.xy * L.atlas_rect.zw + L.atlas_rect.xy;
	float depth = textureLod(shadow_atlas, uv, 0.0).r;
	return mix(1.0 - opacity, 1.0, exp(min(0.0, splane.z - depth) / inv_range * SHADOW_FADE));
}

float ign(vec2 px) {
	return fract(52.9829189 * fract(dot(px, vec2(0.06711056, 0.00583715))));
}

vec3 march(ivec2 px, ivec2 frame_px, float depth) {
	float upm = p.camera.w;
	vec2 uv = (vec2(frame_px) + 0.5) / vec2(p.size.xy);

	// The view ray, in Flow units, out to the scene (reverse Z: 0 is the far plane).
	vec4 near_h = p.inv_view_projection * vec4(uv * 2.0 - 1.0, 1.0, 1.0);
	vec4 far_h = p.inv_view_projection * vec4(uv * 2.0 - 1.0, max(depth, 1e-7), 1.0);
	vec3 cam = p.camera.xyz * upm;
	vec3 hit = far_h.xyz / far_h.w * upm;
	vec3 dir = hit - near_h.xyz / near_h.w * upm;
	float dir_len = length(dir);
	if (dir_len <= 0.0) {
		return vec3(0.0);
	}
	dir /= dir_len;
	float scene_t = depth > 1e-7 ? length(hit - cam) : 1e20;

	vec3 rd_inv = 1.0 / dir;
	float t0;
	float t1;
	if (!intersect_box(cam, rd_inv, p.world_min.xyz, p.world_max.xyz, t0, t1)) {
		return vec3(0.0);
	}
	t0 = max(t0, 0.0);
	t1 = min(t1, scene_t);
	if (t1 <= t0) {
		return vec3(0.0);
	}

	vec3 block = p.block_size.xyz;
	vec3 cell = block / vec3(p.level[0].xyz + 1u);
	vec3 cell_inv = 1.0 / cell;
	float step_len = min(min(cell.x, cell.y), cell.z) * p.block_size.w;
	float sigma = p.misc.x / upm; // per Flow unit, per unit smoke
	float g = p.misc.y;
	float g2 = g * g;
	int light_count = p.counts.y;
	int shadow_steps = p.counts.z;

	Accessor view_acc;
	view_acc.location = ivec4(0x40000000);
	view_acc.valid = false;
	Accessor light_acc;
	light_acc.location = ivec4(0x40000000);
	light_acc.valid = false;

	float transmittance = 1.0;
	vec3 sum = vec3(0.0);
	float t = t0 + step_len * ign(vec2(px));
	for (int i = 0; i < p.counts.w && t < t1; i++) {
		vec3 pos = cam + dir * t;
		float smoke;
		if (!smoke_at(pos, cell_inv, view_acc, smoke)) {
			// An empty block: jump to where the ray leaves it.
			vec3 bmin = vec3(view_acc.location.xyz) * block;
			float b0;
			float b1;
			intersect_box(cam, rd_inv, bmin, bmin + block, b0, b1);
			t = max(b1, t) + step_len * 0.5;
			continue;
		}
		if (smoke > 0.001) {
			float alpha = 1.0 - exp(-smoke * sigma * step_len);
			vec3 in_light = vec3(0.0);
			vec3 pos_m = pos / upm;
			for (int l = 0; l < light_count; l++) {
				Light L = lights[l];
				vec3 ldir;
				float d;
				float atten;
				if (L.direction_cutoff.w < -2.5) {
					// Directional (the sun): the same light everywhere, from one direction.
					ldir = L.direction_cutoff.xyz;
					d = 1e20;
					atten = 1.0;
				} else {
					vec3 to_light = L.position_range.xyz - pos_m;
					d = length(to_light);
					float range = L.position_range.w;
					if (d >= range || d <= 0.0) {
						continue;
					}
					ldir = to_light / d;
					// Godot's own omni falloff (light_functions / scene_forward).
					float nd = d / range;
					nd *= nd;
					nd *= nd;
					nd = max(1.0 - nd, 0.0);
					atten = nd * nd * pow(max(d, 0.0001), -L.color_decay.w);
				}
				if (L.direction_cutoff.w > -1.5) {
					float cutoff = L.direction_cutoff.w;
					float scos = max(dot(-ldir, L.direction_cutoff.xyz), cutoff);
					float rim = max(0.0001, (1.0 - scos) / (1.0 - cutoff));
					atten *= 1.0 - pow(rim, L.spot.x);
				}
				if (atten <= 0.0) {
					continue;
				}
				if (p.misc.w > 0.5) {
					// Scene objects between the light and the point.
					atten *= light_shadow(L, pos_m);
					if (atten <= 0.0) {
						continue;
					}
				}
				// Gas between the point and the light.
				float light_t = 1.0;
				if (shadow_steps > 0) {
					float reach = min(d, p.misc.z) * upm;
					float ds = reach / float(shadow_steps);
					float od = 0.0;
					for (int s = 0; s < shadow_steps; s++) {
						float ls;
						smoke_at(pos + ldir * (ds * (float(s) + 0.5)), cell_inv, light_acc, ls);
						od += ls;
					}
					light_t = exp(-od * sigma * ds);
				}
				// Henyey-Greenstein, scaled so isotropic (g = 0) is 1.
				float c = dot(dir, ldir);
				float phase = (1.0 - g2) / pow(max(1.0 + g2 - 2.0 * g * c, 1e-4), 1.5);
				in_light += L.color_decay.rgb * (atten * phase * light_t);
			}
			sum += transmittance * alpha * in_light;
			transmittance *= 1.0 - alpha;
			if (transmittance < 0.01) {
				break;
			}
		}
		t += step_len;
	}
	return sum * p.albedo.rgb * p.albedo.w;
}

void main() {
	ivec2 px = ivec2(gl_GlobalInvocationID.xy);
	if (px.x >= p.size.z || px.y >= p.size.w) {
		return;
	}
	// The frame pixel this texel stands for: the middle of its res x res footprint.
	int r = p.res.x;
	ivec2 frame_px = min(px * r + r / 2, p.size.xy - 1);
	float depth = texelFetch(depth_tex, frame_px, 0).r;
	imageStore(scatter_img, px, vec4(march(px, frame_px, depth), scene_distance(frame_px, depth)));
}
)";

// Where the gas in front of each pixel turns mostly opaque, as Flow's own ray marcher sees it (each step's opacity
// min(smoke, 1) x (1 - exp(-attenuation x step))): the depth there (clip space, reverse Z), or 0 where the gas never
// gets that thick before the scene. Written into the frame's depth before transparent geometry, so transparent objects
// behind dense gas are hidden by it and those in front draw over it.
const char *GAS_DEPTH_SHADER = R"(
#[compute]
#version 450

layout(local_size_x = 8, local_size_y = 8, local_size_z = 1) in;
@PARAMS_BLOCK@
@SPARSE_DECLS@
layout(set = 0, binding = 2) uniform sampler2D depth_tex;
layout(set = 0, binding = 3, r32f) uniform restrict writeonly image2D gas_depth_img;
@SPARSE_LOOKUP@

// out: the depth where the gas turns mostly opaque (p.res.y 0), or how much of what's behind it the gas up to the
// scene lets through (p.res.y 1: Transparent Sorting Split, the gas in front of a transparent surface).
float gas_depth(ivec2 px, float depth) {
	bool transmittance_out = p.res.y == 1;
	// The gas is solid for sorting where less than this much of what's behind it shows through.
	float opaque_transmittance = float(p.res.z) * 0.001;
	float none = transmittance_out ? 1.0 : 0.0;
	float upm = p.camera.w;
	vec2 uv = (vec2(px) + 0.5) / vec2(p.size.xy);
	vec4 near_h = p.inv_view_projection * vec4(uv * 2.0 - 1.0, 1.0, 1.0);
	vec4 far_h = p.inv_view_projection * vec4(uv * 2.0 - 1.0, max(depth, 1e-7), 1.0);
	vec3 cam = p.camera.xyz * upm;
	vec3 hit = far_h.xyz / far_h.w * upm;
	vec3 dir = hit - near_h.xyz / near_h.w * upm;
	float dir_len = length(dir);
	if (dir_len <= 0.0) {
		return none;
	}
	dir /= dir_len;
	float scene_t = depth > 1e-7 ? length(hit - cam) : 1e20;
	vec3 rd_inv = 1.0 / dir;
	float t0;
	float t1;
	if (!intersect_box(cam, rd_inv, p.world_min.xyz, p.world_max.xyz, t0, t1)) {
		return none;
	}
	t0 = max(t0, 0.0);
	t1 = min(t1, scene_t);
	if (t1 <= t0) {
		return none;
	}
	vec3 block = p.block_size.xyz;
	vec3 cell = block / vec3(p.level[0].xyz + 1u);
	vec3 cell_inv = 1.0 / cell;
	float step_len = min(min(cell.x, cell.y), cell.z) * p.block_size.w;
	float step_alpha = 1.0 - exp(-p.misc.x / upm * step_len);
	Accessor acc;
	acc.location = ivec4(0x40000000);
	acc.valid = false;
	float transmittance = 1.0;
	float t = t0 + step_len * 0.5;
	for (int i = 0; i < p.counts.w && t < t1; i++) {
		vec3 pos = cam + dir * t;
		float smoke;
		if (!smoke_at(pos, cell_inv, acc, smoke)) {
			vec3 bmin = vec3(acc.location.xyz) * block;
			float b0;
			float b1;
			intersect_box(cam, rd_inv, bmin, bmin + block, b0, b1);
			t = max(b1, t) + step_len * 0.5;
			continue;
		}
		transmittance *= 1.0 - min(smoke, 1.0) * step_alpha;
		if (transmittance_out) {
			if (transmittance < 0.001) {
				return 0.0;
			}
		} else if (transmittance < opaque_transmittance) {
			vec4 clip = p.view_projection * vec4(pos / upm, 1.0);
			return clamp(clip.z / clip.w, 1e-6, 1.0);
		}
		t += step_len;
	}
	return transmittance_out ? transmittance : 0.0;
}

void main() {
	ivec2 px = ivec2(gl_GlobalInvocationID.xy);
	if (px.x >= p.size.x || px.y >= p.size.y) {
		return;
	}
	imageStore(gas_depth_img, px, vec4(gas_depth(px, texelFetch(depth_tex, px, 0).r)));
}
)";

// Puts the gas depth into the frame's depth target: a compute pass can't write a depth attachment, a fullscreen
// triangle with gl_FragDepth can. The depth test keeps whatever is nearer (another flow's gas).
const char *GAS_DEPTH_WRITE_SHADER = R"(
#[vertex]
#version 450
void main() {
	vec2 p = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2);
	gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
#[fragment]
#version 450
layout(set = 0, binding = 0) uniform sampler2D gas_depth;
void main() {
	float d = texelFetch(gas_depth, ivec2(gl_FragCoord.xy), 0).r;
	if (d <= 0.0) {
		discard;
	}
	gl_FragDepth = d;
}
)";

// Adds the scattered light to the frame. At a reduced scattering resolution
// each frame pixel blends its four nearest texels, but trusts a texel less the
// further its scene distance is from the pixel's own -- so the glow behind a
// pillar doesn't bleed onto the pillar's edge.
const char *UPSAMPLE_SHADER = R"(
#[compute]
#version 450

layout(local_size_x = 8, local_size_y = 8, local_size_z = 1) in;
@PARAMS_BLOCK@
layout(set = 0, binding = 2) uniform sampler2D depth_tex;
layout(set = 0, binding = 3, rgba16f) uniform restrict readonly image2D scatter_img;
layout(set = 0, binding = 4, rgba16f) uniform restrict image2D color_img;

void main() {
	ivec2 px = ivec2(gl_GlobalInvocationID.xy);
	if (px.x >= p.size.x || px.y >= p.size.y) {
		return;
	}
	int r = p.res.x;
	vec3 light;
	if (r <= 1) {
		light = imageLoad(scatter_img, px).rgb;
	} else {
		float d = scene_distance(px, texelFetch(depth_tex, px, 0).r);
		vec2 f = (vec2(px) + 0.5) / float(r) - 0.5;
		ivec2 base = ivec2(floor(f));
		vec2 w = f - vec2(base);
		ivec2 hi = p.size.zw - 1;
		vec3 sum = vec3(0.0);
		float total = 0.0;
		vec3 nearest = vec3(0.0);
		float nearest_gap = 1e30;
		for (int j = 0; j < 2; j++) {
			for (int i = 0; i < 2; i++) {
				vec4 t = imageLoad(scatter_img, clamp(base + ivec2(i, j), ivec2(0), hi));
				float bilinear = (i == 0 ? 1.0 - w.x : w.x) * (j == 0 ? 1.0 - w.y : w.y);
				float gap = abs(t.a - d) / max(d, 0.01);
				float weight = bilinear / (0.02 + gap * 20.0);
				sum += t.rgb * weight;
				total += weight;
				if (gap < nearest_gap) {
					nearest_gap = gap;
					nearest = t.rgb;
				}
			}
		}
		light = total > 1e-4 ? sum / total : nearest;
	}
	if (all(equal(light, vec3(0.0)))) {
		return;
	}
	vec4 c = imageLoad(color_img, px);
	c.rgb += light;
	imageStore(color_img, px, c);
}
)";

constexpr uint32_t PARAMS_WORDS = 16 + 16 + 4 + 40 + 4 * 8;

RID compile(RenderingDevice *p_rd, const char *p_source, const char *p_name) {
	Ref<RDShaderFile> file;
	file.instantiate();
	const String source = String(p_source).replace("@PARAMS_BLOCK@", PARAMS_BLOCK).replace("@SPARSE_DECLS@", SPARSE_DECLS).replace("@SPARSE_LOOKUP@", SPARSE_LOOKUP);
	ERR_FAIL_COND_V_MSG(physx_parse_shader(file, source) != OK, RID(), vformat("PhysXFlow3D: light scattering %s shader failed to compile.", p_name));
	Ref<RDShaderSPIRV> spirv = file->get_spirv();
	ERR_FAIL_COND_V(spirv.is_null(), RID());
	const String err = spirv->get_stage_compile_error(RD::SHADER_STAGE_COMPUTE);
	ERR_FAIL_COND_V_MSG(!err.is_empty(), RID(), vformat("PhysXFlow3D: light scattering %s shader: %s", p_name, err));
	return p_rd->shader_create_from_spirv(file->get_spirv_stages());
}

} // namespace

bool FlowScatterRD::_ensure(RenderingDevice *p_rd) {
	if (pipeline.is_valid()) {
		return true;
	}
	if (failed) {
		return false;
	}
	failed = true;
	shader = compile(p_rd, SCATTER_SHADER, "scattering");
	ERR_FAIL_COND_V(!shader.is_valid(), false);
	pipeline = p_rd->compute_pipeline_create(shader);
	ERR_FAIL_COND_V(!pipeline.is_valid(), false);
	upsample_shader = compile(p_rd, UPSAMPLE_SHADER, "upsample");
	ERR_FAIL_COND_V(!upsample_shader.is_valid(), false);
	upsample_pipeline = p_rd->compute_pipeline_create(upsample_shader);
	ERR_FAIL_COND_V(!upsample_pipeline.is_valid(), false);

	RD::SamplerState linear;
	linear.mag_filter = RD::SAMPLER_FILTER_LINEAR;
	linear.min_filter = RD::SAMPLER_FILTER_LINEAR;
	linear.repeat_u = RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE;
	linear.repeat_v = RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE;
	linear.repeat_w = RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE;
	linear_sampler = p_rd->sampler_create(linear);
	RD::SamplerState point;
	point_sampler = p_rd->sampler_create(point);
	RD::SamplerState shadow_state;
	shadow_state.mag_filter = RD::SAMPLER_FILTER_LINEAR;
	shadow_state.min_filter = RD::SAMPLER_FILTER_LINEAR;
	shadow_sampler = p_rd->sampler_create(shadow_state);
	params_buffer = p_rd->uniform_buffer_create(PARAMS_WORDS * 4);
	lights_buffer = p_rd->storage_buffer_create(MAX_LIGHTS * sizeof(Light));
	failed = false;
	return true;
}

void FlowScatterRD::_update_params(RenderingDevice *p_rd, const FlowBackend::ScatterSource &p_source, const Params &p_params, int p_light_count, const RID &p_shadow_atlas, const Size2i &p_size, const Size2i &p_low, int p_res, int p_mode) {
	uint32_t words[PARAMS_WORDS] = {};
	float *f = reinterpret_cast<float *>(words);
	int32_t *iw = reinterpret_cast<int32_t *>(words);
	uint32_t w = 0;
	for (int c = 0; c < 4; c++) {
		for (int r = 0; r < 4; r++) {
			f[w++] = (float)p_params.inv_view_projection.columns[c][r];
		}
	}
	for (int c = 0; c < 4; c++) {
		for (int r = 0; r < 4; r++) {
			f[w++] = (float)p_params.view_projection.columns[c][r];
		}
	}
	f[w++] = (float)p_params.camera_position.x;
	f[w++] = (float)p_params.camera_position.y;
	f[w++] = (float)p_params.camera_position.z;
	f[w++] = FlowBackend::UNITS_PER_METER;
	for (int i = 0; i < 40; i++) {
		words[w++] = p_source.level[i];
	}
	f[w++] = p_source.block_size_world[0];
	f[w++] = p_source.block_size_world[1];
	f[w++] = p_source.block_size_world[2];
	f[w++] = MAX(p_params.step_scale, 0.25f);
	iw[w++] = p_source.layer_and_level;
	iw[w++] = p_light_count;
	iw[w++] = MAX(p_params.shadow_steps, 0);
	iw[w++] = MAX(p_params.max_steps, 1);
	for (int i = 0; i < 3; i++) {
		f[w++] = p_source.world_min[i];
	}
	w++;
	for (int i = 0; i < 3; i++) {
		f[w++] = p_source.world_max[i];
	}
	w++;
	f[w++] = p_params.color[0];
	f[w++] = p_params.color[1];
	f[w++] = p_params.color[2];
	f[w++] = p_params.strength;
	f[w++] = p_params.sigma;
	f[w++] = CLAMP(p_params.anisotropy, -0.95f, 0.95f);
	f[w++] = MAX(p_params.shadow_reach, 0.01f);
	f[w++] = (p_params.shadows && p_shadow_atlas.is_valid()) ? 1.0f : 0.0f;
	iw[w++] = p_size.x;
	iw[w++] = p_size.y;
	iw[w++] = p_low.x;
	iw[w++] = p_low.y;
	iw[w++] = p_res;
	iw[w++] = p_mode;
	iw[w++] = (int32_t)Math::round(CLAMP(p_params.opaque_transmittance, 0.0f, 1.0f) * 1000.0f);
	w += 1;
	ERR_FAIL_COND(w != PARAMS_WORDS);
	p_rd->buffer_update(params_buffer, 0, sizeof(words), words);
}

void FlowScatterRD::run(RenderingDevice *p_rd, const FlowBackend::ScatterSource &p_source, const Params &p_params, const Light *p_lights, int p_light_count, const RID &p_depth, const RID &p_color, const RID &p_shadow_atlas, const Size2i &p_size) {
	if (!p_source.valid || p_light_count <= 0 || p_size.x <= 0 || p_size.y <= 0 || !_ensure(p_rd)) {
		return;
	}
	const int count = MIN(p_light_count, MAX_LIGHTS);
	const int res = MAX(p_params.resolution_divisor, 1);
	const Size2i low((p_size.x + res - 1) / res, (p_size.y + res - 1) / res);
	if (!scatter_texture.is_valid() || scatter_size != low) {
		if (scatter_texture.is_valid()) {
			p_rd->free_rid(scatter_texture);
		}
		RD::TextureFormat tf;
		tf.format = RD::DATA_FORMAT_R16G16B16A16_SFLOAT;
		tf.width = low.x;
		tf.height = low.y;
		tf.usage_bits = RD::TEXTURE_USAGE_STORAGE_BIT | RD::TEXTURE_USAGE_SAMPLING_BIT;
		scatter_texture = p_rd->texture_create(tf, RD::TextureView());
		ERR_FAIL_COND(!scatter_texture.is_valid());
		scatter_size = low;
	}

	_update_params(p_rd, p_source, p_params, count, p_shadow_atlas, p_size, low, res, 0);
	p_rd->buffer_update(lights_buffer, 0, count * sizeof(Light), p_lights);

	LocalVector<RD::Uniform> uniforms;
	uniforms.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 0, Vector<RID>({ linear_sampler, RID::from_uint64(p_source.density_rid) })));
	uniforms.push_back(RD::Uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 1, RID::from_uint64(p_source.table_rid)));
	uniforms.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 2, Vector<RID>({ point_sampler, p_depth })));
	uniforms.push_back(RD::Uniform(RD::UNIFORM_TYPE_IMAGE, 3, scatter_texture));
	uniforms.push_back(RD::Uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 4, lights_buffer));
	uniforms.push_back(RD::Uniform(RD::UNIFORM_TYPE_UNIFORM_BUFFER, 5, params_buffer));
	// Something must be bound even when the frame has no shadow atlas.
	const RID atlas = p_shadow_atlas.is_valid() ? p_shadow_atlas : RendererRD::TextureStorage::get_singleton()->texture_rd_get_default(RendererRD::TextureStorage::DEFAULT_RD_TEXTURE_DEPTH);
	uniforms.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 6, Vector<RID>({ shadow_sampler, atlas })));
	const RID set = p_rd->uniform_set_create(uniforms, shader, 0);
	ERR_FAIL_COND(!set.is_valid());
	LocalVector<RD::Uniform> up;
	up.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 2, Vector<RID>({ point_sampler, p_depth })));
	up.push_back(RD::Uniform(RD::UNIFORM_TYPE_IMAGE, 3, scatter_texture));
	up.push_back(RD::Uniform(RD::UNIFORM_TYPE_IMAGE, 4, p_color));
	up.push_back(RD::Uniform(RD::UNIFORM_TYPE_UNIFORM_BUFFER, 5, params_buffer));
	const RID up_set = p_rd->uniform_set_create(up, upsample_shader, 0);
	ERR_FAIL_COND(!up_set.is_valid());
	RD::ComputeListID list = p_rd->compute_list_begin();
	p_rd->compute_list_bind_compute_pipeline(list, pipeline);
	p_rd->compute_list_bind_uniform_set(list, set, 0);
	p_rd->compute_list_dispatch(list, (low.x + 7) / 8, (low.y + 7) / 8, 1);
	p_rd->compute_list_end();
	list = p_rd->compute_list_begin();
	p_rd->compute_list_bind_compute_pipeline(list, upsample_pipeline);
	p_rd->compute_list_bind_uniform_set(list, up_set, 0);
	p_rd->compute_list_dispatch(list, (p_size.x + 7) / 8, (p_size.y + 7) / 8, 1);
	p_rd->compute_list_end();
	p_rd->free_rid(set);
	p_rd->free_rid(up_set);
}

bool FlowScatterRD::_ensure_depth(RenderingDevice *p_rd) {
	if (depth_pipeline.is_valid() && depth_write_shader.is_valid()) {
		return true;
	}
	if (depth_failed || !_ensure(p_rd)) {
		return false;
	}
	depth_failed = true;
	depth_shader = compile(p_rd, GAS_DEPTH_SHADER, "gas depth");
	ERR_FAIL_COND_V(!depth_shader.is_valid(), false);
	depth_pipeline = p_rd->compute_pipeline_create(depth_shader);
	ERR_FAIL_COND_V(!depth_pipeline.is_valid(), false);
	Ref<RDShaderFile> file;
	file.instantiate();
	ERR_FAIL_COND_V_MSG(physx_parse_shader(file, GAS_DEPTH_WRITE_SHADER) != OK, false, "PhysXFlow3D: gas depth write shader failed to compile.");
	depth_write_shader = p_rd->shader_create_from_spirv(file->get_spirv_stages());
	ERR_FAIL_COND_V(!depth_write_shader.is_valid(), false);
	depth_failed = false;
	return true;
}

bool FlowScatterRD::_march_gas(RenderingDevice *p_rd, const FlowBackend::ScatterSource &p_source, const Params &p_params, const RID &p_depth, const Size2i &p_size, int p_mode) {
	if (!p_source.valid || p_size.x <= 0 || p_size.y <= 0 || !_ensure_depth(p_rd)) {
		return false;
	}
	if (!depth_texture.is_valid() || depth_size != p_size) {
		if (depth_texture.is_valid()) {
			p_rd->free_rid(depth_texture);
		}
		RD::TextureFormat tf;
		tf.format = RD::DATA_FORMAT_R32_SFLOAT;
		tf.width = p_size.x;
		tf.height = p_size.y;
		tf.usage_bits = RD::TEXTURE_USAGE_STORAGE_BIT | RD::TEXTURE_USAGE_SAMPLING_BIT;
		depth_texture = p_rd->texture_create(tf, RD::TextureView());
		ERR_FAIL_COND_V(!depth_texture.is_valid(), false);
		depth_size = p_size;
	}
	_update_params(p_rd, p_source, p_params, 0, RID(), p_size, p_size, 1, p_mode);

	LocalVector<RD::Uniform> uniforms;
	uniforms.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 0, Vector<RID>({ linear_sampler, RID::from_uint64(p_source.density_rid) })));
	uniforms.push_back(RD::Uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 1, RID::from_uint64(p_source.table_rid)));
	uniforms.push_back(RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 2, Vector<RID>({ point_sampler, p_depth })));
	uniforms.push_back(RD::Uniform(RD::UNIFORM_TYPE_IMAGE, 3, depth_texture));
	uniforms.push_back(RD::Uniform(RD::UNIFORM_TYPE_UNIFORM_BUFFER, 5, params_buffer));
	const RID set = p_rd->uniform_set_create(uniforms, depth_shader, 0);
	ERR_FAIL_COND_V(!set.is_valid(), false);
	const RD::ComputeListID list = p_rd->compute_list_begin();
	p_rd->compute_list_bind_compute_pipeline(list, depth_pipeline);
	p_rd->compute_list_bind_uniform_set(list, set, 0);
	p_rd->compute_list_dispatch(list, (p_size.x + 7) / 8, (p_size.y + 7) / 8, 1);
	p_rd->compute_list_end();
	p_rd->free_rid(set);
	return true;
}

RID FlowScatterRD::transmittance(RenderingDevice *p_rd, const FlowBackend::ScatterSource &p_source, const Params &p_params, const RID &p_depth, const Size2i &p_size) {
	return _march_gas(p_rd, p_source, p_params, p_depth, p_size, 1) ? depth_texture : RID();
}

void FlowScatterRD::write_depth(RenderingDevice *p_rd, const FlowBackend::ScatterSource &p_source, const Params &p_params, const RID &p_depth, const RID &p_depth_target, const Size2i &p_size) {
	if (!p_depth_target.is_valid() || !_march_gas(p_rd, p_source, p_params, p_depth, p_size, 0)) {
		return;
	}
	// Depth only: no color attachment, so nothing but depth can be written.
	const RID framebuffer = FramebufferCacheRD::get_singleton()->get_cache(p_depth_target);
	ERR_FAIL_COND(!framebuffer.is_valid());
	const RD::FramebufferFormatID format = p_rd->framebuffer_get_format(framebuffer);
	RID *write_pipeline = depth_write_pipelines.getptr(format);
	if (write_pipeline == nullptr) {
		RD::PipelineMultisampleState multisample;
		multisample.sample_count = p_rd->framebuffer_format_get_texture_samples(format);
		RD::PipelineDepthStencilState depth_state;
		depth_state.enable_depth_test = true;
		depth_state.enable_depth_write = true;
		depth_state.depth_compare_operator = RD::COMPARE_OP_GREATER; // reverse Z: keep the nearer
		const RID created = p_rd->render_pipeline_create(depth_write_shader, format, RD::INVALID_ID, RD::RENDER_PRIMITIVE_TRIANGLES, RD::PipelineRasterizationState(), multisample, depth_state, RD::PipelineColorBlendState());
		ERR_FAIL_COND(!created.is_valid());
		write_pipeline = &depth_write_pipelines.insert(format, created)->value;
	}
	const RID write_set = p_rd->uniform_set_create(Vector<RD::Uniform>({ RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 0, Vector<RID>({ point_sampler, depth_texture })) }), depth_write_shader, 0);
	ERR_FAIL_COND(!write_set.is_valid());
	const RD::DrawListID draw = p_rd->draw_list_begin(framebuffer, RD::DRAW_DEFAULT_ALL);
	p_rd->draw_list_bind_render_pipeline(draw, *write_pipeline);
	p_rd->draw_list_bind_uniform_set(draw, write_set, 0);
	p_rd->draw_list_draw(draw, false, 1, 3);
	p_rd->draw_list_end();
	p_rd->free_rid(write_set);
}

void FlowScatterRD::free(RenderingDevice *p_rd) {
	if (p_rd == nullptr) {
		return;
	}
	for (const KeyValue<int64_t, RID> &kv : depth_write_pipelines) {
		p_rd->free_rid(kv.value);
	}
	depth_write_pipelines.clear();
	for (RID *r : { &pipeline, &shader, &upsample_pipeline, &upsample_shader, &scatter_texture, &depth_pipeline, &depth_shader, &depth_texture, &depth_write_shader, &linear_sampler, &point_sampler, &shadow_sampler, &params_buffer, &lights_buffer }) {
		if (r->is_valid()) {
			p_rd->free_rid(*r);
			*r = RID();
		}
	}
}
