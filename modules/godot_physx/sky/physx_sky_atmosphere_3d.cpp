/**************************************************************************/
/*  physx_sky_atmosphere_3d.cpp                                           */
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

#include "physx_sky_atmosphere_3d.h"

#include "../godot_physx_render_thread.h"
#include "../godot_physx_shader_parse.h"
#include "../nodes/physx_compositor_effects.h"
#include "physx_aerial_perspective_effect.h"
#include "physx_cloud_scene_effect.h"
#include "physx_cloud_shadow_effect.h"
#include "physx_sky_clouds_glsl.h"

#include "core/config/engine.h"
#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "core/templates/local_vector.h"
#include "core/templates/pair.h"
#include "core/templates/safe_refcount.h"
#include "scene/3d/camera_3d.h"
#include "scene/3d/light_3d.h"
#include "scene/3d/world_environment.h"
#include "scene/main/scene_tree.h"
#include "scene/main/viewport.h"
#include "scene/main/window.h"
#include "scene/resources/environment.h"
#include "scene/resources/material.h"
#include "scene/resources/shader.h"
#include "scene/resources/sky.h"
#include "scene/resources/texture_rd.h"
#include "servers/rendering/rendering_device.h"
#include "servers/rendering/rendering_device_binds.h"
#include "servers/rendering/rendering_server.h"

#ifdef TOOLS_ENABLED
#include "editor/scene/3d/node_3d_editor_plugin.h"
#include "editor/scene/3d/node_3d_editor_viewport.h"
#endif

#include <array>
#include <atomic>

namespace {

// Lookup table sizes (Unreal's defaults).
constexpr int TRANSMITTANCE_W = 256;
constexpr int TRANSMITTANCE_H = 64;
constexpr int MULTI_SCATTERING_SIZE = 32;
constexpr int SKY_VIEW_W = 192;
constexpr int SKY_VIEW_H = 108;
// The aerial perspective table: longitude, latitude (the sky view table's layout), distance (Unreal's is 32x32x16
// over the camera's frustum, 96 km; this one covers every direction, and the farthest clouds).
constexpr int AERIAL_W = 64;
constexpr int AERIAL_H = 64;
constexpr int AERIAL_D = 32;
constexpr float AERIAL_DEPTH_KM = 160.0f;

constexpr int PARAM_FLOATS = 36; // 9 vec4, see Params in COMMON
using ParamBlock = std::array<float, PARAM_FLOATS>;
constexpr int CLOUD_PARAM_FLOATS = 88; // 2 mat4 + 14 vec4, see CloudParams
using CloudBlock = std::array<float, CLOUD_PARAM_FLOATS>;

// Shared by the passes: the atmosphere (in kilometers, coefficients per kilometer, the planet's center at the origin
// and +Y up), its medium, and the lookup tables' parameterizations.
const char *COMMON = R"(
#version 450
#define PI 3.14159265358979

layout(set = 0, binding = 0, std140) uniform Params {
	vec4 radii; // x: bottom (ground), y: top of the atmosphere, z: -1 / Rayleigh scale height, w: -1 / Mie scale height
	vec4 rayleigh; // rgb: Rayleigh scattering, a: Mie anisotropy
	vec4 mie_scattering; // rgb, a: multiple scattering factor
	vec4 mie_absorption; // rgb, a: view height (from the planet's center)
	vec4 ozone; // rgb: ozone absorption
	vec4 ground; // rgb: ground albedo
	vec4 sun; // xyz: toward the sun
	vec4 sizes; // transmittance w, h; sky view w, h
	vec4 sizes2; // x: multiple scattering size, y: the aerial perspective table's depth (km)
} P;

// Nearest intersection ahead of o along d with a sphere of radius r around the origin, -1 if none.
float ray_sphere(vec3 o, vec3 d, float r) {
	float b = dot(o, d);
	float c = dot(o, o) - r * r;
	float disc = b * b - c;
	if (disc < 0.0) {
		return -1.0;
	}
	float s = sqrt(disc);
	float t0 = -b - s;
	float t1 = -b + s;
	if (t0 < 0.0 && t1 < 0.0) {
		return -1.0;
	}
	if (t0 < 0.0) {
		return max(0.0, t1);
	}
	if (t1 < 0.0) {
		return max(0.0, t0);
	}
	return max(0.0, min(t0, t1));
}

struct Medium {
	vec3 scattering;
	vec3 scattering_mie;
	vec3 scattering_ray;
	vec3 extinction;
};

Medium sample_medium(vec3 p) {
	float h = max(0.0, length(p) - P.radii.x);
	float d_mie = exp(P.radii.w * h);
	float d_ray = exp(P.radii.z * h);
	// Ozone: a tent peaking at 25 km, 30 km wide.
	float d_ozone = h < 25.0 ? clamp(h / 15.0 - 2.0 / 3.0, 0.0, 1.0) : clamp(-h / 15.0 + 8.0 / 3.0, 0.0, 1.0);
	Medium m;
	m.scattering_mie = d_mie * P.mie_scattering.rgb;
	m.scattering_ray = d_ray * P.rayleigh.rgb;
	m.scattering = m.scattering_mie + m.scattering_ray;
	m.extinction = m.scattering_mie + d_mie * P.mie_absorption.rgb + m.scattering_ray + d_ozone * P.ozone.rgb;
	return m;
}

float rayleigh_phase(float cos_theta) {
	return 3.0 / (16.0 * PI) * (1.0 + cos_theta * cos_theta);
}

float hg_phase(float g, float cos_theta) {
	float numer = 1.0 - g * g;
	float denom = 1.0 + g * g + 2.0 * g * cos_theta;
	return numer / (4.0 * PI * denom * sqrt(denom));
}

// The transmittance table's parameterization (Bruneton 2017): view height and view zenith cosine <-> uv.
void uv_to_transmittance(vec2 uv, out float view_height, out float cos_zenith) {
	float bottom = P.radii.x;
	float top = P.radii.y;
	float H = sqrt(top * top - bottom * bottom);
	float rho = H * uv.y;
	view_height = sqrt(rho * rho + bottom * bottom);
	float d_min = top - view_height;
	float d_max = rho + H;
	float d = d_min + uv.x * (d_max - d_min);
	cos_zenith = d == 0.0 ? 1.0 : (H * H - rho * rho - d * d) / (2.0 * view_height * d);
	cos_zenith = clamp(cos_zenith, -1.0, 1.0);
}

vec2 transmittance_to_uv(float view_height, float cos_zenith) {
	float bottom = P.radii.x;
	float top = P.radii.y;
	float H = sqrt(max(0.0, top * top - bottom * bottom));
	float rho = sqrt(max(0.0, view_height * view_height - bottom * bottom));
	float disc = view_height * view_height * (cos_zenith * cos_zenith - 1.0) + top * top;
	float d = max(0.0, -view_height * cos_zenith + sqrt(max(0.0, disc)));
	float d_min = top - view_height;
	float d_max = rho + H;
	return vec2((d - d_min) / (d_max - d_min), rho / H);
}
)";

// Integrates the light scattered toward o along d (Unreal's IntegrateSingleScatteredLuminance): single scattering of
// the sun, plus (with HAS_MULTI_SCATTERING) the multiple scattering table, and optionally the sunlit ground where the
// ray ends on it. Also returns what the multiple scattering table is built from (multi_as_1).
const char *INTEGRATE = R"(
vec3 transmittance_at(float view_height, float cos_zenith) {
	return textureLod(transmittance_lut, transmittance_to_uv(view_height, cos_zenith), 0.0).rgb;
}

#ifdef HAS_MULTI_SCATTERING
vec3 multi_scattering_at(vec3 p, float cos_light_zenith) {
	vec2 uv = clamp(vec2(cos_light_zenith * 0.5 + 0.5, (length(p) - P.radii.x) / (P.radii.y - P.radii.x)), 0.0, 1.0);
	return textureLod(multi_scattering_lut, uv, 0.0).rgb;
}
#endif

vec3 integrate(vec3 o, vec3 d, vec3 light, bool ground, bool mie_ray_phase, bool variable, float samples_min, float samples_max, out vec3 multi_as_1) {
	multi_as_1 = vec3(0.0);
	float bottom = P.radii.x;
	float top = P.radii.y;
	if (dot(o, o) <= bottom * bottom) {
		return vec3(0.0);
	}
	float t_bottom = ray_sphere(o, d, bottom);
	float t_top = ray_sphere(o, d, top);
	float t_max = 0.0;
	if (t_bottom < 0.0) {
		if (t_top < 0.0) {
			return vec3(0.0);
		}
		t_max = t_top;
	} else if (t_top > 0.0) {
		t_max = min(t_top, t_bottom);
	}

	float sample_count = samples_min;
	float sample_floor = samples_min;
	float t_max_floor = t_max;
	if (variable) {
		// More samples on longer rays (all of them by 150 km).
		sample_count = mix(samples_min, samples_max, clamp(t_max / 150.0, 0.0, 1.0));
		sample_floor = floor(sample_count);
		t_max_floor = t_max * sample_floor / sample_count;
	}
	float dt = t_max / sample_count;

	float cos_theta = dot(light, d);
	float mie_phase = hg_phase(P.rayleigh.a, -cos_theta);
	float ray_phase = rayleigh_phase(cos_theta);
	const float uniform_phase = 1.0 / (4.0 * PI);
	const float noise = 0.3;

	vec3 L = vec3(0.0);
	vec3 throughput = vec3(1.0);
	for (float i = 0.0; i < sample_count; i += 1.0) {
		float t;
		if (variable) {
			// Non-linear: denser near the viewer.
			float t0 = i / sample_floor;
			float t1 = (i + 1.0) / sample_floor;
			t0 = t0 * t0;
			t1 = t1 * t1;
			t0 = t_max_floor * t0;
			t1 = t1 > 1.0 ? t_max : t_max_floor * t1;
			t = t0 + (t1 - t0) * noise;
			dt = t1 - t0;
		} else {
			t = t_max * (i + noise) / sample_count;
		}
		vec3 p = o + t * d;
		float h = length(p);
		Medium m = sample_medium(p);
		vec3 step_transmittance = exp(-m.extinction * dt);

		vec3 up = p / h;
		float cos_light = dot(light, up);
		vec3 to_light = transmittance_at(h, cos_light);
		vec3 phase_scattering = mie_ray_phase ? m.scattering_mie * mie_phase + m.scattering_ray * ray_phase : m.scattering * uniform_phase;
		float planet_shadow = ray_sphere(p, light, bottom) >= 0.0 ? 0.0 : 1.0;
		vec3 multi = vec3(0.0);
#ifdef HAS_MULTI_SCATTERING
		multi = multi_scattering_at(p, cos_light);
#endif
		vec3 S = planet_shadow * to_light * phase_scattering + multi * m.scattering;
		multi_as_1 += throughput * m.scattering * dt;
		// Energy-conserving integration over the step (Hillaire 2015).
		vec3 S_int = (S - S * step_transmittance) / max(m.extinction, vec3(1e-9));
		L += throughput * S_int;
		throughput *= step_transmittance;
	}

	if (ground && t_bottom >= 0.0 && t_max == t_bottom) {
		// Sunlight bounced off the ground.
		vec3 p = o + t_bottom * d;
		float h = length(p);
		vec3 up = p / h;
		float n_dot_l = clamp(dot(up, light), 0.0, 1.0);
		L += transmittance_at(h, dot(up, light)) * throughput * n_dot_l * P.ground.rgb / PI;
	}
	return L;
}
)";

const char *TRANSMITTANCE_PASS = R"(
layout(local_size_x = 8, local_size_y = 8) in;
layout(set = 0, binding = 1, rgba16f) uniform restrict writeonly image2D out_lut;

void main() {
	ivec2 px = ivec2(gl_GlobalInvocationID.xy);
	ivec2 size = ivec2(P.sizes.xy);
	if (any(greaterThanEqual(px, size))) {
		return;
	}
	vec2 uv = (vec2(px) + 0.5) / vec2(size);
	float h;
	float mu;
	uv_to_transmittance(uv, h, mu);
	vec3 o = vec3(0.0, h, 0.0);
	vec3 d = vec3(sqrt(max(0.0, 1.0 - mu * mu)), mu, 0.0);
	float t_top = ray_sphere(o, d, P.radii.y);
	float t_bottom = ray_sphere(o, d, P.radii.x);
	float t_max = max(t_top, 0.0);
	if (t_bottom >= 0.0) {
		t_max = min(t_max, t_bottom);
	}
	const int N = 40;
	float dt = t_max / float(N);
	vec3 depth = vec3(0.0);
	for (int i = 0; i < N; i++) {
		depth += sample_medium(o + d * (float(i) + 0.5) * dt).extinction * dt;
	}
	imageStore(out_lut, px, vec4(exp(-depth), 1.0));
}
)";

const char *MULTI_SCATTERING_PASS = R"(
layout(local_size_x = 8, local_size_y = 8) in;
layout(set = 0, binding = 1) uniform sampler2D transmittance_lut;
layout(set = 0, binding = 2, rgba16f) uniform restrict writeonly image2D out_lut;
@INTEGRATE@

void main() {
	ivec2 px = ivec2(gl_GlobalInvocationID.xy);
	int size = int(P.sizes2.x);
	if (any(greaterThanEqual(px, ivec2(size)))) {
		return;
	}
	vec2 uv = (vec2(px) + 0.5) / float(size);
	float cos_light = uv.x * 2.0 - 1.0;
	vec3 light = vec3(sqrt(clamp(1.0 - cos_light * cos_light, 0.0, 1.0)), cos_light, 0.0);
	float h = P.radii.x + uv.y * (P.radii.y - P.radii.x);
	vec3 o = vec3(0.0, h, 0.0);

	// The light scattered once toward this point from every direction (64 spread evenly over the sphere), and how
	// much of a uniform light it would scatter on: the series of higher orders follows from the two.
	const int DIRS = 64;
	vec3 L_sum = vec3(0.0);
	vec3 multi_sum = vec3(0.0);
	for (int i = 0; i < DIRS; i++) {
		float z = 1.0 - (float(i) + 0.5) * 2.0 / float(DIRS);
		float r = sqrt(max(0.0, 1.0 - z * z));
		float phi = float(i) * 2.39996323; // golden angle
		vec3 d = vec3(r * cos(phi), z, r * sin(phi));
		vec3 multi_as_1;
		L_sum += integrate(o, d, light, true, false, false, 20.0, 20.0, multi_as_1);
		multi_sum += multi_as_1;
	}
	vec3 in_scattered = L_sum / float(DIRS); // integrated over the sphere times the isotropic phase
	vec3 r = min(multi_sum / float(DIRS), vec3(0.99));
	vec3 L = in_scattered / (1.0 - r); // 1 + r + r^2 + ...
	imageStore(out_lut, px, vec4(L * P.mie_scattering.a, 1.0));
}
)";

const char *SKY_VIEW_PASS = R"(
layout(local_size_x = 8, local_size_y = 8) in;
layout(set = 0, binding = 1) uniform sampler2D transmittance_lut;
layout(set = 0, binding = 2) uniform sampler2D multi_scattering_lut;
layout(set = 0, binding = 3, rgba16f) uniform restrict writeonly image2D out_lut;
#define HAS_MULTI_SCATTERING
@INTEGRATE@

void main() {
	ivec2 px = ivec2(gl_GlobalInvocationID.xy);
	vec2 size = P.sizes.zw;
	if (any(greaterThanEqual(px, ivec2(size)))) {
		return;
	}
	vec2 uv = (vec2(px) + 0.5) / size;
	// Texel centers span the whole range (Unreal's FromSubUvsToUnit).
	uv = (uv - 0.5 / size) * (size / (size - 1.0));

	// Latitude: more rows near the horizon; longitude: all the way around (world azimuth, +X = 0, toward +Z).
	float h = P.mie_absorption.a;
	float v_horizon = sqrt(max(0.0, h * h - P.radii.x * P.radii.x));
	float beta = acos(clamp(v_horizon / h, -1.0, 1.0));
	float zenith_horizon = PI - beta;
	float view_zenith;
	if (uv.y < 0.5) {
		float c = 1.0 - 2.0 * uv.y;
		c = 1.0 - c * c;
		view_zenith = zenith_horizon * c;
	} else {
		float c = uv.y * 2.0 - 1.0;
		view_zenith = zenith_horizon + beta * c * c;
	}
	float lon = uv.x * 2.0 * PI;
	vec3 d = vec3(sin(view_zenith) * cos(lon), cos(view_zenith), sin(view_zenith) * sin(lon));

	vec3 o = vec3(0.0, h, 0.0);
	if (h > P.radii.y) {
		// Above the atmosphere: start where the ray enters it.
		float t = ray_sphere(o, d, P.radii.y);
		if (t < 0.0) {
			imageStore(out_lut, px, vec4(0.0, 0.0, 0.0, 1.0));
			return;
		}
		o += d * (t - 0.001);
	}
	vec3 multi_as_1;
	// The ground below the horizon lit by the sun (its sky light is added where the sky is drawn).
	vec3 L = integrate(o, d, normalize(P.sun.xyz), true, true, true, 4.0, 32.0, multi_as_1);
	imageStore(out_lut, px, vec4(L, 1.0));
}
)";

// The aerial perspective (Unreal's camera aerial perspective volume): the light the air scatters toward the viewer
// between it and each distance, and how much of what's there gets through. The atmosphere is the same all around the
// planet, so it's indexed by world direction (the sky view table's layout) instead of the camera's frustum: one
// table for every view, the sky's clouds and geometry alike, made when the sun or the viewer's height changes.
// Slices are spread quadratically (dense near the viewer) up to P.sizes2.y km; each column is marched once, front to
// back, through all its slices.
const char *AERIAL_PASS = R"(
layout(local_size_x = 8, local_size_y = 8) in;
layout(set = 0, binding = 1) uniform sampler2D transmittance_lut;
layout(set = 0, binding = 2) uniform sampler2D multi_scattering_lut;
layout(set = 0, binding = 3, rgba16f) uniform restrict writeonly image3D out_lut;
#define HAS_MULTI_SCATTERING
@INTEGRATE@

void main() {
	ivec3 size = imageSize(out_lut);
	ivec2 px = ivec2(gl_GlobalInvocationID.xy);
	if (any(greaterThanEqual(px, size.xy))) {
		return;
	}
	vec2 sz = vec2(size.xy);
	vec2 uv = (vec2(px) + 0.5) / sz;
	uv = (uv - 0.5 / sz) * (sz / (sz - 1.0));
	float h = P.mie_absorption.a;
	float v_horizon = sqrt(max(0.0, h * h - P.radii.x * P.radii.x));
	float beta = acos(clamp(v_horizon / h, -1.0, 1.0));
	float zenith_horizon = PI - beta;
	float view_zenith;
	if (uv.y < 0.5) {
		float c = 1.0 - 2.0 * uv.y;
		c = 1.0 - c * c;
		view_zenith = zenith_horizon * c;
	} else {
		float c = uv.y * 2.0 - 1.0;
		view_zenith = zenith_horizon + beta * c * c;
	}
	float lon = uv.x * 2.0 * PI;
	vec3 d = vec3(sin(view_zenith) * cos(lon), cos(view_zenith), sin(view_zenith) * sin(lon));
	vec3 o = vec3(0.0, h, 0.0);

	vec3 light = normalize(P.sun.xyz);
	float cos_theta = dot(light, d);
	float mie_phase = hg_phase(P.rayleigh.a, -cos_theta);
	float ray_phase = rayleigh_phase(cos_theta);
	// The air ends at the ground: slices past it keep what's in front of it.
	float t_ground = ray_sphere(o, d, P.radii.x);

	vec3 L = vec3(0.0);
	vec3 throughput = vec3(1.0);
	float t = 0.0;
	const int SUB = 4;
	for (int s = 0; s < size.z; s++) {
		float w = (float(s) + 0.5) / float(size.z);
		float t_end = P.sizes2.y * w * w;
		if (t_ground >= 0.0) {
			t_end = min(t_end, t_ground);
		}
		float dt = max(t_end - t, 0.0) / float(SUB);
		for (int k = 0; k < SUB && dt > 0.0; k++) {
			vec3 p = o + d * (t + dt * (float(k) + 0.5));
			float ph = length(p);
			Medium m = sample_medium(p);
			vec3 step_transmittance = exp(-m.extinction * dt);
			vec3 up = p / ph;
			float cos_light = dot(light, up);
			float planet_shadow = ray_sphere(p, light, P.radii.x) >= 0.0 ? 0.0 : 1.0;
			vec3 S = planet_shadow * transmittance_at(ph, cos_light) * (m.scattering_mie * mie_phase + m.scattering_ray * ray_phase) + multi_scattering_at(p, cos_light) * m.scattering;
			L += throughput * (S - S * step_transmittance) / max(m.extinction, vec3(1e-9));
			throughput *= step_transmittance;
		}
		t = max(t, t_end);
		imageStore(out_lut, ivec3(px, s), vec4(L, dot(throughput, vec3(1.0 / 3.0))));
	}
}
)";

// Draws the sky from the sky view table, and the sun's disk through the atmosphere. Godot renders it as the
// background and into the radiance map its ambient light and reflections use (no disk there: the sun's own specular
// covers it).
const char *SKY_SHADER = R"(
shader_type sky;

uniform sampler2D sky_view_lut : filter_linear, repeat_enable;
uniform sampler2D transmittance_lut : filter_linear, repeat_disable;
uniform vec4 atmosphere; // x: ground radius, y: top radius, z: view height (km from the planet's center)
uniform vec2 sky_view_size;
uniform vec3 sun_direction = vec3(0.0, 1.0, 0.0);
uniform float sky_intensity = 1.0;
uniform float sun_cos_half_apex = 0.99999;
uniform float sun_disk_luminance = 0.0;
uniform float sun_cos_halo = 0.94;
uniform float sun_halo_luminance = 0.0;
uniform float sun_halo_power = 6.667;

// The sun's color through the air (transmittance T), kept bright. The disk is drawn far dimmer than the real sun (a few
// times the sky, not a hundred thousand, which would only smear glow, flares and shafts over half the sky), so taken as
// it is, near the horizon (a few percent of it getting through) it fell below the glowing sky around it: no disk at
// sunrise, and a halo blended toward it darkened the sky. Its hue is kept, its brightness held up (its brightest channel
// at least 0.6): at the horizon it still outshines the sky, as the real sun does.
vec3 sun_seen(vec3 T) {
	float peak = max(T.r, max(T.g, T.b));
	return peak > 1e-5 ? T * max(1.0, 0.6 / peak) : vec3(0.0);
}
uniform vec3 moon_direction = vec3(0.0, -1.0, 0.0);
uniform float moon_cos_half_apex = 0.99999;
uniform float moon_disk_luminance = 0.0;
uniform float moon_glow = 0.0;
// The moonlight on the cheap cloud layers: its tint times its strength against the sun's (0 by day, below the horizon).
uniform vec3 moon_light = vec3(0.0);
uniform bool moon_use_texture = false;
uniform sampler2D moon_texture : filter_linear_mipmap, repeat_enable, hint_default_black;
uniform mat3 star_basis = mat3(1.0); // view direction -> the turning star field's frame
uniform float star_visibility = 0.0; // 0 by day, 1 in the night
uniform float star_intensity = 1.0;
uniform vec3 night_glow = vec3(0.0); // what the sky shows when the sun is gone (airglow, starlight, moonlit air)
uniform int revision = 0;

float hash13(vec3 p) {
	p = fract(p * 0.1031);
	p += dot(p, p.zyx + 31.32);
	return fract((p.x + p.y) * p.z);
}

// A field of stars: about one cell in 100 of a grid around the sphere holds one, of random brightness and tint.
vec3 stars(vec3 s) {
	vec3 p = s * 260.0;
	vec3 cell = floor(p);
	float h = hash13(cell);
	if (h < 0.99) {
		return vec3(0.0);
	}
	vec3 jitter = vec3(hash13(cell + 1.7), hash13(cell + 5.3), hash13(cell + 9.1)) - 0.5;
	float dist = length(fract(p) - 0.5 - jitter * 0.6);
	float brightness = pow((h - 0.99) / 0.01, 8.0) * 8.0 + 0.25;
	vec3 tint = mix(vec3(1.0, 0.85, 0.7), vec3(0.75, 0.85, 1.0), hash13(cell + 3.9));
	// About a pixel across at a typical field of view (a cell is ~5 pixels at 80 degrees on 1080p).
	return tint * brightness * smoothstep(0.22, 0.0, dist);
}

// The cheap cloud layer: a 2D field of noise at one altitude, lit as a thin slab.
uniform bool clouds_enabled = false;
uniform float cloud_coverage = 0.5;
uniform float cloud_altitude = 2.0; // km above the ground
uniform float cloud_scale = 6.0; // km per noise unit
uniform float cloud_opacity = 1.0;
uniform vec2 cloud_offset = vec2(0.0); // km, the wind's drift
uniform float cloud_fade_distance = 40.0; // km
uniform vec3 cloud_color = vec3(1.0);
// Cirrus: thin, streaky ice cloud high up, a cheap layer of noise stretched along the wind (above everything else).
uniform int cirrus_type = 0; // 0 streaks, 1 puffs in rows, 2 a veil
uniform float cirrus_coverage = 0.0;
uniform vec3 ground_albedo = vec3(0.4);
uniform float cirrus_opacity = 1.0;
uniform float cirrus_scale = 1.0; // its features' size
uniform float cirrus_halo = 1.0; // the 22 degree halo's strength (cirrostratus)
uniform float cirrus_altitude = 9.0; // km
uniform vec2 cirrus_wind = vec2(1.0, 0.0); // the wind's direction over x, z
// The volumetric clouds: traced each frame into a texture indexed by view direction (cloud_vp), composited here.
uniform bool volumetric_clouds = false;
uniform mat4 cloud_vp = mat4(1.0);
uniform sampler2D clouds_tex : filter_linear, repeat_disable;

float vnoise(vec2 p) {
	vec2 i = floor(p);
	vec2 f = fract(p);
	vec2 u = f * f * (3.0 - 2.0 * f);
	float a = hash13(vec3(i, 7.0));
	float b = hash13(vec3(i + vec2(1.0, 0.0), 7.0));
	float c = hash13(vec3(i + vec2(0.0, 1.0), 7.0));
	float e = hash13(vec3(i + vec2(1.0, 1.0), 7.0));
	return mix(mix(a, b, u.x), mix(c, e, u.x), u.y);
}

// n octaves (cheap shapes need fewer).
float fbm_n(vec2 p, int n) {
	const mat2 turn = mat2(vec2(0.8, 0.6), vec2(-0.6, 0.8));
	float s = 0.0;
	float a = 0.5;
	float norm = 0.0;
	for (int i = 0; i < n; i++) {
		s += a * vnoise(p);
		norm += a;
		p = turn * p * 2.03;
		a *= 0.5;
	}
	return s / norm;
}

float fbm(vec2 p) {
	const mat2 turn = mat2(vec2(0.8, 0.6), vec2(-0.6, 0.8));
	float s = 0.0;
	float a = 0.5;
	for (int i = 0; i < 5; i++) {
		s += a * vnoise(p);
		p = turn * p * 2.03;
		a *= 0.5;
	}
	return s / 0.96875;
}

float cloud_density(vec2 km) {
	float n = fbm((km + cloud_offset) / cloud_scale);
	return clamp((n - (1.0 - cloud_coverage)) * 3.0, 0.0, 1.0);
}

// The moon's face (no texture given): dark maria over bright highlands, mottled, with a few bright craters. p is a
// point on the unit sphere in the moon's own frame.
float vnoise3(vec3 p) {
	vec3 i = floor(p);
	vec3 f = fract(p);
	vec3 u = f * f * (3.0 - 2.0 * f);
	float n000 = hash13(i);
	float n100 = hash13(i + vec3(1.0, 0.0, 0.0));
	float n010 = hash13(i + vec3(0.0, 1.0, 0.0));
	float n110 = hash13(i + vec3(1.0, 1.0, 0.0));
	float n001 = hash13(i + vec3(0.0, 0.0, 1.0));
	float n101 = hash13(i + vec3(1.0, 0.0, 1.0));
	float n011 = hash13(i + vec3(0.0, 1.0, 1.0));
	float n111 = hash13(i + vec3(1.0, 1.0, 1.0));
	return mix(mix(mix(n000, n100, u.x), mix(n010, n110, u.x), u.y), mix(mix(n001, n101, u.x), mix(n011, n111, u.x), u.y), u.z);
}

float fbm3(vec3 p) {
	float s = 0.0;
	float a = 0.5;
	for (int i = 0; i < 4; i++) {
		s += a * vnoise3(p);
		p = p * 2.07 + 17.1;
		a *= 0.5;
	}
	return s / 0.9375;
}

float moon_surface(vec3 p) {
	float maria = smoothstep(0.5, 0.62, fbm3(p * 1.7 + vec3(3.0, 1.0, 7.0)));
	float albedo = mix(1.0, 0.55, maria);
	albedo *= 0.88 + 0.24 * fbm3(p * 7.0);
	// Craters: bright spots with a darker floor, a few per cell of a coarse grid.
	vec3 g = p * 6.0;
	vec3 cell = floor(g);
	float best = 1e9;
	float size = 0.0;
	for (int z = -1; z <= 1; z++) {
		for (int y = -1; y <= 1; y++) {
			for (int x = -1; x <= 1; x++) {
				vec3 c = cell + vec3(float(x), float(y), float(z));
				vec3 cp = c + vec3(hash13(c), hash13(c + 4.1), hash13(c + 8.3));
				float dist = length(g - cp);
				if (dist < best) {
					best = dist;
					size = 0.12 + 0.25 * hash13(c + 2.2);
				}
			}
		}
	}
	float rim = smoothstep(size, size * 0.7, best) - 0.6 * smoothstep(size * 0.7, 0.0, best);
	return albedo * (1.0 + 0.15 * rim);
}
float hg(float g, float cos_theta) {
	float denom = 1.0 + g * g - 2.0 * g * cos_theta;
	return (1.0 - g * g) / (4.0 * PI * denom * sqrt(denom));
}

vec2 transmittance_to_uv(float view_height, float cos_zenith) {
	float bottom = atmosphere.x;
	float top = atmosphere.y;
	float H = sqrt(max(0.0, top * top - bottom * bottom));
	float rho = sqrt(max(0.0, view_height * view_height - bottom * bottom));
	float disc = view_height * view_height * (cos_zenith * cos_zenith - 1.0) + top * top;
	float d = max(0.0, -view_height * cos_zenith + sqrt(max(0.0, disc)));
	float d_min = top - view_height;
	float d_max = rho + H;
	return vec2((d - d_min) / (d_max - d_min), rho / H);
}

bool hits_ground(vec3 o, vec3 d, float r) {
	float b = dot(o, d);
	float c = dot(o, o) - r * r;
	float disc = b * b - c;
	return disc >= 0.0 && -b - sqrt(disc) >= 0.0;
}

// Two pieces: MSVC limits a single string literal to about 16 KB.
)"
						 R"(
void sky() {
	vec3 d = normalize(EYEDIR);
	float h = atmosphere.z;
	float bottom = atmosphere.x;
	vec3 o = vec3(0.0, h, 0.0);
	bool ground = hits_ground(o, d, bottom);

	float v_horizon = sqrt(max(0.0, h * h - bottom * bottom));
	float beta = acos(clamp(v_horizon / h, -1.0, 1.0));
	float zenith_horizon = PI - beta;
	float view_zenith = acos(clamp(d.y, -1.0, 1.0));
	vec2 uv;
	if (!ground) {
		float c = clamp(view_zenith / zenith_horizon, 0.0, 1.0);
		uv.y = (1.0 - sqrt(1.0 - c)) * 0.5;
	} else {
		float c = clamp((view_zenith - zenith_horizon) / beta, 0.0, 1.0);
		uv.y = sqrt(c) * 0.5 + 0.5;
	}
	float lon = atan(d.z, d.x);
	uv.x = (lon < 0.0 ? lon + 2.0 * PI : lon) / (2.0 * PI);
	uv = (uv + 0.5 / sky_view_size) * (sky_view_size / (sky_view_size + 1.0));
	vec3 L = textureLod(sky_view_lut, uv, 0.0).rgb;
	// The zenith's color: the clouds' ambient light.
	vec3 L_up = textureLod(sky_view_lut, vec2(0.5, 0.5 / sky_view_size.y), 0.0).rgb;

	if (ground) {
		// The sky's light on the ground (the table only has the sun's): the dome's mean radiance, about halfway between
		// the zenith's and the horizon's, times the albedo, through the air between it and the viewer. Without it the
		// ground goes black whenever the sun is low.
		float b = dot(o, d);
		float t_g = -b - sqrt(max(b * b - (dot(o, o) - bottom * bottom), 0.0));
		vec3 up_g = normalize(o + d * t_g);
		vec3 T_g = textureLod(transmittance_lut, transmittance_to_uv(bottom, max(dot(up_g, -d), 0.0)), 0.0).rgb;
		vec3 T_o = textureLod(transmittance_lut, transmittance_to_uv(h, max(-d.y, 0.0)), 0.0).rgb;
		vec3 L_horizon = textureLod(sky_view_lut, vec2(uv.x, 0.5), 0.0).rgb;
		L += clamp(T_g / max(T_o, vec3(1e-4)), 0.0, 1.0) * ground_albedo * (L_up + L_horizon) * 0.5;
	}
	L += night_glow * (ground ? 0.25 : 1.0);
	if (!AT_CUBEMAP_PASS && !ground) {
		vec3 T_view = textureLod(transmittance_lut, transmittance_to_uv(h, d.y), 0.0).rgb;
		if (star_visibility > 0.0) {
			L += stars(star_basis * d) * star_visibility * star_intensity * T_view * 0.12;
		}
		float m_dot = dot(d, moon_direction);
		if (moon_disk_luminance > 0.0) {
			// The aureole: moonlight scattered forward by the haze (Mie), against the disk's own brightness -- a tight glow
			// at its edge and a faint skirt out to ten degrees or so.
			float ang = acos(clamp(m_dot, -1.0, 1.0));
			float halo = 0.18 * exp(-ang / 0.02) + 0.067 * exp(-ang / 0.12);
			L += T_view * vec3(0.85, 0.9, 1.0) * moon_disk_luminance * moon_glow * halo;
		}
		if (moon_disk_luminance > 0.0 && m_dot > moon_cos_half_apex) {
			// The moon as a sphere lit by the sun: its phase follows where the sun is.
			float r = sqrt(max(0.0, 1.0 - moon_cos_half_apex * moon_cos_half_apex));
			vec3 q = (d - moon_direction * m_dot) / r;
			vec3 n = q - moon_direction * sqrt(max(0.0, 1.0 - dot(q, q)));
			// The moon's own frame (its face doesn't turn with the view): x across, y toward the zenith.
			vec3 ax = normalize(cross(vec3(0.0, 1.0, 0.0), moon_direction) + vec3(1e-5, 0.0, 0.0));
			vec3 ay = cross(moon_direction, ax);
			vec3 local = vec3(dot(n, ax), dot(n, ay), dot(n, -moon_direction));
			float albedo;
			if (moon_use_texture) {
				vec2 tuv = vec2(atan(local.x, local.z) / (2.0 * PI) + 0.5, 0.5 - asin(clamp(local.y, -1.0, 1.0)) / PI);
				albedo = dot(textureLod(moon_texture, tuv, 0.0).rgb, vec3(0.333)) * 1.6;
			} else {
				albedo = moon_surface(local);
			}
			// Lommel-Seeliger: the moon's dust reflects nearly flat out to the terminator (a full moon is an even disk,
			// not a shaded ball).
			float mu0 = max(dot(n, sun_direction), 0.0);
			float mu = max(local.z, 0.0);
			float ls = 2.0 * mu0 / (mu0 + mu + 1e-4);
			// Earthshine: the faint gray glow of the unlit part.
			vec3 shine = vec3(0.8, 0.88, 1.0) * 0.004;
			float edge = smoothstep(1.0, 0.97, length(q));
			L += T_view * moon_disk_luminance * (vec3(albedo * ls) + shine) * edge;
		}
	}
	if (!AT_CUBEMAP_PASS && !ground && sun_disk_luminance > 0.0) {
		float v_dot_l = dot(d, sun_direction);
		if (v_dot_l > sun_cos_half_apex) {
			// Fade the last quarter of the disk's radius (in cosine), as Unreal does.
			float start = sun_cos_half_apex + (1.0 - sun_cos_half_apex) * 0.25;
			float w = 1.0 - clamp((start - v_dot_l) / (start - sun_cos_half_apex), 0.0, 1.0);
			vec3 T = textureLod(transmittance_lut, transmittance_to_uv(h, d.y), 0.0).rgb;
			L += sun_seen(T) * sun_disk_luminance * w;
		}
	}
	if (!AT_CUBEMAP_PASS && !ground && sun_halo_luminance > 0.0) {
		// The halo a camera shows around something as bright as the sun, painted into the sky as Godot's procedural sky
		// paints it (sun_angle_max, sun_curve): the sky blended toward the sun's color, fully at the disk's edge and
		// falling off from it, at about the brightness Godot's procedural sky gives it (its sun at an energy of 1); the
		// disk, brighter, stays its core, as in a photograph of the sun. It stays
		// at the screen's edge after the disk has left it, where the environment's glow, made from what's on screen, goes
		// with the disk. In the sun's light as it reaches the viewer: reddened toward sunset, gone with the sun below the
		// horizon. Not in the radiance map (no ambient light from it), as the disk.
		float v_dot_l = dot(d, sun_direction);
		if (v_dot_l > sun_cos_halo) {
			float c2 = clamp((sun_cos_half_apex - v_dot_l) / max(sun_cos_half_apex - sun_cos_halo, 1e-6), 0.0, 1.0);
			vec3 T_sun = textureLod(transmittance_lut, transmittance_to_uv(h, sun_direction.y), 0.0).rgb;
			// The table's transmittance doesn't know the planet is in the way: below the horizon it still gives the
			// sunset's red, and the halo glowed on a dark horizon where the sun had set. Faded out as the sun crosses the
			// horizon as seen from here (lower from high up), as the sun light fades.
			float mu_horizon = -sqrt(max(0.0, 1.0 - (atmosphere.x * atmosphere.x) / (h * h)));
			float sun_up = smoothstep(mu_horizon - 0.005, mu_horizon + 0.05, sun_direction.y);
			float w = pow(1.0 - c2, sun_halo_power) * sun_up;
			// Toward the sun's color at the halo's brightness (the disk, far brighter, stays its core), never darker
			// than the sky already is there.
			L = mix(L, max(L, sun_seen(T_sun) * sun_halo_luminance), w);
		}
	}
	if (cirrus_coverage > 0.0 && !ground && d.y > 0.0) {
		float rc = bottom + cirrus_altitude;
		float b = dot(o, d);
		float t = -b + sqrt(max(b * b - (dot(o, o) - rc * rc), 0.0));
		vec2 xz = ((o + d * t).xz + cloud_offset * 1.5) / cirrus_scale;
		// Long along the wind, narrow across it, bent by a warp; in patches (a large-scale mask) with open sky between.
		vec2 w = normalize(cirrus_wind + vec2(1e-5));
		vec2 uv = vec2(dot(xz, w) / 12.0, dot(xz, vec2(-w.y, w.x)) / 1.6);
		// The patches first (smooth, few octaves): clear sky between them costs nothing more.
		float patches = smoothstep(0.45 - cirrus_coverage * 0.35, 0.75 - cirrus_coverage * 0.3, fbm_n(xz / 30.0 + 11.0, 3));
		float dens = 0.0;
		if (patches > 0.0) {
			if (cirrus_type == 1) {
				// Cirrocumulus: small puffs, lined up in rows across the wind (a mackerel sky).
				vec2 q = vec2(dot(xz, w), dot(xz, vec2(-w.y, w.x)));
				vec2 warp = vec2(fbm_n(q * 0.4 + 3.1, 2), fbm_n(q * 0.4 + 7.7, 2)) - 0.5;
				float rows = 0.5 + 0.5 * sin(q.x * 6.0 + warp.y * 8.0);
				float n = fbm_n(q * 1.1 + warp * 2.0, 3) * mix(0.75, 1.05, rows);
				// Thicker toward the middle of a patch, wispy at its edge; far off the puffs are smaller than a pixel, so
				// they melt into a thin even layer instead of sparkling.
				float far = smoothstep(25.0, 70.0, t);
				float edge = (1.0 - cirrus_coverage) * 0.7 + (1.0 - patches) * 0.12;
				float puffs = smoothstep(edge - 0.05, edge + 0.3, n);
				dens = mix(puffs, 0.35 * cirrus_coverage + 0.1, far) * patches * 0.38 * exp(-t / 120.0);
			} else if (cirrus_type == 2) {
				// Cirrostratus: a thin, even veil with faint fibers in it.
				float fibers = fbm_n(uv * 0.5 + 1.7, 2);
				dens = clamp(0.6 + (fibers - 0.5) * 0.8, 0.0, 1.0) * patches * (0.12 + 0.2 * cirrus_coverage) * exp(-t / 120.0);
			} else {
				vec2 warp = vec2(fbm_n(uv * 0.3 + 3.1, 2), fbm_n(uv * 0.3 + 7.7, 2)) - 0.5;
				float n = fbm_n(uv + warp * vec2(3.0, 1.2), 4);
				dens = clamp((n - (1.0 - cirrus_coverage) * 0.8) * 1.8, 0.0, 1.0) * patches * 0.4 * exp(-t / 120.0);
			}
		}
		dens *= cirrus_opacity;
		if (dens > 0.0) {
			float cos_theta = dot(d, sun_direction);
			vec3 sun_T = textureLod(transmittance_lut, transmittance_to_uv(rc, dot(sun_direction, normalize(o + d * t))), 0.0).rgb;
			float sun_up = smoothstep(-0.08, 0.02, sun_direction.y);
			// Ice crystals: a forward lobe (kept moderate: a stronger one turns the layer near the sun a flat bright white,
			// far whiter than the volumetric clouds beside it); thin, so barely self-shadowed.
			vec3 lit = sun_T * sun_up * (0.5 + 4.0 * PI * hg(0.7, cos_theta) * 0.1) * 0.35 + L_up * 1.2 + night_glow;
			if (cirrus_type == 2) {
				// The 22 degree halo: light bent through the veil's hexagonal ice, reddish inside.
				float a = acos(clamp(cos_theta, -1.0, 1.0)) - 0.384;
				lit += sun_T * sun_up * vec3(0.85, 0.9, 1.0) * exp(-a * a / 0.00012) * smoothstep(-0.02, 0.0, a + 0.004) * 1.5 * cirrus_halo;
			}
			if (moon_light.r + moon_light.g + moon_light.b > 0.0) {
				// The moon lights them the same way.
				vec3 moon_T = textureLod(transmittance_lut, transmittance_to_uv(rc, dot(moon_direction, normalize(o + d * t))), 0.0).rgb;
				lit += moon_T * moon_light * (0.5 + 4.0 * PI * hg(0.7, dot(d, moon_direction)) * 0.1) * 0.35;
				if (cirrus_type == 2) {
					float a = acos(clamp(dot(d, moon_direction), -1.0, 1.0)) - 0.384;
					lit += moon_T * moon_light * exp(-a * a / 0.00012) * smoothstep(-0.02, 0.0, a + 0.004) * 0.9 * cirrus_halo; // fainter: against the dark night sky it stands out more
				}
			}
			L = mix(L, lit * cloud_color, dens);
		}
	}	// With volumetric clouds the flat layer stands in for them only in the radiance map (ambient light, reflections).
	if (clouds_enabled && !ground && d.y > 0.0 && (!volumetric_clouds || AT_CUBEMAP_PASS)) {
		// Where the ray meets the cloud layer (a shell around the planet), in km from under the viewer.
		float rc = bottom + cloud_altitude;
		float b = dot(o, d);
		float disc = b * b - (dot(o, o) - rc * rc);
		float t = -b + sqrt(max(disc, 0.0));
		vec3 p = o + d * t;
		float dens = cloud_density(p.xz);
		if (dens > 0.0) {
			// Self-shadow: the layer's density a little toward the sun.
			vec2 toward = normalize(sun_direction.xz + vec2(1e-5)) * cloud_scale * 0.12;
			float shadow = exp(-cloud_density(p.xz + toward) * 2.5 * cloud_opacity);
			float cos_theta = dot(d, sun_direction);
			// Forward scattering (silver lining) over a broad, mostly isotropic lobe.
			float phase = 0.6 + 4.0 * PI * mix(hg(0.6, cos_theta), hg(-0.2, cos_theta), 0.5) * 0.4;
			vec3 sun_T = textureLod(transmittance_lut, transmittance_to_uv(rc, dot(sun_direction, normalize(p))), 0.0).rgb;
			float sun_up = smoothstep(-0.05, 0.05, sun_direction.y);
			vec3 lit = sun_T * sun_up * (0.25 + 0.75 * shadow) * phase * 0.3 + (L_up * 1.4 + night_glow) * (1.0 - 0.4 * dens);
			if (moon_light.r + moon_light.g + moon_light.b > 0.0) {
				// The moon lights it the same way: self-shadowed toward the moon, with the same broad phase.
				vec2 toward_moon = normalize(moon_direction.xz + vec2(1e-5)) * cloud_scale * 0.12;
				float moon_shadow = exp(-cloud_density(p.xz + toward_moon) * 2.5 * cloud_opacity);
				float cos_m = dot(d, moon_direction);
				float moon_phase = 0.6 + 4.0 * PI * mix(hg(0.6, cos_m), hg(-0.2, cos_m), 0.5) * 0.4;
				vec3 moon_T = textureLod(transmittance_lut, transmittance_to_uv(rc, dot(moon_direction, normalize(p))), 0.0).rgb;
				lit += moon_T * moon_light * (0.25 + 0.75 * moon_shadow) * moon_phase * 0.3;
			}
			// Distant clouds dissolve into the haze along the horizon.
			float alpha = dens * cloud_opacity * exp(-t / cloud_fade_distance);
			L = mix(L, lit * cloud_color, clamp(alpha, 0.0, 1.0));
		}
	}
	if (volumetric_clouds && !AT_CUBEMAP_PASS) {
		vec4 clip = cloud_vp * vec4(d, 1.0);
		if (clip.w > 0.0) {
			vec2 n = clip.xy / clip.w;
			if (all(lessThan(abs(n), vec2(1.0)))) {
				vec4 c = textureLod(clouds_tex, n * 0.5 + 0.5, 0.0);
				L = L * c.a + c.rgb;
			}
		}
	}
	COLOR = L * sky_intensity + vec3(float(revision) * 0.0);
}
)";

template <typename T>
void put_vec4(T &r_p, int p_index, float p_x, float p_y, float p_z, float p_w) {
	r_p[p_index * 4 + 0] = p_x;
	r_p[p_index * 4 + 1] = p_y;
	r_p[p_index * 4 + 2] = p_z;
	r_p[p_index * 4 + 3] = p_w;
}

void put_mat4(CloudBlock &r_p, int p_offset, const Projection &p_m) {
	for (int c = 0; c < 4; c++) {
		for (int r = 0; r < 4; r++) {
			r_p[p_offset + c * 4 + r] = (float)p_m.columns[c][r];
		}
	}
}

} // namespace

struct PhysXSkyAtmosphere3D::GPU {
	enum Pass {
		PASS_TRANSMITTANCE,
		PASS_MULTI_SCATTERING,
		PASS_SKY_VIEW,
		PASS_AERIAL,
		PASS_COUNT,
	};
	bool failed = false;
	RID shaders[PASS_COUNT];
	RID pipelines[PASS_COUNT];
	RID params;
	RID sampler;
	RID transmittance, multi_scattering, sky_view;
	RID aerial; // 3D: the aerial perspective (rgb: the air's light toward the viewer, a: transmittance)
	SafeFlag ready; // the tables exist (main thread may hook them up)

	bool ensure(RenderingDevice *p_rd) {
		if (pipelines[PASS_AERIAL].is_valid()) {
			return true;
		}
		if (failed) {
			return false;
		}
		failed = true;
		const char *passes[PASS_COUNT] = { TRANSMITTANCE_PASS, MULTI_SCATTERING_PASS, SKY_VIEW_PASS, AERIAL_PASS };
		const char *names[PASS_COUNT] = { "transmittance", "multiple scattering", "sky view", "aerial perspective" };
		for (int i = 0; i < PASS_COUNT; i++) {
			const String source = String("#[compute]\n") + COMMON + String(passes[i]).replace("@INTEGRATE@", INTEGRATE);
			Ref<RDShaderFile> file;
			file.instantiate();
			ERR_FAIL_COND_V_MSG(physx_parse_shader(file, source) != OK, false, vformat("PhysXSkyAtmosphere3D: the %s shader failed to parse.", names[i]));
			Ref<RDShaderSPIRV> spirv = file->get_spirv();
			ERR_FAIL_COND_V(spirv.is_null(), false);
			const String err = spirv->get_stage_compile_error(RD::SHADER_STAGE_COMPUTE);
			ERR_FAIL_COND_V_MSG(!err.is_empty(), false, vformat("PhysXSkyAtmosphere3D: the %s shader: %s", names[i], err));
			shaders[i] = p_rd->shader_create_from_spirv(file->get_spirv_stages());
			ERR_FAIL_COND_V(!shaders[i].is_valid(), false);
			pipelines[i] = p_rd->compute_pipeline_create(shaders[i]);
			ERR_FAIL_COND_V(!pipelines[i].is_valid(), false);
		}
		params = p_rd->uniform_buffer_create(PARAM_FLOATS * sizeof(float));
		RD::SamplerState ss;
		ss.mag_filter = RD::SAMPLER_FILTER_LINEAR;
		ss.min_filter = RD::SAMPLER_FILTER_LINEAR;
		ss.repeat_u = RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE;
		ss.repeat_v = RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE;
		sampler = p_rd->sampler_create(ss);
		auto table = [&](int p_w, int p_h) {
			RD::TextureFormat tf;
			tf.width = p_w;
			tf.height = p_h;
			tf.format = RD::DATA_FORMAT_R16G16B16A16_SFLOAT;
			tf.usage_bits = RD::TEXTURE_USAGE_STORAGE_BIT | RD::TEXTURE_USAGE_SAMPLING_BIT | RD::TEXTURE_USAGE_CAN_COPY_TO_BIT;
			const RID t = p_rd->texture_create(tf, RD::TextureView());
			p_rd->texture_clear(t, Color(0, 0, 0, 1), 0, 1, 0, 1);
			return t;
		};
		transmittance = table(TRANSMITTANCE_W, TRANSMITTANCE_H);
		multi_scattering = table(MULTI_SCATTERING_SIZE, MULTI_SCATTERING_SIZE);
		sky_view = table(SKY_VIEW_W, SKY_VIEW_H);
		{
			RD::TextureFormat tf;
			tf.texture_type = RD::TEXTURE_TYPE_3D;
			tf.width = AERIAL_W;
			tf.height = AERIAL_H;
			tf.depth = AERIAL_D;
			tf.format = RD::DATA_FORMAT_R16G16B16A16_SFLOAT;
			tf.usage_bits = RD::TEXTURE_USAGE_STORAGE_BIT | RD::TEXTURE_USAGE_SAMPLING_BIT | RD::TEXTURE_USAGE_CAN_COPY_TO_BIT;
			aerial = p_rd->texture_create(tf, RD::TextureView());
			p_rd->texture_clear(aerial, Color(0, 0, 0, 1), 0, 1, 0, 1);
		}
		failed = false;
		ready.set();
		return true;
	}

	void dispatch(RenderingDevice *p_rd, Pass p_pass, const Vector<RD::Uniform> &p_uniforms, int p_w, int p_h) {
		const RID set = p_rd->uniform_set_create(p_uniforms, shaders[p_pass], 0);
		ERR_FAIL_COND(!set.is_valid());
		const RD::ComputeListID list = p_rd->compute_list_begin();
		p_rd->compute_list_bind_compute_pipeline(list, pipelines[p_pass]);
		p_rd->compute_list_bind_uniform_set(list, set, 0);
		p_rd->compute_list_dispatch(list, (p_w + 7) / 8, (p_h + 7) / 8, 1);
		p_rd->compute_list_end();
		p_rd->free_rid(set);
	}

	// The two atmosphere tables when p_tables (they depend only on the atmosphere), then the sky view (the sun and
	// the viewer's height).
	void compute(RenderingDevice *p_rd, const ParamBlock &p_params, bool p_tables) {
		if (!ensure(p_rd)) {
			return;
		}
		p_rd->buffer_update(params, 0, sizeof(float) * PARAM_FLOATS, p_params.data());
		const RD::Uniform u_params(RD::UNIFORM_TYPE_UNIFORM_BUFFER, 0, params);
		if (p_tables) {
			dispatch(p_rd, PASS_TRANSMITTANCE, { u_params, RD::Uniform(RD::UNIFORM_TYPE_IMAGE, 1, transmittance) }, TRANSMITTANCE_W, TRANSMITTANCE_H);
			dispatch(p_rd, PASS_MULTI_SCATTERING, { u_params, RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 1, Vector<RID>({ sampler, transmittance })), RD::Uniform(RD::UNIFORM_TYPE_IMAGE, 2, multi_scattering) }, MULTI_SCATTERING_SIZE, MULTI_SCATTERING_SIZE);
		}
		dispatch(p_rd, PASS_SKY_VIEW, { u_params, RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 1, Vector<RID>({ sampler, transmittance })), RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 2, Vector<RID>({ sampler, multi_scattering })), RD::Uniform(RD::UNIFORM_TYPE_IMAGE, 3, sky_view) }, SKY_VIEW_W, SKY_VIEW_H);
		dispatch(p_rd, PASS_AERIAL, { u_params, RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 1, Vector<RID>({ sampler, transmittance })), RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 2, Vector<RID>({ sampler, multi_scattering })), RD::Uniform(RD::UNIFORM_TYPE_IMAGE, 3, aerial) }, AERIAL_W, AERIAL_H);
	}

	// The volumetric clouds: noise made once, then each frame a trace into `trace`, blended with last frame's
	// (`history`) into `clouds` (what the sky shader reads), and kept as the next frame's history.
	enum CloudPass {
		CLOUD_NOISE_BASE,
		CLOUD_NOISE_DETAIL,
		CLOUD_NOISE_WEATHER,
		CLOUD_TRACE,
		CLOUD_TEMPORAL,
		CLOUD_SHADOW,
		CLOUD_PASS_COUNT,
	};
	bool clouds_failed = false;
	RID cloud_shaders[CLOUD_PASS_COUNT];
	RID cloud_pipelines[CLOUD_PASS_COUNT];
	RID cloud_params;
	RID repeat_sampler;
	RID base_noise, detail_noise, weather;
	RID trace, history, clouds;
	RID shadow_map; // the clouds' optical depth toward the sun, around the camera (made while cloud shadows are on)
	RID shadow_probe; // 1x1: the map's center (the camera's spot), read back for geometry's shadows
	Size2i cloud_size;
	std::atomic<uint64_t> published_clouds{ 0 }; // the RID the sky shader should read (main thread hooks it up)
	// Cloud textures replaced by a resize, freed a few traces later: the sky material's texture still wraps the old one
	// until the main thread hooks up the new one, and freeing it under that wrapper leaves the wrapper dangling.
	LocalVector<Pair<RID, int>> retired;
	std::atomic<uint64_t> published_shadow{ 0 }; // the shadow map, for the cloud shadow effect
	SafeFlag clouds_ready; // the cloud noise and parameters exist (the scene effect may read their RIDs)

	bool ensure_clouds(RenderingDevice *p_rd) {
		if (cloud_pipelines[CLOUD_TEMPORAL].is_valid()) {
			return true;
		}
		if (clouds_failed || !ensure(p_rd)) {
			return false;
		}
		clouds_failed = true;
		const char *names[CLOUD_PASS_COUNT] = { "base noise", "detail noise", "weather", "cloud trace", "cloud temporal", "cloud shadow" };
		for (int i = 0; i < CLOUD_PASS_COUNT; i++) {
			String source = "#[compute]\n";
			switch (i) {
				case CLOUD_NOISE_BASE:
					source += String(physx_sky_clouds::NOISE_COMMON) + physx_sky_clouds::NOISE_BASE;
					break;
				case CLOUD_NOISE_DETAIL:
					source += String(physx_sky_clouds::NOISE_COMMON) + physx_sky_clouds::NOISE_DETAIL;
					break;
				case CLOUD_NOISE_WEATHER:
					source += String(physx_sky_clouds::NOISE_COMMON) + physx_sky_clouds::NOISE_WEATHER;
					break;
				case CLOUD_TRACE:
					source += String(physx_sky_clouds::CLOUD_COMMON) + physx_sky_clouds::CLOUD_SHAPE + String(physx_sky_clouds::CLOUD_MARCH).replace("@AERIAL_LOOKUP@", physx_sky_clouds::AERIAL_LOOKUP) + physx_sky_clouds::CLOUD_TRACE;
					break;
				case CLOUD_SHADOW:
					source += String(physx_sky_clouds::CLOUD_COMMON) + physx_sky_clouds::CLOUD_SHAPE + physx_sky_clouds::CLOUD_SHADOW;
					break;
				default:
					source += String(physx_sky_clouds::CLOUD_COMMON) + physx_sky_clouds::CLOUD_TEMPORAL;
					break;
			}
			Ref<RDShaderFile> file;
			file.instantiate();
			ERR_FAIL_COND_V_MSG(physx_parse_shader(file, source) != OK, false, vformat("PhysXSkyAtmosphere3D: the %s shader failed to parse.", names[i]));
			Ref<RDShaderSPIRV> spirv = file->get_spirv();
			ERR_FAIL_COND_V(spirv.is_null(), false);
			const String err = spirv->get_stage_compile_error(RD::SHADER_STAGE_COMPUTE);
			ERR_FAIL_COND_V_MSG(!err.is_empty(), false, vformat("PhysXSkyAtmosphere3D: the %s shader: %s", names[i], err));
			cloud_shaders[i] = p_rd->shader_create_from_spirv(file->get_spirv_stages());
			ERR_FAIL_COND_V(!cloud_shaders[i].is_valid(), false);
			cloud_pipelines[i] = p_rd->compute_pipeline_create(cloud_shaders[i]);
			ERR_FAIL_COND_V(!cloud_pipelines[i].is_valid(), false);
		}
		cloud_params = p_rd->uniform_buffer_create(CLOUD_PARAM_FLOATS * sizeof(float));
		RD::SamplerState ss;
		ss.mag_filter = RD::SAMPLER_FILTER_LINEAR;
		ss.min_filter = RD::SAMPLER_FILTER_LINEAR;
		ss.repeat_u = RD::SAMPLER_REPEAT_MODE_REPEAT;
		ss.repeat_v = RD::SAMPLER_REPEAT_MODE_REPEAT;
		ss.repeat_w = RD::SAMPLER_REPEAT_MODE_REPEAT;
		repeat_sampler = p_rd->sampler_create(ss);

		// The noise, once.
		auto volume = [&](int p_size, RD::TextureType p_type) {
			RD::TextureFormat tf;
			tf.texture_type = p_type;
			tf.width = p_size;
			tf.height = p_size;
			tf.depth = p_type == RD::TEXTURE_TYPE_3D ? p_size : 1;
			tf.format = RD::DATA_FORMAT_R16_SFLOAT;
			tf.usage_bits = RD::TEXTURE_USAGE_STORAGE_BIT | RD::TEXTURE_USAGE_SAMPLING_BIT;
			return p_rd->texture_create(tf, RD::TextureView());
		};
		base_noise = volume(128, RD::TEXTURE_TYPE_3D);
		detail_noise = volume(32, RD::TEXTURE_TYPE_3D);
		weather = volume(512, RD::TEXTURE_TYPE_2D);
		auto make = [&](CloudPass p_pass, RID p_tex, int p_x, int p_y, int p_z) {
			const RID set = p_rd->uniform_set_create({ RD::Uniform(RD::UNIFORM_TYPE_IMAGE, 0, p_tex) }, cloud_shaders[p_pass], 0);
			const RD::ComputeListID list = p_rd->compute_list_begin();
			p_rd->compute_list_bind_compute_pipeline(list, cloud_pipelines[p_pass]);
			p_rd->compute_list_bind_uniform_set(list, set, 0);
			p_rd->compute_list_dispatch(list, p_x, p_y, p_z);
			p_rd->compute_list_end();
			p_rd->free_rid(set);
		};
		make(CLOUD_NOISE_BASE, base_noise, 32, 32, 32);
		make(CLOUD_NOISE_DETAIL, detail_noise, 8, 8, 8);
		make(CLOUD_NOISE_WEATHER, weather, 64, 64, 1);
		clouds_failed = false;
		clouds_ready.set();
		return true;
	}

	void ensure_cloud_targets(RenderingDevice *p_rd, const Size2i &p_size) {
		if (p_size == cloud_size && clouds.is_valid()) {
			return;
		}
		for (RID *r : { &trace, &history, &clouds }) {
			if (r->is_valid()) {
				retired.push_back(Pair<RID, int>(*r, 4));
				*r = RID();
			}
		}
		cloud_size = p_size;
		RD::TextureFormat tf;
		tf.width = p_size.x;
		tf.height = p_size.y;
		tf.format = RD::DATA_FORMAT_R16G16B16A16_SFLOAT;
		tf.usage_bits = RD::TEXTURE_USAGE_STORAGE_BIT | RD::TEXTURE_USAGE_SAMPLING_BIT | RD::TEXTURE_USAGE_CAN_COPY_TO_BIT | RD::TEXTURE_USAGE_CAN_COPY_FROM_BIT;
		trace = p_rd->texture_create(tf, RD::TextureView());
		history = p_rd->texture_create(tf, RD::TextureView());
		clouds = p_rd->texture_create(tf, RD::TextureView());
		for (RID r : { trace, history, clouds }) {
			p_rd->texture_clear(r, Color(0, 0, 0, 1), 0, 1, 0, 1);
		}
		published_clouds.store(clouds.get_id());
	}

	void trace_clouds(RenderingDevice *p_rd, const CloudBlock &p_params, const Size2i &p_size, bool p_shadows, ObjectID p_node) {
		if (!ensure_clouds(p_rd) || p_size.x <= 0 || p_size.y <= 0) {
			return;
		}
		for (uint32_t i = 0; i < retired.size();) {
			if (--retired[i].second <= 0) {
				p_rd->free_rid(retired[i].first);
				retired.remove_at_unordered(i);
			} else {
				i++;
			}
		}
		ensure_cloud_targets(p_rd, p_size);
		p_rd->capture_timestamp("PhysXSky clouds begin");
		p_rd->buffer_update(cloud_params, 0, sizeof(float) * CLOUD_PARAM_FLOATS, p_params.data());
		const RD::Uniform u_params(RD::UNIFORM_TYPE_UNIFORM_BUFFER, 0, cloud_params);
		auto run = [&](CloudPass p_pass, const Vector<RD::Uniform> &p_uniforms) {
			const RID set = p_rd->uniform_set_create(p_uniforms, cloud_shaders[p_pass], 0);
			ERR_FAIL_COND(!set.is_valid());
			const RD::ComputeListID list = p_rd->compute_list_begin();
			p_rd->compute_list_bind_compute_pipeline(list, cloud_pipelines[p_pass]);
			p_rd->compute_list_bind_uniform_set(list, set, 0);
			p_rd->compute_list_dispatch(list, (p_size.x + 7) / 8, (p_size.y + 7) / 8, 1);
			p_rd->compute_list_end();
			p_rd->free_rid(set);
		};
		run(CLOUD_TRACE, { u_params, RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 1, Vector<RID>({ repeat_sampler, base_noise })), RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 2, Vector<RID>({ repeat_sampler, detail_noise })), RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 3, Vector<RID>({ repeat_sampler, weather })), RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 4, Vector<RID>({ sampler, transmittance })), RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 5, Vector<RID>({ sampler, sky_view })), RD::Uniform(RD::UNIFORM_TYPE_IMAGE, 6, trace), RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 11, Vector<RID>({ sampler, aerial })) });
		run(CLOUD_TEMPORAL, { u_params, RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 1, Vector<RID>({ sampler, trace })), RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 2, Vector<RID>({ sampler, history })), RD::Uniform(RD::UNIFORM_TYPE_IMAGE, 3, clouds) });
		p_rd->texture_copy(clouds, history, Vector3(), Vector3(), Vector3(p_size.x, p_size.y, 1), 0, 0, 0, 0);
		if (p_shadows) {
			constexpr int SHADOW_SIZE = 512;
			if (!shadow_map.is_valid()) {
				RD::TextureFormat tf;
				tf.width = SHADOW_SIZE;
				tf.height = SHADOW_SIZE;
				tf.format = RD::DATA_FORMAT_R16_SFLOAT;
				tf.usage_bits = RD::TEXTURE_USAGE_STORAGE_BIT | RD::TEXTURE_USAGE_SAMPLING_BIT | RD::TEXTURE_USAGE_CAN_COPY_FROM_BIT;
				shadow_map = p_rd->texture_create(tf, RD::TextureView());
				published_shadow.store(shadow_map.get_id());
				tf.width = 1;
				tf.height = 1;
				tf.usage_bits = RD::TEXTURE_USAGE_SAMPLING_BIT | RD::TEXTURE_USAGE_CAN_COPY_TO_BIT | RD::TEXTURE_USAGE_CAN_COPY_FROM_BIT;
				shadow_probe = p_rd->texture_create(tf, RD::TextureView());
			}
			const Vector<RD::Uniform> shadow_uniforms = { u_params,
				RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 1, Vector<RID>({ repeat_sampler, base_noise })),
				RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 2, Vector<RID>({ repeat_sampler, detail_noise })),
				RD::Uniform(RD::UNIFORM_TYPE_SAMPLER_WITH_TEXTURE, 3, Vector<RID>({ repeat_sampler, weather })),
				RD::Uniform(RD::UNIFORM_TYPE_IMAGE, 7, shadow_map) };
			const RID set = p_rd->uniform_set_create(shadow_uniforms, cloud_shaders[CLOUD_SHADOW], 0);
			if (set.is_valid()) {
				const RD::ComputeListID list = p_rd->compute_list_begin();
				p_rd->compute_list_bind_compute_pipeline(list, cloud_pipelines[CLOUD_SHADOW]);
				p_rd->compute_list_bind_uniform_set(list, set, 0);
				p_rd->compute_list_dispatch(list, SHADOW_SIZE / 8, SHADOW_SIZE / 8, 1);
				p_rd->compute_list_end();
				p_rd->free_rid(set);
				// The camera's own spot (the map's center: where its way to the light crosses the layer's bottom), back
				// to the main thread a frame or two late: geometry's shadows fade with it.
				p_rd->texture_copy(shadow_map, shadow_probe, Vector3(SHADOW_SIZE / 2, SHADOW_SIZE / 2, 0), Vector3(), Vector3(1, 1, 1), 0, 0, 0, 0);
				p_rd->texture_get_data_async(shadow_probe, 0, callable_mp_static(&PhysXSkyAtmosphere3D::_camera_shadow_read).bind((uint64_t)p_node));
			}
		}
		p_rd->capture_timestamp("PhysXSky clouds end");
	}

	void free(RenderingDevice *p_rd) {
		for (const Pair<RID, int> &r : retired) {
			p_rd->free_rid(r.first);
		}
		retired.clear();
		for (RID r : { trace, history, clouds, shadow_probe, shadow_map, base_noise, detail_noise, weather, cloud_params, repeat_sampler }) {
			if (r.is_valid()) {
				p_rd->free_rid(r);
			}
		}
		for (int i = 0; i < CLOUD_PASS_COUNT; i++) {
			if (cloud_pipelines[i].is_valid()) {
				p_rd->free_rid(cloud_pipelines[i]);
			}
			if (cloud_shaders[i].is_valid()) {
				p_rd->free_rid(cloud_shaders[i]);
			}
		}
		for (RID r : { transmittance, multi_scattering, sky_view, aerial, params, sampler }) {
			if (r.is_valid()) {
				p_rd->free_rid(r);
			}
		}
		for (int i = 0; i < PASS_COUNT; i++) {
			if (pipelines[i].is_valid()) {
				p_rd->free_rid(pipelines[i]);
			}
			if (shaders[i].is_valid()) {
				p_rd->free_rid(shaders[i]);
			}
		}
	}
};

PhysXSkyAtmosphere3D::PhysXSkyAtmosphere3D() {
	// Before other nodes: it moves the sun and moon, and what reads them this frame (light shafts aim at the light
	// in screen space) must see where the sky draws them, not where they were a frame ago.
	set_process_priority(-100);
	gpu = memnew(GPU);
	shader.instantiate();
	shader->set_code(SKY_SHADER);
	material.instantiate();
	material->set_shader(shader);
	transmittance_texture.instantiate();
	sky_view_texture.instantiate();
	material->set_shader_parameter("sky_view_lut", sky_view_texture);
	material->set_shader_parameter("transmittance_lut", transmittance_texture);
	material->set_shader_parameter("sky_view_size", Vector2(SKY_VIEW_W, SKY_VIEW_H));
	clouds_texture.instantiate();
	material->set_shader_parameter("clouds_tex", clouds_texture);
	sky.instantiate();
	sky->set_material(material);
	sky->set_process_mode(Sky::PROCESS_MODE_AUTOMATIC);
}

PhysXSkyAtmosphere3D::~PhysXSkyAtmosphere3D() {
	// Let go of the GPU textures before they're freed (the wrappers would dangle).
	transmittance_texture->set_texture_rd_rid(RID());
	sky_view_texture->set_texture_rd_rid(RID());
	clouds_texture->set_texture_rd_rid(RID());
	GPU *g = gpu;
	gpu = nullptr;
	godot_physx_run_on_render_thread([g]() {
		RenderingDevice *rd = RenderingServer::get_singleton() ? RenderingServer::get_singleton()->get_rendering_device() : nullptr;
		if (rd != nullptr) {
			g->free(rd);
		}
		memdelete(g);
	});
}

DirectionalLight3D *PhysXSkyAtmosphere3D::_get_sun() const {
	if (!is_inside_tree() || sun_path.is_empty()) {
		return nullptr;
	}
	return Object::cast_to<DirectionalLight3D>(get_node_or_null(sun_path));
}

WorldEnvironment *PhysXSkyAtmosphere3D::_get_world_environment() const {
	if (!is_inside_tree()) {
		return nullptr;
	}
	if (!environment_path.is_empty()) {
		return Object::cast_to<WorldEnvironment>(get_node_or_null(environment_path));
	}
	// The scene's only one.
	Node *root = get_tree()->get_edited_scene_root();
	if (root == nullptr || !root->is_ancestor_of(this)) {
		root = get_tree()->get_current_scene();
	}
	if (root == nullptr || !(root == this || root->is_ancestor_of(this))) {
		root = get_tree()->get_root();
	}
	TypedArray<Node> found = root->find_children("*", "WorldEnvironment", true, false);
	if (WorldEnvironment *self_root = Object::cast_to<WorldEnvironment>(root)) {
		found.push_back(self_root);
	}
	return found.size() == 1 ? Object::cast_to<WorldEnvironment>(found[0]) : nullptr;
}

void PhysXSkyAtmosphere3D::_apply_environment() {
	// The sky goes into the environment's renderer side only: the Environment resource (saved with the scene) keeps
	// its own Sky.
	WorldEnvironment *we = _get_world_environment();
	const RID env = (we != nullptr && we->get_environment().is_valid()) ? we->get_environment()->get_rid() : RID();
	if (env == applied_environment) {
		return;
	}
	_release_environment();
	if (env.is_valid()) {
		RenderingServer::get_singleton()->environment_set_sky(env, sky->get_rid());
		applied_environment = env;
	}
}

void PhysXSkyAtmosphere3D::_release_environment() {
	if (!applied_environment.is_valid()) {
		return;
	}
	RID own;
	WorldEnvironment *we = _get_world_environment();
	if (we != nullptr && we->get_environment().is_valid() && we->get_environment()->get_rid() == applied_environment && we->get_environment()->get_sky().is_valid()) {
		own = we->get_environment()->get_sky()->get_rid();
	}
	RenderingServer::get_singleton()->environment_set_sky(applied_environment, own);
	applied_environment = RID();
}

Color PhysXSkyAtmosphere3D::get_sun_transmittance(const Vector3 &p_to_sun, float p_altitude_km) const {
	// The transmittance table's integral, for one ray: the optical depth to the top of the atmosphere.
	const double bottom = planet_radius;
	const double top = planet_radius + atmosphere_height;
	const Vector3 d = p_to_sun.normalized();
	const double h = bottom + MAX(p_altitude_km, 0.001f);
	// From (0, h, 0) along d: the ground first?
	const double b = h * d.y;
	const double c_ground = h * h - bottom * bottom;
	const double disc_ground = b * b - c_ground;
	if (disc_ground >= 0.0 && -b - Math::sqrt(disc_ground) >= 0.0) {
		return Color(0, 0, 0);
	}
	const double disc_top = b * b - (h * h - top * top);
	const double t_max = -b + Math::sqrt(MAX(disc_top, 0.0));
	const int N = 64;
	const double dt = t_max / N;
	double depth[3] = { 0, 0, 0 };
	for (int i = 0; i < N; i++) {
		const double t = (i + 0.5) * dt;
		const double px = d.x * t;
		const double py = h + d.y * t;
		const double pz = d.z * t;
		const double alt = MAX(Math::sqrt(px * px + py * py + pz * pz) - bottom, 0.0);
		const double d_ray = Math::exp(-alt / rayleigh_scale_height);
		const double d_mie = Math::exp(-alt / mie_scale_height);
		const double d_ozone = alt < 25.0 ? CLAMP(alt / 15.0 - 2.0 / 3.0, 0.0, 1.0) : CLAMP(-alt / 15.0 + 8.0 / 3.0, 0.0, 1.0);
		for (int k = 0; k < 3; k++) {
			const double ray = rayleigh_color[k] * rayleigh_scale;
			const double mie = mie_color[k] * mie_scale + mie_absorption_color[k] * mie_absorption_scale;
			const double ozone = ozone_color[k] * ozone_scale;
			depth[k] += (d_ray * ray + d_mie * mie + d_ozone * ozone) * dt;
		}
	}
	return Color(Math::exp(-depth[0]), Math::exp(-depth[1]), Math::exp(-depth[2]));
}

DirectionalLight3D *PhysXSkyAtmosphere3D::_get_moon() const {
	if (!is_inside_tree() || moon_path.is_empty()) {
		return nullptr;
	}
	return Object::cast_to<DirectionalLight3D>(get_node_or_null(moon_path));
}

void PhysXSkyAtmosphere3D::_celestial(Vector3 &r_to_sun, Vector3 &r_to_moon, Basis &r_stars) const {
	// The sun's declination over the year and its hour angle over the day (solar time), then its place in the local
	// sky (east, north, up) at this latitude. The moon trails the sun by its phase (0.5: opposite, full), on about
	// the same path; the stars turn about the celestial pole.
	const double phi = Math::deg_to_rad((double)latitude);
	const double decl = Math::deg_to_rad(-23.44) * Math::cos(Math::TAU * (day_of_year + 10) / 365.0);
	const double hour = Math::deg_to_rad(15.0 * (time_of_day - 12.0));
	const Basis heading(Vector3(0, 1, 0), Math::deg_to_rad((double)north_heading));
	const Vector3 east = heading.xform(Vector3(1, 0, 0));
	const Vector3 north = heading.xform(Vector3(0, 0, -1));
	const Vector3 up(0, 1, 0);
	auto place = [&](double p_hour, double p_decl) {
		const double e = -Math::cos(p_decl) * Math::sin(p_hour);
		const double n = Math::sin(p_decl) * Math::cos(phi) - Math::cos(p_decl) * Math::cos(p_hour) * Math::sin(phi);
		const double u = Math::sin(p_decl) * Math::sin(phi) + Math::cos(p_decl) * Math::cos(p_hour) * Math::cos(phi);
		return (east * e + north * n + up * u).normalized();
	};
	r_to_sun = place(hour, decl);
	const double elongation = Math::TAU * moon_phase;
	r_to_moon = place(hour - elongation, decl * Math::cos(elongation));
	const Vector3 pole = (north * Math::cos(phi) + up * Math::sin(phi)).normalized();
	const double sidereal = Math::TAU * (time_of_day / 24.0 + day_of_year / 365.0);
	r_stars = Basis(pole, -sidereal);
}

PhysXSkyAtmosphere3D::DrivenLight &PhysXSkyAtmosphere3D::_capture(DirectionalLight3D *p_light, int p_slot) {
	DrivenLight &d = driven[p_slot];
	if (d.id != p_light->get_instance_id()) {
		d = DrivenLight();
		d.id = p_light->get_instance_id();
		d.transform = p_light->get_transform();
		d.color = p_light->get_color();
		d.energy = p_light->get_param(Light3D::PARAM_ENERGY);
		d.shadow_opacity = p_light->get_param(Light3D::PARAM_SHADOW_OPACITY);
		d.visible = p_light->is_visible();
	} else if (d.set_energy >= 0.0f && (Math::abs(p_light->get_param(Light3D::PARAM_ENERGY) - d.set_energy) > 1e-4f || !p_light->get_color().is_equal_approx(d.set_color))) {
		// Changed by the user since we last set it: that's the new full-strength energy and tint.
		d.energy = p_light->get_param(Light3D::PARAM_ENERGY);
		d.color = p_light->get_color();
	}
	if (d.set_shadow_opacity >= 0.0f && Math::abs(p_light->get_param(Light3D::PARAM_SHADOW_OPACITY) - d.set_shadow_opacity) > 1e-4f) {
		d.shadow_opacity = p_light->get_param(Light3D::PARAM_SHADOW_OPACITY);
	}
	return d;
}

void PhysXSkyAtmosphere3D::_restore_lights() {
	for (DrivenLight &d : driven) {
		clear_sky_energy.erase(d.id);
		if (DirectionalLight3D *light = Object::cast_to<DirectionalLight3D>(ObjectDB::get_instance(d.id))) {
			light->set_transform(d.transform);
			light->set_color(d.color);
			light->set_param(Light3D::PARAM_ENERGY, d.energy);
			light->set_param(Light3D::PARAM_SHADOW_OPACITY, d.shadow_opacity);
			light->set_visible(d.visible);
			if (d.aimed) {
				light->set_physics_interpolation_mode(d.interpolation);
			}
		}
		d = DrivenLight();
	}
}

void PhysXSkyAtmosphere3D::_aim_light(DirectionalLight3D *p_light, int p_slot, const Vector3 &p_toward) {
	if (p_light == nullptr) {
		return;
	}
	DrivenLight &d = _capture(p_light, p_slot);
	if (!d.aimed) {
		// Moved every frame, not every physics tick: interpolated, the light (and the light shafts, which read its
		// interpolated transform) would trail the sky's disk by up to a tick.
		d.aimed = true;
		d.interpolation = p_light->get_physics_interpolation_mode();
		p_light->set_physics_interpolation_mode(Node::PHYSICS_INTERPOLATION_MODE_OFF);
	}
	// It shines along -Z: away from what it stands for.
	const Vector3 up = Math::abs(p_toward.y) > 0.999f ? Vector3(0, 0, -1) : Vector3(0, 1, 0);
	Transform3D xf = p_light->get_global_transform();
	xf.basis = Basis::looking_at(-p_toward, up);
	p_light->set_global_transform(xf);
}

void PhysXSkyAtmosphere3D::_drive_lights(const Vector3 &p_to_sun, const Vector3 &p_to_moon, float p_view_height) {
	if (!drive_sun_color) {
		return;
	}
	const float altitude = p_view_height - planet_radius;
	// Each light: its own color and energy (or the node's override) tinted and dimmed by the air it shines through,
	// and switched off (no shadow cost) while it gives nothing.
	// Fades out over the last few degrees above the horizon, gone once the disk is below it, instead of switching off
	// at full strength.
	auto horizon_fade = [](const Vector3 &p_toward) {
		const float f = CLAMP((p_toward.y + 0.005f) / 0.055f, 0.0f, 1.0f);
		return f * f * (3.0f - 2.0f * f);
	};
	// Returns the light's clear-sky energy.
	auto drive = [&](DirectionalLight3D *p_light, int p_slot, const Vector3 &p_toward, float p_energy, float p_scale, const Color &p_tint, float p_shadow) -> float {
		if (p_light == nullptr) {
			return 0.0f;
		}
		DrivenLight &d = _capture(p_light, p_slot);
		const Color t = get_sun_transmittance(p_toward, altitude);
		const float peak = MAX(MAX(t.r, t.g), t.b);
		const Color base = d.color * p_tint;
		Color color = p_light->get_color();
		if (peak > 1e-4f) {
			color = Color(t.r / peak * base.r, t.g / peak * base.g, t.b / peak * base.b);
			p_light->set_color(color);
		}
		const float energy = (p_energy >= 0.0f ? p_energy : d.energy) * p_scale * peak * horizon_fade(p_toward);
		p_light->set_param(Light3D::PARAM_ENERGY, energy);
		clear_sky_energy[p_light->get_instance_id()] = energy;
		p_light->set_visible(d.visible && energy > 1e-4f);
		d.set_energy = energy;
		d.set_color = color;
		d.set_shadow_opacity = d.shadow_opacity * p_shadow;
		p_light->set_param(Light3D::PARAM_SHADOW_OPACITY, d.set_shadow_opacity);
		return energy;
	};
	// Geometry's own shadows under the cloud over the camera: a cloud that takes the light's direct light leaves less
	// for geometry to block, so they fade (by their opacity: the light itself stays as bright) to where the cloud
	// shadow pass darkens the ground around them. The light's shadows only reach a short way from the camera, well
	// inside one cloud's shadow.
	float sun_shadow = 1.0f;
	float moon_shadow = 1.0f;
	if (cloud_shadows && volumetric_clouds) {
		const float above = CLAMP(1.0f - (camera_altitude_km - cloud_altitude) / MAX(cloud_thickness, 1e-3f), 0.0f, 1.0f);
		const float t = Math::exp(-camera_cloud_depth.load() * above);
		sun_shadow = Math::lerp(1.0f, t, cloud_shadow_strength * _cloud_shadow_fade(p_to_sun, p_to_moon, false));
		moon_shadow = Math::lerp(1.0f, t, cloud_shadow_strength * _cloud_shadow_fade(p_to_sun, p_to_moon, true));
	}
	const float sun_light = drive(_get_sun(), 0, p_to_sun, sun_energy, 1.0f, Color(1, 1, 1), sun_shadow);
	if (DirectionalLight3D *moon = _get_moon()) {
		// Lit fraction of the disk from the sun-moon angle. It takes over from the sun by brightness: it comes in as the
		// sun's light falls below twice its own, and is full once the sun is no brighter (a daytime moon stays off).
		const float lit = 0.5f * (1.0f - p_to_sun.dot(p_to_moon));
		const Color t = get_sun_transmittance(p_to_moon, altitude);
		const float moon_light = moon_energy * lit * MAX(MAX(t.r, t.g), t.b) * horizon_fade(p_to_moon);
		const float night = moon_light > 1e-5f ? CLAMP((2.0f * moon_light - sun_light) / moon_light, 0.0f, 1.0f) : 0.0f;
		drive(moon, 1, p_to_moon, moon_energy, lit * night, moon_tint, moon_shadow);
		// What light shafts (and the lens effects' choice of set) measure the moon by: its light, or what its disk is drawn
		// as when that's brighter. The disk never goes below a visible minimum, so a very dim moon light would otherwise
		// set the shafts' threshold far under the disk and its glow, and they'd bloom half the sky.
		float &reference = clear_sky_energy[moon->get_instance_id()];
		if (reference > 1e-4f) {
			const float disk = moon_disk_intensity * MAX(3.0f * moon_energy, 0.4f) / 3.0f * MAX(MAX(t.r, t.g), t.b) * horizon_fade(p_to_moon);
			reference = MAX(reference, disk);
		}
	}
}
float PhysXSkyAtmosphere3D::_cloud_shadow_fade(const Vector3 &p_to_sun, const Vector3 &p_to_moon, bool p_moon) {
	// How much the clouds' shadows count, from the light they fall from: gone as it nears the horizon (the shadow would
	// stretch to it). The moon's come in as it takes over as the clouds' key light (the sun 3.4 to 6.9 degrees down).
	if (!p_moon) {
		return CLAMP(p_to_sun.y / 0.08f, 0.0f, 1.0f);
	}
	const float f = CLAMP((-0.06f - p_to_sun.y) / 0.06f, 0.0f, 1.0f);
	return CLAMP(p_to_moon.y / 0.08f, 0.0f, 1.0f) * f * f * (3.0f - 2.0f * f);
}

Vector3 PhysXSkyAtmosphere3D::get_sun_direction() const {
	if (drive_sun_direction) {
		Vector3 to_sun, to_moon;
		Basis stars;
		_celestial(to_sun, to_moon, stars);
		return to_sun;
	}
	if (DirectionalLight3D *sun = _get_sun()) {
		return sun->get_global_transform().basis.get_column(2).normalized();
	}
	// No sun (a night with no cycle): the moon light sets the scene, the sun is opposite it.
	if (DirectionalLight3D *moon = _get_moon()) {
		return -moon->get_global_transform().basis.get_column(2).normalized();
	}
	return Vector3(0, 1, 0);
}

void PhysXSkyAtmosphere3D::_mark_dirty() {
	params_dirty = true;
}

void PhysXSkyAtmosphere3D::_update(bool p_force) {
	if (!is_inside_tree()) {
		return;
	}
	_apply_environment();

	// The sun and moon: placed by the time of day, or where the sun light points with the moon opposite, or (no sun)
	// where the moon light points with the sun opposite.
	Vector3 to_sun(0, 1, 0);
	Vector3 to_moon(0, -1, 0);
	Basis star_basis;
	if (drive_sun_direction) {
		_celestial(to_sun, to_moon, star_basis);
		_aim_light(_get_sun(), 0, to_sun);
		_aim_light(_get_moon(), 1, to_moon);
	} else {
		to_sun = get_sun_direction();
		to_moon = -to_sun;
		if (_get_sun() != nullptr) {
			_aim_light(_get_moon(), 1, to_moon);
		}
	}
	// The viewer's height above sea level (this node's height).
	float altitude_km = 0.001f;
	if (Camera3D *cam = _view_camera()) {
		altitude_km = MAX((float)(cam->get_global_position().y - get_global_position().y) * 0.001f, 0.001f);
	}
	const float view_height = planet_radius + altitude_km;

	const bool tables = params_dirty;
	const bool moved = !to_sun.is_equal_approx(last_sun) || !to_moon.is_equal_approx(last_moon) || Math::abs(view_height - last_view_height) > 1e-4f;
	if (!(p_force || tables || moved)) {
		// Still hook the tables up once they exist.
		if (gpu->ready.is_set() && !sky_view_texture->get_texture_rd_rid().is_valid()) {
			transmittance_texture->set_texture_rd_rid(gpu->transmittance);
			sky_view_texture->set_texture_rd_rid(gpu->sky_view);
		}
		return;
	}
	params_dirty = false;
	last_sun = to_sun;
	last_moon = to_moon;
	last_view_height = view_height;

	ParamBlock p = {};
	put_vec4(p, 0, planet_radius, planet_radius + atmosphere_height, -1.0f / MAX(rayleigh_scale_height, 0.01f), -1.0f / MAX(mie_scale_height, 0.01f));
	put_vec4(p, 1, rayleigh_color.r * rayleigh_scale, rayleigh_color.g * rayleigh_scale, rayleigh_color.b * rayleigh_scale, mie_anisotropy);
	put_vec4(p, 2, mie_color.r * mie_scale, mie_color.g * mie_scale, mie_color.b * mie_scale, multi_scattering);
	put_vec4(p, 3, mie_absorption_color.r * mie_absorption_scale, mie_absorption_color.g * mie_absorption_scale, mie_absorption_color.b * mie_absorption_scale, view_height);
	put_vec4(p, 4, ozone_color.r * ozone_scale, ozone_color.g * ozone_scale, ozone_color.b * ozone_scale, 0);
	put_vec4(p, 5, ground_albedo.r, ground_albedo.g, ground_albedo.b, 0);
	put_vec4(p, 6, to_sun.x, to_sun.y, to_sun.z, 0);
	put_vec4(p, 7, TRANSMITTANCE_W, TRANSMITTANCE_H, SKY_VIEW_W, SKY_VIEW_H);
	put_vec4(p, 8, MULTI_SCATTERING_SIZE, AERIAL_DEPTH_KM, 0, 0);
	GPU *g = gpu;
	godot_physx_run_on_render_thread([g, p, tables]() {
		RenderingDevice *rd = RenderingServer::get_singleton()->get_rendering_device();
		if (rd != nullptr) {
			g->compute(rd, p, tables);
		}
	});
	if (gpu->ready.is_set() && !sky_view_texture->get_texture_rd_rid().is_valid()) {
		transmittance_texture->set_texture_rd_rid(gpu->transmittance);
		sky_view_texture->set_texture_rd_rid(gpu->sky_view);
	}

	// The disk as big as the sun light says it is (its angular size, which also softens its shadows), if it says.
	float disk_degrees = sun_disk_size;
	if (DirectionalLight3D *sun = _get_sun()) {
		if (sun->get_param(Light3D::PARAM_SIZE) > 0.0f) {
			disk_degrees = sun->get_param(Light3D::PARAM_SIZE);
		}
	}
	const float half_apex = Math::deg_to_rad(disk_degrees * 0.5f);
	material->set_shader_parameter("atmosphere", Vector4(planet_radius, planet_radius + atmosphere_height, view_height, 0));
	material->set_shader_parameter("sun_direction", to_sun);
	material->set_shader_parameter("sky_intensity", sky_intensity);
	material->set_shader_parameter("sun_cos_half_apex", Math::cos(half_apex));
	// The disk's brightness: about Godot's own sun's (4), a bright white on screen -- not the real sun's, thousands of
	// times the sky, which only feeds glow, lens effects and light shafts until they smear it over half the sky. Not scaled with the sky's intensity
	// (the shader multiplies everything by it, so it's divided out here).
	const float sun_disk_luminance_value = sun_disk_intensity * 4.0f / MAX(sky_intensity, 0.01f);
	material->set_shader_parameter("sun_disk_luminance", sun_disk_luminance_value);
	// The halo's brightness at the disk's edge: Godot's procedural sky's (its sun's color at an energy of 1), in the sky's
	// units (the shader multiplies by its intensity).
	material->set_shader_parameter("sun_cos_halo", Math::cos(MAX(Math::deg_to_rad(sun_halo_size), half_apex + 1e-4f)));
	material->set_shader_parameter("sun_halo_luminance", sun_disk_luminance_value > 0.0f ? sun_halo_intensity / MAX(sky_intensity, 0.01f) : 0.0f);
	material->set_shader_parameter("sun_halo_power", 1.0f / MAX(sun_halo_curve, 0.01f));
	const float moon_half_apex = Math::deg_to_rad(moon_disk_size * 0.5f);
	material->set_shader_parameter("moon_direction", to_moon);
	material->set_shader_parameter("moon_cos_half_apex", Math::cos(moon_half_apex));
	// As bright as its light, like Godot's sun disk against the sun's energy (about 3x), but never too dim to see, and
	// under the tonemapper's white so the maria show; not scaled with the sky's intensity (divided out here). Brighter
	// than its light, it would feed glow, lens effects and light shafts far more than the moonlight does.
	material->set_shader_parameter("moon_disk_luminance", moon_disk_intensity * MAX(3.0f * moon_energy, 0.4f) / MAX(sky_intensity, 0.01f));
	// The halo (the aureole):
	const float moon_lit = 0.5f * (1.0f - to_sun.dot(to_moon));
	// As the moon is lit, only at night, and with the haze: Earth's aerosols (mie_scale 0.003996) give the default.
	material->set_shader_parameter("moon_glow", moon_glow * moon_lit * CLAMP((0.05f - to_sun.y) / 0.15f, 0.0f, 1.0f) * CLAMP(mie_scale / 0.003996f, 0.0f, 4.0f));
	// The cheap layers' moonlight, as the volumetric clouds get it: the moon light's strength against the sun's.
	const float moon_night = CLAMP((0.05f - to_sun.y) / 0.15f, 0.0f, 1.0f);
	const float moon_strength = to_moon.y > 0.0f ? moon_energy * moon_lit * moon_night : 0.0f;
	material->set_shader_parameter("moon_light", Vector3(moon_tint.r, moon_tint.g, moon_tint.b) * moon_strength);
	material->set_shader_parameter("moon_use_texture", moon_texture.is_valid());
	material->set_shader_parameter("moon_texture", moon_texture);
	// Night: stars and the night sky's own glow come up as the sun sinks past -2 to -12 degrees.
	const float night = CLAMP((-0.035f - to_sun.y) / 0.17f, 0.0f, 1.0f);
	material->set_shader_parameter("star_basis", star_basis.inverse());
	material->set_shader_parameter("star_visibility", night * night);
	material->set_shader_parameter("star_intensity", star_intensity);
	material->set_shader_parameter("night_glow", Vector3(night_sky_color.r, night_sky_color.g, night_sky_color.b) * night);
	material->set_shader_parameter("clouds_enabled", clouds_enabled || volumetric_clouds);
	if (!volumetric_clouds) {
		material->set_shader_parameter("volumetric_clouds", false);
	}
	material->set_shader_parameter("cloud_coverage", cloud_coverage);
	material->set_shader_parameter("cloud_altitude", cloud_altitude);
	material->set_shader_parameter("cloud_scale", cloud_scale);
	material->set_shader_parameter("cloud_opacity", cloud_opacity);
	material->set_shader_parameter("cloud_offset", cloud_offset);
	material->set_shader_parameter("cloud_fade_distance", cloud_fade_distance);
	material->set_shader_parameter("cloud_color", Vector3(cloud_color.r, cloud_color.g, cloud_color.b));
	material->set_shader_parameter("cirrus_type", (int)cirrus_type);
	material->set_shader_parameter("cirrus_coverage", cirrus_coverage);
	material->set_shader_parameter("ground_albedo", Vector3(ground_albedo.r, ground_albedo.g, ground_albedo.b));
	material->set_shader_parameter("cirrus_opacity", cirrus_opacity);
	material->set_shader_parameter("cirrus_scale", cirrus_scale);
	material->set_shader_parameter("cirrus_halo", cirrus_halo);
	material->set_shader_parameter("cirrus_altitude", cirrus_altitude);
	material->set_shader_parameter("cirrus_wind", wind.is_zero_approx() ? Vector2(1, 0) : wind.normalized());
	material->set_shader_parameter("revision", (int)(++revision & 0x7fffffff));
	_drive_lights(to_sun, to_moon, view_height);
}

void PhysXSkyAtmosphere3D::set_cloud_type(CloudType p_type) {
	cloud_type = p_type;
	// altitude, thickness (km), coverage, density, scale (km), bottom softness, top roundness, anvil, erosion,
	// stretch, bottom density, shape scale
	struct Preset {
		float v[12];
	};
	static const Preset presets[CLOUD_TYPE_MAX] = {
		{ { 0 } }, // custom: nothing changes
		{ { 1.5f, 2.5f, 0.5f, 1.0f, 6.0f, 0.08f, 0.55f, 0.0f, 0.35f, 1.0f, 0.0f, 1.0f } }, // cumulus
		{ { 1.0f, 0.8f, 0.8f, 1.2f, 3.0f, 0.15f, 0.5f, 0.0f, 0.4f, 1.5f, 0.2f, 1.0f } }, // stratocumulus
		{ { 0.5f, 0.6f, 0.97f, 1.5f, 8.0f, 0.25f, 0.6f, 0.0f, 0.1f, 3.0f, 0.4f, 2.0f } }, // stratus
		{ { 4.0f, 0.6f, 0.6f, 0.8f, 1.5f, 0.2f, 0.4f, 0.0f, 0.5f, 1.0f, 0.0f, 0.6f } }, // altocumulus
		{ { 4.5f, 1.0f, 0.92f, 0.6f, 10.0f, 0.3f, 0.6f, 0.0f, 0.15f, 4.0f, 0.2f, 2.0f } }, // altostratus
		{ { 1.2f, 9.0f, 0.42f, 1.5f, 12.0f, 0.05f, 0.75f, 1.0f, 0.3f, 1.0f, 0.5f, 0.5f } }, // cumulonimbus
	};
	if (p_type > CLOUD_TYPE_CUSTOM && p_type < CLOUD_TYPE_MAX) {
		const float *v = presets[p_type].v;
		cloud_altitude = v[0];
		cloud_thickness = v[1];
		cloud_coverage = v[2];
		cloud_density = v[3];
		cloud_scale = v[4];
		cloud_bottom_softness = v[5];
		cloud_top_roundness = v[6];
		cloud_anvil = v[7];
		cloud_erosion = v[8];
		cloud_stretch = v[9];
		cloud_bottom_density = v[10];
		cloud_shape_scale = v[11];
		notify_property_list_changed();
	}
	_mark_dirty();
}

void PhysXSkyAtmosphere3D::_uninstall_scene_clouds() {
	if (scene_effect.is_valid() && scene_world.is_valid()) {
		PhysXCompositorEffects::uninstall(scene_world, scene_effect);
	}
	scene_world = ObjectID();
}

void PhysXSkyAtmosphere3D::_uninstall_aerial() {
	if (aerial_effect.is_valid() && aerial_world.is_valid()) {
		PhysXCompositorEffects::uninstall(aerial_world, aerial_effect);
	}
	aerial_world = ObjectID();
}

// The aerial perspective on geometry, with or without clouds (the atmosphere's own, as Unreal's sky atmosphere).
void PhysXSkyAtmosphere3D::_update_aerial() {
	if (aerial_perspective_distance_scale <= 0.0f || !is_inside_tree() || !gpu->ready.is_set()) {
		_uninstall_aerial();
		return;
	}
	Camera3D *cam = _view_camera();
	World3D *world = get_world_3d().ptr();
	if (cam == nullptr || world == nullptr) {
		return;
	}
	if (aerial_effect.is_null()) {
		aerial_effect.instantiate();
	}
	PhysXAerialPerspectiveEffect::Params ap;
	ap.aerial = gpu->aerial;
	ap.origin = get_global_position();
	ap.planet_radius = planet_radius;
	ap.depth_km = AERIAL_DEPTH_KM;
	ap.start_km = aerial_perspective_start_depth;
	ap.distance_scale = aerial_perspective_distance_scale;
	ap.sky_intensity = sky_intensity;
	// The night sky's glow, as the sky and the clouds add it.
	const float night = CLAMP((-0.035f - last_sun.y) / 0.17f, 0.0f, 1.0f);
	ap.night = night_sky_color * night;
	aerial_effect->set_params(ap);
	PhysXCompositorEffects::install(world, cam, aerial_effect, PhysXCompositorEffects::ORDER_AERIAL);
	aerial_world = world->get_instance_id();
}

void PhysXSkyAtmosphere3D::_uninstall_shadows() {
	if (shadow_effect.is_valid() && shadow_world.is_valid()) {
		PhysXCompositorEffects::uninstall(shadow_world, shadow_effect);
	}
	shadow_world = ObjectID();
}

// The camera the sky is seen through, and its viewport: in the editor, the 3D view last looked through (or the camera
// it previews), not the edited scene's current camera, which the view needn't be looking through.
Camera3D *PhysXSkyAtmosphere3D::_view_camera(Viewport **r_viewport) const {
	Viewport *vp = get_viewport();
#ifdef TOOLS_ENABLED
	if (Engine::get_singleton()->is_editor_hint() && Node3DEditor::get_singleton() != nullptr) {
		Node3DEditorViewport *view = Node3DEditor::get_singleton()->get_last_used_viewport();
		if (view != nullptr && view->get_viewport_node() != nullptr) {
			vp = view->get_viewport_node();
		}
	}
#endif
	if (r_viewport != nullptr) {
		*r_viewport = vp;
	}
	return vp != nullptr ? vp->get_camera_3d() : nullptr;
}

// The farthest the clouds are marched along a ray (km): beyond it they're under the haze.
constexpr float CLOUD_MAX_MARCH = 80.0f;

void PhysXSkyAtmosphere3D::_update_clouds() {
	if (!volumetric_clouds || !is_inside_tree()) {
		_uninstall_shadows();
		_uninstall_scene_clouds();
		return;
	}
	Viewport *vp = nullptr;
	Camera3D *cam = _view_camera(&vp);
	if (cam == nullptr) {
		return;
	}
	const Size2 view_size = vp->get_visible_rect().size;
	if (view_size.x < 1 || view_size.y < 1) {
		return;
	}
	// The trace's frustum: the camera's, a quarter wider each way (head turns, XR eyes and a frame of lag stay
	// inside), rotation only: the texture is indexed by direction.
	const float aspect = view_size.x / view_size.y;
	float fov_y = vp->is_using_xr() ? 110.0f : (float)cam->get_fov();
	if (!vp->is_using_xr() && cam->get_keep_aspect_mode() == Camera3D::KEEP_WIDTH) {
		fov_y = Math::rad_to_deg(2.0f * Math::atan(Math::tan(Math::deg_to_rad(fov_y) * 0.5f) / aspect));
	}
	const float half = MIN(Math::atan(Math::tan(Math::deg_to_rad(fov_y) * 0.5f) * 1.25f), Math::deg_to_rad(80.0f));
	Projection proj;
	proj.set_perspective(Math::rad_to_deg(half * 2.0f), aspect, 0.1f, 100.0f);
	const Basis cam_basis = cam->get_global_transform().basis.orthonormalized();
	const Projection vp_matrix = proj * Projection(Transform3D(cam_basis.inverse(), Vector3()));
	const Size2i size = Size2i(MAX(1, (int)(view_size.x * volumetric_resolution * 1.25f)), MAX(1, (int)(view_size.y * volumetric_resolution * 1.25f)));
	if (cloud_depth_aware != last_depth_aware) {
		// The scene pass's history is stale when it starts again.
		last_depth_aware = cloud_depth_aware;
		scene_epoch++;
	}
	if (size != last_cloud_size) {
		cloud_frame = 0; // a new texture: no history
		last_cloud_size = size;
	}

	const Vector3 rel = cam->get_global_position() - get_global_position();
	const float bottom = planet_radius + cloud_altitude;
	const Vector3 to_sun = last_sun;
	const float night = CLAMP((-0.035f - to_sun.y) / 0.17f, 0.0f, 1.0f);
	CloudBlock b = {};
	put_mat4(b, 0, vp_matrix.inverse());
	put_mat4(b, 16, cloud_frame > 0 ? last_cloud_vp : vp_matrix);
	put_vec4(b, 8, rel.x * 0.001f, planet_radius + MAX((float)rel.y * 0.001f, 0.001f), rel.z * 0.001f, (float)cloud_frame);
	put_vec4(b, 9, bottom, bottom + cloud_thickness, planet_radius, CLOUD_MAX_MARCH);
	// Extinction of the densest cloud, per km: opaque enough that a cloud's body hides what's behind it (cirrus,
	// stars, the moon), soft at its edges.
	put_vec4(b, 10, cloud_coverage, cloud_density * 19.0f, cloud_scale * 10.0f, MAX(cloud_thickness * 2.5f, 0.5f) * cloud_shape_scale);
	put_vec4(b, 11, cloud_offset.x, cloud_offset.y, cloud_offset.x * 0.3f, 0.0f);
	// The clouds' key light (one per trace): the sun, then the moon, crossfaded through zero so neither pops. The sun's
	// fades out between 1.7 and 3.4 degrees below the horizon (the clouds are going into the planet's shadow anyway),
	// then the moon's comes in by 6.9 degrees, as bright against the sun as its light is (phase), and fading in and out
	// at its own horizon.
	auto smooth01 = [](float p_x) {
		const float x = CLAMP(p_x, 0.0f, 1.0f);
		return x * x * (3.0f - 2.0f * x);
	};
	Vector3 key = to_sun;
	float key_strength = smooth01((to_sun.y + 0.06f) / 0.03f);
	Color key_color(1, 1, 1);
	if (to_sun.y < -0.06f) {
		key = last_moon;
		const float lit = 0.5f * (1.0f - to_sun.dot(last_moon));
		key_strength = moon_energy * lit * smooth01((-0.06f - to_sun.y) / 0.06f) * smooth01((last_moon.y + 0.005f) / 0.055f);
		key_color = moon_tint;
	}
	put_vec4(b, 12, key.x, key.y, key.z, key_strength);
	put_vec4(b, 21, key_color.r, key_color.g, key_color.b, 0);
	put_vec4(b, 13, MIN(cloud_thickness, 3.0f), 4.0f / MAX(sky_intensity, 0.01f), 1.0f, aerial_perspective_distance_scale);
	put_vec4(b, 14, night_sky_color.r * night, night_sky_color.g * night, night_sky_color.b * night, 0);
	put_vec4(b, 15, size.x, size.y, SKY_VIEW_W, SKY_VIEW_H);
	put_vec4(b, 16, planet_radius, planet_radius + atmosphere_height, AERIAL_DEPTH_KM, aerial_perspective_start_depth);
	put_vec4(b, 17, cloud_color.r, cloud_color.g, cloud_color.b, 0);
	constexpr float SHADOW_HALF_EXTENT = 10.0f; // km: a 20 km square, ~40 m per texel
	// The map is centered where the camera's way to the key light crosses the layer's bottom, not over the camera:
	// what the ground in view needs. A light 20 degrees up under clouds at 8 km crosses them 21 km away, outside a
	// square around the camera (the camera's own texel was clamped to the map's edge: the wrong cloud).
	const Vector3 key_c = Vector3(key.x, MAX(key.y, 0.05f), key.z).normalized();
	const float up_km = cloud_altitude - (float)rel.y * 0.001f;
	const Vector2 shadow_off = Vector2(key_c.x, key_c.z) / key_c.y * MAX(up_km, 0.0f);
	put_vec4(b, 18, SHADOW_HALF_EXTENT, shadow_off.x, shadow_off.y, 0);
	put_vec4(b, 19, cloud_bottom_softness, cloud_top_roundness, cloud_anvil, cloud_erosion);
	put_vec4(b, 20, cloud_stretch, cloud_bottom_density, cloud_multiple_scattering, 0);
	last_cloud_vp = vp_matrix;
	cloud_frame++;

	GPU *g = gpu;
	const bool shadows = cloud_shadows;
	const ObjectID id = get_instance_id();
	godot_physx_run_on_render_thread([g, b, size, shadows, id]() {
		RenderingDevice *rd = RenderingServer::get_singleton()->get_rendering_device();
		if (rd != nullptr) {
			g->trace_clouds(rd, b, size, shadows, id);
		}
	});
	if (cloud_shadows) {
		if (shadow_effect.is_null()) {
			shadow_effect.instantiate();
		}
		PhysXCloudShadowEffect::Params sp;
		sp.shadow_map = RID::from_uint64(gpu->published_shadow.load());
		sp.origin = get_global_position();
		sp.center_km = Vector2(rel.x, rel.z) * 0.001f + shadow_off;
		sp.half_extent_km = SHADOW_HALF_EXTENT;
		sp.bottom_km = cloud_altitude;
		sp.thickness_km = cloud_thickness;
		sp.to_sun = key; // the shadows fall from the key light: the sun, or the moon by night
		// Fades out as the light sets (its light is gone, and the shadow would stretch to the horizon).
		// As the light is dimmed (the pass works out how much of each pixel that light is).
		const bool moon_key = to_sun.y < -0.06f;
		sp.strength = cloud_shadow_strength * MAX(_cloud_shadow_fade(to_sun, last_moon, false), moon_key ? _cloud_shadow_fade(to_sun, last_moon, true) : 0.0f);
		shadow_effect->set_params(sp);
		// Geometry's shadows under the cloud at the camera, every frame (the clouds drift).
		camera_altitude_km = (float)rel.y * 0.001f;
		_drive_lights(last_sun, last_moon, last_view_height);
		if (World3D *world = get_world_3d().ptr()) {
			PhysXCompositorEffects::install(world, cam, shadow_effect, PhysXCompositorEffects::ORDER_CLOUD_SHADOW);
			shadow_world = world->get_instance_id();
		}
	} else {
		_uninstall_shadows();
	}
	if (cloud_depth_aware && gpu->clouds_ready.is_set()) {
		if (scene_effect.is_null()) {
			scene_effect.instantiate();
		}
		PhysXCloudSceneEffect::Params cp;
		cp.cloud_params = gpu->cloud_params;
		cp.base_noise = gpu->base_noise;
		cp.detail_noise = gpu->detail_noise;
		cp.weather = gpu->weather;
		cp.transmittance = gpu->transmittance;
		cp.sky_view = gpu->sky_view;
		cp.aerial = gpu->aerial;
		cp.origin = get_global_position();
		cp.sky_intensity = sky_intensity;
		cp.resolution = volumetric_resolution;
		cp.ground_radius = planet_radius;
		cp.layer_bottom = bottom;
		cp.layer_top = bottom + cloud_thickness;
		cp.max_march = CLOUD_MAX_MARCH;
		cp.epoch = scene_epoch;
		cp.sky_clouds = RID::from_uint64(gpu->published_clouds.load());
		cp.sky_clouds_vp = vp_matrix;
		cp.enabled = true;
		scene_effect->set_params(cp);
		if (World3D *world = get_world_3d().ptr()) {
			PhysXCompositorEffects::install(world, cam, scene_effect, PhysXCompositorEffects::ORDER_CLOUDS);
			scene_world = world->get_instance_id();
		}
	} else {
		_uninstall_scene_clouds();
	}
	const uint64_t published = gpu->published_clouds.load();
	if (published != 0 && clouds_texture->get_texture_rd_rid().get_id() != published) {
		clouds_texture->set_texture_rd_rid(RID::from_uint64(published));
	}
	material->set_shader_parameter("cloud_vp", vp_matrix);
	material->set_shader_parameter("volumetric_clouds", clouds_texture->get_texture_rd_rid().is_valid());
}

void PhysXSkyAtmosphere3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_TREE: {
			set_process_internal(true);
			_update(true);
			update_configuration_warnings();
		} break;
		case NOTIFICATION_EXIT_TREE: {
			_uninstall_shadows();
			_uninstall_scene_clouds();
			_uninstall_aerial();
			_restore_lights();
			_release_environment();
			set_process_internal(false);
		} break;
		case NOTIFICATION_EDITOR_PRE_SAVE: {
			// The scene keeps the lights as the user set them, not as the sky last drove them.
			_restore_lights();
		} break;
		case NOTIFICATION_EDITOR_POST_SAVE: {
			_update(true);
		} break;
		case NOTIFICATION_INTERNAL_PROCESS: {
			if (drive_sun_direction && day_length > 0.0f && !Engine::get_singleton()->is_editor_hint()) {
				time_of_day = Math::fposmod(time_of_day + (float)get_process_delta_time() * 24.0f / (day_length * 60.0f), 24.0f);
			}
			if ((clouds_enabled || volumetric_clouds || cirrus_coverage > 0.0f) && !wind.is_zero_approx() && !Engine::get_singleton()->is_editor_hint()) {
				// The wind drifts the layer (m/s -> km); only the shader's offset changes, the tables stay.
				cloud_offset -= wind * (float)get_process_delta_time() * 0.001f;
				material->set_shader_parameter("cloud_offset", cloud_offset);
				material->set_shader_parameter("revision", (int)(++revision & 0x7fffffff));
			}
			_update(false);
			_update_aerial();
			_update_clouds();
		} break;
	}
}

PackedStringArray PhysXSkyAtmosphere3D::get_configuration_warnings() const {
	PackedStringArray warnings = Node3D::get_configuration_warnings();
	if (!is_inside_tree()) {
		return warnings;
	}
	if (_get_sun() == nullptr && _get_moon() == nullptr) {
		warnings.push_back(RTR("Set \"Sun\" (or, for a night with no day, \"Moon\") to a DirectionalLight3D: the sky follows its direction."));
	}
	WorldEnvironment *we = _get_world_environment();
	if (we == nullptr || we->get_environment().is_null()) {
		warnings.push_back(RTR("No WorldEnvironment with an Environment to draw the sky in (set \"Environment\" if there are several)."));
	} else if (we->get_environment()->get_background() != Environment::BG_SKY) {
		warnings.push_back(RTR("The environment's background mode isn't Sky: the sky only lights the scene, it isn't drawn."));
	}
	return warnings;
}

#define SKY_SETTER(m_type, m_name, m_expr) \
	void PhysXSkyAtmosphere3D::set_##m_name(m_type p_value) { \
		m_name = m_expr; \
		_mark_dirty(); \
	}

SKY_SETTER(float, planet_radius, MAX(p_value, 1.0f))
SKY_SETTER(float, atmosphere_height, MAX(p_value, 1.0f))
SKY_SETTER(const Color &, rayleigh_color, p_value)
SKY_SETTER(float, rayleigh_scale, MAX(p_value, 0.0f))
SKY_SETTER(float, rayleigh_scale_height, MAX(p_value, 0.01f))
SKY_SETTER(const Color &, mie_color, p_value)
SKY_SETTER(float, mie_scale, MAX(p_value, 0.0f))
SKY_SETTER(const Color &, mie_absorption_color, p_value)
SKY_SETTER(float, mie_absorption_scale, MAX(p_value, 0.0f))
SKY_SETTER(float, mie_anisotropy, CLAMP(p_value, -0.999f, 0.999f))
SKY_SETTER(float, mie_scale_height, MAX(p_value, 0.01f))
SKY_SETTER(const Color &, ozone_color, p_value)
SKY_SETTER(float, ozone_scale, MAX(p_value, 0.0f))
SKY_SETTER(const Color &, ground_albedo, p_value)
SKY_SETTER(float, multi_scattering, MAX(p_value, 0.0f))
SKY_SETTER(float, sky_intensity, MAX(p_value, 0.0f))
SKY_SETTER(float, sun_disk_size, CLAMP(p_value, 0.0f, 20.0f))
SKY_SETTER(float, sun_disk_intensity, MAX(p_value, 0.0f))
SKY_SETTER(float, sun_halo_size, CLAMP(p_value, 0.0f, 90.0f))
SKY_SETTER(float, sun_halo_intensity, MAX(p_value, 0.0f))
SKY_SETTER(float, sun_halo_curve, CLAMP(p_value, 0.01f, 1.0f))
SKY_SETTER(float, sun_energy, p_value < 0.0f ? -1.0f : p_value)

SKY_SETTER(float, time_of_day, Math::fposmod(p_value, 24.0f))
SKY_SETTER(float, day_length, MAX(p_value, 0.0f))
SKY_SETTER(float, latitude, CLAMP(p_value, -90.0f, 90.0f))
SKY_SETTER(int, day_of_year, CLAMP(p_value, 1, 365))
SKY_SETTER(float, north_heading, p_value)
SKY_SETTER(float, moon_phase, Math::fposmod(p_value, 1.0f))
SKY_SETTER(float, moon_energy, MAX(p_value, 0.0f))
SKY_SETTER(float, moon_disk_size, CLAMP(p_value, 0.0f, 20.0f))
SKY_SETTER(float, moon_disk_intensity, MAX(p_value, 0.0f))
SKY_SETTER(float, star_intensity, MAX(p_value, 0.0f))
SKY_SETTER(float, moon_glow, MAX(p_value, 0.0f))
SKY_SETTER(const Ref<Texture2D> &, moon_texture, p_value)
SKY_SETTER(const Color &, moon_tint, p_value)
SKY_SETTER(const Color &, night_sky_color, p_value)
SKY_SETTER(bool, clouds_enabled, p_value)
SKY_SETTER(float, cloud_coverage, CLAMP(p_value, 0.0f, 1.0f))
SKY_SETTER(float, cloud_altitude, CLAMP(p_value, 0.05f, 20.0f))
SKY_SETTER(float, cloud_scale, MAX(p_value, 0.01f))
SKY_SETTER(float, cloud_opacity, CLAMP(p_value, 0.0f, 1.0f))
SKY_SETTER(const Vector2 &, wind, p_value)
SKY_SETTER(float, cloud_fade_distance, MAX(p_value, 0.1f))
SKY_SETTER(float, aerial_perspective_distance_scale, MAX(p_value, 0.0f))
SKY_SETTER(float, aerial_perspective_start_depth, MAX(p_value, 0.0f))
SKY_SETTER(const Color &, cloud_color, p_value)
void PhysXSkyAtmosphere3D::set_volumetric_clouds(bool p_value) {
	volumetric_clouds = p_value;
	_mark_dirty();
	notify_property_list_changed(); // the settings it enables show or hide
}
SKY_SETTER(float, cloud_thickness, CLAMP(p_value, 0.1f, 15.0f))
SKY_SETTER(float, cloud_density, MAX(p_value, 0.0f))
SKY_SETTER(float, volumetric_resolution, CLAMP(p_value, 0.125f, 1.0f))
void PhysXSkyAtmosphere3D::set_cloud_shadows(bool p_value) {
	cloud_shadows = p_value;
	_mark_dirty();
	notify_property_list_changed(); // the settings it enables show or hide
}
SKY_SETTER(bool, cloud_depth_aware, p_value)
SKY_SETTER(float, cloud_bottom_softness, CLAMP(p_value, 0.001f, 1.0f))
SKY_SETTER(float, cloud_top_roundness, CLAMP(p_value, 0.0f, 0.999f))
SKY_SETTER(float, cloud_anvil, CLAMP(p_value, 0.0f, 1.0f))
SKY_SETTER(float, cloud_erosion, CLAMP(p_value, 0.0f, 1.0f))
SKY_SETTER(float, cloud_stretch, CLAMP(p_value, 1.0f, 20.0f))
SKY_SETTER(float, cloud_bottom_density, CLAMP(p_value, 0.0f, 1.0f))
SKY_SETTER(float, cloud_multiple_scattering, CLAMP(p_value, 0.0f, 1.0f))
SKY_SETTER(float, cloud_shape_scale, CLAMP(p_value, 0.1f, 10.0f))
SKY_SETTER(CirrusType, cirrus_type, p_value)
SKY_SETTER(float, cirrus_coverage, CLAMP(p_value, 0.0f, 1.0f))
SKY_SETTER(float, cirrus_opacity, CLAMP(p_value, 0.0f, 1.0f))
SKY_SETTER(float, cirrus_scale, CLAMP(p_value, 0.1f, 10.0f))
SKY_SETTER(float, cirrus_halo, MAX(p_value, 0.0f))
SKY_SETTER(float, cirrus_altitude, CLAMP(p_value, 1.0f, 20.0f))
SKY_SETTER(float, cloud_shadow_strength, CLAMP(p_value, 0.0f, 1.0f))

#undef SKY_SETTER

void PhysXSkyAtmosphere3D::set_drive_sun_color(bool p_enable) {
	_restore_lights();
	drive_sun_color = p_enable;
	_mark_dirty();
}

void PhysXSkyAtmosphere3D::set_drive_sun_direction(bool p_enable) {
	_restore_lights();
	drive_sun_direction = p_enable;
	_mark_dirty();
}

void PhysXSkyAtmosphere3D::set_sun_path(const NodePath &p_path) {
	_restore_lights();
	sun_path = p_path;
	_mark_dirty();
	update_configuration_warnings();
}

void PhysXSkyAtmosphere3D::set_moon_path(const NodePath &p_path) {
	_restore_lights();
	moon_path = p_path;
	_mark_dirty();
	update_configuration_warnings();
}

void PhysXSkyAtmosphere3D::set_environment_path(const NodePath &p_path) {
	_release_environment();
	environment_path = p_path;
	_mark_dirty();
	update_configuration_warnings();
}

// The volumetric clouds' settings show only while they are on, the shadow strength only with the cloud shadows (as
// Environment hides an effect's settings while it's off). Hidden settings keep their values.
void PhysXSkyAtmosphere3D::_validate_property(PropertyInfo &p_property) const {
	static const char *volumetric_only[] = {
		"cloud_thickness",
		"cloud_density",
		"cloud_multiple_scattering",
		"volumetric_resolution",
		"cloud_depth_aware",
		"cloud_shadows",
		"cloud_shadow_strength",
		"cloud_bottom_softness",
		"cloud_top_roundness",
		"cloud_anvil",
		"cloud_erosion",
		"cloud_stretch",
		"cloud_bottom_density",
		"cloud_shape_scale",
	};
	bool hide = false;
	if (!volumetric_clouds) {
		for (const char *name : volumetric_only) {
			if (p_property.name == name) {
				hide = true;
				break;
			}
		}
	}
	if (!cloud_shadows && p_property.name == "cloud_shadow_strength") {
		hide = true;
	}
	if (hide) {
		p_property.usage = PROPERTY_USAGE_NO_EDITOR;
	}
}

void PhysXSkyAtmosphere3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_sun_path", "path"), &PhysXSkyAtmosphere3D::set_sun_path);
	ClassDB::bind_method(D_METHOD("get_sun_path"), &PhysXSkyAtmosphere3D::get_sun_path);
	ClassDB::bind_method(D_METHOD("set_environment_path", "path"), &PhysXSkyAtmosphere3D::set_environment_path);
	ClassDB::bind_method(D_METHOD("get_environment_path"), &PhysXSkyAtmosphere3D::get_environment_path);
	ClassDB::bind_method(D_METHOD("set_drive_sun_color", "enable"), &PhysXSkyAtmosphere3D::set_drive_sun_color);
	ClassDB::bind_method(D_METHOD("is_driving_sun_color"), &PhysXSkyAtmosphere3D::is_driving_sun_color);
	ClassDB::bind_method(D_METHOD("set_sun_energy", "energy"), &PhysXSkyAtmosphere3D::set_sun_energy);
	ClassDB::bind_method(D_METHOD("get_sun_energy"), &PhysXSkyAtmosphere3D::get_sun_energy);
	ClassDB::bind_method(D_METHOD("set_planet_radius", "km"), &PhysXSkyAtmosphere3D::set_planet_radius);
	ClassDB::bind_method(D_METHOD("get_planet_radius"), &PhysXSkyAtmosphere3D::get_planet_radius);
	ClassDB::bind_method(D_METHOD("set_atmosphere_height", "km"), &PhysXSkyAtmosphere3D::set_atmosphere_height);
	ClassDB::bind_method(D_METHOD("get_atmosphere_height"), &PhysXSkyAtmosphere3D::get_atmosphere_height);
	ClassDB::bind_method(D_METHOD("set_rayleigh_color", "color"), &PhysXSkyAtmosphere3D::set_rayleigh_color);
	ClassDB::bind_method(D_METHOD("get_rayleigh_color"), &PhysXSkyAtmosphere3D::get_rayleigh_color);
	ClassDB::bind_method(D_METHOD("set_rayleigh_scale", "scale"), &PhysXSkyAtmosphere3D::set_rayleigh_scale);
	ClassDB::bind_method(D_METHOD("get_rayleigh_scale"), &PhysXSkyAtmosphere3D::get_rayleigh_scale);
	ClassDB::bind_method(D_METHOD("set_rayleigh_scale_height", "km"), &PhysXSkyAtmosphere3D::set_rayleigh_scale_height);
	ClassDB::bind_method(D_METHOD("get_rayleigh_scale_height"), &PhysXSkyAtmosphere3D::get_rayleigh_scale_height);
	ClassDB::bind_method(D_METHOD("set_mie_color", "color"), &PhysXSkyAtmosphere3D::set_mie_color);
	ClassDB::bind_method(D_METHOD("get_mie_color"), &PhysXSkyAtmosphere3D::get_mie_color);
	ClassDB::bind_method(D_METHOD("set_mie_scale", "scale"), &PhysXSkyAtmosphere3D::set_mie_scale);
	ClassDB::bind_method(D_METHOD("get_mie_scale"), &PhysXSkyAtmosphere3D::get_mie_scale);
	ClassDB::bind_method(D_METHOD("set_mie_absorption_color", "color"), &PhysXSkyAtmosphere3D::set_mie_absorption_color);
	ClassDB::bind_method(D_METHOD("get_mie_absorption_color"), &PhysXSkyAtmosphere3D::get_mie_absorption_color);
	ClassDB::bind_method(D_METHOD("set_mie_absorption_scale", "scale"), &PhysXSkyAtmosphere3D::set_mie_absorption_scale);
	ClassDB::bind_method(D_METHOD("get_mie_absorption_scale"), &PhysXSkyAtmosphere3D::get_mie_absorption_scale);
	ClassDB::bind_method(D_METHOD("set_mie_anisotropy", "g"), &PhysXSkyAtmosphere3D::set_mie_anisotropy);
	ClassDB::bind_method(D_METHOD("get_mie_anisotropy"), &PhysXSkyAtmosphere3D::get_mie_anisotropy);
	ClassDB::bind_method(D_METHOD("set_mie_scale_height", "km"), &PhysXSkyAtmosphere3D::set_mie_scale_height);
	ClassDB::bind_method(D_METHOD("get_mie_scale_height"), &PhysXSkyAtmosphere3D::get_mie_scale_height);
	ClassDB::bind_method(D_METHOD("set_ozone_color", "color"), &PhysXSkyAtmosphere3D::set_ozone_color);
	ClassDB::bind_method(D_METHOD("get_ozone_color"), &PhysXSkyAtmosphere3D::get_ozone_color);
	ClassDB::bind_method(D_METHOD("set_ozone_scale", "scale"), &PhysXSkyAtmosphere3D::set_ozone_scale);
	ClassDB::bind_method(D_METHOD("get_ozone_scale"), &PhysXSkyAtmosphere3D::get_ozone_scale);
	ClassDB::bind_method(D_METHOD("set_ground_albedo", "color"), &PhysXSkyAtmosphere3D::set_ground_albedo);
	ClassDB::bind_method(D_METHOD("get_ground_albedo"), &PhysXSkyAtmosphere3D::get_ground_albedo);
	ClassDB::bind_method(D_METHOD("set_multi_scattering", "factor"), &PhysXSkyAtmosphere3D::set_multi_scattering);
	ClassDB::bind_method(D_METHOD("get_multi_scattering"), &PhysXSkyAtmosphere3D::get_multi_scattering);
	ClassDB::bind_method(D_METHOD("set_sky_intensity", "intensity"), &PhysXSkyAtmosphere3D::set_sky_intensity);
	ClassDB::bind_method(D_METHOD("get_sky_intensity"), &PhysXSkyAtmosphere3D::get_sky_intensity);
	ClassDB::bind_method(D_METHOD("set_sun_disk_size", "degrees"), &PhysXSkyAtmosphere3D::set_sun_disk_size);
	ClassDB::bind_method(D_METHOD("get_sun_disk_size"), &PhysXSkyAtmosphere3D::get_sun_disk_size);
	ClassDB::bind_method(D_METHOD("set_sun_disk_intensity", "intensity"), &PhysXSkyAtmosphere3D::set_sun_disk_intensity);
	ClassDB::bind_method(D_METHOD("get_sun_disk_intensity"), &PhysXSkyAtmosphere3D::get_sun_disk_intensity);
	ClassDB::bind_method(D_METHOD("set_sun_halo_size", "degrees"), &PhysXSkyAtmosphere3D::set_sun_halo_size);
	ClassDB::bind_method(D_METHOD("get_sun_halo_size"), &PhysXSkyAtmosphere3D::get_sun_halo_size);
	ClassDB::bind_method(D_METHOD("set_sun_halo_intensity", "intensity"), &PhysXSkyAtmosphere3D::set_sun_halo_intensity);
	ClassDB::bind_method(D_METHOD("get_sun_halo_intensity"), &PhysXSkyAtmosphere3D::get_sun_halo_intensity);
	ClassDB::bind_method(D_METHOD("set_sun_halo_curve", "curve"), &PhysXSkyAtmosphere3D::set_sun_halo_curve);
	ClassDB::bind_method(D_METHOD("get_sun_halo_curve"), &PhysXSkyAtmosphere3D::get_sun_halo_curve);
	ClassDB::bind_method(D_METHOD("get_sun_transmittance", "to_sun", "altitude_km"), &PhysXSkyAtmosphere3D::get_sun_transmittance, DEFVAL(0.0f));
	ClassDB::bind_method(D_METHOD("get_sky"), &PhysXSkyAtmosphere3D::get_sky);
	ClassDB::bind_method(D_METHOD("set_drive_sun_direction", "enable"), &PhysXSkyAtmosphere3D::set_drive_sun_direction);
	ClassDB::bind_method(D_METHOD("is_driving_sun_direction"), &PhysXSkyAtmosphere3D::is_driving_sun_direction);
	ClassDB::bind_method(D_METHOD("set_time_of_day", "hours"), &PhysXSkyAtmosphere3D::set_time_of_day);
	ClassDB::bind_method(D_METHOD("get_time_of_day"), &PhysXSkyAtmosphere3D::get_time_of_day);
	ClassDB::bind_method(D_METHOD("set_day_length", "minutes"), &PhysXSkyAtmosphere3D::set_day_length);
	ClassDB::bind_method(D_METHOD("get_day_length"), &PhysXSkyAtmosphere3D::get_day_length);
	ClassDB::bind_method(D_METHOD("set_latitude", "degrees"), &PhysXSkyAtmosphere3D::set_latitude);
	ClassDB::bind_method(D_METHOD("get_latitude"), &PhysXSkyAtmosphere3D::get_latitude);
	ClassDB::bind_method(D_METHOD("set_day_of_year", "day"), &PhysXSkyAtmosphere3D::set_day_of_year);
	ClassDB::bind_method(D_METHOD("get_day_of_year"), &PhysXSkyAtmosphere3D::get_day_of_year);
	ClassDB::bind_method(D_METHOD("set_north_heading", "degrees"), &PhysXSkyAtmosphere3D::set_north_heading);
	ClassDB::bind_method(D_METHOD("get_north_heading"), &PhysXSkyAtmosphere3D::get_north_heading);
	ClassDB::bind_method(D_METHOD("set_moon_path", "path"), &PhysXSkyAtmosphere3D::set_moon_path);
	ClassDB::bind_method(D_METHOD("get_moon_path"), &PhysXSkyAtmosphere3D::get_moon_path);
	ClassDB::bind_method(D_METHOD("set_moon_phase", "phase"), &PhysXSkyAtmosphere3D::set_moon_phase);
	ClassDB::bind_method(D_METHOD("get_moon_phase"), &PhysXSkyAtmosphere3D::get_moon_phase);
	ClassDB::bind_method(D_METHOD("set_moon_energy", "energy"), &PhysXSkyAtmosphere3D::set_moon_energy);
	ClassDB::bind_method(D_METHOD("get_moon_energy"), &PhysXSkyAtmosphere3D::get_moon_energy);
	ClassDB::bind_method(D_METHOD("set_moon_disk_size", "degrees"), &PhysXSkyAtmosphere3D::set_moon_disk_size);
	ClassDB::bind_method(D_METHOD("get_moon_disk_size"), &PhysXSkyAtmosphere3D::get_moon_disk_size);
	ClassDB::bind_method(D_METHOD("set_moon_disk_intensity", "intensity"), &PhysXSkyAtmosphere3D::set_moon_disk_intensity);
	ClassDB::bind_method(D_METHOD("get_moon_disk_intensity"), &PhysXSkyAtmosphere3D::get_moon_disk_intensity);
	ClassDB::bind_method(D_METHOD("set_moon_tint", "color"), &PhysXSkyAtmosphere3D::set_moon_tint);
	ClassDB::bind_method(D_METHOD("get_moon_tint"), &PhysXSkyAtmosphere3D::get_moon_tint);
	ClassDB::bind_method(D_METHOD("set_moon_glow", "glow"), &PhysXSkyAtmosphere3D::set_moon_glow);
	ClassDB::bind_method(D_METHOD("get_moon_glow"), &PhysXSkyAtmosphere3D::get_moon_glow);
	ClassDB::bind_method(D_METHOD("set_moon_texture", "texture"), &PhysXSkyAtmosphere3D::set_moon_texture);
	ClassDB::bind_method(D_METHOD("get_moon_texture"), &PhysXSkyAtmosphere3D::get_moon_texture);
	ClassDB::bind_method(D_METHOD("set_star_intensity", "intensity"), &PhysXSkyAtmosphere3D::set_star_intensity);
	ClassDB::bind_method(D_METHOD("get_star_intensity"), &PhysXSkyAtmosphere3D::get_star_intensity);
	ClassDB::bind_method(D_METHOD("set_night_sky_color", "color"), &PhysXSkyAtmosphere3D::set_night_sky_color);
	ClassDB::bind_method(D_METHOD("get_night_sky_color"), &PhysXSkyAtmosphere3D::get_night_sky_color);
	ClassDB::bind_method(D_METHOD("get_sun_direction"), &PhysXSkyAtmosphere3D::get_sun_direction);
	ClassDB::bind_method(D_METHOD("set_clouds_enabled", "enable"), &PhysXSkyAtmosphere3D::set_clouds_enabled);
	ClassDB::bind_method(D_METHOD("is_clouds_enabled"), &PhysXSkyAtmosphere3D::is_clouds_enabled);
	ClassDB::bind_method(D_METHOD("set_cloud_coverage", "coverage"), &PhysXSkyAtmosphere3D::set_cloud_coverage);
	ClassDB::bind_method(D_METHOD("get_cloud_coverage"), &PhysXSkyAtmosphere3D::get_cloud_coverage);
	ClassDB::bind_method(D_METHOD("set_cloud_altitude", "km"), &PhysXSkyAtmosphere3D::set_cloud_altitude);
	ClassDB::bind_method(D_METHOD("get_cloud_altitude"), &PhysXSkyAtmosphere3D::get_cloud_altitude);
	ClassDB::bind_method(D_METHOD("set_cloud_scale", "km"), &PhysXSkyAtmosphere3D::set_cloud_scale);
	ClassDB::bind_method(D_METHOD("get_cloud_scale"), &PhysXSkyAtmosphere3D::get_cloud_scale);
	ClassDB::bind_method(D_METHOD("set_cloud_opacity", "opacity"), &PhysXSkyAtmosphere3D::set_cloud_opacity);
	ClassDB::bind_method(D_METHOD("get_cloud_opacity"), &PhysXSkyAtmosphere3D::get_cloud_opacity);
	ClassDB::bind_method(D_METHOD("set_wind", "wind"), &PhysXSkyAtmosphere3D::set_wind);
	ClassDB::bind_method(D_METHOD("get_wind"), &PhysXSkyAtmosphere3D::get_wind);
	ClassDB::bind_method(D_METHOD("set_aerial_perspective_distance_scale", "scale"), &PhysXSkyAtmosphere3D::set_aerial_perspective_distance_scale);
	ClassDB::bind_method(D_METHOD("get_aerial_perspective_distance_scale"), &PhysXSkyAtmosphere3D::get_aerial_perspective_distance_scale);
	ClassDB::bind_method(D_METHOD("set_aerial_perspective_start_depth", "km"), &PhysXSkyAtmosphere3D::set_aerial_perspective_start_depth);
	ClassDB::bind_method(D_METHOD("get_aerial_perspective_start_depth"), &PhysXSkyAtmosphere3D::get_aerial_perspective_start_depth);
	ClassDB::bind_method(D_METHOD("set_cloud_fade_distance", "km"), &PhysXSkyAtmosphere3D::set_cloud_fade_distance);
	ClassDB::bind_method(D_METHOD("get_cloud_fade_distance"), &PhysXSkyAtmosphere3D::get_cloud_fade_distance);
	ClassDB::bind_method(D_METHOD("set_cloud_color", "color"), &PhysXSkyAtmosphere3D::set_cloud_color);
	ClassDB::bind_method(D_METHOD("get_cloud_color"), &PhysXSkyAtmosphere3D::get_cloud_color);
	ClassDB::bind_method(D_METHOD("set_volumetric_clouds", "enable"), &PhysXSkyAtmosphere3D::set_volumetric_clouds);
	ClassDB::bind_method(D_METHOD("is_volumetric_clouds"), &PhysXSkyAtmosphere3D::is_volumetric_clouds);
	ClassDB::bind_method(D_METHOD("set_cloud_thickness", "km"), &PhysXSkyAtmosphere3D::set_cloud_thickness);
	ClassDB::bind_method(D_METHOD("get_cloud_thickness"), &PhysXSkyAtmosphere3D::get_cloud_thickness);
	ClassDB::bind_method(D_METHOD("set_cloud_density", "density"), &PhysXSkyAtmosphere3D::set_cloud_density);
	ClassDB::bind_method(D_METHOD("get_cloud_density"), &PhysXSkyAtmosphere3D::get_cloud_density);
	ClassDB::bind_method(D_METHOD("set_cloud_type", "type"), &PhysXSkyAtmosphere3D::set_cloud_type);
	ClassDB::bind_method(D_METHOD("get_cloud_type"), &PhysXSkyAtmosphere3D::get_cloud_type);
	ClassDB::bind_method(D_METHOD("set_cloud_bottom_softness", "fraction"), &PhysXSkyAtmosphere3D::set_cloud_bottom_softness);
	ClassDB::bind_method(D_METHOD("get_cloud_bottom_softness"), &PhysXSkyAtmosphere3D::get_cloud_bottom_softness);
	ClassDB::bind_method(D_METHOD("set_cloud_top_roundness", "fraction"), &PhysXSkyAtmosphere3D::set_cloud_top_roundness);
	ClassDB::bind_method(D_METHOD("get_cloud_top_roundness"), &PhysXSkyAtmosphere3D::get_cloud_top_roundness);
	ClassDB::bind_method(D_METHOD("set_cloud_anvil", "amount"), &PhysXSkyAtmosphere3D::set_cloud_anvil);
	ClassDB::bind_method(D_METHOD("get_cloud_anvil"), &PhysXSkyAtmosphere3D::get_cloud_anvil);
	ClassDB::bind_method(D_METHOD("set_cloud_erosion", "amount"), &PhysXSkyAtmosphere3D::set_cloud_erosion);
	ClassDB::bind_method(D_METHOD("get_cloud_erosion"), &PhysXSkyAtmosphere3D::get_cloud_erosion);
	ClassDB::bind_method(D_METHOD("set_cloud_stretch", "stretch"), &PhysXSkyAtmosphere3D::set_cloud_stretch);
	ClassDB::bind_method(D_METHOD("get_cloud_stretch"), &PhysXSkyAtmosphere3D::get_cloud_stretch);
	ClassDB::bind_method(D_METHOD("set_cloud_bottom_density", "amount"), &PhysXSkyAtmosphere3D::set_cloud_bottom_density);
	ClassDB::bind_method(D_METHOD("get_cloud_bottom_density"), &PhysXSkyAtmosphere3D::get_cloud_bottom_density);
	ClassDB::bind_method(D_METHOD("set_cloud_shape_scale", "scale"), &PhysXSkyAtmosphere3D::set_cloud_shape_scale);
	ClassDB::bind_method(D_METHOD("get_cloud_shape_scale"), &PhysXSkyAtmosphere3D::get_cloud_shape_scale);
	ClassDB::bind_method(D_METHOD("set_cirrus_type", "type"), &PhysXSkyAtmosphere3D::set_cirrus_type);
	ClassDB::bind_method(D_METHOD("get_cirrus_type"), &PhysXSkyAtmosphere3D::get_cirrus_type);
	ClassDB::bind_method(D_METHOD("set_cirrus_coverage", "coverage"), &PhysXSkyAtmosphere3D::set_cirrus_coverage);
	ClassDB::bind_method(D_METHOD("get_cirrus_coverage"), &PhysXSkyAtmosphere3D::get_cirrus_coverage);
	ClassDB::bind_method(D_METHOD("set_cirrus_opacity", "value"), &PhysXSkyAtmosphere3D::set_cirrus_opacity);
	ClassDB::bind_method(D_METHOD("get_cirrus_opacity"), &PhysXSkyAtmosphere3D::get_cirrus_opacity);
	ClassDB::bind_method(D_METHOD("set_cirrus_scale", "value"), &PhysXSkyAtmosphere3D::set_cirrus_scale);
	ClassDB::bind_method(D_METHOD("get_cirrus_scale"), &PhysXSkyAtmosphere3D::get_cirrus_scale);
	ClassDB::bind_method(D_METHOD("set_cirrus_halo", "value"), &PhysXSkyAtmosphere3D::set_cirrus_halo);
	ClassDB::bind_method(D_METHOD("get_cirrus_halo"), &PhysXSkyAtmosphere3D::get_cirrus_halo);
	ClassDB::bind_method(D_METHOD("set_cirrus_altitude", "km"), &PhysXSkyAtmosphere3D::set_cirrus_altitude);
	ClassDB::bind_method(D_METHOD("get_cirrus_altitude"), &PhysXSkyAtmosphere3D::get_cirrus_altitude);

	BIND_ENUM_CONSTANT(CLOUD_TYPE_CUSTOM);
	BIND_ENUM_CONSTANT(CLOUD_TYPE_CUMULUS);
	BIND_ENUM_CONSTANT(CLOUD_TYPE_STRATOCUMULUS);
	BIND_ENUM_CONSTANT(CLOUD_TYPE_STRATUS);
	BIND_ENUM_CONSTANT(CLOUD_TYPE_ALTOCUMULUS);
	BIND_ENUM_CONSTANT(CLOUD_TYPE_ALTOSTRATUS);
	BIND_ENUM_CONSTANT(CLOUD_TYPE_CUMULONIMBUS);
	BIND_ENUM_CONSTANT(CLOUD_TYPE_MAX);
	BIND_ENUM_CONSTANT(CIRRUS_TYPE_CIRRUS);
	BIND_ENUM_CONSTANT(CIRRUS_TYPE_CIRROCUMULUS);
	BIND_ENUM_CONSTANT(CIRRUS_TYPE_CIRROSTRATUS);
	ClassDB::bind_method(D_METHOD("set_cloud_shadows", "enable"), &PhysXSkyAtmosphere3D::set_cloud_shadows);
	ClassDB::bind_method(D_METHOD("is_cloud_shadows"), &PhysXSkyAtmosphere3D::is_cloud_shadows);
	ClassDB::bind_method(D_METHOD("set_cloud_shadow_strength", "strength"), &PhysXSkyAtmosphere3D::set_cloud_shadow_strength);
	ClassDB::bind_method(D_METHOD("get_cloud_shadow_strength"), &PhysXSkyAtmosphere3D::get_cloud_shadow_strength);
	ClassDB::bind_method(D_METHOD("set_cloud_multiple_scattering", "amount"), &PhysXSkyAtmosphere3D::set_cloud_multiple_scattering);
	ClassDB::bind_method(D_METHOD("get_cloud_multiple_scattering"), &PhysXSkyAtmosphere3D::get_cloud_multiple_scattering);
	ClassDB::bind_method(D_METHOD("set_volumetric_resolution", "scale"), &PhysXSkyAtmosphere3D::set_volumetric_resolution);
	ClassDB::bind_method(D_METHOD("get_volumetric_resolution"), &PhysXSkyAtmosphere3D::get_volumetric_resolution);
	ClassDB::bind_method(D_METHOD("set_cloud_depth_aware", "enable"), &PhysXSkyAtmosphere3D::set_cloud_depth_aware);
	ClassDB::bind_method(D_METHOD("is_cloud_depth_aware"), &PhysXSkyAtmosphere3D::is_cloud_depth_aware);
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "sun", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "DirectionalLight3D"), "set_sun_path", "get_sun_path");
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "environment", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "WorldEnvironment"), "set_environment_path", "get_environment_path");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "drive_sun_color"), "set_drive_sun_color", "is_driving_sun_color");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "sun_energy", PROPERTY_HINT_RANGE, "-1,16,0.01,or_greater"), "set_sun_energy", "get_sun_energy");
	ADD_GROUP("Look", "");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "sky_intensity", PROPERTY_HINT_RANGE, "0,16,0.01,or_greater"), "set_sky_intensity", "get_sky_intensity");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "sun_disk_size", PROPERTY_HINT_RANGE, "0,10,0.001,suffix:°"), "set_sun_disk_size", "get_sun_disk_size");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "sun_disk_intensity", PROPERTY_HINT_RANGE, "0,16,0.01,or_greater"), "set_sun_disk_intensity", "get_sun_disk_intensity");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "sun_halo_size", PROPERTY_HINT_RANGE, "0,90,0.1,suffix:°"), "set_sun_halo_size", "get_sun_halo_size");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "sun_halo_intensity", PROPERTY_HINT_RANGE, "0,4,0.01,or_greater"), "set_sun_halo_intensity", "get_sun_halo_intensity");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "sun_halo_curve", PROPERTY_HINT_RANGE, "0.01,1,0.01"), "set_sun_halo_curve", "get_sun_halo_curve");
	ADD_GROUP("Time of Day", "");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "drive_sun_direction"), "set_drive_sun_direction", "is_driving_sun_direction");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "time_of_day", PROPERTY_HINT_RANGE, "0,24,0.01,suffix:h"), "set_time_of_day", "get_time_of_day");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "day_length", PROPERTY_HINT_RANGE, "0,120,0.1,or_greater,suffix:min"), "set_day_length", "get_day_length");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "latitude", PROPERTY_HINT_RANGE, "-90,90,0.1,suffix:\u00B0"), "set_latitude", "get_latitude");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "day_of_year", PROPERTY_HINT_RANGE, "1,365,1"), "set_day_of_year", "get_day_of_year");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "north_heading", PROPERTY_HINT_RANGE, "-180,180,0.1,suffix:\u00B0"), "set_north_heading", "get_north_heading");
	ADD_GROUP("Night", "");
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "moon", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "DirectionalLight3D"), "set_moon_path", "get_moon_path");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "moon_phase", PROPERTY_HINT_RANGE, "0,1,0.001"), "set_moon_phase", "get_moon_phase");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "moon_energy", PROPERTY_HINT_RANGE, "0,1,0.001,or_greater"), "set_moon_energy", "get_moon_energy");
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "moon_tint", PROPERTY_HINT_COLOR_NO_ALPHA), "set_moon_tint", "get_moon_tint");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "moon_disk_size", PROPERTY_HINT_RANGE, "0,10,0.001,suffix:\u00B0"), "set_moon_disk_size", "get_moon_disk_size");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "moon_disk_intensity", PROPERTY_HINT_RANGE, "0,16,0.01,or_greater"), "set_moon_disk_intensity", "get_moon_disk_intensity");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "moon_glow", PROPERTY_HINT_RANGE, "0,4,0.01,or_greater"), "set_moon_glow", "get_moon_glow");
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "moon_texture", PROPERTY_HINT_RESOURCE_TYPE, "Texture2D"), "set_moon_texture", "get_moon_texture");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "star_intensity", PROPERTY_HINT_RANGE, "0,16,0.01,or_greater"), "set_star_intensity", "get_star_intensity");
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "night_sky_color", PROPERTY_HINT_COLOR_NO_ALPHA), "set_night_sky_color", "get_night_sky_color");
	ADD_GROUP("Clouds", "");
	// First: a type fills in the properties after it (which keep any values saved with the scene).
	ADD_PROPERTY(PropertyInfo(Variant::INT, "cloud_type", PROPERTY_HINT_ENUM, "Custom,Cumulus,Stratocumulus,Stratus,Altocumulus,Altostratus,Cumulonimbus"), "set_cloud_type", "get_cloud_type");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "clouds_enabled"), "set_clouds_enabled", "is_clouds_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_coverage", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_cloud_coverage", "get_cloud_coverage");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_altitude", PROPERTY_HINT_RANGE, "0.05,20,0.01,suffix:km"), "set_cloud_altitude", "get_cloud_altitude");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_scale", PROPERTY_HINT_RANGE, "0.1,50,0.1,or_greater,suffix:km"), "set_cloud_scale", "get_cloud_scale");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_opacity", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_cloud_opacity", "get_cloud_opacity");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR2, "wind", PROPERTY_HINT_NONE, "suffix:m/s"), "set_wind", "get_wind");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_fade_distance", PROPERTY_HINT_RANGE, "1,200,0.1,or_greater,suffix:km"), "set_cloud_fade_distance", "get_cloud_fade_distance");
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "cloud_color", PROPERTY_HINT_COLOR_NO_ALPHA), "set_cloud_color", "get_cloud_color");
	ADD_SUBGROUP("Volumetric", "");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "volumetric_clouds"), "set_volumetric_clouds", "is_volumetric_clouds");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_thickness", PROPERTY_HINT_RANGE, "0.1,15,0.01,suffix:km"), "set_cloud_thickness", "get_cloud_thickness");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_density", PROPERTY_HINT_RANGE, "0,4,0.01,or_greater"), "set_cloud_density", "get_cloud_density");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_multiple_scattering", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_cloud_multiple_scattering", "get_cloud_multiple_scattering");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "volumetric_resolution", PROPERTY_HINT_RANGE, "0.125,1,0.005"), "set_volumetric_resolution", "get_volumetric_resolution");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "cloud_depth_aware"), "set_cloud_depth_aware", "is_cloud_depth_aware");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "cloud_shadows"), "set_cloud_shadows", "is_cloud_shadows");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_shadow_strength", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_cloud_shadow_strength", "get_cloud_shadow_strength");
	ADD_SUBGROUP("Shape", "");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_bottom_softness", PROPERTY_HINT_RANGE, "0.001,1,0.001"), "set_cloud_bottom_softness", "get_cloud_bottom_softness");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_top_roundness", PROPERTY_HINT_RANGE, "0,0.999,0.001"), "set_cloud_top_roundness", "get_cloud_top_roundness");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_anvil", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_cloud_anvil", "get_cloud_anvil");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_erosion", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_cloud_erosion", "get_cloud_erosion");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_stretch", PROPERTY_HINT_RANGE, "1,20,0.01"), "set_cloud_stretch", "get_cloud_stretch");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_bottom_density", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_cloud_bottom_density", "get_cloud_bottom_density");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cloud_shape_scale", PROPERTY_HINT_RANGE, "0.1,10,0.01"), "set_cloud_shape_scale", "get_cloud_shape_scale");
	ADD_SUBGROUP("Cirrus", "cirrus_");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "cirrus_type", PROPERTY_HINT_ENUM, "Cirrus,Cirrocumulus,Cirrostratus"), "set_cirrus_type", "get_cirrus_type");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cirrus_coverage", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_cirrus_coverage", "get_cirrus_coverage");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cirrus_opacity", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_cirrus_opacity", "get_cirrus_opacity");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cirrus_scale", PROPERTY_HINT_RANGE, "0.1,10,0.01"), "set_cirrus_scale", "get_cirrus_scale");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cirrus_halo", PROPERTY_HINT_RANGE, "0,4,0.01"), "set_cirrus_halo", "get_cirrus_halo");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cirrus_altitude", PROPERTY_HINT_RANGE, "1,20,0.1,suffix:km"), "set_cirrus_altitude", "get_cirrus_altitude");
	ADD_GROUP("Aerial Perspective", "aerial_perspective_");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "aerial_perspective_distance_scale", PROPERTY_HINT_RANGE, "0,3,0.01,or_greater"), "set_aerial_perspective_distance_scale", "get_aerial_perspective_distance_scale");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "aerial_perspective_start_depth", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater,suffix:km"), "set_aerial_perspective_start_depth", "get_aerial_perspective_start_depth");
	ADD_GROUP("Planet", "");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "planet_radius", PROPERTY_HINT_RANGE, "1,100000,1,or_greater,suffix:km"), "set_planet_radius", "get_planet_radius");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "atmosphere_height", PROPERTY_HINT_RANGE, "1,1000,0.1,or_greater,suffix:km"), "set_atmosphere_height", "get_atmosphere_height");
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "ground_albedo", PROPERTY_HINT_COLOR_NO_ALPHA), "set_ground_albedo", "get_ground_albedo");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "multi_scattering", PROPERTY_HINT_RANGE, "0,2,0.01"), "set_multi_scattering", "get_multi_scattering");
	ADD_GROUP("Rayleigh", "rayleigh_");
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "rayleigh_color", PROPERTY_HINT_COLOR_NO_ALPHA), "set_rayleigh_color", "get_rayleigh_color");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "rayleigh_scale", PROPERTY_HINT_RANGE, "0,2,0.0001,or_greater,suffix:1/km"), "set_rayleigh_scale", "get_rayleigh_scale");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "rayleigh_scale_height", PROPERTY_HINT_RANGE, "0.01,100,0.01,or_greater,suffix:km"), "set_rayleigh_scale_height", "get_rayleigh_scale_height");
	ADD_GROUP("Mie", "mie_");
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "mie_color", PROPERTY_HINT_COLOR_NO_ALPHA), "set_mie_color", "get_mie_color");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "mie_scale", PROPERTY_HINT_RANGE, "0,5,0.0001,or_greater,suffix:1/km"), "set_mie_scale", "get_mie_scale");
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "mie_absorption_color", PROPERTY_HINT_COLOR_NO_ALPHA), "set_mie_absorption_color", "get_mie_absorption_color");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "mie_absorption_scale", PROPERTY_HINT_RANGE, "0,5,0.0001,or_greater,suffix:1/km"), "set_mie_absorption_scale", "get_mie_absorption_scale");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "mie_anisotropy", PROPERTY_HINT_RANGE, "-0.999,0.999,0.001"), "set_mie_anisotropy", "get_mie_anisotropy");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "mie_scale_height", PROPERTY_HINT_RANGE, "0.01,20,0.01,or_greater,suffix:km"), "set_mie_scale_height", "get_mie_scale_height");
	ADD_GROUP("Ozone", "ozone_");
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "ozone_color", PROPERTY_HINT_COLOR_NO_ALPHA), "set_ozone_color", "get_ozone_color");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "ozone_scale", PROPERTY_HINT_RANGE, "0,1,0.0001,or_greater,suffix:1/km"), "set_ozone_scale", "get_ozone_scale");
}

void PhysXSkyAtmosphere3D::_camera_shadow_read(const PackedByteArray &p_data, uint64_t p_node) {
	// Render thread: the node may be gone by now.
	PhysXSkyAtmosphere3D *node = Object::cast_to<PhysXSkyAtmosphere3D>(ObjectDB::get_instance(ObjectID(p_node)));
	if (node == nullptr || p_data.size() < 2) {
		return;
	}
	const uint16_t half = (uint16_t)p_data[0] | ((uint16_t)p_data[1] << 8);
	node->camera_cloud_depth.store(MAX(Math::half_to_float(half), 0.0f));
}

HashMap<ObjectID, float> PhysXSkyAtmosphere3D::clear_sky_energy;

float PhysXSkyAtmosphere3D::get_clear_sky_energy(const Light3D *p_light) {
	ERR_FAIL_NULL_V(p_light, 0.0f);
	const float *e = clear_sky_energy.getptr(p_light->get_instance_id());
	return e != nullptr ? *e : p_light->get_param(Light3D::PARAM_ENERGY);
}
