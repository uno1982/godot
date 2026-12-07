/**************************************************************************/
/*  physx_sky_clouds_glsl.h                                               */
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

// The volumetric clouds' compute shaders (PhysXSkyAtmosphere3D): the noise they're shaped from (made once), the ray
// march through the cloud layer (Unreal's VolumetricCloud: shadow rays toward the sun, multiple scattering in
// octaves, the sky's light from above), and the temporal pass that blends each frame with the last.

namespace physx_sky_clouds {

// Tileable noise, periodic in every axis with period `per` (in cells).
inline const char *NOISE_COMMON = R"(
#version 450

vec3 hash33(vec3 p) {
	p = fract(p * vec3(0.1031, 0.1030, 0.0973));
	p += dot(p, p.yxz + 33.33);
	return fract((p.xxy + p.yxx) * p.zyx);
}

// Worley: 1 near a feature point, 0 far from one.
float worley(vec3 p, float per) {
	vec3 q = p * per;
	vec3 cell = floor(q);
	vec3 f = q - cell;
	float d = 1e9;
	for (int z = -1; z <= 1; z++) {
		for (int y = -1; y <= 1; y++) {
			for (int x = -1; x <= 1; x++) {
				vec3 o = vec3(x, y, z);
				vec3 c = mod(cell + o, per);
				vec3 fp = o + hash33(c + 17.0) - f;
				d = min(d, dot(fp, fp));
			}
		}
	}
	return 1.0 - clamp(sqrt(d), 0.0, 1.0);
}

float gradient_noise(vec3 p, float per) {
	vec3 q = p * per;
	vec3 i = floor(q);
	vec3 f = q - i;
	vec3 u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
	float n = 0.0;
	float r[8];
	for (int k = 0; k < 8; k++) {
		vec3 o = vec3(k & 1, (k >> 1) & 1, (k >> 2) & 1);
		vec3 g = hash33(mod(i + o, per)) * 2.0 - 1.0;
		r[k] = dot(normalize(g + 1e-5), f - o);
	}
	float x0 = mix(r[0], r[1], u.x);
	float x1 = mix(r[2], r[3], u.x);
	float x2 = mix(r[4], r[5], u.x);
	float x3 = mix(r[6], r[7], u.x);
	return mix(mix(x0, x1, u.y), mix(x2, x3, u.y), u.z) * 0.5 + 0.5;
}

float remap(float v, float lo, float hi, float new_lo, float new_hi) {
	return new_lo + (v - lo) / max(hi - lo, 1e-5) * (new_hi - new_lo);
}
)";

// The base shape: Perlin-Worley (billowy, connected), 128^3.
inline const char *NOISE_BASE = R"(
layout(local_size_x = 4, local_size_y = 4, local_size_z = 4) in;
layout(set = 0, binding = 0, r16f) uniform restrict writeonly image3D out_noise;

void main() {
	ivec3 px = ivec3(gl_GlobalInvocationID);
	int size = imageSize(out_noise).x;
	if (any(greaterThanEqual(px, ivec3(size)))) {
		return;
	}
	vec3 p = (vec3(px) + 0.5) / float(size);
	float perlin = gradient_noise(p, 4.0) * 0.625 + gradient_noise(p, 8.0) * 0.25 + gradient_noise(p, 16.0) * 0.125;
	float w = worley(p, 4.0) * 0.625 + worley(p, 8.0) * 0.25 + worley(p, 16.0) * 0.125;
	float pw = clamp(remap(perlin, w - 1.0, 1.0, 0.0, 1.0), 0.0, 1.0);
	imageStore(out_noise, px, vec4(pw));
}
)";

// The detail that erodes the edges: Worley, 32^3.
inline const char *NOISE_DETAIL = R"(
layout(local_size_x = 4, local_size_y = 4, local_size_z = 4) in;
layout(set = 0, binding = 0, r16f) uniform restrict writeonly image3D out_noise;

void main() {
	ivec3 px = ivec3(gl_GlobalInvocationID);
	int size = imageSize(out_noise).x;
	if (any(greaterThanEqual(px, ivec3(size)))) {
		return;
	}
	vec3 p = (vec3(px) + 0.5) / float(size);
	float w = worley(p, 4.0) * 0.625 + worley(p, 8.0) * 0.25 + worley(p, 16.0) * 0.125;
	imageStore(out_noise, px, vec4(w));
}
)";

// The weather map: where there are clouds (coverage), 512^2, tileable.
inline const char *NOISE_WEATHER = R"(
layout(local_size_x = 8, local_size_y = 8, local_size_z = 1) in;
layout(set = 0, binding = 0, r16f) uniform restrict writeonly image2D out_noise;

void main() {
	ivec2 px = ivec2(gl_GlobalInvocationID.xy);
	int size = imageSize(out_noise).x;
	if (any(greaterThanEqual(px, ivec2(size)))) {
		return;
	}
	vec3 p = vec3((vec2(px) + 0.5) / float(size), 0.5);
	float n = gradient_noise(p, 4.0) * 0.5 + gradient_noise(p, 8.0) * 0.25 + gradient_noise(p, 16.0) * 0.15 + gradient_noise(p, 32.0) * 0.1;
	float w = worley(p, 6.0) * 0.6 + worley(p, 12.0) * 0.4;
	imageStore(out_noise, px, vec4(clamp(n * 0.7 + w * 0.45 - 0.15, 0.0, 1.0)));
}
)";

inline const char *CLOUD_COMMON = R"(
#version 450
#define PI 3.14159265358979

layout(set = 0, binding = 0, std140) uniform CloudParams {
	mat4 inv_vp; // the trace texture's clip space -> a world direction (rotation only)
	mat4 prev_vp; // a world direction -> last frame's trace clip space
	vec4 origin; // xyz: the camera, in km with the planet's center at the origin; w: frame number
	vec4 layer; // x: cloud bottom radius, y: cloud top radius, z: ground radius, w: farthest march (km)
	vec4 shape; // x: coverage, y: extinction (1/km) of the densest cloud, z: weather scale (km), w: shape scale (km)
	vec4 wind; // xy: weather offset (km), z: shape drift (km), w: detail strength
	vec4 sun; // xyz: toward the key light (the sun; the moon at night), w: its strength against the sun's
	vec4 light; // x: shadow ray length (km), y: sun scale (over the sky intensity), z: ambient scale, w: aerial perspective distance scale (0: none)
	vec4 night; // rgb: the night sky's glow
	vec4 sizes; // trace w, h; sky view w, h
	vec4 atm; // x: atmosphere bottom radius, y: atmosphere top radius, z: aerial perspective table depth (km), w: its start (km)
	vec4 tint; // rgb: cloud color
	vec4 shadow; // x: half the cloud shadow map's width (km), yz: its center (km from the camera over x, z)
	vec4 profile; // the cloud type's shape over height: x bottom rise, y top fade start, z anvil, w erosion
	vec4 shape2; // x: stretch along the wind (1: none), y: density toward the bottom (0: even), z: multiple scattering (0..1)
	vec4 key_color; // rgb: the key light's tint (white for the sun, the moon's tint)
} C;
)";

// The aerial perspective table's lookup (the sky node's, shared by the clouds and the pass over geometry); the includer
// declares `sampler3D aerial_lut`. Toward world direction d from height h (km from the planet's center), dist km away:
// rgb the air's light in front (the sky's units, before its intensity), a what gets through. p: x the table's depth
// (km), y where it starts (km), z the distance scale (0: none), w the planet's radius (km).
inline const char *AERIAL_LOOKUP = R"(
vec4 aerial_at(vec3 d, float h, float dist, vec4 p) {
	if (p.z <= 0.0) {
		return vec4(0.0, 0.0, 0.0, 1.0);
	}
	float w = sqrt(clamp(max(dist - p.y, 0.0) * p.z / p.x, 0.0, 1.0));
	vec3 size = vec3(textureSize(aerial_lut, 0));
	// The sky view table's layout: latitude (rows packed toward the horizon), world longitude.
	float v_horizon = sqrt(max(0.0, h * h - p.w * p.w));
	float beta = acos(clamp(v_horizon / h, -1.0, 1.0));
	float zenith_horizon = 3.14159265359 - beta;
	float view_zenith = acos(clamp(d.y, -1.0, 1.0));
	vec2 uv;
	if (view_zenith <= zenith_horizon) {
		float c = clamp(view_zenith / zenith_horizon, 0.0, 1.0);
		uv.y = (1.0 - sqrt(1.0 - c)) * 0.5;
	} else {
		float c = clamp((view_zenith - zenith_horizon) / beta, 0.0, 1.0);
		uv.y = sqrt(c) * 0.5 + 0.5;
	}
	float lon = atan(d.z, d.x);
	uv.x = (lon < 0.0 ? lon + 6.28318530718 : lon) / 6.28318530718;
	uv = (uv + 0.5 / size.xy) * (size.xy / (size.xy + 1.0));
	vec4 ap = textureLod(aerial_lut, vec3(uv, w), 0.0);
	// Nearer than the first slice's center: toward none at the viewer.
	float fade = clamp(w * size.z * 2.0, 0.0, 1.0);
	return vec4(ap.rgb * fade, mix(1.0, ap.a, fade));
}
)";

// The clouds' shape (shared by the trace and the shadow map).
inline const char *CLOUD_SHAPE = R"(
layout(set = 0, binding = 1) uniform sampler3D base_noise;
layout(set = 0, binding = 2) uniform sampler3D detail_noise;
layout(set = 0, binding = 3) uniform sampler2D weather_map;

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

vec2 transmittance_to_uv(float view_height, float cos_zenith) {
	float bottom = C.atm.x;
	float top = C.atm.y;
	float H = sqrt(max(0.0, top * top - bottom * bottom));
	float rho = sqrt(max(0.0, view_height * view_height - bottom * bottom));
	float disc = view_height * view_height * (cos_zenith * cos_zenith - 1.0) + top * top;
	float d = max(0.0, -view_height * cos_zenith + sqrt(max(0.0, disc)));
	float d_min = top - view_height;
	float d_max = rho + H;
	return vec2((d - d_min) / (d_max - d_min), rho / H);
}

float hg(float g, float cos_theta) {
	float denom = 1.0 + g * g - 2.0 * g * cos_theta;
	return (1.0 - g * g) / (4.0 * PI * denom * sqrt(denom));
}

// Two lobes: a strong forward one (the silver lining) and a soft backward one.
float phase(float cos_theta, float scale) {
	return mix(hg(0.8 * scale, cos_theta), hg(-0.3 * scale, cos_theta), 0.3);
}

float remap(float v, float lo, float hi, float new_lo, float new_hi) {
	return new_lo + (v - lo) / max(hi - lo, 1e-5) * (new_hi - new_lo);
}

// Height in the layer, 0 at the bottom, 1 at the top.
float layer_fraction(vec3 p) {
	return (length(p) - C.layer.x) / (C.layer.y - C.layer.x);
}

// The coverage where p is (cheap: one 2D fetch), to skip empty air quickly.
float coverage_at(vec3 p) {
	float w = textureLod(weather_map, (p.xz + C.wind.xy) / C.shape.z, 0.0).r;
	// Coverage 0: nothing; 0.5: about half the sky; 1: all of it.
	return clamp((w - (0.62 - C.shape.x * 0.5)) * 2.5, 0.0, 1.0);
}

// Extinction (1/km) at p. The cloud type sets the shape over height (C.profile, C.shape2).
float density(vec3 p, float cov, bool detail) {
	float h = layer_fraction(p);
	if (h < 0.0 || h > 1.0 || cov <= 0.0) {
		return 0.0;
	}
	// Rises from the bottom over profile.x, fades from profile.y to the top (cumulus: flat bottoms, rounded tops).
	float profile = smoothstep(0.0, max(C.profile.x, 1e-3), h) * smoothstep(1.0, min(C.profile.y, 0.999), h);
	// An anvil: the top spreads out where the rest has narrowed (cumulonimbus).
	float anvil = C.profile.z * smoothstep(0.7, 0.88, h) * smoothstep(1.0, 0.94, h);
	profile = max(profile, anvil);
	cov = min(cov + anvil * 0.5, 1.0);
	vec3 q = vec3(p.x, length(p) - C.layer.x, p.z);
	q.xz += C.wind.xy * 0.5;
	q.x += C.wind.z;
	// Stretched along the wind direction (x) for streaky types.
	q.x /= max(C.shape2.x, 1.0);
	float base = textureLod(base_noise, q / C.shape.w, 0.0).r;
	float d = clamp(remap(base, 1.0 - cov, 1.0, 0.0, 1.0), 0.0, 1.0) * profile;
	if (d <= 0.0) {
		return 0.0;
	}
	if (detail) {
		float erode = textureLod(detail_noise, q / (C.shape.w * 0.18), 0.0).r;
		// Wispy at the bottom, billowy at the top.
		erode = mix(1.0 - erode, erode, clamp(h * 4.0, 0.0, 1.0));
		d = remap(d, erode * C.profile.w, 1.0, 0.0, 1.0);
	}
	// Denser toward the bottom (stratus, the dark base of a storm cloud).
	d *= mix(1.0, 1.6 - 1.2 * h, C.shape2.y);
	return max(d, 0.0) * C.shape.y;
}
)";

// The march through the layer (shared by the sky's trace and the pass over the scene's geometry).
inline const char *CLOUD_MARCH = R"(
layout(set = 0, binding = 4) uniform sampler2D transmittance_lut;
layout(set = 0, binding = 5) uniform sampler2D sky_view_lut;
layout(set = 0, binding = 11) uniform sampler3D aerial_lut;
@AERIAL_LOOKUP@

// The sky view table's uv for direction d seen from height h (as the sky shader's lookup).
vec2 sky_view_uv(vec3 d, float h) {
	float bottom = C.atm.x;
	float v_horizon = sqrt(max(0.0, h * h - bottom * bottom));
	float beta = acos(clamp(v_horizon / h, -1.0, 1.0));
	float zenith_horizon = PI - beta;
	float view_zenith = acos(clamp(d.y, -1.0, 1.0));
	vec2 uv;
	if (view_zenith <= zenith_horizon) {
		float c = clamp(view_zenith / zenith_horizon, 0.0, 1.0);
		uv.y = (1.0 - sqrt(1.0 - c)) * 0.5;
	} else {
		float c = clamp((view_zenith - zenith_horizon) / beta, 0.0, 1.0);
		uv.y = sqrt(c) * 0.5 + 0.5;
	}
	float lon = atan(d.z, d.x);
	uv.x = (lon < 0.0 ? lon + 2.0 * PI : lon) / (2.0 * PI);
	vec2 size = C.sizes.zw;
	return (uv + 0.5 / size) * (size / (size + 1.0));
}

// Interleaved gradient noise (as PXTGI's), stepped through time by the golden ratio: each pixel walks evenly through
// its offsets frame after frame, so the temporal pass averages the sampling into the true value (no fixed bands).
float ign(vec2 px, float frame) {
	float n = fract(52.9829189 * fract(dot(px, vec2(0.06711056, 0.00583715))));
	return fract(n + frame * 0.6180339887);
}

// The stretch of the ray from o along d inside the cloud layer (from below: from the bottom up to the top), as
// (start, end); end <= start when it misses. p_ground: a ray from below the layer that hits the ground misses. From in
// or above the layer, a ray through the layer's bottom ends there only if it goes on into the ground; one that misses
// the ground dips under the bottom and comes back up into the layer (the air under it is empty: marched as empty
// steps). Ending it at the bottom left the clouds beyond the dip out: a line at the bottom's horizon, between rays
// just above it (on through the layer) and just below (ending where they leave it).
// A camera on a boundary (within float rounding of it) has the near root there at about 0, of either sign: the far
// root says whether the ray goes through, and the near one is clamped. (Testing the near root's sign made every
// cloud vanish for a frame at the layer's top, 0.5 m thick at Earth's radius, and speckled rings over the ground.)
vec2 layer_span(vec3 o, vec3 d, bool p_ground) {
	vec2 t_top = ray_sphere(o, d, C.layer.y);
	vec2 t_bottom = ray_sphere(o, d, C.layer.x);
	float r = length(o);
	float t0;
	float t1;
	bool into_ground = t_bottom.y > 0.0 && ray_sphere(o, d, C.layer.z).x > 0.0;
	if (r < C.layer.x) {
		if (p_ground && ray_sphere(o, d, C.layer.z).x > 0.0) {
			return vec2(0.0);
		}
		t0 = max(t_bottom.y, 0.0);
		t1 = t_top.y;
	} else if (r < C.layer.y) {
		t0 = 0.0;
		t1 = into_ground ? max(t_bottom.x, 0.0) : t_top.y;
	} else {
		t0 = max(t_top.x, 0.0);
		// (A ray leaving a camera on the top grazes it for well under a meter: no cloud there.)
		if (t_top.y < t0 + 1e-3) {
			return vec2(0.0);
		}
		t1 = into_ground ? t_bottom.x : t_top.y;
	}
	return vec2(t0, min(t1, t0 + C.layer.w));
}

// The clouds' light (rgb, before the sky intensity) and transmittance (a) along o + d * [t0, t1]; px seeds the jitter.
vec4 cloud_march(vec3 o, vec3 d, float t0, float t1, vec2 px) {
	float span = t1 - t0;
	int steps = int(mix(48.0, 128.0, clamp(span / 30.0, 0.0, 1.0)));
	float dt = span / float(steps);
	float t = t0 + dt * ign(px, C.origin.w);

	vec3 sun = C.sun.xyz;
	float cos_theta = dot(d, sun);
	// The sky's light from above (the zenith of the sky view table), as Unreal's distant sky light.
	vec2 up_uv = (vec2(0.5, 0.0) + 0.5 / C.sizes.zw) * (C.sizes.zw / (C.sizes.zw + 1.0));
	// (The sky shader scales the result by the sky intensity, as it does the sky.)
	vec3 sky_up = textureLod(sky_view_lut, up_uv, 0.0).rgb + C.night.rgb;

	vec3 L = vec3(0.0);
	float T = 1.0;
	// Where along the ray the cloud is, weighted by how much light each step takes (Unreal's): the depth the air in
	// front of it is looked up at.
	float t_weighted = 0.0;
	float weight = 0.0;
	// Adaptive steps: coarse through empty air; at the first cloud, back up a step and go on in fine steps (the long
	// rays of a tall cloud would otherwise slice its surface into terraces), back to coarse after a run of empty ones.
	// Rays end where the cloud turns opaque, so the fine steps are few.
	float dt_coarse = dt;
	float dt_fine = dt;
	bool fine = false;
	int empty_fine = 0;
	for (int i = 0; i < 256; i++) {
		if (T < 0.01 || t > t1) {
			break;
		}
		vec3 p = o + d * t;
		float cov = coverage_at(p);
		if (cov <= 0.0) {
			// Empty air: stride on.
			fine = false;
			t += dt_coarse * 2.0;
			continue;
		}
		float sigma = density(p, cov, true);
		if (sigma > 0.0 && !fine) {
			fine = true;
			// Fine where the terraces would show: 100 m near, growing with distance (far off they're under a pixel).
			dt_fine = clamp(t * 0.01, 0.1, dt_coarse);
			empty_fine = 0;
			t = max(t - dt_coarse, t0) + dt_fine * ign(px + vec2(5.0, 11.0), C.origin.w);
			continue;
		}
		dt = fine ? dt_fine : dt_coarse;
		if (sigma > 0.0) {
			empty_fine = 0;
			float h = layer_fraction(p);
			vec3 up = normalize(p);
			// The key light through the air, and not at all where the planet is in its way (after sunset the clouds keep
			// the sun a little longer than the ground, then go dark).
			vec3 sun_T = textureLod(transmittance_lut, transmittance_to_uv(length(p), dot(up, sun)), 0.0).rgb;
			if (ray_sphere(p, sun, C.layer.z).x > 0.0) {
				sun_T = vec3(0.0);
			}
			// Shadow ray toward the sun, steps spread quadratically (Unreal's), through the layer.
			float od = 0.0;
			float prev = 0.0;
			const int SHADOW_STEPS = 6;
			// Jittered within each segment too (decorrelated from the view ray's), averaged over frames.
			float shadow_jitter = ign(px + vec2(37.0, 17.0), C.origin.w + 0.5);
			for (int s = 1; s <= SHADOW_STEPS; s++) {
				float nt = float(s) / float(SHADOW_STEPS);
				nt *= nt;
				float seg = nt - prev;
				vec3 sp = p + sun * C.light.x * (prev + seg * shadow_jitter);
				prev = nt;
				float sh = layer_fraction(sp);
				if (sh < 0.0 || sh > 1.0) {
					break;
				}
				od += density(sp, coverage_at(sp), false) * seg * C.light.x;
			}
			// Multiple scattering in three octaves: each scatters, is shadowed and is phased less.
			vec3 sun_light = vec3(0.0);
			float a = 1.0;
			float b = 1.0;
			float c = 1.0;
			// Multiple scattering as octaves (Wrenninge): each one weaker (a), less attenuated (b) and less forward (c).
			// cloud_multiple_scattering s sets 1 + 8 s octaves (the last one partial, so it fades in smoothly), and
			// how much each keeps: 0 single scattering, 0.25 three octaves (0.6, 0.35), 1 nine (0.9, 0.8).
			float ms_s = C.shape2.z;
			float ms_n = 1.0 + 8.0 * ms_s;
			float ms_a = 0.5 + 0.4 * ms_s;
			float ms_b = 0.2 + 0.6 * ms_s;
			for (int ms = 0; float(ms) < ms_n; ms++) {
				sun_light += min(ms_n - float(ms), 1.0) * a * exp(-od * b) * phase(cos_theta, c);
				a *= ms_a;
				b *= ms_b;
				c *= 0.4;
			}
			sun_light *= sun_T * C.light.y * C.sun.w * C.key_color.rgb;
			// Sky light from the dome above (isotropic: half the sphere's radiance), dimmer toward the cloud's bottom.
			vec3 ambient = sky_up * 0.5 * C.light.z * (0.25 + 0.75 * h);
			vec3 S = (sun_light + ambient) * sigma * C.tint.rgb;
			// The last step stops at the ray's end (a surface in the cloud).
			float step_T = exp(-sigma * min(dt, t1 - t + dt * 0.5));
			L += T * (S - S * step_T) / max(sigma, 1e-6);
			t_weighted += t * T * (1.0 - step_T);
			weight += T * (1.0 - step_T);
			T *= step_T;
		} else if (fine && ++empty_fine > 6) {
			fine = false;
		}
		t += dt;
	}
	if (weight > 1e-4) {
		// The air in front of the cloud (the aerial perspective, as geometry gets it): the cloud's light dims through it,
		// and the air's own light covers it as far as the cloud hides what's behind (the sky behind already has it).
		vec4 ap = aerial_at(d, length(o), t_weighted / weight, vec4(C.atm.z, C.atm.w, C.light.w, C.atm.x));
		L = L * ap.a + (ap.rgb + C.night.rgb * (1.0 - ap.a)) * (1.0 - T);
	}
	return vec4(L, T);
}
)";

// The sky's trace: each texel a direction of the widened, rotation-only frustum (C.inv_vp).
inline const char *CLOUD_TRACE = R"(
layout(local_size_x = 8, local_size_y = 8) in;
layout(set = 0, binding = 6, rgba16f) uniform restrict writeonly image2D out_clouds;

void main() {
	ivec2 px = ivec2(gl_GlobalInvocationID.xy);
	vec2 size = C.sizes.xy;
	if (any(greaterThanEqual(px, ivec2(size)))) {
		return;
	}
	vec2 ndc = (vec2(px) + 0.5) / size * 2.0 - 1.0;
	vec4 v = C.inv_vp * vec4(ndc, 0.5, 1.0);
	vec3 d = normalize(v.xyz / v.w);
	vec2 t = layer_span(C.origin.xyz, d, true);
	vec4 result = vec4(0.0, 0.0, 0.0, 1.0);
	if (t.y > t.x) {
		result = cloud_march(C.origin.xyz, d, t.x, t.y, vec2(px));
	}
	imageStore(out_clouds, px, result);
}
)";

// The clouds in front of geometry inside the cloud layer's reach (cloud_depth_aware): each texel (a fraction of the
// frame's size) whose surface is before the layer's far side marches from the camera to it, through the part of the
// way inside the layer; the rest stop at once (most of them in ground-level scenes).
inline const char *CLOUD_SCENE = R"(
layout(local_size_x = 8, local_size_y = 8) in;
layout(set = 0, binding = 8) uniform sampler2D scene_depth;
layout(set = 0, binding = 9, rgba16f) uniform restrict writeonly image2D out_scene;
// xyz: the surface's world position (meters, for the temporal pass's reprojection); w: the surface's distance (km) when
// it's inside the layer's reach, 0 when no cloud is in front of it, -1 for the sky and geometry beyond the layer (the
// sky's clouds).
layout(set = 0, binding = 10, rgba32f) uniform restrict writeonly image2D out_position;
layout(push_constant, std430) uniform ScenePush {
	mat4 inv_view_proj; // clip -> world (meters)
	vec4 camera; // xyz: the camera (world meters), w: unused
	vec4 origin; // xyz: the sky node (sea level, world meters)
} S;

void main() {
	ivec2 px = ivec2(gl_GlobalInvocationID.xy);
	ivec2 size = imageSize(out_scene);
	if (any(greaterThanEqual(px, size))) {
		return;
	}
	ivec2 depth_size = textureSize(scene_depth, 0);
	// The full-size pixel at the texel's center. (Taking the nearest of the texel's pixels made its sample jump between
	// the block's corners over smooth ground: a moire of rings in the distances, crawling as the camera moved.) An edge
	// gets texels on both sides of it; the upsample matches pixels to them by distance.
	ivec2 q = min(ivec2((vec2(px) + 0.5) * vec2(depth_size) / vec2(size)), depth_size - 1);
	float z = texelFetch(scene_depth, q, 0).r;
	vec2 ndc = (vec2(q) + 0.5) / vec2(depth_size) * 2.0 - 1.0;
	vec3 o = (S.camera.xyz - S.origin.xyz) * 0.001 + vec3(0.0, C.layer.z, 0.0);
	// Only geometry inside the cloud layer's reach is marched here: the sky (reverse Z: 0 is the far plane) and
	// geometry beyond the layer's far side take the sky's own clouds (its trace, looked up by direction), so the two
	// sides of the horizon are one method.
	vec4 result = vec4(0.0, 0.0, 0.0, 1.0);
	vec3 world = vec3(0.0);
	float end = -1.0;
	if (z > 0.0) {
		vec4 w = S.inv_view_proj * vec4(ndc, z, 1.0);
		world = w.xyz / w.w;
		vec3 rel = (world - S.camera.xyz) * 0.001;
		float dist = length(rel);
		vec3 d = rel / max(dist, 1e-9);
		vec2 t = layer_span(o, d, false);
		if (t.y <= t.x || dist <= t.x) {
			end = 0.0; // no cloud before the surface
		} else if (dist < t.y) {
			result = cloud_march(o, d, t.x, dist, vec2(px));
			end = dist;
		}
	}
	imageStore(out_scene, px, result);
	imageStore(out_position, px, vec4(world, end));
}
)";

// The cloud shadow map: from the layer's bottom straight under each texel (a square around where the camera's way to
// the key light crosses the bottom), the optical depth of the clouds toward the light. The scene's pixels look up where their own way to the sun crosses the bottom.
inline const char *CLOUD_SHADOW = R"(
layout(local_size_x = 8, local_size_y = 8) in;
layout(set = 0, binding = 7, r16f) uniform restrict writeonly image2D out_shadow;

void main() {
	ivec2 px = ivec2(gl_GlobalInvocationID.xy);
	ivec2 size = imageSize(out_shadow);
	if (any(greaterThanEqual(px, size))) {
		return;
	}
	vec2 uv = (vec2(px) + 0.5) / vec2(size);
	vec2 xz = C.origin.xz + C.shadow.yz + (uv * 2.0 - 1.0) * C.shadow.x;
	vec3 sun = normalize(vec3(C.sun.x, max(C.sun.y, 0.05), C.sun.z));
	// Flat over the map's few tens of km (the planet's curve drops ~30 m at 20 km).
	vec3 p0 = vec3(xz.x, C.layer.x, xz.y);
	float len = min((C.layer.y - C.layer.x) / sun.y, 12.0);
	const int N = 12;
	float od = 0.0;
	for (int i = 0; i < N; i++) {
		vec3 p = p0 + sun * len * (float(i) + 0.5) / float(N);
		od += density(p, coverage_at(p), false) * len / float(N);
	}
	imageStore(out_shadow, px, vec4(od));
}
)";
// Blends this frame's trace with last frame's result, found where this pixel's direction was last frame; the history
// is clamped to this frame's neighborhood so moving clouds don't smear.
inline const char *CLOUD_TEMPORAL = R"(
layout(local_size_x = 8, local_size_y = 8) in;
layout(set = 0, binding = 1) uniform sampler2D current;
layout(set = 0, binding = 2) uniform sampler2D history;
layout(set = 0, binding = 3, rgba16f) uniform restrict writeonly image2D out_clouds;

void main() {
	ivec2 px = ivec2(gl_GlobalInvocationID.xy);
	vec2 size = C.sizes.xy;
	if (any(greaterThanEqual(px, ivec2(size)))) {
		return;
	}
	// The trace's jitter is interleaved gradient noise: it averages out over a small neighborhood (what it's made
	// for), not over a few frames alone -- so this frame's value is a 3x3 weighted average (1 2 1), and the box the
	// history is clamped to comes from the same neighborhood.
	vec4 cur = vec4(0.0);
	vec4 lo = vec4(1e9);
	vec4 hi = vec4(-1e9);
	for (int y = -1; y <= 1; y++) {
		for (int x = -1; x <= 1; x++) {
			vec4 n = texelFetch(current, clamp(px + ivec2(x, y), ivec2(0), ivec2(size) - 1), 0);
			float w = (x == 0 ? 2.0 : 1.0) * (y == 0 ? 2.0 : 1.0);
			cur += n * w;
			lo = min(lo, n);
			hi = max(hi, n);
		}
	}
	cur /= 16.0;
	vec2 ndc = (vec2(px) + 0.5) / size * 2.0 - 1.0;
	vec4 v = C.inv_vp * vec4(ndc, 0.5, 1.0);
	vec3 d = normalize(v.xyz / v.w);
	vec4 prev = C.prev_vp * vec4(d, 1.0);
	vec4 result = cur;
	if (C.origin.w > 0.0 && prev.w > 0.0) {
		vec2 puv = prev.xy / prev.w * 0.5 + 0.5;
		if (all(greaterThan(puv, vec2(0.0))) && all(lessThan(puv, vec2(1.0)))) {
			vec4 h = clamp(textureLod(history, puv, 0.0), lo, hi);
			result = mix(cur, h, 0.9);
		}
	}
	imageStore(out_clouds, px, result);
}
)";

} // namespace physx_sky_clouds
