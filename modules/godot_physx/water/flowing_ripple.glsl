#[compute]
#version 450

// PhysXFlowingWater3D's ripples: small waves on the water around the camera, made by bodies in it (submit_sphere()) and
// carried along by the current. A fine square window of cells (finer than the flow's) that follows the camera; each
// cell holds the ripples' height now and a sub-step ago (a damped 2D wave equation, as water_ripple.glsl's for
// PhysXWaterSurface3D). Per sub-step:
//   pass 0 (carry): each cell takes the ripples from where the current brings them (semi-Lagrangian, from the flow's
//     state at this point), and from where the window was if it moved.
//   passes 2 and 3 (with dispersion): how each cell accelerates when every wave length travels at its own speed, as on
//     real water: w^2 = g k tanh(k d), long waves at sqrt(g d), short ones slower. (At one speed for all, a boat slower
//     than it leaves no wake at all, and one at just that speed piles the water up.) Worked out locally:
//       k tanh(k d) ~ k erf(k s / sqrt(2)) = sqrt(2 / pi) * integral from 0 to s of k^2 exp(-k^2 q^2 / 2) dq,
//     with s = d sqrt(pi / 2): the Laplacians of the heights blurred by every width q up to about the depth, added up.
//     The blurs are a pyramid, each level half the last one's resolution (pass 2 makes them, finest first; pass 3
//     adds the levels up, coarsest first, each weighted by the depth there).
//   pass 1 (waves): the wave equation, at those accelerations or (without dispersion) at the speed of a wave in water
//     this deep (sqrt(g h)), damped, dying out in the last few centimeters at the waterline; bodies pull the surface
//     toward a dimple under them, and boats' hulls (PhysXWaterWake3D) toward their dips, leaving foam.

layout(local_size_x = 8, local_size_y = 8) in;

layout(set = 0, binding = 0, std140) uniform Params {
	vec4 window; // xy world x, z of cell (0, 0)'s corner; z cell size (m); w dt (s, one sub-step)
	vec4 flow_grid; // xy world x, z of the flow grid's cell (0, 0) corner; z its cell size (m); w gravity (m/s2)
	vec4 control; // x damping per second, y how deep a body's dimple is (times its radius), z least depth (m) of water, w foam kept per sub-step
	ivec4 counts; // x cells a side, y the flow grid's cells a side, z bodies, w hulls
};

layout(push_constant, std430) uniform Push {
	ivec4 pass; // x: the pass; yz: how many cells the window moved since the last sub-step
	ivec4 level; // x the pyramid's level this pass writes, y levels (0: no dispersion), z its cells a side, w its source's
};

// The flow (shallow_water.glsl's state): r surface height, g depth, b and a velocity along x and z.
layout(set = 0, binding = 1, rgba32f) uniform restrict readonly image2D flow_state;
// The ripples: r height now (m, over the flow's surface), g a sub-step ago, b foam from hulls (pushed out from them),
// a foam from propellers (stays put). Sampled by the water's material.
layout(set = 0, binding = 2, rgba32f) uniform restrict image2D ripple_tex;
// Scratch: the ripples after pass 0.
layout(set = 0, binding = 3, rgba32f) uniform restrict image2D ripple_tmp;
// Two per body: (world x, z, radius, strength 0..1), (from its center to near its end, world xz, for a long body: the
// radius is then its half-width; 0, 0). A piece of a hull, or of foam, is:
// (world x, z, radius, 0), (dip in m, foam per second, 1 if the foam drifts out with the hull's, 1).
layout(set = 0, binding = 4, std430) restrict readonly buffer Bodies {
	vec4 bodies[];
};
// Four per hull: world xz of its bow and stern; half-beam (m), foam per second at the bow, how fast foam is pushed out
// from its line (m/s) and over what distance (m); its half-beam at 8 stations from bow to stern, as fractions.
layout(set = 0, binding = 5, std430) restrict readonly buffer Hulls {
	vec4 hulls[];
};

// The pyramid (see above), bound per pass: what it reads (a level's heights; in pass 1 the accelerations), the next
// coarser level's accelerations, and what it writes.
layout(set = 1, binding = 0, r32f) uniform restrict readonly image2D level_in;
layout(set = 1, binding = 1, r32f) uniform restrict readonly image2D coarser_in;
layout(set = 1, binding = 2, r32f) uniform restrict writeonly image2D level_out;

// The flow at a world point, bilinear between its cell centers: depth (x) and velocity (yz).
vec3 flow_at(vec2 world_xz) {
	int n = counts.y;
	vec2 f = (world_xz - flow_grid.xy) / flow_grid.z - 0.5;
	ivec2 i = ivec2(floor(f));
	vec2 t = f - vec2(i);
	vec3 sum = vec3(0.0);
	for (int k = 0; k < 4; k++) {
		ivec2 o = ivec2(k & 1, k >> 1);
		ivec2 c = clamp(i + o, ivec2(0), ivec2(n - 1));
		vec4 s = imageLoad(flow_state, c);
		float w = (o.x == 1 ? t.x : 1.0 - t.x) * (o.y == 1 ? t.y : 1.0 - t.y);
		sum += w * vec3(s.g, s.b, s.a);
	}
	return sum;
}

// The ripples and their foam at a point in this window's cells (cell centers at whole numbers), bilinear; none past the
// window.
vec4 ripple_at(vec2 p) {
	int n = counts.x;
	ivec2 i = ivec2(floor(p));
	vec2 t = p - vec2(i);
	vec4 sum = vec4(0.0);
	for (int k = 0; k < 4; k++) {
		ivec2 o = ivec2(k & 1, k >> 1);
		ivec2 c = i + o;
		if (c.x < 0 || c.y < 0 || c.x >= n || c.y >= n) {
			continue;
		}
		float w = (o.x == 1 ? t.x : 1.0 - t.x) * (o.y == 1 ? t.y : 1.0 - t.y);
		sum += w * imageLoad(ripple_tex, c);
	}
	return sum;
}

float height_tmp(ivec2 c, float p_fallback) {
	int n = counts.x;
	if (c.x < 0 || c.y < 0 || c.x >= n || c.y >= n) {
		return p_fallback; // the window's edge: no slope across it
	}
	return imageLoad(ripple_tmp, c).r;
}

float level_height(ivec2 c) {
	return imageLoad(level_in, clamp(c, ivec2(0), ivec2(level.w - 1))).r;
}

// Pass 2: a level from the finer one, blurred (1 3 3 1) and halved.
void reduce_level(ivec2 c) {
	const float w[4] = float[4](0.125, 0.375, 0.375, 0.125);
	float sum = 0.0;
	for (int y = 0; y < 4; y++) {
		for (int x = 0; x < 4; x++) {
			sum += w[x] * w[y] * level_height(2 * c + ivec2(x - 1, y - 1));
		}
	}
	imageStore(level_out, c, vec4(sum, 0.0, 0.0, 0.0));
}

// How much a level is blurred (m, standard deviation): made by the halvings, by reading it back between its cells, and
// by its Laplacian's own width.
float level_blur(int l) {
	return window.z * sqrt(0.75 * float(1 << (2 * l)) - 0.5833);
}

// A level's share of the integral up to `s`, its blurs spread along it (trapezoids between one level and the next).
float level_weight(int l, float s) {
	float at = level_blur(l);
	float w;
	if (l == 0) {
		w = min(at, s);
	} else {
		float a = level_blur(l - 1);
		float e = clamp(s, a, at) - a;
		w = 0.5 * e * e / (at - a);
	}
	if (l == level.y - 1) {
		w += max(s - at, 0.0);
	} else {
		float b = level_blur(l + 1);
		float e = clamp(s, at, b) - at;
		w += e * (1.0 - 0.5 * e / (b - at));
	}
	return 0.7979 * w; // sqrt(2 / pi)
}

// Pass 3: a level's part of the accelerations (over g), on top of the coarser ones'.
void accelerate(ivec2 c) {
	float dx = window.z * float(1 << level.x);
	float depth = flow_at(window.xy + (vec2(c) + 0.5) * dx).x;
	float h = level_height(c);
	float lap = level_height(c + ivec2(1, 0)) + level_height(c - ivec2(1, 0)) + level_height(c + ivec2(0, 1)) + level_height(c - ivec2(0, 1)) - 4.0 * h;
	float sum = level_weight(level.x, 1.2533 * depth) * lap / (dx * dx); // sqrt(pi / 2)
	if (level.x < level.y - 1) {
		// Between the coarser level's cells, smoothly (a quadratic B-spline): linear blending's creases, sweeping under a
		// moving boat, sent small waves out ahead of it.
		int last = (level.z + 1) / 2 - 1;
		ivec2 i = c / 2;
		ivec2 to = ivec2((c.x & 1) * 2 - 1, (c.y & 1) * 2 - 1); // toward the nearer neighbor
		const float w[3] = float[3](0.03125, 0.6875, 0.28125);
		for (int y = -1; y <= 1; y++) {
			for (int x = -1; x <= 1; x++) {
				sum += w[x + 1] * w[y + 1] * imageLoad(coarser_in, clamp(i + to * ivec2(x, y), ivec2(0), ivec2(last))).r;
			}
		}
	}
	imageStore(level_out, c, vec4(sum, 0.0, 0.0, 0.0));
}

// How high the bow's ridge stands, times the hull's deepest dip.
const float BOW_WAVE = 1.2;

// How fast hulls' foam spreads into the water beside it (m^2/s).
const float FOAM_MIXING = 0.08;

// The hulls' foam at a point in the window's cells, bilinear.
float foam_at(vec2 p) {
	ivec2 i = ivec2(floor(p));
	vec2 t = p - vec2(i);
	ivec2 last = ivec2(counts.x - 1);
	return mix(mix(imageLoad(ripple_tmp, clamp(i, ivec2(0), last)).b, imageLoad(ripple_tmp, clamp(i + ivec2(1, 0), ivec2(0), last)).b, t.x),
			mix(imageLoad(ripple_tmp, clamp(i + ivec2(0, 1), ivec2(0), last)).b, imageLoad(ripple_tmp, clamp(i + ivec2(1, 1), ivec2(0), last)).b, t.x), t.y);
}

// A hull's half-beam (m) at `t` along it (0 bow, 1 stern).
float half_beam_at(int hull, float t) {
	float u = clamp(t, 0.0, 1.0) * 7.0;
	int i = min(int(u), 6);
	vec4 a = hulls[hull * 4 + 2];
	vec4 b = hulls[hull * 4 + 3];
	float st[8] = float[8](a.x, a.y, a.z, a.w, b.x, b.y, b.z, b.w);
	return hulls[hull * 4 + 1].x * mix(st[i], st[i + 1], u - float(i));
}

void main() {
	ivec2 c = ivec2(gl_GlobalInvocationID.xy);
	if (pass.x >= 2) {
		if (c.x < level.z && c.y < level.z) {
			if (pass.x == 2) {
				reduce_level(c);
			} else {
				accelerate(c);
			}
		}
		return;
	}
	int n = counts.x;
	if (c.x >= n || c.y >= n) {
		return;
	}
	float dx = window.z;
	float dt = window.w;
	vec2 xz = window.xy + (vec2(c) + 0.5) * dx;
	vec3 flow = flow_at(xz);
	float depth = flow.x;

	if (pass.x == 0) {
		// Where the water here was a sub-step ago, in the window as it was then.
		vec2 from = vec2(c) + vec2(pass.yz) - flow.yz * dt / dx;
		vec4 carried = depth > control.z ? ripple_at(from) : vec4(0.0);
		imageStore(ripple_tmp, c, carried);
		imageStore(level_out, c, vec4(carried.r, 0.0, 0.0, 0.0));
		return;
	}

	if (depth <= control.z) {
		imageStore(ripple_tex, c, vec4(0.0));
		return;
	}
	vec4 st = imageLoad(ripple_tmp, c);
	float h = st.r;
	float hp = st.g;
	float rise; // what gravity adds to the height this sub-step
	if (level.y > 0) {
		rise = flow_grid.w * dt * dt * imageLoad(level_in, c).r;
	} else {
		float lap = height_tmp(c + ivec2(1, 0), h) + height_tmp(c - ivec2(1, 0), h) + height_tmp(c + ivec2(0, 1), h) + height_tmp(c - ivec2(0, 1), h) - 4.0 * h;
		// c^2 dt^2 / dx^2, at most 0.5 (stable).
		rise = min(flow_grid.w * depth * dt * dt / (dx * dx), 0.5) * lap;
	}
	// Damped, and more so in the last few centimeters, where the waves run up the bank and die.
	float a = clamp((control.x + 20.0 * (1.0 - smoothstep(control.z, 0.05, depth))) * dt, 0.0, 1.0);
	float hn = h * (2.0 - a) - hp * (1.0 - a) + rise;

	// Bodies: the surface pulled toward a dimple under each, gently (a low-pass, so it doesn't kick), and only near
	// one (see water_ripple.glsl: without the weight it damped every ripple everywhere).
	float target = 0.0;
	float weight = 0.0;
	float hull_dip = 0.0; // a hull's pieces overlap: the deepest counts, not their sum
	float deepest = 0.0; // the hulls' deepest dip: how high a wave may stand
	float foam_made = 0.0;
	float foam_put = 0.0;
	for (int i = 0; i < counts.z; i++) {
		vec4 b = bodies[i * 2];
		vec4 piece = bodies[i * 2 + 1];
		vec2 from = xz - b.xy;
		if (piece.w < 0.5) {
			from -= piece.xy * clamp(dot(from, piece.xy) / max(dot(piece.xy, piece.xy), 1e-6), -1.0, 1.0);
		} else {
			deepest = max(deepest, piece.x);
		}
		float t = length(from) / max(b.z, 1e-4);
		if (t < 1.6) {
			float w = exp(-pow(t * 1.1, 6.0));
			if (piece.w > 0.5) {
				hull_dip = max(hull_dip, piece.x * w);
				weight = max(weight, piece.x > 0.0 ? w : 0.0);
				foam_made += piece.y * w * piece.z;
				foam_put += piece.y * w * (1.0 - piece.z);
			} else {
				target -= b.z * w * b.w * control.y;
				weight = max(weight, w * b.w);
			}
		}
	}
	target = min(target, -min(hull_dip, 0.7 * depth));
	hn += (target - hn) * weight * clamp(6.0 * dt, 0.0, 1.0);

	// Foam from hulls: churned in along their sides, heaviest at the bow, and pushed out from the hull's line, so it
	// peels off in two bands (as water_wake.glsl's).
	vec2 push = vec2(0.0);
	float ridge = 0.0;
	for (int i = 0; i < counts.w; i++) {
		vec4 track = hulls[i * 4];
		vec4 hull = hulls[i * 4 + 1];
		vec2 ab = track.zw - track.xy;
		float tl = dot(xz - track.xy, ab) / max(dot(ab, ab), 1e-6);
		vec2 away = xz - (track.xy + ab * tl);
		float dist = length(away);
		float hb = half_beam_at(i, tl);
		float beside = smoothstep(-0.1, 0.05, tl) * (1.0 - smoothstep(0.85, 1.0, tl));
		float band = exp(-pow((dist - 1.2 * hb) / max(0.45 * hull.x, 0.05), 2.0));
		foam_made += hull.y * mix(1.0, 0.3, clamp(tl, 0.0, 1.0)) * beside * band * smoothstep(0.8 * hb, hb, dist);
		// The water the bow shoves aside stands up beside it: the ridge that peels off as the wake's V.
		float off = (dist - hb - 0.35 * hull.x) / max(0.6 * hull.x, 2.0 * dx);
		ridge = max(ridge, exp(-off * off) * smoothstep(-0.15, 0.1, tl) * (1.0 - smoothstep(0.3, 0.7, tl)));
		// Along the hull and some way behind it: not another boat's foam across the lake.
		if (dist > 1e-3) {
			push += away / dist * hull.z * exp(-dist / max(hull.w, 0.1)) * smoothstep(-0.1, 0.1, tl) * (1.0 - smoothstep(4.0, 10.0, tl));
		}
	}
	ridge *= min(deepest, 0.5 * depth) * BOW_WAVE;
	hn += max(ridge - hn, 0.0) * smoothstep(0.0, 0.02, ridge) * clamp(10.0 * dt, 0.0, 1.0);
	// The churned water also mixes into the water beside it: the bands widen and soften as they go.
	vec2 p = vec2(c) - push * dt / dx;
	float reach = max(2.0, ceil(sqrt(4.0 * FOAM_MIXING * dt) / dx));
	float mixed = 4.0 * FOAM_MIXING * dt / (reach * reach * dx * dx);
	float foam = mix(foam_at(p), 0.25 * (foam_at(p + vec2(reach, 0.0)) + foam_at(p - vec2(reach, 0.0)) + foam_at(p + vec2(0.0, reach)) + foam_at(p - vec2(0.0, reach))), mixed);
	foam = foam * control.w + foam_made * dt;
	float put = st.a * control.w + foam_put * dt;

	// With a boat about, a wave can't stand more than a few of its dips high: past that it breaks into foam (a boat going
	// round in circles gathers its wake in the middle, lap after lap).
	if (deepest > 0.0) {
		float limit = max(deepest * 4.0, 0.3);
		float over = abs(hn) - limit;
		if (over > 0.0) {
			foam += over;
			hn = sign(hn) * (limit + over * 0.25);
		}
	}
	imageStore(ripple_tex, c, vec4(hn, h, clamp(foam, 0.0, 1.0), clamp(put, 0.0, 1.0)));
}
