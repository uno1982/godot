/**************************************************************************/
/*  physx_flowing_water_3d.cpp                                            */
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

#include "physx_flowing_water_3d.h"

#include "physx_water_source_3d.h"
#include "water_look_inc.h"

#include "core/config/engine.h"
#include "core/config/project_settings.h"
#include "core/io/image.h"
#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "scene/3d/camera_3d.h"
#include "scene/3d/mesh_instance_3d.h"
#include "scene/3d/physics/collision_shape_3d.h"
#include "scene/main/viewport.h"
#include "scene/resources/3d/height_map_shape_3d.h"
#include "scene/resources/3d/primitive_meshes.h"
#include "scene/resources/3d/world_3d.h"
#include "scene/resources/image_texture.h"
#include "scene/resources/material.h"
#include "scene/resources/shader.h"
#include "scene/resources/texture_rd.h"
#include "servers/physics_3d/physics_server_3d.h"

namespace {
// The water's look: a grid of vertices at the cells' centers, raised to the water's surface (a dry cell's vertex
// sinks just under its ground, so the waterline is where the surface meets the terrain). The same model and settings
// as PhysXWaterSurface3D's material (water_color, shallow_color, foam_color, foam_breakup, shore_edge_softness...),
// with its foam lace (WATER_LOOK_SHADER_INC): alpha blended over what's below, the color turning from shallow_color
// to water_color over shallow_depth of water, thin water clearer, a soft edge at the waterline. Lit, like the demo
// project's water_surface.gdshader.
const char *FLOWING_WATER_SHADER_A = R"(
shader_type spatial;
render_mode blend_mix, cull_back, diffuse_burley, specular_schlick_ggx;

// From PhysXFlowingWater3D: r surface height, g depth, b and a velocity (x, z).
uniform sampler2D state_tex : hint_default_black, filter_linear, repeat_disable;
uniform vec2 grid_center;
uniform float grid_size = 128.0;
uniform float cell_size = 0.5;

// Deep water's color; alpha is how much it hides what's below it.
uniform vec4 water_color : source_color = vec4(0.09, 0.32, 0.42, 0.65);
// Shallow water's color and alpha, turning into water_color over shallow_depth meters of water.
uniform vec4 shallow_color : source_color = vec4(0.42, 0.66, 0.64, 0.55);
uniform float shallow_tint : hint_range(0.0, 1.0) = 0.6;
uniform float shallow_depth : hint_range(0.05, 10.0, 0.05) = 1.5;
uniform float roughness_val : hint_range(0.0, 1.0) = 0.04;
uniform vec4 foam_color : source_color = vec4(0.92, 0.95, 0.97, 0.95);
// How much fading foam breaks up into lace instead of thinning evenly (0 = solid sheet until it's gone).
uniform float foam_breakup : hint_range(0.0, 1.0) = 0.6;
// Size of that lace: noise cells per meter.
uniform float foam_detail_scale = 1.5;
// How long (s) the ripples and the foam's lace drift with the current before they start over (two copies, half a
// cycle apart, take turns, so they never stretch far).
uniform float flow_cycle : hint_range(0.2, 10.0, 0.1) = 2.0;
// Wind waves (PhysXFlowingWater3D's wind: the slopes of an FFT wind sea on a tile wind_tile_size meters across,
// repeated): how much they tilt the light. They calm in water shallower than wind_calm_depth, and on running water
// the current's ripples take over.
uniform sampler2D wind_deriv_tex : hint_default_black, filter_linear, repeat_enable;
uniform float wind_tile_size = 16.0;
uniform float wind_strength : hint_range(0.0, 2.0) = 1.0;
uniform float wind_calm_depth : hint_range(0.0, 2.0, 0.01) = 0.3;
// Ripples carried by the current, on running water: none below ripple_min_speed (m/s; a lake's slow eddies keep the
// wind's waves), full strength at ripple_speed.
uniform float ripple_strength : hint_range(0.0, 1.0) = 0.18;
uniform float ripple_min_speed : hint_range(0.0, 5.0, 0.05) = 0.5;
uniform float ripple_speed : hint_range(0.1, 10.0, 0.1) = 2.0;
// Their size: waves per meter (larger = smaller waves).
uniform float ripple_scale : hint_range(0.1, 10.0, 0.05) = 0.8;
// Shallow running water (a sheet down a slope, water just poured) is churned by the ground under it: fine choppy
// ripples, boiling in place rather than carried along, strongest in the thinnest water. 0 = glassy.
uniform float shallow_chop : hint_range(0.0, 2.0, 0.05) = 1.0;
// Soft contact with the ground: the surface fades out over this much water depth (m) at the waterline.
uniform float shore_edge_softness : hint_range(0.0, 0.5, 0.005) = 0.08;
// Ragged waterline: how much water depth (m) drifting small-scale noise adds or takes away at the edge.
uniform float shore_edge_breakup : hint_range(0.0, 0.2, 0.005) = 0.035;
// Size of the shore's small-scale detail (the rim's lace, the ragged edge and wet line). 1 = default; higher = finer.
uniform float shore_detail_scale : hint_range(0.1, 5.0, 0.05) = 1.0;
// Thin bright rim just behind the waterline, where foam the current carries piles up against the shore (a still
// lake's edge has none: no surf).
uniform float shore_rim_strength : hint_range(0.0, 1.0) = 0.8;
// Wet ground: rgb blended over the ground where the water has been, alpha the strength -- darkens it, fading as it
// dries (PhysXFlowingWater3D.wet_ground_dry_time).
uniform vec4 wet_sand_color : source_color = vec4(0.16, 0.12, 0.07, 0.45);
uniform float wet_sand_roughness : hint_range(0.0, 1.0) = 0.5;
// From PhysXFlowingWater3D: how wet each cell's ground is (0..1), and the clock for the drifting detail.
uniform sampler2D wet_tex : hint_default_black, filter_linear, repeat_disable;
// From PhysXFlowingWater3D: the foam on the water (0..1), formed where it churns and carried along by it.
uniform sampler2D foam_tex : hint_default_black, filter_linear, repeat_disable;
uniform float water_time = 0.0;
// From PhysXFlowingWater3D: ripples from the bodies in the water (r: height, m), in a window ripple_size meters across
// from ripple_origin, ripple_cell meters a cell; ripple_size 0 = none.
uniform sampler2D ripple_tex : hint_default_black, filter_linear, repeat_disable;
uniform vec2 ripple_origin;
uniform float ripple_size = 0.0;
uniform float ripple_cell = 0.1;
// How much the bodies' ripples tilt the light.
uniform float body_ripple_strength : hint_range(0.0, 4.0) = 1.0;
)";

const char *FLOWING_WATER_SHADER_B = R"(
varying vec2 v_world_xz;

vec4 state_at(vec2 world_xz) {
	return textureLod(state_tex, (world_xz - grid_center) / grid_size + 0.5, 0.0);
}

float wet_at(vec2 world_xz) {
	return textureLod(wet_tex, (world_xz - grid_center) / grid_size + 0.5, 0.0).r;
}

// Depth (x) and wetness (y) averaged over about a cell around world_xz (four filtered taps half a cell out). Water and
// wet ground are decided per cell, so their edges are a staircase of cells; where a bank runs at an angle to the grid
// the steps read as teeth. Averaged, the edges come out as smooth curves.
vec2 edge_fields(vec2 world_xz) {
	float h = 0.5 * cell_size;
	vec2 sum = vec2(0.0);
	for (int i = 0; i < 4; i++) {
		vec2 p = world_xz + vec2((i & 1) == 0 ? -h : h, (i & 2) == 0 ? -h : h);
		sum += vec2(state_at(p).g, wet_at(p));
	}
	return 0.25 * sum;
}

bool wet_or_water(vec2 world_xz) {
	return state_at(world_xz).g > 0.001 || wet_at(world_xz) > 0.02;
}

float bed_at(vec2 world_xz) {
	vec4 s = state_at(world_xz);
	return s.r - s.g;
}

// How far the film over the ground (wet ground, thin water) lies above the bed. The bed is bilinear between the
// terrain's samples, but the terrain is drawn as triangles: where the ground twists or bends over a crest, its
// triangles rise above the bilinear bed (up to about 20 cm on a steep bank) and showed through the film as light
// slivers. Lifted by the bed's twist and its bend over the cell, the film clears them.
float film_lift(vec2 world_xz) {
	float e = cell_size;
	float b = bed_at(world_xz);
	float twist = bed_at(world_xz + vec2(e, e)) + bed_at(world_xz - vec2(e, e)) - bed_at(world_xz + vec2(e, -e)) - bed_at(world_xz + vec2(-e, e));
	float bend_x = 2.0 * b - bed_at(world_xz + vec2(e, 0.0)) - bed_at(world_xz - vec2(e, 0.0));
	float bend_z = 2.0 * b - bed_at(world_xz + vec2(0.0, e)) - bed_at(world_xz - vec2(0.0, e));
	return 0.05 + 0.75 * abs(twist) + 0.5 * max(max(bend_x, bend_z), 0.0);
}

// The surface's height at world_xz. Over wet ground, and on dry ground next to water or wet ground, the mesh lies on
// the ground as a thin film (where the wet ground and the waterline fade out); dry ground further off, it sinks under
// it. (Sinking right next to the water drew the waterline and the wet edge as cell-sized steps into the slope.)
float surface_at(vec2 world_xz) {
	vec4 s = state_at(world_xz);
	if (s.g > 0.001) {
		// Thin water lies at least as high as the film: just over the ground, it went under the terrain's own mesh
		// (coarser or triangulated differently) in patches.
		return max(s.r, s.r - s.g + film_lift(world_xz));
	}
	// The diagonal neighbors count too: the wet edge is filtered across the cells, so it reaches into the triangles to a
	// vertex wet only diagonally, and that vertex sunk drew a light notch into the wet edge.
	float e = cell_size;
	bool near = wet_at(world_xz) > 0.02;
	for (int i = 0; i < 9 && !near; i++) {
		near = i != 4 && wet_or_water(world_xz + e * vec2(float(i % 3 - 1), float(i / 3 - 1)));
	}
	return near ? s.r + film_lift(world_xz) : s.r - 0.1;
}

// The bodies' ripples at world_xz: their window's uv (xy) and how far inside it they show (z: 0 at its edges, 1 a tenth
// of the way in).
vec3 ripple_window(vec2 world_xz) {
	vec2 ruv = (world_xz - ripple_origin) / max(ripple_size, 1e-3);
	vec2 edge = min(ruv, 1.0 - ruv);
	return vec3(ruv, ripple_size > 0.0 ? smoothstep(0.0, 0.1, min(edge.x, edge.y)) : 0.0);
}

void vertex() {
	vec2 world_xz = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xz;
	v_world_xz = world_xz;
	VERTEX.y = surface_at(world_xz) - MODEL_MATRIX[3].y;
	// The bodies' ripples raise and lower the surface, as on PhysXWaterSurface3D (only on water: they're zero over dry
	// ground).
	vec3 rw = ripple_window(world_xz);
	if (rw.z > 0.0 && state_at(world_xz).g > 0.001) {
		VERTEX.y += textureLod(ripple_tex, rw.xy, 0.0).r * rw.z;
	}
	float e = cell_size;
	float sx = surface_at(world_xz + vec2(e, 0.0)) - surface_at(world_xz - vec2(e, 0.0));
	float sz = surface_at(world_xz + vec2(0.0, e)) - surface_at(world_xz - vec2(0.0, e));
	NORMAL = normalize(vec3(-sx, 2.0 * e, -sz));
}

// Gradient noise and its slope (x: value, y and z: d/dx and d/dz), for the ripples. Smooth to the second derivative
// (quintic): value noise's slope breaks along its grid, and the finest ripples showed it as squares.
vec2 ripple_gradient(vec2 i) {
	float a = 6.2831853 * foam_hash(i);
	return vec2(cos(a), sin(a));
}

vec3 ripple_noise(vec2 p) {
	vec2 i = floor(p);
	vec2 f = fract(p);
	vec2 u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
	vec2 du = 30.0 * f * f * (f * (f - 2.0) + 1.0);
	vec2 ga = ripple_gradient(i);
	vec2 gb = ripple_gradient(i + vec2(1.0, 0.0));
	vec2 gc = ripple_gradient(i + vec2(0.0, 1.0));
	vec2 gd = ripple_gradient(i + vec2(1.0, 1.0));
	float va = dot(ga, f);
	float vb = dot(gb, f - vec2(1.0, 0.0));
	float vc = dot(gc, f - vec2(0.0, 1.0));
	float vd = dot(gd, f - vec2(1.0, 1.0));
	float k = va - vb - vc + vd;
	float value = va + u.x * (vb - va) + u.y * (vc - va) + u.x * u.y * k;
	vec2 slope = ga + u.x * (gb - ga) + u.y * (gc - ga) + u.x * u.y * (ga - gb - gc + gd) + du * (u.yx * k + vec2(vb, vc) - va);
	return vec3(value, slope);
}

// The ripples' slope (along X and Z) at world_xz: up to p_octaves sizes, each 2.1 times finer than the last and
// turned so the noise's grid doesn't line up. Water has ripples of every size down to a few centimeters: the finer
// ones fade in as they grow past a few pixels on screen (p_pixel: a pixel's size in world_xz's units), so coming
// closer shows ever smaller ripples, and far off they don't flicker. Ripples much longer than the water is deep don't
// form: sizes over p_longest (in world_xz's units) fade out, the rest standing in for them, so a thin sheet only
// shows small ones. (Fading sizes in and out, not scaling the pattern by depth: scaled by a depth that changes from
// point to point, the noise would be drawn into strands.) p_flow maps the point into the noise's frame; its transpose
// maps the slope back.
vec2 ripple_slope(vec2 world_xz, mat2 p_flow, int p_octaves, float p_pixel, float p_longest) {
	vec2 slope = vec2(0.0);
	float freq = ripple_scale;
	float amp = 1.0;
	float total = 0.0;
	mat2 turn = mat2(vec2(0.8, 0.6), vec2(-0.6, 0.8));
	mat2 m = p_flow;
	for (int o = 0; o < p_octaves; o++) {
		float shown = 1.0 - smoothstep(0.08, 0.2, freq * p_pixel);
		if (shown <= 0.0) {
			break;
		}
		float formed = smoothstep(0.7, 1.4, p_longest * freq);
		if (formed > 0.0) {
			vec3 n = ripple_noise(m * world_xz * freq + float(o) * 17.0);
			slope += amp * formed * shown * (transpose(m) * n.yz);
		}
		total += amp * formed;
		m = turn * m;
		amp *= 0.62;
		freq *= 2.1;
	}
	// As strong in all, however many sizes are left (2: the first three's sum).
	return slope * min(2.0 / max(total, 1e-3), 2.5);
}

void fragment() {
	// Depth, velocity and wetness per pixel, filtered between the cells: taken from the vertices, they'd be blended
	// across each triangle, and the waterline would follow the triangles' diagonals in a zigzag.
	vec4 st = state_at(v_world_xz);
	vec2 edges = edge_fields(v_world_xz);
	float depth = max(edges.x, 0.0);
	vec2 vel = st.ba;
	float wet_here = edges.y;
	// The waterline, ragged: the depth it's measured in wobbles with slow drifting noise (only where there's water).
	vec2 q = v_world_xz * shore_detail_scale;
	float eb = 0.5 * foam_value_noise(q * 2.3 + vec2(water_time * 0.25, 0.0)) + 0.3 * foam_value_noise(q * 6.1 + vec2(3.0, water_time * 0.4)) + 0.2 * foam_value_noise(q * 15.0 - 7.0);
	float shore = depth > 0.001 ? depth + (eb - 0.5) * 2.0 * shore_edge_breakup : -1.0;
	float soft = max(shore_edge_softness, 1e-3);

	float shallow = (1.0 - smoothstep(0.0, shallow_depth, depth)) * shallow_tint;
	vec3 base_rgb = mix(water_color.rgb, shallow_color.rgb, shallow);
	float base_a = mix(water_color.a, shallow_color.a, shallow);
	// Thin water is clear: the last few cm at the edge let the ground show through, turning opaque by ~25 cm.
	base_a *= mix(0.4, 1.0, smoothstep(0.0, 0.25, shore));

	// The solver's foam, its lace drifting with the current: two copies half a cycle apart, each carried along for a
	// cycle and then started over, faded in and out in turn so the restart doesn't show.
	float foam_amount = textureLod(foam_tex, (v_world_xz - grid_center) / grid_size + 0.5, 0.0).r;
	// Boats' foam, kept with the bodies' ripples.
	vec3 rw = ripple_window(v_world_xz);
	vec2 boat_foam = textureLod(ripple_tex, rw.xy, 0.0).ba;
	foam_amount = max(foam_amount, min(boat_foam.x + boat_foam.y, 1.0) * rw.z);
	float cycle = max(flow_cycle, 0.05);
	float ph0 = fract(water_time / cycle);
	float ph1 = fract(water_time / cycle + 0.5);
	float lace0 = foam_lace(foam_amount, v_world_xz - vel * ph0 * cycle);
	float lace1 = foam_lace(foam_amount, v_world_xz - vel * ph1 * cycle + 23.0);
	float swap = abs(1.0 - 2.0 * ph0);
	float foam = mix(lace0, lace1, swap);

	// Running water: ripples carried by the current; none on a film.
	float speed = length(vel);
	float running = smoothstep(ripple_min_speed, max(ripple_speed, ripple_min_speed + 0.01), speed);
	vec2 slope = vec2(0.0);
	// Shallow water: 1 in a thin sheet, 0 from 40 cm down.
	float shallow_w = 1.0 - smoothstep(0.05, 0.4, depth);
	// Where the water spreads out (or gathers) fast, as just poured, ripples carried along would be pulled apart
	// into rays over a cycle: there it's churned instead (spread: 0..1).
	float e2 = cell_size;
	float divergence = (state_at(v_world_xz + vec2(e2, 0.0)).b - state_at(v_world_xz - vec2(e2, 0.0)).b + state_at(v_world_xz + vec2(0.0, e2)).a - state_at(v_world_xz - vec2(0.0, e2)).a) / (2.0 * e2);
	float spread = smoothstep(0.3, 1.0, abs(divergence) * max(flow_cycle, 0.05) * 0.5);
	mat2 still = mat2(vec2(1.0, 0.0), vec2(0.0, 1.0));
	// A pixel's size on the water (m), for the ripples' finest sizes.
	vec2 fw = fwidth(v_world_xz);
	float pixel = max(fw.x, fw.y);
	// The longest ripples the depth lets form (m), and slowly drifting patches where the surface is rougher or calmer:
	// real ripples are never even.
	float longest = 0.15 + 6.0 * depth;
	float patches = 0.25 + 0.75 * smoothstep(0.3, 0.75, foam_value_noise(v_world_xz * 0.3 + vec2(water_time * 0.07, -water_time * 0.05)));
	if (running > 0.0) {
		// Round, not turned to follow the current: noise turned by a direction that changes from point to point winds
		// into strands, like stretched skin.
		slope = mix(ripple_slope(v_world_xz - vel * ph0 * cycle, still, 6, pixel, longest), ripple_slope(v_world_xz - vel * ph1 * cycle + 41.0, still, 6, pixel, longest), swap);
		slope *= ripple_strength * running * smoothstep(0.0, 0.1, depth) * (1.0 - 0.6 * shallow_w) * (1.0 - spread) * mix(1.0, patches, 0.6);
	}
	// Shallow running water's chop: twice as fine, rolling down the current. Carried for a short cycle only (a third
	// of flow_cycle): carried further by an uneven current, it would be pulled into streaks.
	float churn = shallow_chop * max(shallow_w, spread * running) * smoothstep(0.1, 1.0, speed) * smoothstep(0.0, 0.005, depth);
	if (churn > 0.0) {
		float c_cycle = max(flow_cycle / 3.0, 0.05);
		float c0 = fract(water_time / c_cycle);
		float c1 = fract(water_time / c_cycle + 0.5);
		vec2 cp = v_world_xz * 2.0;
		vec2 c_drift = 2.0 * vel; // in cp's units: twice the meters
		vec2 chop = mix(ripple_slope(cp - c_drift * c0 * c_cycle, still, 6, 2.0 * pixel, 2.0 * longest), ripple_slope(cp - c_drift * c1 * c_cycle + 57.0, still, 6, 2.0 * pixel, 2.0 * longest), abs(1.0 - 2.0 * c0));
		slope += chop * 1.6 * ripple_strength * churn * patches;
	}
	// The wind's waves everywhere else, calmer in the shallows and where the current's ripples take over.
	vec2 wind = textureLod(wind_deriv_tex, v_world_xz / wind_tile_size + 0.5, 0.0).xy;
	slope += wind * wind_strength * smoothstep(0.0, wind_calm_depth, depth) * (1.0 - 0.7 * running);
	// The bodies' ripples: their slope by central differences, faded out toward the window's edges.
	if (rw.z > 0.0) {
		vec2 ruv = rw.xy;
		float d = ripple_cell / ripple_size;
		vec2 rs = vec2(textureLod(ripple_tex, ruv + vec2(d, 0.0), 0.0).r - textureLod(ripple_tex, ruv - vec2(d, 0.0), 0.0).r, textureLod(ripple_tex, ruv + vec2(0.0, d), 0.0).r - textureLod(ripple_tex, ruv - vec2(0.0, d), 0.0).r) / (2.0 * ripple_cell);
		slope += rs * body_ripple_strength * rw.z;
	}
	vec3 n_world = normalize((INV_VIEW_MATRIX * vec4(NORMAL, 0.0)).xyz);
	n_world = normalize(n_world - vec3(slope.x, 0.0, slope.y) * (1.0 - foam));
	NORMAL = normalize((VIEW_MATRIX * vec4(n_world, 0.0)).xyz);
	// Bright rim right behind the waterline, broken into lace, where the current has brought foam.
	float rim = smoothstep(0.0, soft * 0.5, shore) * (1.0 - smoothstep(soft * 0.6, soft * 2.2, shore));
	rim *= smoothstep(0.05, 0.4, foam_amount);
	foam = max(foam, rim * shore_rim_strength * (0.55 + 0.45 * foam_value_noise(v_world_xz * 6.0 * shore_detail_scale)));

	ALBEDO = mix(base_rgb, foam_color.rgb, foam);
	float water_a = mix(base_a, foam_color.a, foam) * smoothstep(0.0, soft, shore);
	// Wet ground under the thin water and where it has been: noise eats into the wet edge, so it dries back ragged.
	vec2 wp = v_world_xz * shore_detail_scale;
	float wn = 0.6 * foam_value_noise(wp * 1.7) + 0.4 * foam_value_noise(wp * 5.3 + 7.0);
	float wet = clamp((wet_here - 0.35 * wn) / 0.65, 0.0, 1.0) * (1.0 - smoothstep(0.05, 0.35, depth));
	float wet_a = wet * wet * (3.0 - 2.0 * wet) * wet_sand_color.a * (1.0 - water_a);
	ALPHA = water_a + wet_a;
	ALBEDO = (ALBEDO * water_a + wet_sand_color.rgb * wet_a) / max(ALPHA, 1e-4);
	ROUGHNESS = mix(mix(roughness_val, 0.8, foam), wet_sand_roughness, wet_a / max(ALPHA, 1e-4));
	METALLIC = 0.0;
}
)";

real_t default_gravity() {
	return GLOBAL_GET("physics/3d/default_gravity");
}
} // namespace

PhysXFlowingWater3D::PhysXFlowingWater3D() {
	set_notify_transform(true);
}

PhysXFlowingWater3D::~PhysXFlowingWater3D() {
	if (state_texture.is_valid()) {
		state_texture->set_texture_rd_rid(RID());
	}
	if (wet_texture.is_valid()) {
		wet_texture->set_texture_rd_rid(RID());
	}
	if (foam_texture.is_valid()) {
		foam_texture->set_texture_rd_rid(RID());
	}
	if (wind_texture.is_valid()) {
		wind_texture->set_texture_rd_rid(RID());
	}
	if (ripple_texture.is_valid()) {
		ripple_texture->set_texture_rd_rid(RID());
	}
	if (caustics_texture.is_valid()) {
		caustics_texture->set_texture_rd_rid(RID());
	}
}

void PhysXFlowingWater3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_grid_resolution", "resolution"), &PhysXFlowingWater3D::set_grid_resolution);
	ClassDB::bind_method(D_METHOD("get_grid_resolution"), &PhysXFlowingWater3D::get_grid_resolution);
	ClassDB::bind_method(D_METHOD("set_cell_size", "size"), &PhysXFlowingWater3D::set_cell_size);
	ClassDB::bind_method(D_METHOD("get_cell_size"), &PhysXFlowingWater3D::get_cell_size);
	ClassDB::bind_method(D_METHOD("set_terrain", "path"), &PhysXFlowingWater3D::set_terrain);
	ClassDB::bind_method(D_METHOD("get_terrain"), &PhysXFlowingWater3D::get_terrain);
	ClassDB::bind_method(D_METHOD("set_terrain_collision_mask", "mask"), &PhysXFlowingWater3D::set_terrain_collision_mask);
	ClassDB::bind_method(D_METHOD("get_terrain_collision_mask"), &PhysXFlowingWater3D::get_terrain_collision_mask);
	ClassDB::bind_method(D_METHOD("set_water_level", "level"), &PhysXFlowingWater3D::set_water_level);
	ClassDB::bind_method(D_METHOD("get_water_level"), &PhysXFlowingWater3D::get_water_level);
	ClassDB::bind_method(D_METHOD("set_fill_on_start", "fill"), &PhysXFlowingWater3D::set_fill_on_start);
	ClassDB::bind_method(D_METHOD("get_fill_on_start"), &PhysXFlowingWater3D::get_fill_on_start);
	ClassDB::bind_method(D_METHOD("set_edge_mode", "mode"), &PhysXFlowingWater3D::set_edge_mode);
	ClassDB::bind_method(D_METHOD("get_edge_mode"), &PhysXFlowingWater3D::get_edge_mode);
	ClassDB::bind_method(D_METHOD("set_friction", "friction"), &PhysXFlowingWater3D::set_friction);
	ClassDB::bind_method(D_METHOD("get_friction"), &PhysXFlowingWater3D::get_friction);
	ClassDB::bind_method(D_METHOD("set_damping", "damping"), &PhysXFlowingWater3D::set_damping);
	ClassDB::bind_method(D_METHOD("get_damping"), &PhysXFlowingWater3D::get_damping);
	ClassDB::bind_method(D_METHOD("set_wet_ground_dry_time", "seconds"), &PhysXFlowingWater3D::set_wet_ground_dry_time);
	ClassDB::bind_method(D_METHOD("get_wet_ground_dry_time"), &PhysXFlowingWater3D::get_wet_ground_dry_time);
	ClassDB::bind_method(D_METHOD("set_foam_amount", "amount"), &PhysXFlowingWater3D::set_foam_amount);
	ClassDB::bind_method(D_METHOD("get_foam_amount"), &PhysXFlowingWater3D::get_foam_amount);
	ClassDB::bind_method(D_METHOD("set_wind_speed", "speed"), &PhysXFlowingWater3D::set_wind_speed);
	ClassDB::bind_method(D_METHOD("get_wind_speed"), &PhysXFlowingWater3D::get_wind_speed);
	ClassDB::bind_method(D_METHOD("set_wind_direction", "direction"), &PhysXFlowingWater3D::set_wind_direction);
	ClassDB::bind_method(D_METHOD("get_wind_direction"), &PhysXFlowingWater3D::get_wind_direction);
	ClassDB::bind_method(D_METHOD("set_wind_fetch", "fetch"), &PhysXFlowingWater3D::set_wind_fetch);
	ClassDB::bind_method(D_METHOD("get_wind_fetch"), &PhysXFlowingWater3D::get_wind_fetch);
	ClassDB::bind_method(D_METHOD("set_wind_tile_size", "size"), &PhysXFlowingWater3D::set_wind_tile_size);
	ClassDB::bind_method(D_METHOD("get_wind_tile_size"), &PhysXFlowingWater3D::get_wind_tile_size);
	ClassDB::bind_method(D_METHOD("set_foam_lifetime", "seconds"), &PhysXFlowingWater3D::set_foam_lifetime);
	ClassDB::bind_method(D_METHOD("get_foam_lifetime"), &PhysXFlowingWater3D::get_foam_lifetime);
	ClassDB::bind_method(D_METHOD("set_cpu_readback", "enabled"), &PhysXFlowingWater3D::set_cpu_readback);
	ClassDB::bind_method(D_METHOD("get_cpu_readback"), &PhysXFlowingWater3D::get_cpu_readback);
	ClassDB::bind_method(D_METHOD("set_substeps", "substeps"), &PhysXFlowingWater3D::set_substeps);
	ClassDB::bind_method(D_METHOD("get_substeps"), &PhysXFlowingWater3D::get_substeps);
	ClassDB::bind_method(D_METHOD("set_body_ripples", "enabled"), &PhysXFlowingWater3D::set_body_ripples);
	ClassDB::bind_method(D_METHOD("get_body_ripples"), &PhysXFlowingWater3D::get_body_ripples);
	ClassDB::bind_method(D_METHOD("set_body_ripple_window", "size"), &PhysXFlowingWater3D::set_body_ripple_window);
	ClassDB::bind_method(D_METHOD("get_body_ripple_window"), &PhysXFlowingWater3D::get_body_ripple_window);
	ClassDB::bind_method(D_METHOD("set_body_ripple_cell_size", "size"), &PhysXFlowingWater3D::set_body_ripple_cell_size);
	ClassDB::bind_method(D_METHOD("get_body_ripple_cell_size"), &PhysXFlowingWater3D::get_body_ripple_cell_size);
	ClassDB::bind_method(D_METHOD("set_body_ripple_amplitude", "amplitude"), &PhysXFlowingWater3D::set_body_ripple_amplitude);
	ClassDB::bind_method(D_METHOD("get_body_ripple_amplitude"), &PhysXFlowingWater3D::get_body_ripple_amplitude);
	ClassDB::bind_method(D_METHOD("set_body_ripple_damping", "damping"), &PhysXFlowingWater3D::set_body_ripple_damping);
	ClassDB::bind_method(D_METHOD("get_body_ripple_damping"), &PhysXFlowingWater3D::get_body_ripple_damping);
	ClassDB::bind_method(D_METHOD("set_body_ripple_dispersion", "enabled"), &PhysXFlowingWater3D::set_body_ripple_dispersion);
	ClassDB::bind_method(D_METHOD("get_body_ripple_dispersion"), &PhysXFlowingWater3D::get_body_ripple_dispersion);
	ClassDB::bind_method(D_METHOD("set_caustics_enabled", "enabled"), &PhysXFlowingWater3D::set_caustics_enabled);
	ClassDB::bind_method(D_METHOD("get_caustics_enabled"), &PhysXFlowingWater3D::get_caustics_enabled);
	ClassDB::bind_method(D_METHOD("set_caustics_sun_direction", "direction"), &PhysXFlowingWater3D::set_caustics_sun_direction);
	ClassDB::bind_method(D_METHOD("get_caustics_sun_direction"), &PhysXFlowingWater3D::get_caustics_sun_direction);
	ClassDB::bind_method(D_METHOD("set_caustics_reference_depth", "depth"), &PhysXFlowingWater3D::set_caustics_reference_depth);
	ClassDB::bind_method(D_METHOD("get_caustics_reference_depth"), &PhysXFlowingWater3D::get_caustics_reference_depth);
	ClassDB::bind_method(D_METHOD("set_caustics_window", "size"), &PhysXFlowingWater3D::set_caustics_window);
	ClassDB::bind_method(D_METHOD("get_caustics_window"), &PhysXFlowingWater3D::get_caustics_window);
	ClassDB::bind_method(D_METHOD("get_caustics_texture"), &PhysXFlowingWater3D::get_caustics_texture);
	ClassDB::bind_method(D_METHOD("get_caustics_light_right"), &PhysXFlowingWater3D::get_caustics_light_right);
	ClassDB::bind_method(D_METHOD("get_caustics_light_up"), &PhysXFlowingWater3D::get_caustics_light_up);
	ClassDB::bind_method(D_METHOD("get_caustics_origin"), &PhysXFlowingWater3D::get_caustics_origin);
	ClassDB::bind_method(D_METHOD("get_caustics_half_extent"), &PhysXFlowingWater3D::get_caustics_half_extent);
	ClassDB::bind_method(D_METHOD("add_caustics_receiver", "material"), &PhysXFlowingWater3D::add_caustics_receiver);
	ClassDB::bind_method(D_METHOD("remove_caustics_receiver", "material"), &PhysXFlowingWater3D::remove_caustics_receiver);
	ClassDB::bind_method(D_METHOD("set_water_material", "material"), &PhysXFlowingWater3D::set_water_material);
	ClassDB::bind_method(D_METHOD("get_water_material"), &PhysXFlowingWater3D::get_water_material);

	ClassDB::bind_method(D_METHOD("set_terrain_heights", "heights"), &PhysXFlowingWater3D::set_terrain_heights);
	ClassDB::bind_method(D_METHOD("get_terrain_heights"), &PhysXFlowingWater3D::get_terrain_heights);
	ClassDB::bind_method(D_METHOD("refresh_terrain"), &PhysXFlowingWater3D::refresh_terrain);
	ClassDB::bind_method(D_METHOD("add_source", "position", "radius", "rate"), &PhysXFlowingWater3D::add_source);
	ClassDB::bind_method(D_METHOD("set_source_rate", "id", "rate"), &PhysXFlowingWater3D::set_source_rate);
	ClassDB::bind_method(D_METHOD("remove_source", "id"), &PhysXFlowingWater3D::remove_source);
	ClassDB::bind_method(D_METHOD("add_water", "position", "radius", "depth"), &PhysXFlowingWater3D::add_water);
	ClassDB::bind_method(D_METHOD("fill", "level"), &PhysXFlowingWater3D::fill);
	ClassDB::bind_method(D_METHOD("sample_depth", "world_pos"), &PhysXFlowingWater3D::sample_depth);
	ClassDB::bind_method(D_METHOD("get_total_volume"), &PhysXFlowingWater3D::get_total_volume);
	ClassDB::bind_method(D_METHOD("get_grid_center"), &PhysXFlowingWater3D::get_grid_center);
	ClassDB::bind_method(D_METHOD("get_grid_size"), &PhysXFlowingWater3D::get_grid_size);
	ClassDB::bind_method(D_METHOD("is_simulating"), &PhysXFlowingWater3D::is_simulating);
	ClassDB::bind_method(D_METHOD("get_state_texture"), &PhysXFlowingWater3D::get_state_texture);
	ClassDB::bind_method(D_METHOD("set_baked_state", "state"), &PhysXFlowingWater3D::set_baked_state);
	ClassDB::bind_method(D_METHOD("get_baked_state"), &PhysXFlowingWater3D::get_baked_state);
	ClassDB::bind_method(D_METHOD("capture_state"), &PhysXFlowingWater3D::capture_state);
	ClassDB::bind_method(D_METHOD("set_editor_simulating", "simulating"), &PhysXFlowingWater3D::set_editor_simulating);
	ClassDB::bind_method(D_METHOD("is_editor_simulating"), &PhysXFlowingWater3D::is_editor_simulating);

	ADD_GROUP("Grid", "");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "grid_resolution", PROPERTY_HINT_RANGE, "16,2048,1"), "set_grid_resolution", "get_grid_resolution");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cell_size", PROPERTY_HINT_RANGE, "0.05,10,0.01,or_greater,suffix:m"), "set_cell_size", "get_cell_size");
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "terrain", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "CollisionShape3D"), "set_terrain", "get_terrain");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "terrain_collision_mask", PROPERTY_HINT_LAYERS_3D_PHYSICS), "set_terrain_collision_mask", "get_terrain_collision_mask");
	ADD_GROUP("Water", "");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "water_level", PROPERTY_HINT_RANGE, "-1000,1000,0.01,or_less,or_greater,suffix:m"), "set_water_level", "get_water_level");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "fill_on_start"), "set_fill_on_start", "get_fill_on_start");
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "baked_state", PROPERTY_HINT_RESOURCE_TYPE, "Image"), "set_baked_state", "get_baked_state");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "edge_mode", PROPERTY_HINT_ENUM, "Wall,Water Level,Open"), "set_edge_mode", "get_edge_mode");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "friction", PROPERTY_HINT_RANGE, "0,0.2,0.001,or_greater"), "set_friction", "get_friction");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "damping", PROPERTY_HINT_RANGE, "0,5,0.01,or_greater"), "set_damping", "get_damping");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wet_ground_dry_time", PROPERTY_HINT_RANGE, "0.1,120,0.1,or_greater,suffix:s"), "set_wet_ground_dry_time", "get_wet_ground_dry_time");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "foam_amount", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater"), "set_foam_amount", "get_foam_amount");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "foam_lifetime", PROPERTY_HINT_RANGE, "0.1,60,0.1,or_greater,suffix:s"), "set_foam_lifetime", "get_foam_lifetime");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "substeps", PROPERTY_HINT_RANGE, "1,32,1"), "set_substeps", "get_substeps");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "cpu_readback"), "set_cpu_readback", "get_cpu_readback");
	ADD_GROUP("Wind", "wind_");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wind_speed", PROPERTY_HINT_RANGE, "0,30,0.1,or_greater,suffix:m/s"), "set_wind_speed", "get_wind_speed");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR2, "wind_direction"), "set_wind_direction", "get_wind_direction");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wind_fetch", PROPERTY_HINT_RANGE, "1,100000,1,or_greater,suffix:m"), "set_wind_fetch", "get_wind_fetch");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wind_tile_size", PROPERTY_HINT_RANGE, "2,256,0.1,or_greater,suffix:m"), "set_wind_tile_size", "get_wind_tile_size");
	ADD_GROUP("Body Ripples", "");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "body_ripples"), "set_body_ripples", "get_body_ripples");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "body_ripple_window", PROPERTY_HINT_RANGE, "2,1000,0.1,or_greater,suffix:m"), "set_body_ripple_window", "get_body_ripple_window");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "body_ripple_cell_size", PROPERTY_HINT_RANGE, "0.02,2,0.01,suffix:m"), "set_body_ripple_cell_size", "get_body_ripple_cell_size");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "body_ripple_amplitude", PROPERTY_HINT_RANGE, "0,4,0.01,or_greater"), "set_body_ripple_amplitude", "get_body_ripple_amplitude");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "body_ripple_damping", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater"), "set_body_ripple_damping", "get_body_ripple_damping");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "body_ripple_dispersion"), "set_body_ripple_dispersion", "get_body_ripple_dispersion");
	ADD_GROUP("Caustics", "caustics_");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "caustics_enabled"), "set_caustics_enabled", "get_caustics_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "caustics_sun_direction"), "set_caustics_sun_direction", "get_caustics_sun_direction");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "caustics_reference_depth", PROPERTY_HINT_RANGE, "0.05,20,0.01,suffix:m"), "set_caustics_reference_depth", "get_caustics_reference_depth");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "caustics_window", PROPERTY_HINT_RANGE, "2,100,0.1,suffix:m"), "set_caustics_window", "get_caustics_window");
	ADD_GROUP("Rendering", "");
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "water_material", PROPERTY_HINT_RESOURCE_TYPE, "ShaderMaterial"), "set_water_material", "get_water_material");

	BIND_ENUM_CONSTANT(EDGE_MODE_WALL);
	BIND_ENUM_CONSTANT(EDGE_MODE_WATER_LEVEL);
	BIND_ENUM_CONSTANT(EDGE_MODE_OPEN);
}

void PhysXFlowingWater3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_TREE: {
			add_to_group(group_name());
		} break;
		case NOTIFICATION_EXIT_TREE: {
			remove_from_group(group_name());
		} break;
		case NOTIFICATION_ENTER_WORLD: {
			_rebuild();
			set_physics_process_internal(true);
			if (Engine::get_singleton()->is_editor_hint() && _terrain_from_collision()) {
				// Again once the whole scene is in: the static bodies after this node weren't in the physics space.
				callable_mp(this, &PhysXFlowingWater3D::_rebuild).call_deferred();
			}
		} break;
		case NOTIFICATION_EXIT_WORLD: {
			set_physics_process_internal(false);
			HeightMapShape3D *shape = Object::cast_to<HeightMapShape3D>(ObjectDB::get_instance(terrain_shape));
			if (shape != nullptr && shape->is_connected(CoreStringName(changed), callable_mp(this, &PhysXFlowingWater3D::_on_terrain_changed))) {
				shape->disconnect(CoreStringName(changed), callable_mp(this, &PhysXFlowingWater3D::_on_terrain_changed));
			}
			terrain_shape = ObjectID();
		} break;
		case NOTIFICATION_TRANSFORM_CHANGED: {
			// The grid follows the node in the editor; while running it stays where it was built.
			if (Engine::get_singleton()->is_editor_hint() && is_inside_world()) {
				_rebuild();
			}
		} break;
		case NOTIFICATION_INTERNAL_PHYSICS_PROCESS: {
			_physics_step(get_physics_process_delta_time());
		} break;
	}
}

HeightMapShape3D *PhysXFlowingWater3D::_terrain_shape() const {
	if (terrain.is_empty() || !is_inside_tree()) {
		return nullptr;
	}
	const CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(get_node_or_null(terrain));
	if (cs == nullptr) {
		return nullptr;
	}
	return Object::cast_to<HeightMapShape3D>(cs->get_shape().ptr());
}

void PhysXFlowingWater3D::_on_terrain_changed() {
	bed_dirty = true;
	if (Engine::get_singleton()->is_editor_hint() && !editor_simulating) {
		_sample_terrain();
		_update_preview();
	}
}

bool PhysXFlowingWater3D::_terrain_from_collision() const {
	const HeightMapShape3D *shape = _terrain_shape();
	return (shape == nullptr || shape->get_map_width() < 2 || shape->get_map_depth() < 2) && terrain_collision_mask != 0;
}

// The ground from collision: at each cell's center, the top of the first static body straight down (on
// terrain_collision_mask's layers), whatever made it -- a mesh terrain, a terrain plugin's collision, CSG, a building.
// Bodies that move (rigid, character, kinematic) aren't ground. Where nothing is hit, the node's own height.
void PhysXFlowingWater3D::_sample_collision(float *r_bed) const {
	const int n = grid_resolution;
	const float origin_y = (float)get_global_position().y;
	PhysicsDirectSpaceState3D *space = get_world_3d().is_valid() ? get_world_3d()->get_direct_space_state() : nullptr;
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	PhysicsDirectSpaceState3D::RayParameters ray;
	ray.collision_mask = terrain_collision_mask;
	ray.hit_back_faces = false;
	const real_t size = n * cell_size;
	ground_hits = 0;
	for (int z = 0; z < n; z++) {
		for (int x = 0; x < n; x++) {
			float height = origin_y;
			if (space != nullptr) {
				const real_t wx = grid_center.x - size * 0.5 + (x + 0.5) * cell_size;
				const real_t wz = grid_center.y - size * 0.5 + (z + 0.5) * cell_size;
				ray.from = Vector3(wx, origin_y + TERRAIN_RAY_REACH, wz);
				ray.to = Vector3(wx, origin_y - TERRAIN_RAY_REACH, wz);
				PhysicsDirectSpaceState3D::RayResult hit;
				// A moving body in the way is left out (for the rest of the grid too) and the ray cast again.
				for (int tries = 0; tries < 8 && space->intersect_ray(ray, hit); tries++) {
					if (ps->body_get_mode(hit.rid) == PhysicsServer3D::BODY_MODE_STATIC) {
						height = (float)hit.position.y;
						ground_hits++;
						break;
					}
					ray.exclude.insert(hit.rid);
				}
			}
			r_bed[z * n + x] = height;
		}
	}
}

// The ground at each cell's center: the terrain shape's height there (bilinear between its samples, clamped at its
// edges); without one, the static collision under it (see _sample_collision()); with neither, the node's own height.
void PhysXFlowingWater3D::_sample_terrain() {
	const int n = grid_resolution;
	bed.resize(n * n);
	float *bw = bed.ptrw();
	const float origin_y = (float)get_global_position().y;
	HeightMapShape3D *shape = _terrain_shape();
	const CollisionShape3D *cs = shape != nullptr ? Object::cast_to<CollisionShape3D>(get_node_or_null(terrain)) : nullptr;
	const int hits_before = ground_hits;
	ground_hits = -1;
	if (shape == nullptr || cs == nullptr || shape->get_map_width() < 2 || shape->get_map_depth() < 2) {
		if (terrain_collision_mask != 0 && is_inside_world()) {
			_sample_collision(bw);
		}
		if (Engine::get_singleton()->is_editor_hint() && (ground_hits == 0) != (hits_before == 0)) {
			update_configuration_warnings();
		}
		if (ground_hits >= 0) {
			return;
		}
		for (int i = 0; i < n * n; i++) {
			bw[i] = origin_y;
		}
		return;
	}
	const Transform3D xform = cs->get_global_transform();
	const Transform3D inv = xform.affine_inverse();
	const int w = shape->get_map_width();
	const int d = shape->get_map_depth();
	const Vector<real_t> map = shape->get_map_data();
	const real_t *h = map.ptr();
	const real_t half_w = (w - 1) * 0.5;
	const real_t half_d = (d - 1) * 0.5;
	const real_t size = n * cell_size;
	for (int z = 0; z < n; z++) {
		for (int x = 0; x < n; x++) {
			const Vector3 world(grid_center.x - size * 0.5 + (x + 0.5) * cell_size, 0.0, grid_center.y - size * 0.5 + (z + 0.5) * cell_size);
			const Vector3 local = inv.xform(world);
			const real_t fx = CLAMP(local.x + half_w, (real_t)0.0, (real_t)(w - 1));
			const real_t fz = CLAMP(local.z + half_d, (real_t)0.0, (real_t)(d - 1));
			const int x0 = MIN((int)fx, w - 2);
			const int z0 = MIN((int)fz, d - 2);
			const real_t tx = fx - x0;
			const real_t tz = fz - z0;
			const real_t a = Math::lerp(h[z0 * w + x0], h[z0 * w + x0 + 1], tx);
			const real_t b = Math::lerp(h[(z0 + 1) * w + x0], h[(z0 + 1) * w + x0 + 1], tx);
			const real_t height = Math::lerp(a, b, tz);
			bw[z * n + x] = (float)xform.xform(Vector3(local.x, height, local.z)).y;
		}
	}
}

void PhysXFlowingWater3D::_rebuild() {
	if (!is_inside_world()) {
		return;
	}
	const Vector3 origin = get_global_position();
	grid_center = Vector2(origin.x, origin.z);

	HeightMapShape3D *shape = _terrain_shape();
	HeightMapShape3D *old_shape = Object::cast_to<HeightMapShape3D>(ObjectDB::get_instance(terrain_shape));
	const Callable on_changed = callable_mp(this, &PhysXFlowingWater3D::_on_terrain_changed);
	if (old_shape != shape) {
		if (old_shape != nullptr && old_shape->is_connected(CoreStringName(changed), on_changed)) {
			old_shape->disconnect(CoreStringName(changed), on_changed);
		}
		terrain_shape = shape != nullptr ? shape->get_instance_id() : ObjectID();
		if (shape != nullptr) {
			shape->connect(CoreStringName(changed), on_changed);
		}
	}
	if (!bed_from_script || bed.size() != grid_resolution * grid_resolution) {
		bed_from_script = false;
		_sample_terrain();
	}
	_fill_start_depth();

	// Unbound first, so the material below shows the preview.
	built = false;
	texture_bound = false;
	// Readbacks of the old solver (an editor simulation just stopped) aren't this water's state any more.
	depth_cache.clear();
	velocity_cache.clear();
	cache_serial = 0;
	if (state_texture.is_valid()) {
		state_texture->set_texture_rd_rid(RID());
	}
	if (wet_texture.is_valid()) {
		wet_texture->set_texture_rd_rid(RID());
	}
	if (foam_texture.is_valid()) {
		foam_texture->set_texture_rd_rid(RID());
	}
	if (ripple_texture.is_valid()) {
		ripple_texture->set_texture_rd_rid(RID());
	}

	if (mesh_instance == nullptr) {
		mesh_instance = memnew(MeshInstance3D);
		mesh_instance->set_cast_shadows_setting(GeometryInstance3D::SHADOW_CASTING_SETTING_OFF);
		add_child(mesh_instance, false, INTERNAL_MODE_BACK);
		_update_surface_rendering();
	}
	mesh_instance->set_as_top_level(true);
	mesh_instance->set_global_transform(Transform3D(Basis(), Vector3(grid_center.x, 0.0, grid_center.y)));
	// A vertex at every cell's center.
	Ref<PlaneMesh> plane;
	plane.instantiate();
	plane->set_size(Vector2(1, 1) * (grid_resolution - 1) * cell_size);
	plane->set_subdivide_width(grid_resolution - 2);
	plane->set_subdivide_depth(grid_resolution - 2);
	mesh_instance->set_mesh(plane);
	_update_bounds();
	_apply_material();
	_build_wind();
	update_gizmos();

	bed_dirty = false;
	build_pending = false;
	if (!Engine::get_singleton()->is_editor_hint() || editor_simulating) {
		if (!bed_from_script && _terrain_from_collision()) {
			build_pending = true;
		} else {
			_build_solver();
		}
	}
}

void PhysXFlowingWater3D::_update_bounds() {
	if (mesh_instance == nullptr) {
		return;
	}
	float low = water_level;
	float high = water_level;
	for (int i = 0; i < bed.size(); i++) {
		low = MIN(low, bed[i]);
		high = MAX(high, bed[i]);
	}
	// The surface can rise well above where it starts (a source, ground raised under water).
	const real_t half = grid_resolution * cell_size * 0.5;
	mesh_instance->set_custom_aabb(AABB(Vector3(-half, low - 1.0, -half), Vector3(half * 2.0, high - low + 50.0, half * 2.0)));
}

void PhysXFlowingWater3D::_fill_start_depth() {
	const int n = grid_resolution;
	const int cells = n * n;
	start_depth.resize(cells);
	float *dw = start_depth.ptrw();
	start_velocity.clear();
	if (baked_state.is_valid() && baked_state->get_width() == n && baked_state->get_height() == n) {
		start_velocity.resize(cells * 2);
		float *vw = start_velocity.ptrw();
		for (int z = 0; z < n; z++) {
			for (int x = 0; x < n; x++) {
				const Color c = baked_state->get_pixel(x, z);
				const int i = z * n + x;
				dw[i] = MAX(c.r, 0.0f);
				vw[i * 2 + 0] = c.g;
				vw[i * 2 + 1] = c.b;
			}
		}
		return;
	}
	for (int i = 0; i < cells; i++) {
		dw[i] = fill_on_start ? MAX(water_level - bed[i], 0.0f) : 0.0f;
	}
}

void PhysXFlowingWater3D::set_baked_state(const Ref<Image> &p_state) {
	baked_state = p_state;
	update_configuration_warnings();
	if (!built) {
		_rebuild();
	}
}

Ref<Image> PhysXFlowingWater3D::capture_state() const {
	_refresh_cache();
	const int n = grid_resolution;
	if (depth_cache.size() != n * n || velocity_cache.size() != n * n) {
		return Ref<Image>();
	}
	Vector<uint8_t> bytes;
	bytes.resize(n * n * 3 * sizeof(float));
	float *w = (float *)bytes.ptrw();
	for (int i = 0; i < n * n; i++) {
		w[i * 3 + 0] = depth_cache[i];
		w[i * 3 + 1] = velocity_cache[i].x;
		w[i * 3 + 2] = velocity_cache[i].y;
	}
	return Image::create_from_data(n, n, false, Image::FORMAT_RGBF, bytes);
}

PackedStringArray PhysXFlowingWater3D::get_configuration_warnings() const {
	PackedStringArray warnings = Node3D::get_configuration_warnings();
	if (baked_state.is_valid() && (baked_state->get_width() != grid_resolution || baked_state->get_height() != grid_resolution)) {
		warnings.push_back(vformat(RTR("The baked state is %dx%d but the grid is %dx%d: it isn't used. Bake again."), baked_state->get_width(), baked_state->get_height(), grid_resolution, grid_resolution));
	}
	if (!is_inside_tree()) {
		return warnings;
	}
	if (!terrain.is_empty() && _terrain_shape() == nullptr) {
		warnings.push_back(RTR("\"terrain\" isn't a CollisionShape3D with a HeightMapShape3D: the ground comes from the static collision under the grid instead."));
	}
	if (_terrain_shape() == nullptr && terrain_collision_mask == 0) {
		warnings.push_back(RTR("No ground: set \"terrain\" or \"terrain_collision_mask\". The ground is flat at this node's height."));
	} else if (ground_hits == 0) {
		warnings.push_back(RTR("No static collision under the grid on \"terrain_collision_mask\"'s layers: the ground is flat at this node's height."));
	}
	return warnings;
}

void PhysXFlowingWater3D::set_editor_simulating(bool p_simulating) {
	if (!Engine::get_singleton()->is_editor_hint() || editor_simulating == p_simulating) {
		return;
	}
	editor_simulating = p_simulating;
	bed_from_script = false;
	_rebuild();
}

Ref<Texture2D> PhysXFlowingWater3D::get_state_texture() const {
	return texture_bound ? Ref<Texture2D>(state_texture) : Ref<Texture2D>();
}

void PhysXFlowingWater3D::_build_solver() {
	if (!solver.has_device()) {
		return;
	}
	// Before build(): the ripples' window is made with the flow, so it's there when the solver is.
	solver.build_ripples(body_ripples ? _ripple_cells() : 0);
	ripple_window_placed = false;
	_build_caustics();
	solver.build(grid_resolution, bed, start_depth, start_velocity);
	depth_cache.clear();
	velocity_cache.clear();
	cache_serial = 0;
	built = true;
}

void PhysXFlowingWater3D::_apply_material() {
	if (mesh_instance == nullptr) {
		return;
	}
	if (water_material.is_valid()) {
		active_material = water_material;
	} else {
		// The default is the node's own, not the property's: a saved scene doesn't carry the shader and its textures.
		if (default_material.is_null()) {
			Ref<Shader> shader;
			shader.instantiate();
			shader->set_code(String(FLOWING_WATER_SHADER_A) + WATER_LOOK_SHADER_INC + FLOWING_WATER_SHADER_B);
			default_material.instantiate();
			default_material->set_shader(shader);
		}
		active_material = default_material;
	}
	mesh_instance->set_material_override(active_material);
	_update_material();
	_update_preview();
	_bind_textures();
	wind_bound = false; // the (new) material gets the wind's texture on the next step
}

void PhysXFlowingWater3D::_build_wind() {
	wind_bound = false;
	wind_editor_steps = 0;
	if (wind_texture.is_valid()) {
		wind_texture->set_texture_rd_rid(RID());
	}
	if (active_material.is_valid()) {
		active_material->set_shader_parameter("wind_deriv_tex", Variant());
	}
	if (wind_speed <= 0.0f || !is_inside_world()) {
		return;
	}
	WaterSolver::Settings s;
	// Only the FFT ocean is used: the ripple layer is a token grid, left resting.
	s.grid_resolution = 16;
	s.domain_size = Vector2(4, 4);
	s.grid_center = grid_center;
	s.depth = 10.0f;
	s.ocean_grid_resolution = 64;
	s.ocean_domain_size = Vector2(wind_tile_size, wind_tile_size);
	s.wind_speed = wind_speed;
	s.wind_direction = wind_direction;
	s.wave_amplitude = 1.0f;
	s.fetch = wind_fetch;
	s.caustics_enabled = false;
	wind_solver.configure(s);
	wind_solver.set_foam_settings(false, 1.0f, 0.0f, 1.0f, 0.0f, 0.0f);
	wind_solver.set_rest_threshold(1.0f);
	wind_solver.set_height_readback(true, false); // the waves are only drawn
}

void PhysXFlowingWater3D::_step_wind(double p_delta) {
	if (wind_speed <= 0.0f || !wind_solver.has_device()) {
		return;
	}
	if (!wind_bound && wind_solver.is_available()) {
		_bind_wind();
	}
	// In the editor the water is drawn still (water_time doesn't run): a few steps make the waves, then they're left.
	if (Engine::get_singleton()->is_editor_hint() && !editor_simulating) {
		if (wind_editor_steps >= 4) {
			return;
		}
		if (wind_solver.is_available()) {
			wind_editor_steps++;
		}
	}
	wind_solver.step(p_delta);
}

void PhysXFlowingWater3D::_bind_wind() {
	if (active_material.is_null()) {
		return;
	}
	if (wind_texture.is_null()) {
		wind_texture.instantiate();
	}
	wind_texture->set_texture_rd_rid(wind_solver.get_ocean_derivative_texture_rd_rid());
	active_material->set_shader_parameter("wind_deriv_tex", wind_texture);
	active_material->set_shader_parameter("wind_tile_size", wind_tile_size);
	wind_bound = true;
}

void PhysXFlowingWater3D::set_wind_speed(float p_speed) {
	const bool was_on = wind_speed > 0.0f;
	wind_speed = MAX(p_speed, 0.0f);
	if (was_on && wind_speed > 0.0f && wind_solver.is_available()) {
		wind_solver.reinit_spectrum(wind_speed, wind_direction, 1.0f, wind_fetch);
		wind_editor_steps = 0;
	} else {
		_build_wind();
	}
}

void PhysXFlowingWater3D::set_wind_direction(const Vector2 &p_direction) {
	wind_direction = p_direction;
	if (wind_speed > 0.0f && wind_solver.is_available()) {
		wind_solver.reinit_spectrum(wind_speed, wind_direction, 1.0f, wind_fetch);
		wind_editor_steps = 0;
	}
}

void PhysXFlowingWater3D::set_wind_fetch(float p_fetch) {
	wind_fetch = MAX(p_fetch, 1.0f);
	if (wind_speed > 0.0f && wind_solver.is_available()) {
		wind_solver.reinit_spectrum(wind_speed, wind_direction, 1.0f, wind_fetch);
		wind_editor_steps = 0;
	}
}

void PhysXFlowingWater3D::set_wind_tile_size(float p_size) {
	wind_tile_size = MAX(p_size, 1.0f);
	_build_wind();
}

void PhysXFlowingWater3D::_bind_textures() {
	if (!texture_bound || active_material.is_null()) {
		return;
	}
	active_material->set_shader_parameter("state_tex", state_texture);
	active_material->set_shader_parameter("wet_tex", wet_texture);
	active_material->set_shader_parameter("foam_tex", foam_texture);
	active_material->set_shader_parameter("ripple_tex", ripple_texture);
}

void PhysXFlowingWater3D::_update_material() {
	if (active_material.is_null()) {
		return;
	}
	active_material->set_shader_parameter("grid_center", grid_center);
	active_material->set_shader_parameter("grid_size", grid_resolution * cell_size);
	active_material->set_shader_parameter("cell_size", cell_size);
}

// Before the solver's texture is up (and in the editor): the starting water, from the CPU.
void PhysXFlowingWater3D::_update_preview() {
	const int n = grid_resolution;
	if (bed.size() != n * n || active_material.is_null()) {
		return;
	}
	Vector<uint8_t> bytes;
	bytes.resize(n * n * 4 * sizeof(float));
	float *w = (float *)bytes.ptrw();
	const bool from_start = start_depth.size() == n * n;
	const bool moving = start_velocity.size() == n * n * 2;
	for (int i = 0; i < n * n; i++) {
		const float d = from_start ? start_depth[i] : (fill_on_start ? MAX(water_level - bed[i], 0.0f) : 0.0f);
		w[i * 4 + 0] = bed[i] + d;
		w[i * 4 + 1] = d;
		w[i * 4 + 2] = moving ? start_velocity[i * 2 + 0] : 0.0f;
		w[i * 4 + 3] = moving ? start_velocity[i * 2 + 1] : 0.0f;
	}
	Ref<Image> image = Image::create_from_data(n, n, false, Image::FORMAT_RGBAF, bytes);
	if (preview_texture.is_valid() && preview_texture->get_width() == n) {
		preview_texture->update(image);
	} else {
		preview_texture = ImageTexture::create_from_image(image);
	}
	if (!texture_bound) {
		active_material->set_shader_parameter("state_tex", preview_texture);
		// No wet ground or foam in the preview: the textures that held them are the solver's.
		active_material->set_shader_parameter("wet_tex", Variant());
		active_material->set_shader_parameter("foam_tex", Variant());
	}
}

PhysXFlowingWater3D::Source PhysXFlowingWater3D::_make_source(const Vector3 &p_position, float p_radius, float p_rate, bool p_once) const {
	Source s;
	const real_t size = grid_resolution * cell_size;
	s.cell = Vector2((p_position.x - grid_center.x + size * 0.5) / cell_size, (p_position.z - grid_center.y + size * 0.5) / cell_size);
	s.radius = MAX(p_radius / cell_size, 0.5f);
	s.rate = p_rate;
	s.once = p_once;
	// The cells the shader adds to (centers within the radius), so the volume is exact.
	const int x0 = MAX((int)Math::floor(s.cell.x - s.radius), 0);
	const int x1 = MIN((int)Math::ceil(s.cell.x + s.radius), grid_resolution - 1);
	const int z0 = MAX((int)Math::floor(s.cell.y - s.radius), 0);
	const int z1 = MIN((int)Math::ceil(s.cell.y + s.radius), grid_resolution - 1);
	for (int z = z0; z <= z1; z++) {
		for (int x = x0; x <= x1; x++) {
			if (Vector2(x + 0.5f, z + 0.5f).distance_to(s.cell) < s.radius) {
				s.cells++;
			}
		}
	}
	return s;
}

void PhysXFlowingWater3D::_physics_step(double p_delta) {
	_step_wind(p_delta);
	if (Engine::get_singleton()->is_editor_hint() && !editor_simulating) {
		return;
	}
	if (build_pending) {
		// Every static body is in the physics space by now.
		build_pending = false;
		_sample_terrain();
		_fill_start_depth();
		_update_bounds();
		_update_preview();
		_build_solver();
		return;
	}
	if (!built || !solver.is_available()) {
		return;
	}
	if (!texture_bound) {
		if (state_texture.is_null()) {
			state_texture.instantiate();
		}
		state_texture->set_texture_rd_rid(solver.get_state_texture());
		if (wet_texture.is_null()) {
			wet_texture.instantiate();
		}
		wet_texture->set_texture_rd_rid(solver.get_wet_texture());
		if (foam_texture.is_null()) {
			foam_texture.instantiate();
		}
		foam_texture->set_texture_rd_rid(solver.get_foam_texture());
		if (ripple_texture.is_null()) {
			ripple_texture.instantiate();
		}
		ripple_texture->set_texture_rd_rid(solver.get_ripple_texture());
		texture_bound = true;
		_bind_textures();
	}
	water_time += p_delta;
	if (active_material.is_valid()) {
		active_material->set_shader_parameter("water_time", (float)water_time);
	}
	if (bed_dirty) {
		bed_dirty = false;
		if (!bed_from_script) {
			_sample_terrain();
		}
		solver.set_bed(bed);
	}
	PackedFloat32Array packed;
	auto pack = [&](const Source &p_source) {
		if (p_source.cells == 0 || packed.size() / 4 >= ShallowWaterSolver::MAX_SOURCES) {
			return;
		}
		const float rate = p_source.once ? p_source.rate / (float)p_delta : p_source.rate;
		packed.push_back(p_source.cell.x);
		packed.push_back(p_source.cell.y);
		packed.push_back(p_source.radius);
		packed.push_back(rate / (p_source.cells * cell_size * cell_size));
	};
	for (const KeyValue<int, Source> &kv : sources) {
		pack(kv.value);
	}
	for (const Source &s : one_shots) {
		pack(s);
	}
	for (const ObjectID &id : source_nodes) {
		const PhysXWaterSource3D *node = Object::cast_to<PhysXWaterSource3D>(ObjectDB::get_instance(id));
		if (node != nullptr && node->is_enabled() && node->is_inside_tree()) {
			pack(_make_source(node->get_global_position(), node->get_radius(), node->get_rate(), false));
		}
	}
	one_shots.clear();
	ShallowWaterSolver::StepSettings settings;
	settings.gravity = (float)default_gravity();
	settings.cell_size = cell_size;
	settings.friction = friction;
	settings.damping = damping;
	settings.edge_mode = (ShallowWaterSolver::EdgeMode)edge_mode;
	settings.edge_level = water_level;
	settings.fill_level = pending_fill;
	settings.substeps = substeps;
	settings.dry_time = wet_ground_dry_time;
	settings.foam_amount = foam_amount;
	settings.foam_lifetime = foam_lifetime;
	pending_fill = -1e30f;
	solver.step(p_delta, settings, packed, cpu_readback);
	_step_ripples(p_delta);
	_render_caustics();
}

Vector2 PhysXFlowingWater3D::_window_center(float p_size) const {
	const Viewport *viewport = get_viewport();
	const Camera3D *camera = viewport != nullptr ? viewport->get_camera_3d() : nullptr;
	if (camera == nullptr) {
		return grid_center;
	}
	// A third of the window ahead of the camera, along where it looks: the water it sees is mostly in front.
	const Transform3D xf = camera->get_global_transform();
	Vector2 ahead = Vector2(-xf.basis.get_column(2).x, -xf.basis.get_column(2).z);
	ahead = ahead.length() > 1e-3 ? ahead.normalized() : Vector2();
	return Vector2(xf.origin.x, xf.origin.z) + ahead * (p_size / 3.0f);
}

namespace {
constexpr float CAUSTICS_SPACING = 0.1f; // m between the caustics grid's vertices

float material_float(const Ref<ShaderMaterial> &p_material, const StringName &p_name, float p_default) {
	const Variant v = p_material.is_valid() ? p_material->get_shader_parameter(p_name) : Variant();
	return v.get_type() == Variant::FLOAT || v.get_type() == Variant::INT ? (float)v : p_default;
}
} // namespace

void PhysXFlowingWater3D::_build_caustics() {
	// The map is freed and made again: receivers still holding it would draw with a freed texture.
	if (caustics_texture.is_valid()) {
		caustics_texture->set_texture_rd_rid(RID());
	}
	solver.build_caustics(caustics_enabled ? CLAMP((int)Math::round(caustics_window / CAUSTICS_SPACING) + 1, 2, 1024) : 0, caustics_window);
}

void PhysXFlowingWater3D::_render_caustics() {
	if (!caustics_enabled || !solver.is_available()) {
		return;
	}
	const RID map = solver.get_caustics_texture();
	if (map.is_null()) {
		return;
	}
	if (caustics_texture.is_null()) {
		caustics_texture.instantiate();
	}
	if (caustics_texture->get_texture_rd_rid() != map) {
		caustics_texture->set_texture_rd_rid(map);
	}
	// Snapped to the grid's spacing: a grid sliding over the water shimmers.
	const Vector2 c = (_window_center(caustics_window) / CAUSTICS_SPACING).round() * CAUSTICS_SPACING;
	ShallowWaterSolver::CausticsSettings s;
	s.center = Vector3(c.x, water_level, c.y);
	s.sun_direction = caustics_sun_direction;
	s.reference_depth = caustics_reference_depth;
	s.flow_origin = grid_center - Vector2(1, 1) * (grid_resolution * cell_size * 0.5f);
	s.flow_cell_size = cell_size;
	if (body_ripples && solver.get_ripple_texture().is_valid()) {
		s.ripple_origin = Vector2(ripple_window_cell) * body_ripple_cell_size;
		s.ripple_size = _ripple_cells() * body_ripple_cell_size;
		s.ripple_cell_size = body_ripple_cell_size;
	}
	if (wind_speed > 0.0f && wind_solver.is_available()) {
		s.wind_slope = wind_solver.get_ocean_derivative_texture_rd_rid();
		s.wind_tile_size = wind_tile_size;
	}
	// The wind's calm and the current's ripples as the water's material has them.
	s.wind_strength = material_float(active_material, "wind_strength", 1.0f);
	s.wind_calm_depth = material_float(active_material, "wind_calm_depth", 0.3f);
	s.ripple_min_speed = material_float(active_material, "ripple_min_speed", 0.5f);
	s.ripple_speed = material_float(active_material, "ripple_speed", 2.0f);
	solver.render_caustics(s);
	for (const Ref<ShaderMaterial> &m : caustics_receivers) {
		m->set_shader_parameter("caustics_tex", caustics_texture);
		m->set_shader_parameter("caustics_origin", solver.get_caustics_origin());
		m->set_shader_parameter("caustics_light_right", solver.get_caustics_light_right());
		m->set_shader_parameter("caustics_light_up", solver.get_caustics_light_up());
		m->set_shader_parameter("caustics_sun_direction", caustics_sun_direction.normalized());
		m->set_shader_parameter("caustics_half_extent", solver.get_caustics_half_extent());
	}
}

Ref<Texture2D> PhysXFlowingWater3D::get_caustics_texture() const {
	return caustics_texture;
}

void PhysXFlowingWater3D::set_caustics_enabled(bool p_enabled) {
	if (caustics_enabled == p_enabled) {
		return;
	}
	caustics_enabled = p_enabled;
	_build_caustics();
}

void PhysXFlowingWater3D::set_caustics_window(float p_size) {
	caustics_window = CLAMP(p_size, 2.0f, 100.0f);
	_build_caustics();
}

void PhysXFlowingWater3D::add_caustics_receiver(const Ref<ShaderMaterial> &p_material) {
	if (p_material.is_valid() && !caustics_receivers.has(p_material)) {
		caustics_receivers.push_back(p_material);
	}
}

void PhysXFlowingWater3D::remove_caustics_receiver(const Ref<ShaderMaterial> &p_material) {
	caustics_receivers.erase(p_material);
}

int PhysXFlowingWater3D::_ripple_cells() const {
	return CLAMP((int)Math::round(body_ripple_window / body_ripple_cell_size), 16, 2048);
}

void PhysXFlowingWater3D::_step_ripples(double p_delta) {
	const int n = _ripple_cells();
	if (!body_ripples || solver.get_ripple_texture().is_null()) {
		wake_hulls.clear();
		if (active_material.is_valid()) {
			active_material->set_shader_parameter("ripple_size", 0.0f);
		}
		return;
	}
	// The window moves by whole cells of the dispersion pyramid's coarsest level, so its levels stay put in the world.
	const Vector2 center = _window_center(body_ripple_window);
	const float r = body_ripple_cell_size;
	const int block = 1 << (ShallowWaterSolver::MAX_RIPPLE_LEVELS - 1);
	const Vector2i cell = Vector2i((int)Math::round((center.x / r - n / 2) / block), (int)Math::round((center.y / r - n / 2) / block)) * block;
	const Vector2i shift = ripple_window_placed ? cell - ripple_window_cell : Vector2i();
	ripple_window_cell = cell;
	ripple_window_placed = true;

	PackedFloat32Array packed, hulls;
	auto pack = [&](const Vector4 &p_a, const Vector4 &p_b) {
		if (packed.size() < ShallowWaterSolver::MAX_BODIES * ShallowWaterSolver::BODY_FLOATS) {
			for (int i = 0; i < 4; i++) {
				packed.push_back(p_a[i]);
			}
			for (int i = 0; i < 4; i++) {
				packed.push_back(p_b[i]);
			}
		}
	};
	// A hull's dips, tuned for PhysXWaterWake3D's own grid, make waves about twice as high in these finer ripples.
	constexpr float HULL_DIP = 0.5f;
	for (const WakeHull &h : wake_hulls) {
		const float values[8] = { (float)h.bow.x, (float)h.bow.y, (float)h.stern.x, (float)h.stern.y, h.half_beam, h.foam, h.foam_push, h.foam_reach };
		for (const float v : values) {
			hulls.push_back(v);
		}
		for (const float v : h.profile) {
			hulls.push_back(v);
		}
		for (const WakePiece &p : h.pieces) {
			pack(Vector4(p.world_xz.x, p.world_xz.y, p.radius, 0.0f), Vector4(p.depth * HULL_DIP, p.foam, p.drift ? 1.0f : 0.0f, 1.0f));
		}
	}
	wake_hulls.clear();
	for (const KeyValue<int, RippleBody> &kv : ripple_bodies) {
		pack(kv.value.sphere, Vector4(kv.value.half_axis.x, kv.value.half_axis.y, 0.0f, 0.0f));
	}
	ShallowWaterSolver::RippleSettings s;
	s.origin = Vector2(cell) * r;
	s.cell_size = r;
	s.shift = shift;
	s.flow_origin = grid_center - Vector2(1, 1) * (grid_resolution * cell_size * 0.5f);
	s.flow_cell_size = cell_size;
	s.gravity = (float)default_gravity();
	s.damping = body_ripple_damping;
	s.amplitude = body_ripple_amplitude;
	s.dispersion = body_ripple_dispersion;
	s.foam_lifetime = foam_lifetime;
	solver.step_ripples(p_delta, s, packed, hulls);
	if (active_material.is_valid()) {
		active_material->set_shader_parameter("ripple_origin", s.origin);
		active_material->set_shader_parameter("ripple_size", n * r);
		active_material->set_shader_parameter("ripple_cell", r);
	}
}

void PhysXFlowingWater3D::submit_sphere(int p_owner, Vector3 p_world_pos, float p_radius, float p_strength) {
	ripple_bodies[p_owner] = { Vector4(p_world_pos.x, p_world_pos.z, p_radius, CLAMP(p_strength, 0.0f, 1.0f)), Vector2() };
}

void PhysXFlowingWater3D::submit_long_body(int p_owner, const Vector3 &p_world_pos, const Vector2 &p_half_axis, float p_half_width, float p_radius, float p_strength) {
	ripple_bodies[p_owner] = { Vector4(p_world_pos.x, p_world_pos.z, p_half_width, CLAMP(p_strength, 0.0f, 1.0f)), p_half_axis };
}

void PhysXFlowingWater3D::clear_sphere(int p_owner) {
	ripple_bodies.erase(p_owner);
}

void PhysXFlowingWater3D::submit_wake(const WakeHull &p_hull) {
	if (wake_hulls.size() < (uint32_t)ShallowWaterSolver::MAX_HULLS) {
		wake_hulls.push_back(p_hull);
	}
}

void PhysXFlowingWater3D::set_body_ripples(bool p_enabled) {
	if (body_ripples == p_enabled) {
		return;
	}
	body_ripples = p_enabled;
	_rebuild();
}

void PhysXFlowingWater3D::set_body_ripple_window(float p_size) {
	body_ripple_window = CLAMP(p_size, 2.0f, 1000.0f);
	if (body_ripples) {
		_rebuild();
	}
}

void PhysXFlowingWater3D::set_body_ripple_cell_size(float p_size) {
	body_ripple_cell_size = CLAMP(p_size, 0.02f, 2.0f);
	if (body_ripples) {
		_rebuild();
	}
}

void PhysXFlowingWater3D::_refresh_cache() const {
	// Every sample asks: unpacking the whole grid each time (only to find it had it already) cost 12 ms a tick with
	// one boat floating, and more with every log.
	if (!built || solver.get_state_serial() == cache_serial) {
		return;
	}
	uint64_t serial = 0;
	Vector<float> depth;
	Vector<Vector2> velocity;
	if (!solver.get_state(depth, velocity, &serial)) {
		return;
	}
	depth_cache = depth;
	velocity_cache = velocity;
	cache_serial = serial;
}

bool PhysXFlowingWater3D::_cell_at(const Vector3 &p_world, int &r_x0, int &r_z0, float &r_fx, float &r_fz) const {
	const int n = grid_resolution;
	const real_t size = n * cell_size;
	const real_t gx = (p_world.x - grid_center.x + size * 0.5) / cell_size - 0.5;
	const real_t gz = (p_world.z - grid_center.y + size * 0.5) / cell_size - 0.5;
	if (gx < -0.5 || gz < -0.5 || gx > n - 0.5 || gz > n - 0.5) {
		return false;
	}
	const real_t cx = CLAMP(gx, (real_t)0.0, (real_t)(n - 1));
	const real_t cz = CLAMP(gz, (real_t)0.0, (real_t)(n - 1));
	r_x0 = MIN((int)cx, n - 2);
	r_z0 = MIN((int)cz, n - 2);
	r_fx = (float)(cx - r_x0);
	r_fz = (float)(cz - r_z0);
	return true;
}

float PhysXFlowingWater3D::_bilinear(const float *p_grid, const Vector3 &p_world) const {
	int x0, z0;
	float fx, fz;
	if (!_cell_at(p_world, x0, z0, fx, fz)) {
		return 0.0f;
	}
	const int n = grid_resolution;
	const float a = Math::lerp(p_grid[z0 * n + x0], p_grid[z0 * n + x0 + 1], fx);
	const float b = Math::lerp(p_grid[(z0 + 1) * n + x0], p_grid[(z0 + 1) * n + x0 + 1], fx);
	return Math::lerp(a, b, fz);
}

float PhysXFlowingWater3D::sample_depth(const Vector3 &p_world_position) const {
	_refresh_cache();
	const int cells = grid_resolution * grid_resolution;
	if (depth_cache.size() == cells) {
		return _bilinear(depth_cache.ptr(), p_world_position);
	}
	if (start_depth.size() == cells) {
		return _bilinear(start_depth.ptr(), p_world_position);
	}
	return 0.0f;
}

float PhysXFlowingWater3D::sample_height(Vector3 p_world_pos) const {
	if (bed.size() != grid_resolution * grid_resolution) {
		return -Math::INF;
	}
	const float depth = sample_depth(p_world_pos);
	if (depth <= WET_DEPTH) {
		return -Math::INF;
	}
	return _bilinear(bed.ptr(), p_world_pos) + depth;
}

Vector3 PhysXFlowingWater3D::sample_velocity(Vector3 p_world_pos) const {
	_refresh_cache();
	int x0, z0;
	float fx, fz;
	const int n = grid_resolution;
	if (velocity_cache.size() != n * n || !_cell_at(p_world_pos, x0, z0, fx, fz)) {
		return Vector3();
	}
	const Vector2 *v = velocity_cache.ptr();
	const Vector2 a = v[z0 * n + x0].lerp(v[z0 * n + x0 + 1], fx);
	const Vector2 b = v[(z0 + 1) * n + x0].lerp(v[(z0 + 1) * n + x0 + 1], fx);
	const Vector2 r = a.lerp(b, fz);
	return Vector3(r.x, 0.0, r.y);
}

bool PhysXFlowingWater3D::covers(Vector3 p_world_pos) const {
	const real_t half = grid_resolution * cell_size * 0.5;
	return Math::abs(p_world_pos.x - grid_center.x) <= half && Math::abs(p_world_pos.z - grid_center.y) <= half;
}

bool PhysXFlowingWater3D::is_wet(Vector3 p_world_pos) const {
	return sample_depth(p_world_pos) > WET_DEPTH;
}

float PhysXFlowingWater3D::get_total_volume() const {
	_refresh_cache();
	const Vector<float> &d = depth_cache.size() == grid_resolution * grid_resolution ? depth_cache : start_depth;
	double sum = 0.0;
	for (int i = 0; i < d.size(); i++) {
		sum += d[i];
	}
	return (float)(sum * cell_size * cell_size);
}

void PhysXFlowingWater3D::attach_source_node(Node3D *p_source) {
	const ObjectID id = p_source->get_instance_id();
	if (source_nodes.find(id) < 0) {
		source_nodes.push_back(id);
	}
}

void PhysXFlowingWater3D::detach_source_node(Node3D *p_source) {
	source_nodes.erase(p_source->get_instance_id());
}

int PhysXFlowingWater3D::add_source(const Vector3 &p_position, float p_radius, float p_rate) {
	const int id = next_source++;
	sources[id] = _make_source(p_position, p_radius, p_rate, false);
	return id;
}

void PhysXFlowingWater3D::set_source_rate(int p_id, float p_rate) {
	ERR_FAIL_COND_MSG(!sources.has(p_id), vformat("PhysXFlowingWater3D: no source %d.", p_id));
	sources[p_id].rate = p_rate;
}

void PhysXFlowingWater3D::remove_source(int p_id) {
	sources.erase(p_id);
}

void PhysXFlowingWater3D::add_water(const Vector3 &p_position, float p_radius, float p_depth) {
	Source s = _make_source(p_position, p_radius, 0.0f, true);
	s.rate = p_depth * s.cells * cell_size * cell_size; // m3 over this tick
	one_shots.push_back(s);
}

void PhysXFlowingWater3D::fill(float p_level) {
	pending_fill = MAX(pending_fill, p_level);
}

void PhysXFlowingWater3D::set_terrain_heights(const PackedFloat32Array &p_heights) {
	ERR_FAIL_COND_MSG(p_heights.size() != grid_resolution * grid_resolution, vformat("PhysXFlowingWater3D: set_terrain_heights() needs grid_resolution squared (%d) heights.", grid_resolution * grid_resolution));
	bed = p_heights;
	bed_from_script = true;
	if (!built) {
		_rebuild();
		return;
	}
	bed_dirty = true;
}

void PhysXFlowingWater3D::refresh_terrain() {
	bed_from_script = false;
	bed_dirty = true;
	if (!built) {
		_rebuild();
	}
}

void PhysXFlowingWater3D::set_grid_resolution(int p_resolution) {
	grid_resolution = CLAMP(p_resolution, 16, 2048);
	bed_from_script = false;
	update_configuration_warnings();
	_rebuild();
}

void PhysXFlowingWater3D::set_cell_size(float p_size) {
	cell_size = MAX(p_size, 0.01f);
	_rebuild();
}

void PhysXFlowingWater3D::set_terrain(const NodePath &p_path) {
	terrain = p_path;
	bed_from_script = false;
	update_configuration_warnings();
	_rebuild();
}

void PhysXFlowingWater3D::set_terrain_collision_mask(uint32_t p_mask) {
	terrain_collision_mask = p_mask;
	bed_from_script = false;
	update_configuration_warnings();
	_rebuild();
}

void PhysXFlowingWater3D::set_water_level(float p_level) {
	water_level = p_level;
	update_gizmos();
	if (!built) {
		_rebuild();
	}
}

void PhysXFlowingWater3D::set_fill_on_start(bool p_fill) {
	fill_on_start = p_fill;
	update_gizmos();
	if (!built) {
		_rebuild();
	}
}

void PhysXFlowingWater3D::set_water_material(const Ref<ShaderMaterial> &p_material) {
	water_material = p_material;
	_apply_material();
}
