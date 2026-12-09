/* clang-format off */
#[vertex]
#version 450

// PhysXFlowingWater3D's caustics: the light-space caustic map of water_caustics_map.glsl (PhysXWaterSurface3D's),
// over a window around the camera. The water's grid is drawn from an orthographic projection along the sun, each
// vertex moved to where its sunlight lands after refracting through the surface (one reference depth down), so the
// map's brightness is how much light each spot gathers. Receivers (the ground, what floats) look the map up by
// projecting their world position onto the same light-space basis, like a shadow map.
//
// The surface here is the flow's (it slopes, steps and runs), plus the bodies' ripples (flowing_ripple.glsl) and the
// wind's waves (the FFT wind sea's slopes, a repeating tile), calmed as the water's material calms them. Two instances,
// added together: 0 the refracted light (R), 1 the flat surface along the sun, unrefracted: G whether a receiver's
// sunlight came through water, B the surface's height there (meters above the map's origin), so a receiver knows
// how deep under the water it is.

layout(set = 0, binding = 0, std140) uniform Params {
	vec4 sun_dir_ior; // xyz the sun's direction (unit, from the sun), w index of refraction
	vec4 light_right_ext; // xyz light-space right (unit), w the map's half extent (m)
	vec4 light_up_refdepth; // xyz light-space up (unit), w the reference depth (m along the refracted ray)
	vec4 origin; // xyz the map's center (world), w unused
	vec4 flow_grid; // xy world x, z of the flow grid's cell (0, 0) corner, z its cell size, w its cells a side
	vec4 ripple_window; // xy world x, z of the ripple window's corner, z its size (m; 0: no ripples), w its cell size
	vec4 wind; // x the wind tile's size (m; 0: no wind waves), y calm depth, z ripple_min_speed, w ripple_speed
	vec4 extra; // x wind_strength
};

// The flow: r surface height, g depth, b and a velocity (x, z).
layout(set = 0, binding = 1) uniform sampler2D state_tex;
// The bodies' ripples: r height (m).
layout(set = 0, binding = 2) uniform sampler2D ripple_tex;
// The wind sea's slope (xy: d/dx, d/dz), periodic over wind.x (repeat sampler).
layout(set = 0, binding = 3) uniform sampler2D wind_slope_tex;

layout(location = 0) in vec2 in_xz;

layout(location = 0) out vec2 v_xz;
layout(location = 1) flat out int v_mode;

vec4 flow_at(vec2 world_xz) {
	return textureLod(state_tex, (world_xz - flow_grid.xy) / (flow_grid.z * flow_grid.w), 0.0);
}

// The water's surface height at world_xz, blended between the wet cells only: a dry cell's r is its ground, and
// blending a bank into the water (or a step across it) tilts the surface steeply along every shore, which focused
// a bright line there and on the dry ground beyond it. y: 1 if any of the four cells is wet, else 0 (x is then the
// ground's height).
vec2 water_height(vec2 world_xz) {
	vec2 t = (world_xz - flow_grid.xy) / flow_grid.z - 0.5;
	vec2 f = fract(t);
	ivec2 c = ivec2(floor(t));
	int last = int(flow_grid.w) - 1;
	float sum = 0.0;
	float weight = 0.0;
	float any = 0.0;
	for (int k = 0; k < 4; k++) {
		ivec2 o = ivec2(k & 1, k >> 1);
		vec4 s = texelFetch(state_tex, clamp(c + o, ivec2(0), ivec2(last)), 0);
		float w = (o.x == 1 ? f.x : 1.0 - f.x) * (o.y == 1 ? f.y : 1.0 - f.y);
		any += w * s.r;
		w *= step(1e-3, s.g);
		sum += w * s.r;
		weight += w;
	}
	return weight > 1e-6 ? vec2(sum / weight, 1.0) : vec2(any, 0.0);
}

// A neighbor's surface height for a slope: where the neighbor is dry ground, the water's own (a one-sided slope),
// not the bank's.
float neighbor_height(vec2 world_xz, float own) {
	vec2 n = water_height(world_xz);
	return mix(own, n.x, n.y);
}

float ripple_at(vec2 world_xz) {
	vec2 uv = (world_xz - ripple_window.xy) / ripple_window.z;
	vec2 edge = min(uv, 1.0 - uv);
	return textureLod(ripple_tex, uv, 0.0).r * smoothstep(0.0, 0.1, min(edge.x, edge.y));
}

// The surface at world_xz: x its height above origin.y, y the water's depth, zw its slope (d/dx, d/dz). Each layer's
// slope at its own scale: the flow's and the ripples' across one of their cells (smaller steps across bilinear cells
// gave a slope that jumped at every cell's edge, and each jump focused the light into a straight line), the wind's
// exact, from its FFT (wind_slope_tex, as the water's material has it).
vec4 surface(vec2 world_xz) {
	vec4 s = flow_at(world_xz);
	float own = water_height(world_xz).x;
	float h = own - origin.y;
	float ef = flow_grid.z;
	vec2 slope = vec2(neighbor_height(world_xz + vec2(ef, 0.0), own) - neighbor_height(world_xz - vec2(ef, 0.0), own), neighbor_height(world_xz + vec2(0.0, ef), own) - neighbor_height(world_xz - vec2(0.0, ef), own)) / (2.0 * ef);
	if (ripple_window.z > 0.0) {
		float er = ripple_window.w;
		h += ripple_at(world_xz);
		slope += vec2(ripple_at(world_xz + vec2(er, 0.0)) - ripple_at(world_xz - vec2(er, 0.0)), ripple_at(world_xz + vec2(0.0, er)) - ripple_at(world_xz - vec2(0.0, er))) / (2.0 * er);
	}
	if (wind.x > 0.0) {
		// As the material: calm in the shallows, and where the current's ripples take over.
		float running = smoothstep(wind.z, max(wind.w, wind.z + 0.01), length(s.ba));
		float calm = smoothstep(0.0, wind.y, s.g) * (1.0 - 0.7 * running);
		slope += textureLod(wind_slope_tex, world_xz / wind.x + 0.5, 0.0).xy * extra.x * calm;
	}
	return vec4(h, s.g, slope);
}

void main() {
	vec2 xz = origin.xz + in_xz;
	vec4 sd = surface(xz);
	vec3 world = vec3(xz.x, origin.y + sd.x, xz.y);
	vec3 lin = normalize(sun_dir_ior.xyz);
	vec3 p = world;
	v_mode = gl_InstanceIndex;
	if (gl_InstanceIndex == 0) {
		vec3 n = normalize(vec3(-sd.z, 1.0, -sd.w));
		p = world + refract(lin, n, 1.0 / max(sun_dir_ior.w, 1.001)) * light_up_refdepth.w;
	}
	float half_extent = max(light_right_ext.w, 1e-3);
	v_xz = xz;
	gl_Position = vec4(dot(p - origin.xyz, light_right_ext.xyz) / half_extent, dot(p - origin.xyz, light_up_refdepth.xyz) / half_extent, 0.0, 1.0);
}

#[fragment]
#version 450

layout(set = 0, binding = 0, std140) uniform Params {
	vec4 sun_dir_ior;
	vec4 light_right_ext;
	vec4 light_up_refdepth;
	vec4 origin;
	vec4 flow_grid;
	vec4 ripple_window;
	vec4 wind;
	vec4 extra;
};

layout(set = 0, binding = 1) uniform sampler2D state_tex;
layout(set = 0, binding = 2) uniform sampler2D ripple_tex;
layout(set = 0, binding = 3) uniform sampler2D wind_slope_tex;

layout(location = 0) in vec2 v_xz;
layout(location = 1) flat in int v_mode;

layout(location = 0) out vec4 out_color;

// As in the vertex stage.
vec4 flow_at(vec2 world_xz) {
	return textureLod(state_tex, (world_xz - flow_grid.xy) / (flow_grid.z * flow_grid.w), 0.0);
}

// The water's surface height at world_xz, blended between the wet cells only: a dry cell's r is its ground, and
// blending a bank into the water (or a step across it) tilts the surface steeply along every shore, which focused
// a bright line there and on the dry ground beyond it. y: 1 if any of the four cells is wet, else 0 (x is then the
// ground's height).
vec2 water_height(vec2 world_xz) {
	vec2 t = (world_xz - flow_grid.xy) / flow_grid.z - 0.5;
	vec2 f = fract(t);
	ivec2 c = ivec2(floor(t));
	int last = int(flow_grid.w) - 1;
	float sum = 0.0;
	float weight = 0.0;
	float any = 0.0;
	for (int k = 0; k < 4; k++) {
		ivec2 o = ivec2(k & 1, k >> 1);
		vec4 s = texelFetch(state_tex, clamp(c + o, ivec2(0), ivec2(last)), 0);
		float w = (o.x == 1 ? f.x : 1.0 - f.x) * (o.y == 1 ? f.y : 1.0 - f.y);
		any += w * s.r;
		w *= step(1e-3, s.g);
		sum += w * s.r;
		weight += w;
	}
	return weight > 1e-6 ? vec2(sum / weight, 1.0) : vec2(any, 0.0);
}

// A neighbor's surface height for a slope: where the neighbor is dry ground, the water's own (a one-sided slope),
// not the bank's.
float neighbor_height(vec2 world_xz, float own) {
	vec2 n = water_height(world_xz);
	return mix(own, n.x, n.y);
}

float ripple_at(vec2 world_xz) {
	vec2 uv = (world_xz - ripple_window.xy) / ripple_window.z;
	vec2 edge = min(uv, 1.0 - uv);
	return textureLod(ripple_tex, uv, 0.0).r * smoothstep(0.0, 0.1, min(edge.x, edge.y));
}

// As in the vertex stage. The surface at world_xz: x its height above origin.y, y the water's depth, zw its slope (d/dx, d/dz). Each layer's
// slope at its own scale: the flow's and the ripples' across one of their cells (smaller steps across bilinear cells
// gave a slope that jumped at every cell's edge, and each jump focused the light into a straight line), the wind's
// exact, from its FFT (wind_slope_tex, as the water's material has it).
vec4 surface(vec2 world_xz) {
	vec4 s = flow_at(world_xz);
	float own = water_height(world_xz).x;
	float h = own - origin.y;
	float ef = flow_grid.z;
	vec2 slope = vec2(neighbor_height(world_xz + vec2(ef, 0.0), own) - neighbor_height(world_xz - vec2(ef, 0.0), own), neighbor_height(world_xz + vec2(0.0, ef), own) - neighbor_height(world_xz - vec2(0.0, ef), own)) / (2.0 * ef);
	if (ripple_window.z > 0.0) {
		float er = ripple_window.w;
		h += ripple_at(world_xz);
		slope += vec2(ripple_at(world_xz + vec2(er, 0.0)) - ripple_at(world_xz - vec2(er, 0.0)), ripple_at(world_xz + vec2(0.0, er)) - ripple_at(world_xz - vec2(0.0, er))) / (2.0 * er);
	}
	if (wind.x > 0.0) {
		// As the material: calm in the shallows, and where the current's ripples take over.
		float running = smoothstep(wind.z, max(wind.w, wind.z + 0.01), length(s.ba));
		float calm = smoothstep(0.0, wind.y, s.g) * (1.0 - 0.7 * running);
		slope += textureLod(wind_slope_tex, world_xz / wind.x + 0.5, 0.0).xy * extra.x * calm;
	}
	return vec4(h, s.g, slope);
}

void main() {
	vec4 sd = surface(v_xz);
	// Light only comes through water (fading in over the first 2 cm).
	float wet = smoothstep(0.0, 0.02, sd.y);
	if (v_mode == 1) {
		out_color = vec4(0.0, wet, wet * sd.x, 0.0);
		return;
	}
	// Where this pixel's light lands, worked out again per pixel (smoother than between the vertices), and how much
	// the refraction gathered it: the water's area here over the area its light lands on, both as seen along the sun
	// (water_caustics_map.glsl's measure).
	vec3 n = normalize(vec3(-sd.z, 1.0, -sd.w));
	vec3 lin = normalize(sun_dir_ior.xyz);
	vec3 world = vec3(v_xz.x, origin.y + sd.x, v_xz.y);
	vec3 p = world + refract(lin, n, 1.0 / max(sun_dir_ior.w, 1.001)) * light_up_refdepth.w - origin.xyz;
	vec2 landed = vec2(dot(p, light_right_ext.xyz), dot(p, light_up_refdepth.xyz));
	vec2 src_dx = dFdx(v_xz);
	vec2 src_dy = dFdy(v_xz);
	vec2 dst_dx = dFdx(landed);
	vec2 dst_dy = dFdy(landed);
	float source_area = abs(src_dx.x * src_dy.y - src_dx.y * src_dy.x);
	float landed_area = abs(dst_dx.x * dst_dy.y - dst_dx.y * dst_dy.x);
	float flat_projection_area = abs(light_right_ext.x * light_up_refdepth.z - light_right_ext.z * light_up_refdepth.x);
	float concentration = flat_projection_area * source_area / max(landed_area, 1e-9);
	float focused = max(concentration - 1.0, 0.0);
	float incidence = max(dot(-lin, n), 0.0);
	out_color = vec4(incidence * focused / (focused + 8.0) * wet, 0.0, 0.0, 0.0);
}
