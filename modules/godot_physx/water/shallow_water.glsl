#[compute]
#version 450

// PhysXFlowingWater3D's solver: water flowing over terrain on a square grid of cells, the shallow water equations as
// Chentanez and Mueller solve them (Real-Time Eulerian Water Simulation Using a Restricted Tall Cell Grid's height
// field, SCA 2010), with the outflow limit of the virtual-pipes model (Mei, Decaudin and Hu 2007). Each cell holds a
// depth of water over its ground; each face between two cells a velocity (a staggered grid: a cell owns the velocity
// on its +x face and on its +z face). Per sub-step:
//   pass 0 (velocities): each face's velocity is carried along by the flow (conserving momentum, from the previous
//     sub-step's velocities), sped up by the slope of the water's surface across the face, slowed by the bed's
//     friction; a face out of a dry cell, or up into ground above the water, carries nothing.
//   pass 1 (flows): each face's flow is its velocity times the depth of the cell it comes out of; if a cell's
//     outflows would take more water than it holds this sub-step, they're all scaled down to take exactly what it
//     holds.
//   pass 2 (depths): each cell's depth changes by its inflows minus its outflows; water sources and drains, the
//     grid's edges, and the cell's velocity for the material and the CPU.
// Once per step, after the sub-steps:
//   pass 3 (foam): the foam is carried along by the water (semi-Lagrangian, from foam_tex into foam_tmp), fades, and
//     forms where the water churns: where its velocity changes fast from cell to cell (shear, currents meeting or
//     parting, the water speeding up over a drop or piling up below one).
//   pass 4 (foam copy): foam_tmp back into foam_tex, which the material samples.
// Water is never made or lost (outside sources, drains and the edges) and a depth never goes below zero, whatever the
// ground does: a change to the ground keeps each cell's depth, so ground raised under water lifts that water, which
// then flows off it. The ground can change at any time (bed_tex is written from the CPU).

layout(local_size_x = 8, local_size_y = 8) in;

layout(set = 0, binding = 0, std140) uniform Params {
	vec4 step_params; // dt (s, one sub-step), gravity (m/s2), cell size (m), the velocities' damping per sub-step (0-1)
	vec4 limits; // the deepest water a flow carries (m, keeps a sub-step stable), the edge's water level (m), the fill level (m, or very low), the least depth (m) of wet water
	vec4 friction; // x: the bed's friction coefficient (drag = x * speed^2 / depth), y: wet ground's drying factor per sub-step
	vec4 foam; // x: the whole step (s), y: the foam's fading factor per step, z: how fast churning water foams (1/s)
	ivec4 counts; // grid cells a side, edge mode (0 wall, 1 water level, 2 open), sources
};

layout(push_constant, std430) uniform Push {
	ivec4 pass; // x: 0 velocities, 1 flows, 2 depths, 3 foam, 4 foam copy
};

// r: ground height (m, world).
layout(set = 0, binding = 1, r32f) uniform restrict readonly image2D bed_tex;
// r: water surface height (ground + depth, m), g: depth (m), b, a: velocity along x and z (m/s). Sampled by the
// water's material too.
layout(set = 0, binding = 2, rgba32f) uniform restrict image2D state_tex;
// Outflows (m3/s) to the -x, +x, -z and +z neighbor.
layout(set = 0, binding = 3, rgba32f) uniform restrict image2D flow_tex;
// Sources and drains: center (cells), radius (cells), depth added per second (m/s, negative drains).
layout(set = 0, binding = 4, std430) restrict readonly buffer Sources {
	vec4 sources[];
};
// For the CPU (sample_height() and friends): per cell the depth, and the velocity as two halves.
layout(set = 0, binding = 5, std430) restrict writeonly buffer Readback {
	uvec2 readback[];
};
// Face velocities (m/s): r on the cell's +x face, g on its +z face. Pass 0 reads the previous sub-step's (in) and
// writes this one's (out); passes 1 and 2 read out.
layout(set = 0, binding = 6, rg32f) uniform restrict readonly image2D velocity_in;
layout(set = 0, binding = 7, rg32f) uniform restrict image2D velocity_out;
// How wet the ground is (0..1, for the water's material): 1 under water, drying by friction.y a sub-step after.
layout(set = 0, binding = 8, r32f) uniform restrict image2D wet_tex;
// Foam on the water (0..1, for the material), and the scratch pass 3 writes it into.
layout(set = 0, binding = 9, r32f) uniform restrict image2D foam_tex;
layout(set = 0, binding = 10, r32f) uniform restrict image2D foam_tmp;

bool inside(ivec2 c, int n) {
	return c.x >= 0 && c.y >= 0 && c.x < n && c.y < n;
}

float depth_at(ivec2 c, int n) {
	return inside(c, n) ? imageLoad(state_tex, c).g : 0.0;
}

// A face's previous velocity along p_axis: the face on cell c's + side (zero past the grid).
float velocity_at(ivec2 c, int p_axis, int n) {
	return inside(c, n) ? imageLoad(velocity_in, c)[p_axis] : 0.0;
}

// The discharge (m2/s) through the + face of cell c along e: its velocity times the depth of the cell it comes from.
float discharge(ivec2 c, ivec2 e, int p_axis, int n) {
	float u = velocity_at(c, p_axis, n);
	return u * (u > 0.0 ? depth_at(c, n) : depth_at(c + e, n));
}

// The velocity across the face between cell c and the next cell along p_axis (0 x, 1 z).
float face_velocity(ivec2 c, int p_axis, int n) {
	float dt = step_params.x;
	float g = step_params.y;
	float dx = step_params.z;
	float wet = limits.w;
	ivec2 e = p_axis == 0 ? ivec2(1, 0) : ivec2(0, 1);
	ivec2 t = ivec2(e.y, e.x); // across
	ivec2 nc = c + e;
	if (!inside(nc, n)) {
		return 0.0; // the grid's edge: a wall
	}
	float depth = imageLoad(state_tex, c).g;
	float ndepth = imageLoad(state_tex, nc).g;
	float u = velocity_at(c, p_axis, n);

	// Carried along by the flow, conserving momentum (Stelling and Duinmeijer 2003, A staggered conservative scheme
	// for every Froude number in rapidly varied shallow water flows): through each of the two cells either side, the
	// mean discharge carries the velocity of the face upstream of it in. Water flowing into a cell brings its speed
	// with it, so it runs out over dry ground as fast as it should (a dam break's front at 2 sqrt(g h)).
	float face_depth = 0.5 * (depth + ndepth);
	if (face_depth > wet) {
		float u_back = velocity_at(c - e, p_axis, n);
		float u_ahead = velocity_at(nc, p_axis, n);
		float q_mid = discharge(c, e, p_axis, n);
		float q_here = 0.5 * (discharge(c - e, e, p_axis, n) + q_mid); // through cell c
		float q_next = 0.5 * (q_mid + discharge(nc, e, p_axis, n)); // through the next cell
		float u_here = q_here > 0.0 ? u_back : u;
		float u_next = q_next > 0.0 ? u : u_ahead;
		float along = ((q_next * u_next - q_here * u_here) - u * (q_next - q_here)) / (face_depth * dx);
		// Across the flow: upwind, by the mean of the four faces across this one.
		float w = 0.25 * (velocity_at(c, 1 - p_axis, n) + velocity_at(nc, 1 - p_axis, n) + velocity_at(c - t, 1 - p_axis, n) + velocity_at(nc - t, 1 - p_axis, n));
		float across = w > 0.0 ? (u - velocity_at(c - t, p_axis, n)) : (velocity_at(c + t, p_axis, n) - u);
		u -= dt * (along + w * across / dx);
	}

	float bed = imageLoad(bed_tex, c).r;
	float nbed = imageLoad(bed_tex, nc).r;
	float surface = bed + depth;
	float nsurface = nbed + ndepth;
	u -= dt * g * (nsurface - surface) / dx;
	// Nothing flows out of a dry cell, or up into ground above the water it would come from.
	if ((u > 0.0 && (depth < wet || nbed >= surface)) || (u < 0.0 && (ndepth < wet || bed >= nsurface))) {
		return 0.0;
	}
	// The bed's friction (quadratic, as in Manning's or Chezy's law), implicit so it can't reverse the flow; the
	// damping that calms still water; and at most half a cell a sub-step.
	float up_depth = max(u > 0.0 ? depth : ndepth, wet);
	u /= 1.0 + dt * friction.x * abs(u) / up_depth;
	u *= step_params.w;
	float u_max = 0.5 * dx / dt;
	return clamp(u, -u_max, u_max);
}

void velocities(ivec2 c, int n) {
	imageStore(velocity_out, c, vec4(face_velocity(c, 0, n), face_velocity(c, 1, n), 0.0, 0.0));
}

void flows(ivec2 c, int n) {
	float dt = step_params.x;
	float dx = step_params.z;
	float depth = imageLoad(state_tex, c).g;
	// The four faces' velocities, pointing out of this cell: -x and -z are the neighbors' faces.
	vec2 own = imageLoad(velocity_out, c).rg;
	float u_left = c.x > 0 ? imageLoad(velocity_out, c + ivec2(-1, 0)).r : 0.0;
	float u_back = c.y > 0 ? imageLoad(velocity_out, c + ivec2(0, -1)).g : 0.0;
	vec4 out_velocity = max(vec4(-u_left, own.r, -u_back, own.g), vec4(0.0));
	// Through a face of the cell's width, as deep as the water it comes from.
	vec4 f = out_velocity * min(depth, limits.x) * dx;
	float out_volume = (f.x + f.y + f.z + f.w) * dt;
	float held = depth * dx * dx;
	if (out_volume > held) {
		f *= held / max(out_volume, 1e-20);
	}
	imageStore(flow_tex, c, f);
}

void depths(ivec2 c, int n) {
	float dt = step_params.x;
	float dx = step_params.z;
	float bed = imageLoad(bed_tex, c).r;
	vec4 s = imageLoad(state_tex, c);
	vec4 f = imageLoad(flow_tex, c);
	// Inflows: each neighbor's outflow toward this cell (none past the grid).
	float in_left = c.x > 0 ? imageLoad(flow_tex, c + ivec2(-1, 0)).y : 0.0;
	float in_right = c.x < n - 1 ? imageLoad(flow_tex, c + ivec2(1, 0)).x : 0.0;
	float in_back = c.y > 0 ? imageLoad(flow_tex, c + ivec2(0, -1)).w : 0.0;
	float in_front = c.y < n - 1 ? imageLoad(flow_tex, c + ivec2(0, 1)).z : 0.0;
	float old_depth = s.g;
	float depth = old_depth + dt * (in_left + in_right + in_back + in_front - (f.x + f.y + f.z + f.w)) / (dx * dx);
	for (int i = 0; i < counts.z; i++) {
		vec4 src = sources[i];
		if (distance(vec2(c) + 0.5, src.xy) < src.z) {
			depth += dt * src.w;
		}
	}
	// A film too thin to move (under limits.w) soaks into the ground as it dries: left standing, it would stay on the
	// slope it ran down for good, and the next water over it would tip one cell after another over limits.w, wetting
	// the whole slope at once, far ahead of that water.
	if (depth <= limits.w) {
		depth *= friction.y;
	}
	depth = max(depth, limits.z - bed);
	bool edge = c.x == 0 || c.y == 0 || c.x == n - 1 || c.y == n - 1;
	if (edge && counts.y == 1) {
		depth = limits.y - bed;
	} else if (edge && counts.y == 2) {
		depth = 0.0;
	}
	depth = max(depth, 0.0);
	// The cell's velocity: the mean of its two faces along each axis.
	vec2 own = imageLoad(velocity_out, c).rg;
	float u_left = c.x > 0 ? imageLoad(velocity_out, c + ivec2(-1, 0)).r : 0.0;
	float u_back = c.y > 0 ? imageLoad(velocity_out, c + ivec2(0, -1)).g : 0.0;
	vec2 v = depth > limits.w ? 0.5 * vec2(u_left + own.r, u_back + own.g) : vec2(0.0);
	imageStore(state_tex, c, vec4(bed + depth, depth, v));
	float wet = depth > limits.w ? 1.0 : imageLoad(wet_tex, c).r * friction.y;
	imageStore(wet_tex, c, vec4(wet));
	readback[c.y * n + c.x] = uvec2(floatBitsToUint(depth), packHalf2x16(v));
}

// The foam at a point in cells (cell centers at whole numbers), bilinear; none past the grid.
float foam_sample(vec2 p, int n) {
	ivec2 i = ivec2(floor(p));
	vec2 f = p - vec2(i);
	float a = inside(i, n) ? imageLoad(foam_tex, i).r : 0.0;
	float b = inside(i + ivec2(1, 0), n) ? imageLoad(foam_tex, i + ivec2(1, 0)).r : 0.0;
	float c = inside(i + ivec2(0, 1), n) ? imageLoad(foam_tex, i + ivec2(0, 1)).r : 0.0;
	float d = inside(i + ivec2(1, 1), n) ? imageLoad(foam_tex, i + ivec2(1, 1)).r : 0.0;
	return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}

// A neighbor's velocity for the gradient: a dry one (or one past the grid) counts as this cell's, so a bank isn't
// taken for shear.
vec2 wet_velocity(ivec2 c, vec2 own, int n) {
	if (!inside(c, n)) {
		return own;
	}
	vec4 s = imageLoad(state_tex, c);
	return s.g > limits.w ? s.ba : own;
}

void foam_step(ivec2 c, int n) {
	float dx = step_params.z;
	vec4 s = imageLoad(state_tex, c);
	if (s.g <= limits.w) {
		imageStore(foam_tmp, c, vec4(0.0));
		return;
	}
	vec2 v = s.ba;
	float carried = foam_sample(vec2(c) - v * foam.x / dx, n) * foam.y;
	// How fast the velocity changes across the water (1/s): shear, and currents meeting or parting.
	vec2 ddx = (wet_velocity(c + ivec2(1, 0), v, n) - wet_velocity(c - ivec2(1, 0), v, n)) / (2.0 * dx);
	vec2 ddz = (wet_velocity(c + ivec2(0, 1), v, n) - wet_velocity(c - ivec2(0, 1), v, n)) / (2.0 * dx);
	// (Not where it's just fast: a smooth chute down a valley runs faster than its own waves and stays glassy.)
	float churn = smoothstep(1.0, 3.5, sqrt(dot(ddx, ddx) + dot(ddz, ddz)));
	float made = foam.z * foam.x * churn;
	imageStore(foam_tmp, c, vec4(min(carried + made, 1.0)));
}

void main() {
	ivec2 c = ivec2(gl_GlobalInvocationID.xy);
	int n = counts.x;
	if (!inside(c, n)) {
		return;
	}
	if (pass.x == 0) {
		velocities(c, n);
	} else if (pass.x == 1) {
		flows(c, n);
	} else if (pass.x == 2) {
		depths(c, n);
	} else if (pass.x == 3) {
		foam_step(c, n);
	} else {
		imageStore(foam_tex, c, imageLoad(foam_tmp, c));
	}
}
