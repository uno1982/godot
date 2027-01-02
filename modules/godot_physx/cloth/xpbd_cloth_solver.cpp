/**************************************************************************/
/*  xpbd_cloth_solver.cpp                                                 */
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

#include "xpbd_cloth_solver.h"

#include "core/templates/hash_map.h"

void XPBDClothSolver::clear() {
	rest_positions.clear();
	positions.clear();
	prev.clear();
	velocities.clear();
	inv_mass.clear();
	base_inv_mass.clear();
	pinned.clear();
	pin_target.clear();
	pin_from.clear();
	contact.clear();
	contact_point.clear();
	contact_normal.clear();
	contact_body.clear();
	contact_bodies.clear();
	contact_surface_friction.clear();
	contact_surface_bounce.clear();
	constraints.clear();
	constraint_kinds.clear();
	tetrahedra.clear();
	edge_stiffness.clear();
	indices.clear();
	cols = 0;
	rows = 0;
	rest_volume = 0.0f;
	applied_rest_scale = 1.0f;
}

// Signed enclosed volume of the closed triangle mesh via the divergence
// theorem: V = (1/6) sum over tris of x_a . (x_b x x_c), in the mesh's own
// winding. Origin-independent for a watertight mesh; the centroid offset just
// keeps the numbers small when the body sits far from the world origin.
float XPBDClothSolver::_mesh_volume(const LocalVector<Vector3> &p_pos) const {
	if (p_pos.is_empty() || indices.size() < 3) {
		return 0.0f;
	}
	Vector3 ref;
	for (uint32_t i = 0; i < p_pos.size(); i++) {
		ref += p_pos[i];
	}
	ref /= (float)p_pos.size();
	double v = 0.0;
	for (uint32_t t = 0; t + 2 < indices.size(); t += 3) {
		const Vector3 a = p_pos[indices[t]] - ref;
		const Vector3 b = p_pos[indices[t + 1]] - ref;
		const Vector3 c = p_pos[indices[t + 2]] - ref;
		v += (double)a.dot(b.cross(c));
	}
	return (float)(v / 6.0);
}

float XPBDClothSolver::rest_surface_area() const {
	double area = 0.0;
	for (uint32_t t = 0; t + 2 < indices.size(); t += 3) {
		const Vector3 &a = rest_positions[indices[t]];
		const Vector3 &b = rest_positions[indices[t + 1]];
		const Vector3 &c = rest_positions[indices[t + 2]];
		area += 0.5 * (double)(b - a).cross(c - a).length();
	}
	return (float)area;
}

void XPBDClothSolver::set_total_mass(float p_mass) {
	double total = 0.0;
	for (const float w : base_inv_mass) {
		if (w > 0.0f) {
			total += 1.0 / w;
		}
	}
	if (total <= 0.0 || p_mass <= 0.0f) {
		return;
	}
	const float scale = (float)(total / p_mass);
	for (uint32_t i = 0; i < base_inv_mass.size(); i++) {
		base_inv_mass[i] *= scale;
		inv_mass[i] *= scale; // a pinned vertex stays at 0
	}
}

float XPBDClothSolver::_compliance_of(ConstraintKind p_kind) const {
	switch (p_kind) {
		case KIND_SHEAR:
			return settings.shear_compliance;
		case KIND_BEND:
			return settings.bend_compliance;
		default:
			return settings.stretch_compliance;
	}
}

void XPBDClothSolver::update_compliances() {
	if (is_solid()) {
		for (uint32_t i = 0; i < constraints.size(); i++) {
			constraints[i].compliance = 1.0f / (edge_stiffness[i] * MAX(settings.youngs_modulus, 1.0f));
		}
		return;
	}
	for (uint32_t i = 0; i < constraints.size(); i++) {
		constraints[i].compliance = _compliance_of(constraint_kinds[i]);
	}
}

void XPBDClothSolver::set_rest_length_scale(float p_scale) {
	if (p_scale <= 0.0f || Math::is_equal_approx(p_scale, applied_rest_scale)) {
		return;
	}
	const float rel = p_scale / applied_rest_scale;
	for (uint32_t i = 0; i < constraints.size(); i++) {
		constraints[i].rest *= rel;
	}
	for (Tetrahedron &tetrahedron : tetrahedra) {
		tetrahedron.rest *= rel * rel * rel;
	}
	applied_rest_scale = p_scale;
}

void XPBDClothSolver::_add_constraint(int p_a, int p_b, ConstraintKind p_kind) {
	DistanceConstraint c;
	c.a = p_a;
	c.b = p_b;
	c.rest = (rest_positions[p_a] - rest_positions[p_b]).length();
	c.compliance = _compliance_of(p_kind);
	constraints.push_back(c);
	constraint_kinds.push_back(p_kind);
}

void XPBDClothSolver::build_grid(int p_cols, int p_rows, const Vector2 &p_size) {
	clear();
	cols = MAX(p_cols, 2);
	rows = MAX(p_rows, 2);
	const int n = cols * rows;
	rest_positions.resize(n);

	const float dx = p_size.x / (float)(cols - 1);
	const float dy = p_size.y / (float)(rows - 1);
	thickness = 0.5f * MIN(dx, dy);
	for (int y = 0; y < rows; y++) {
		for (int x = 0; x < cols; x++) {
			rest_positions[y * cols + x] = Vector3(-0.5f * p_size.x + x * dx, 0.5f * p_size.y - y * dy, 0.0f);
		}
	}

	// Triangle mesh (two per quad).
	for (int y = 0; y < rows - 1; y++) {
		for (int x = 0; x < cols - 1; x++) {
			const int a = y * cols + x;
			const int b = a + 1;
			const int c = a + cols;
			const int d = c + 1;
			indices.push_back(a);
			indices.push_back(c);
			indices.push_back(b);
			indices.push_back(b);
			indices.push_back(c);
			indices.push_back(d);
		}
	}

	for (int y = 0; y < rows; y++) {
		for (int x = 0; x < cols; x++) {
			const int i = y * cols + x;
			if (x + 1 < cols) {
				_add_constraint(i, i + 1, KIND_STRETCH); // structural, horizontal
			}
			if (y + 1 < rows) {
				_add_constraint(i, i + cols, KIND_STRETCH); // structural, vertical
			}
			if (x + 1 < cols && y + 1 < rows) {
				_add_constraint(i, i + cols + 1, KIND_SHEAR); // diagonal
				_add_constraint(i + 1, i + cols, KIND_SHEAR); // anti-diagonal
			}
			if (x + 2 < cols) {
				_add_constraint(i, i + 2, KIND_BEND); // bending, horizontal
			}
			if (y + 2 < rows) {
				_add_constraint(i, i + 2 * cols, KIND_BEND); // bending, vertical
			}
		}
	}

	_finalize();
}

void XPBDClothSolver::build_mesh(const PackedVector3Array &p_positions, const PackedInt32Array &p_indices) {
	clear();
	const int n = p_positions.size();
	if (n < 3 || p_indices.size() < 3) {
		return;
	}
	rest_positions.resize(n);
	for (int i = 0; i < n; i++) {
		rest_positions[i] = p_positions[i];
	}
	indices.resize(p_indices.size());
	float min_edge = 1.0e20f;
	for (int i = 0; i < (int)p_indices.size(); i++) {
		indices[i] = p_indices[i];
	}

	// Unique edges -> structural constraints; edge -> the two opposite vertices
	// of its adjacent triangles -> bending constraints.
	HashMap<uint64_t, int> edge_other; // packed (min,max) -> opposite vertex of the first tri seen
	HashMap<uint64_t, int> edge_face; // packed (min,max) -> first index of that triangle
	auto key = [](int a, int b) -> uint64_t {
		const uint32_t lo = MIN(a, b);
		const uint32_t hi = MAX(a, b);
		return ((uint64_t)hi << 32) | lo;
	};
	HashMap<uint64_t, bool> have_structural;
	for (int t = 0; t + 2 < (int)indices.size(); t += 3) {
		const int v[3] = { indices[t], indices[t + 1], indices[t + 2] };
		for (int e = 0; e < 3; e++) {
			const int a = v[e];
			const int b = v[(e + 1) % 3];
			const int opp = v[(e + 2) % 3];
			const uint64_t k = key(a, b);
			min_edge = MIN(min_edge, (float)(rest_positions[a] - rest_positions[b]).length());
			if (!have_structural.has(k)) {
				have_structural[k] = true;
				_add_constraint(a, b, KIND_STRETCH);
			}
			HashMap<uint64_t, int>::Iterator it = edge_other.find(k);
			if (it == edge_other.end()) {
				edge_other[k] = opp;
				edge_face[k] = t;
			} else if (it->value != opp) {
				if (settings.bending) {
					_add_constraint(it->value, opp, KIND_BEND);
				}
				if (settings.quad_shear) {
					// Jolt's test: the faces within 8 degrees of one plane, the diagonals within 8 degrees of square.
					const int f0 = edge_face[k];
					const Vector3 &p0 = rest_positions[indices[f0]];
					const Vector3 n0 = (rest_positions[indices[f0 + 2]] - p0).cross(rest_positions[indices[f0 + 1]] - p0);
					const Vector3 &q0 = rest_positions[v[0]];
					const Vector3 n1 = (rest_positions[v[2]] - q0).cross(rest_positions[v[1]] - q0);
					const float sin_tol = Math::sin(Math::deg_to_rad(8.0f));
					const float cos_tol = Math::cos(Math::deg_to_rad(8.0f));
					const float n_dot = n0.dot(n1);
					if (n_dot > 0.0f && n_dot * n_dot > cos_tol * cos_tol * n0.length_squared() * n1.length_squared()) {
						const Vector3 &corner = rest_positions[MIN(a, b)];
						const Vector3 d0 = rest_positions[it->value] - corner;
						const Vector3 d1 = rest_positions[opp] - corner;
						const float d_dot = d0.dot(d1);
						if (d_dot * d_dot < sin_tol * sin_tol * d0.length_squared() * d1.length_squared()) {
							_add_constraint(it->value, opp, KIND_STRETCH);
						}
					}
				}
			}
		}
	}
	thickness = 0.5f * (min_edge < 1.0e19f ? min_edge : 0.02f);
	_finalize();
}

void XPBDClothSolver::build_solid(const PackedVector3Array &p_positions, const PackedInt32Array &p_indices, const PackedInt32Array &p_tetrahedra) {
	clear();
	const int n = p_positions.size();
	if (n < 4 || p_indices.size() < 12 || p_tetrahedra.size() < 4) {
		return;
	}
	rest_positions.resize(n);
	for (int i = 0; i < n; i++) {
		rest_positions[i] = p_positions[i];
	}
	indices.resize(p_indices.size());
	for (int i = 0; i < (int)p_indices.size(); i++) {
		indices[i] = p_indices[i];
	}

	HashMap<uint64_t, uint32_t> edges; // packed (min,max) -> its constraint
	auto edge = [&](int p_a, int p_b) -> uint32_t {
		const uint64_t key = ((uint64_t)MAX(p_a, p_b) << 32) | (uint32_t)MIN(p_a, p_b);
		const HashMap<uint64_t, uint32_t>::ConstIterator found = edges.find(key);
		if (found) {
			return found->value;
		}
		const uint32_t index = constraints.size();
		edges[key] = index;
		_add_constraint(p_a, p_b, KIND_STRETCH);
		edge_stiffness.push_back(0.0f);
		return index;
	};

	LocalVector<float> mass; // for a density of 1
	mass.resize(n);
	for (int i = 0; i < n; i++) {
		mass[i] = 0.0f;
	}
	float total_volume = 0.0f;
	for (int t = 0; t + 3 < (int)p_tetrahedra.size(); t += 4) {
		Tetrahedron tetrahedron;
		for (int k = 0; k < 4; k++) {
			tetrahedron.v[k] = p_tetrahedra[t + k];
		}
		const Vector3 &o = rest_positions[tetrahedron.v[0]];
		tetrahedron.rest = (rest_positions[tetrahedron.v[1]] - o).cross(rest_positions[tetrahedron.v[2]] - o).dot(rest_positions[tetrahedron.v[3]] - o);
		if (tetrahedron.rest < 0.0f) {
			SWAP(tetrahedron.v[2], tetrahedron.v[3]);
			tetrahedron.rest = -tetrahedron.rest;
		}
		if (tetrahedron.rest < 1.0e-12f) {
			continue; // flat
		}
		const float volume = tetrahedron.rest / 6.0f;
		total_volume += volume;
		for (int a = 0; a < 4; a++) {
			mass[tetrahedron.v[a]] += volume * 0.25f;
			for (int b = a + 1; b < 4; b++) {
				// Springs along the six edges that stretch as hard as the material would: sum(k L^2 cos^4) = E V.
				const uint32_t c = edge(tetrahedron.v[a], tetrahedron.v[b]);
				edge_stiffness[c] += volume / (1.2f * MAX(constraints[c].rest * constraints[c].rest, 1.0e-10f));
			}
		}
		tetrahedra.push_back(tetrahedron);
	}
	if (tetrahedra.is_empty()) {
		clear();
		return;
	}
	// A surface vertex or edge that only flat tetrahedra had still needs holding.
	const float mean_volume = total_volume / (float)tetrahedra.size();
	float min_edge = 1.0e20f;
	for (uint32_t t = 0; t + 2 < indices.size(); t += 3) {
		for (int e = 0; e < 3; e++) {
			const uint32_t c = edge(indices[t + e], indices[t + (e + 1) % 3]);
			min_edge = MIN(min_edge, constraints[c].rest);
			if (edge_stiffness[c] == 0.0f) {
				edge_stiffness[c] = mean_volume / (1.2f * MAX(constraints[c].rest * constraints[c].rest, 1.0e-10f));
			}
		}
	}
	thickness = 0.5f * min_edge;
	_finalize();
	const float min_mass = 0.1f * total_volume / (float)n;
	for (int i = 0; i < n; i++) {
		base_inv_mass[i] = 1.0f / MAX(mass[i], min_mass);
		inv_mass[i] = base_inv_mass[i];
	}
	update_compliances();
}

void XPBDClothSolver::_finalize() {
	const int n = rest_positions.size();
	positions.resize(n);
	prev.resize(n);
	velocities.resize(n);
	inv_mass.resize(n);
	base_inv_mass.resize(n);
	pinned.resize(n);
	pin_target.resize(n);
	pin_from.resize(n);
	contact.resize(n);
	contact_point.resize(n);
	contact_normal.resize(n);
	contact_body.resize(n);
	contact_surface_friction.resize(n);
	contact_surface_bounce.resize(n);
	for (int i = 0; i < n; i++) {
		contact[i] = 0;
	}

	// Vertex mass from the surrounding triangle area * areal density.
	LocalVector<float> mass;
	mass.resize(n);
	for (int i = 0; i < n; i++) {
		mass[i] = 0.0f;
		velocities[i] = Vector3();
		pinned[i] = 0;
		pin_target[i] = Vector3(NAN, NAN, NAN);
	}
	for (int t = 0; t + 2 < (int)indices.size(); t += 3) {
		const int a = indices[t];
		const int b = indices[t + 1];
		const int c = indices[t + 2];
		const float area = 0.5f * (rest_positions[b] - rest_positions[a]).cross(rest_positions[c] - rest_positions[a]).length();
		const float m = area * settings.density / 3.0f;
		mass[a] += m;
		mass[b] += m;
		mass[c] += m;
	}
	for (int i = 0; i < n; i++) {
		const float m = MAX(mass[i], 1.0e-6f);
		base_inv_mass[i] = 1.0f / m;
		inv_mass[i] = base_inv_mass[i];
	}

	rest_volume = _mesh_volume(rest_positions);
}

// One global XPBD volume constraint: C = V(x) - pressure * rest_volume, with the
// per-vertex gradient dV/dx_i accumulated from the incident triangles. Keeps a
// closed soft body from pancaking under gravity and lets pressure > 1 inflate it.
void XPBDClothSolver::_apply_gas_pressure(float p_sdt) {
	if (settings.gas_pressure <= 0.0f || indices.size() < 3) {
		return;
	}
	double six_volume = 0.0;
	for (uint32_t t = 0; t + 2 < indices.size(); t += 3) {
		six_volume += (double)positions[indices[t]].dot(positions[indices[t + 1]].cross(positions[indices[t + 2]]));
	}
	if (Math::abs(six_volume) < 1.0e-9) {
		return;
	}
	// p = n R T / V, impulse = p * A * dt along the face normal. The sign of the volume follows the winding, so the
	// push points out either way.
	const float coefficient = (float)(settings.gas_pressure * p_sdt / six_volume);
	for (uint32_t t = 0; t + 2 < indices.size(); t += 3) {
		const int a = indices[t];
		const int b = indices[t + 1];
		const int c = indices[t + 2];
		const Vector3 impulse = (positions[b] - positions[a]).cross(positions[c] - positions[a]) * coefficient;
		velocities[a] += impulse * inv_mass[a];
		velocities[b] += impulse * inv_mass[b];
		velocities[c] += impulse * inv_mass[c];
	}
}

// The springs of a solid body, with XPBD's Rayleigh damping (Macklin et al. 2016): it resists the part of the motion that
// changes an edge's length, so a body that only falls or rolls isn't slowed.
void XPBDClothSolver::_solve_solid_edges(float p_sdt) {
	const float gamma = settings.internal_damping / p_sdt;
	for (const DistanceConstraint &c : constraints) {
		const float wa = inv_mass[c.a];
		const float wb = inv_mass[c.b];
		const float w = wa + wb;
		if (w == 0.0f) {
			continue;
		}
		Vector3 d = positions[c.a] - positions[c.b];
		const float len = d.length();
		if (len < 1.0e-9f) {
			continue;
		}
		d /= len;
		const float moved = (float)d.dot((positions[c.a] - prev[c.a]) - (positions[c.b] - prev[c.b]));
		const float dlambda = (c.rest - len - gamma * moved) / ((1.0f + gamma) * w + c.compliance / (p_sdt * p_sdt));
		positions[c.a] += d * (dlambda * wa);
		positions[c.b] -= d * (dlambda * wb);
	}
}

// Each tetrahedron keeps its signed volume, so one pushed inside out comes back.
void XPBDClothSolver::_solve_tetrahedra(float p_sdt) {
	// Energy K / 2 * (V - V0)^2 / V0, written for 6 V: compliance = 36 V0 / K = 6 * (6 V0) / K.
	const float compliance_scale = 6.0f / (MAX(settings.bulk_modulus, 1.0f) * p_sdt * p_sdt);
	const float gamma = settings.internal_damping / p_sdt;
	for (const Tetrahedron &t : tetrahedra) {
		const Vector3 &o = positions[t.v[0]];
		const Vector3 a = positions[t.v[1]] - o;
		const Vector3 b = positions[t.v[2]] - o;
		const Vector3 c = positions[t.v[3]] - o;
		const Vector3 ga = b.cross(c);
		const Vector3 gb = c.cross(a);
		const Vector3 gc = a.cross(b);
		const Vector3 go = -(ga + gb + gc);
		const float wo = inv_mass[t.v[0]];
		const float wa = inv_mass[t.v[1]];
		const float wb = inv_mass[t.v[2]];
		const float wc = inv_mass[t.v[3]];
		const float w = wo * go.length_squared() + wa * ga.length_squared() + wb * gb.length_squared() + wc * gc.length_squared();
		if (w <= 0.0f) {
			continue;
		}
		const float moved = (float)(go.dot(o - prev[t.v[0]]) + ga.dot(positions[t.v[1]] - prev[t.v[1]]) + gb.dot(positions[t.v[2]] - prev[t.v[2]]) + gc.dot(positions[t.v[3]] - prev[t.v[3]]));
		const float dlambda = (t.rest - (float)a.dot(ga) - gamma * moved) / ((1.0f + gamma) * w + t.rest * compliance_scale);
		positions[t.v[0]] += go * (dlambda * wo);
		positions[t.v[1]] += ga * (dlambda * wa);
		positions[t.v[2]] += gb * (dlambda * wb);
		positions[t.v[3]] += gc * (dlambda * wc);
	}
}

void XPBDClothSolver::_solve_volume(float p_sdt) {
	if (settings.pressure <= 0.0f || Math::is_zero_approx(rest_volume) || indices.size() < 3) {
		return;
	}
	const int n = positions.size();

	Vector3 ref;
	for (int i = 0; i < n; i++) {
		ref += positions[i];
	}
	ref /= (float)MAX(n, 1);

	LocalVector<Vector3> grad;
	grad.resize(n);
	for (int i = 0; i < n; i++) {
		grad[i] = Vector3();
	}
	double vol = 0.0;
	for (uint32_t t = 0; t + 2 < indices.size(); t += 3) {
		const int ia = indices[t];
		const int ib = indices[t + 1];
		const int ic = indices[t + 2];
		const Vector3 a = positions[ia] - ref;
		const Vector3 b = positions[ib] - ref;
		const Vector3 c = positions[ic] - ref;
		vol += (double)a.dot(b.cross(c));
		grad[ia] += b.cross(c) * (1.0f / 6.0f);
		grad[ib] += c.cross(a) * (1.0f / 6.0f);
		grad[ic] += a.cross(b) * (1.0f / 6.0f);
	}
	const float constraint = (float)(vol / 6.0) - settings.pressure * rest_volume;

	float denom = 0.0f;
	for (int i = 0; i < n; i++) {
		denom += inv_mass[i] * grad[i].length_squared();
	}
	if (denom < 1.0e-12f) {
		return;
	}
	// pressure_stiffness in (0,1] -> XPBD compliance: 1 is near-rigid, small
	// values are soft. Scaled by rest_volume^2 so the response is shape-size
	// independent.
	const float k = CLAMP(settings.pressure_stiffness, 0.01f, 1.0f);
	const float compliance = (1.0f - k) * 1.0e-3f * MAX(rest_volume * rest_volume, 1.0e-6f);
	const float alpha = compliance / (p_sdt * p_sdt);
	const float dlambda = -constraint / (denom + alpha);
	for (int i = 0; i < n; i++) {
		if (inv_mass[i] == 0.0f) {
			continue;
		}
		positions[i] += grad[i] * (dlambda * inv_mass[i]);
	}
}

void XPBDClothSolver::reset(const Transform3D &p_xform) {
	const int n = rest_positions.size();
	positions.resize(n);
	prev.resize(n);
	velocities.resize(n);
	for (int i = 0; i < n; i++) {
		positions[i] = p_xform.xform(rest_positions[i]);
		prev[i] = positions[i];
		velocities[i] = Vector3();
	}
}

void XPBDClothSolver::set_pinned(int p_vertex, bool p_pinned) {
	if (p_vertex < 0 || p_vertex >= (int)pinned.size()) {
		return;
	}
	pinned[p_vertex] = p_pinned ? 1 : 0;
	inv_mass[p_vertex] = p_pinned ? 0.0f : base_inv_mass[p_vertex];
	if (!p_pinned) {
		pin_target[p_vertex] = Vector3(NAN, NAN, NAN);
	}
}

bool XPBDClothSolver::is_pinned(int p_vertex) const {
	return p_vertex >= 0 && p_vertex < (int)pinned.size() && pinned[p_vertex] != 0;
}

void XPBDClothSolver::set_pin_target(int p_vertex, const Vector3 &p_world_pos) {
	if (p_vertex < 0 || p_vertex >= (int)pin_target.size()) {
		return;
	}
	pin_target[p_vertex] = p_world_pos;
	pinned[p_vertex] = 1;
	inv_mass[p_vertex] = 0.0f;
}

void XPBDClothSolver::clear_pin_target(int p_vertex) {
	if (p_vertex < 0 || p_vertex >= (int)pin_target.size()) {
		return;
	}
	pin_target[p_vertex] = Vector3(NAN, NAN, NAN);
}

void XPBDClothSolver::clear_contacts() {
	for (uint32_t i = 0; i < contact.size(); i++) {
		contact[i] = 0;
	}
	contact_bodies.clear();
}

void XPBDClothSolver::set_contact(int p_vertex, const Vector3 &p_point, const Vector3 &p_normal, float p_friction, int p_body, float p_bounce) {
	if (p_vertex < 0 || p_vertex >= (int)contact.size()) {
		return;
	}
	contact[p_vertex] = 1; // 2 once a substep holds the vertex against it
	contact_point[p_vertex] = p_point;
	contact_normal[p_vertex] = p_normal;
	contact_body[p_vertex] = p_body;
	contact_surface_friction[p_vertex] = p_friction;
	contact_surface_bounce[p_vertex] = p_bounce;
}

void XPBDClothSolver::_apply_aero(float p_dt, const Vector3 &p_wind) {
	if (settings.drag <= 0.0f && settings.lift <= 0.0f) {
		return;
	}
	const int n = positions.size();
	aero_dv.resize(n);
	for (int i = 0; i < n; i++) {
		aero_dv[i] = Vector3();
	}
	for (int t = 0; t + 2 < (int)indices.size(); t += 3) {
		const int a = indices[t];
		const int b = indices[t + 1];
		const int c = indices[t + 2];
		const Vector3 e1 = positions[b] - positions[a];
		const Vector3 e2 = positions[c] - positions[a];
		Vector3 cr = e1.cross(e2);
		const float twice_area = cr.length();
		if (twice_area < 1.0e-9f) {
			continue;
		}
		const Vector3 nrm = cr / twice_area;
		const float area = 0.5f * twice_area;
		const Vector3 v_tri = (velocities[a] + velocities[b] + velocities[c]) / 3.0f;
		const Vector3 rel = p_wind - v_tri;
		const float vn = nrm.dot(rel);
		const Vector3 tangential = rel - nrm * vn;
		// Drag pushes along the normal in proportion to how square-on the flow is;
		// lift nudges along the in-plane flow so slack cloth ripples.
		const Vector3 force = nrm * (settings.drag * area * vn * Math::abs(vn)) + tangential * (settings.lift * area * Math::abs(vn));
		const Vector3 impulse = force * (p_dt / 3.0f);
		aero_dv[a] += impulse * inv_mass[a];
		aero_dv[b] += impulse * inv_mass[b];
		aero_dv[c] += impulse * inv_mass[c];
	}
	// Explicit drag on a light, fast vertex overshoots, flips its velocity and grows each step:
	// the air may slow a vertex to its own speed, not past it.
	for (int i = 0; i < n; i++) {
		Vector3 dv = aero_dv[i];
		const float rel = (p_wind - velocities[i]).length();
		const float mag = dv.length();
		if (mag > rel && mag > 0.0f) {
			dv *= rel / mag;
		}
		velocities[i] += dv;
	}
}

// Jolt's contact (SoftBodyMotionProperties::ApplyCollisionConstraintsAndUpdateVelocities): the vertex is moved out of the
// surface, and loses the speed it has against it along the normal and by friction, sharing it with a body that has a mass.
// p_arriving: its velocity before the substep's constraints. It bounces if that is faster into the surface than p_bounce_speed.
void XPBDClothSolver::_solve_contact(int p_vertex, float p_inv_sdt, const Vector3 &p_arriving, float p_bounce_speed) {
	Vector3 &position = positions[p_vertex];
	const Vector3 &normal = contact_normal[p_vertex];
	const float depth = contact_radius - (float)(position - contact_point[p_vertex]).dot(normal);
	if (depth <= 0.0f) {
		return;
	}
	position += normal * depth; // the next substep starts here, so this doesn't become speed
	contact[p_vertex] = 2; // touching
	ContactBody *body = contact_body[p_vertex] < 0 ? nullptr : &contact_bodies[contact_body[p_vertex]];
	const Vector3 surface_velocity = body ? body->velocity_at(position) : Vector3();
	const Vector3 relative = velocities[p_vertex] - surface_velocity;
	const Vector3 along_normal = normal * normal.dot(relative);
	const Vector3 sliding = relative - along_normal;
	const float sliding_speed = sliding.length();
	Vector3 change = along_normal;
	const float arriving = (float)(p_arriving - surface_velocity).dot(normal);
	if (arriving < -p_bounce_speed) {
		change += normal * (contact_surface_bounce[p_vertex] * arriving);
	}
	if (sliding_speed > 1.0e-9f) {
		change += sliding * MIN(contact_friction * contact_surface_friction[p_vertex] * depth * p_inv_sdt / sliding_speed, 1.0f);
	}
	if (!body || body->inv_mass <= 0.0f) {
		velocities[p_vertex] -= change;
		return;
	}
	const Vector3 arm = position - body->center;
	const Vector3 arm_cross_normal = arm.cross(normal);
	const float w1 = inv_mass[p_vertex];
	const float w2 = body->inv_mass + (float)arm_cross_normal.dot(body->inv_inertia.xform(arm_cross_normal));
	const Vector3 impulse = change / (w1 + w2);
	velocities[p_vertex] -= impulse * w1;
	body->linear_velocity += impulse * body->inv_mass;
	body->angular_velocity += body->inv_inertia.xform(arm.cross(impulse));
}

void XPBDClothSolver::step(float p_dt, const Vector3 &p_gravity, const Vector3 &p_wind) {
	const int n = positions.size();
	if (n == 0 || p_dt <= 0.0f) {
		return;
	}
	const int substeps = MAX(settings.substeps, 1);
	const float sdt = p_dt / (float)substeps;
	const float vel_retain = MAX(1.0f - settings.damping * p_dt, 0.0f);

	_apply_aero(p_dt, p_wind);

	// Solve around the body, as Jolt does: a substep moves a vertex by less than what a float can tell apart 100 m from
	// the world's origin, and gravity would be rounded away.
	const Vector3 origin = positions[0];
	for (int i = 0; i < n; i++) {
		positions[i] -= origin;
		contact_point[i] -= origin;
	}
	for (ContactBody &body : contact_bodies) {
		body.center -= origin;
	}

	for (int i = 0; i < n; i++) {
		pin_from[i] = positions[i];
	}

	for (int s = 0; s < substeps; s++) {
		_apply_gas_pressure(sdt);

		// Integrate.
		const float pin_t = (float)(s + 1) / (float)substeps;
		for (int i = 0; i < n; i++) {
			prev[i] = positions[i];
			if (inv_mass[i] == 0.0f) {
				const Vector3 &target = pin_target[i];
				if (!Math::is_nan(target.x)) {
					// Move the pin to its anchor at its own speed: a jump in the first substep flings its neighbors.
					positions[i] = pin_from[i].lerp(target - origin, pin_t);
				}
				continue;
			}
			velocities[i] += p_gravity * sdt;
			positions[i] += velocities[i] * sdt;
		}

		// One Gauss-Seidel pass over the distance constraints (small-steps XPBD:
		// lambda resets each substep, so its accumulation term drops out).
		for (uint32_t ci = 0; ci < constraints.size() && !is_solid(); ci++) {
			const DistanceConstraint &c = constraints[ci];
			const float wa = inv_mass[c.a];
			const float wb = inv_mass[c.b];
			const float w = wa + wb;
			if (w == 0.0f) {
				continue;
			}
			Vector3 d = positions[c.a] - positions[c.b];
			const float len = d.length();
			if (len < 1.0e-9f) {
				continue;
			}
			d /= len;
			const float constraint = len - c.rest;
			const float alpha = c.compliance / (sdt * sdt);
			const float dlambda = -constraint / (w + alpha);
			positions[c.a] += d * (dlambda * wa);
			positions[c.b] -= d * (dlambda * wb);
		}

		// Optional closed-mesh volume/pressure constraint (soft bodies).
		_solve_volume(sdt);
		if (is_solid()) {
			_solve_solid_edges(sdt);
			_solve_tetrahedra(sdt);
		}

		// Contact planes: keep each vertex on the outside of the surface it touched at the start of the step.
		for (int i = 0; i < n && !contact_after_velocity; i++) {
			if (!contact[i] || inv_mass[i] == 0.0f) {
				continue;
			}
			const float d = (positions[i] - contact_point[i]).dot(contact_normal[i]) - contact_radius;
			if (d < 0.0f) {
				positions[i] -= contact_normal[i] * d;
				contact[i] = 2; // touching
			}
		}

		// Update velocities from the constrained motion.
		const float inv_sdt = 1.0f / sdt;
		const float max_speed = settings.max_speed;
		const float bounce_speed = 2.0f * (float)p_gravity.length() * sdt; // Jolt's: a resting vertex doesn't bounce
		for (int i = 0; i < n; i++) {
			if (inv_mass[i] == 0.0f) {
				velocities[i] = Vector3();
				continue;
			}
			Vector3 v = (positions[i] - prev[i]) * inv_sdt * vel_retain;
			if (max_speed > 0.0f) {
				const float sp = v.length();
				if (sp > max_speed) {
					v *= max_speed / sp;
				}
			}
			const Vector3 arriving = velocities[i];
			velocities[i] = v;
			if (contact_after_velocity && contact[i]) {
				_solve_contact(i, inv_sdt, arriving, bounce_speed);
			}
		}
	}

	for (int i = 0; i < n; i++) {
		positions[i] += origin;
		contact_point[i] += origin;
	}
	for (ContactBody &body : contact_bodies) {
		body.center += origin;
	}
}
