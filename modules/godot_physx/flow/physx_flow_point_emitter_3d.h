/**************************************************************************/
/*  physx_flow_point_emitter_3d.h                                         */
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

#include "scene/3d/node_3d.h"

class PhysXFlow3D;
class PhysXParticleFluid3D;

// A cloud of points that each feed smoke / heat / fuel into a PhysXFlow3D (NVIDIA Flow's point emitter): the points
// of a liquid stream, sparks, a trail. Give it positions with set_points() -- each step, for points that move -- and
// optionally per-point velocities, temperatures, fuels and smokes; points without their own value use this node's.
// Positions and velocities are in this node's space. Or set `source` to a PhysXParticleFluid3D: each step the node
// then takes its points from that fluid's particles itself (at most source_max_points, spread over the fluid). Like
// PhysXFlowEmitter3D, it feeds the flow `flow` points at, or the scene's only one.
class PhysXFlowPointEmitter3D : public Node3D {
	GDCLASS(PhysXFlowPointEmitter3D, Node3D);

public:
	static constexpr const char *GROUP = "physx_flow_point_emitters";

private:
	bool enabled = true;
	Vector3 velocity;
	float temperature = 1.0f;
	float fuel = 0.0f;
	float burn = 0.0f;
	float smoke = 1.0f;
	float divergence = 0.0f;
	float couple_rate = 200.0f;
	int substeps = 1;
	bool allocate = true;
	NodePath flow_path;
	NodePath source_path;
	int source_max_points = 3000;

	PackedVector3Array positions;
	PackedVector3Array velocities;
	PackedFloat32Array temperatures;
	PackedFloat32Array fuels;
	PackedFloat32Array smokes;

protected:
	void _notification(int p_what);
	static void _bind_methods();

public:
	void set_enabled(bool p_enabled) { enabled = p_enabled; }
	bool is_enabled() const { return enabled; }
	void set_velocity(const Vector3 &p_velocity) { velocity = p_velocity; }
	Vector3 get_velocity() const { return velocity; }
	void set_temperature(float p_v) { temperature = p_v; }
	float get_temperature() const { return temperature; }
	void set_fuel(float p_v) { fuel = MAX(p_v, 0.0f); }
	float get_fuel() const { return fuel; }
	void set_burn(float p_v) { burn = MAX(p_v, 0.0f); }
	float get_burn() const { return burn; }
	void set_smoke(float p_v) { smoke = MAX(p_v, 0.0f); }
	float get_smoke() const { return smoke; }
	void set_divergence(float p_v) { divergence = p_v; }
	float get_divergence() const { return divergence; }
	void set_couple_rate(float p_v) { couple_rate = MAX(p_v, 0.0f); }
	float get_couple_rate() const { return couple_rate; }
	void set_substeps(int p_v) { substeps = CLAMP(p_v, 1, 16); }
	int get_substeps() const { return substeps; }
	void set_allocate(bool p_allocate) { allocate = p_allocate; }
	bool is_allocating() const { return allocate; }

	void set_points(const PackedVector3Array &p_positions, const PackedVector3Array &p_velocities = PackedVector3Array());
	PackedVector3Array get_points() const { return positions; }
	PackedVector3Array get_point_velocities() const { return velocities; }
	void set_point_temperatures(const PackedFloat32Array &p_values) { temperatures = p_values; }
	PackedFloat32Array get_point_temperatures() const { return temperatures; }
	void set_point_fuels(const PackedFloat32Array &p_values) { fuels = p_values; }
	PackedFloat32Array get_point_fuels() const { return fuels; }
	void set_point_smokes(const PackedFloat32Array &p_values) { smokes = p_values; }
	PackedFloat32Array get_point_smokes() const { return smokes; }
	void clear_points();
	int get_point_count() const { return positions.size(); }

	void set_flow_path(const NodePath &p_path);
	NodePath get_flow_path() const { return flow_path; }
	// The PhysXFlow3D this feeds: flow_path's, or with it empty, the scene's only one; null if neither applies.
	PhysXFlow3D *get_flow() const;

	void set_source_path(const NodePath &p_path);
	NodePath get_source_path() const { return source_path; }
	void set_source_max_points(int p_v) { source_max_points = MAX(p_v, 1); }
	int get_source_max_points() const { return source_max_points; }
	// The fluid source_path points at; null if it's empty or doesn't point at one.
	PhysXParticleFluid3D *get_source() const;
	// With a source set: replaces the points with its particles' current positions (in this node's space) and drops
	// the per-point velocities. The flow calls it each step before reading the points.
	void update_from_source();

	PackedStringArray get_configuration_warnings() const override;
};
