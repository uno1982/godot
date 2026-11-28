/**************************************************************************/
/*  physx_flow_point_emitter_3d.cpp                                       */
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

#include "physx_flow_point_emitter_3d.h"

#include "../nodes/physx_particle_fluid_3d.h"
#include "physx_flow_3d.h"

#include "core/object/class_db.h"
#include "scene/main/scene_tree.h"

void PhysXFlowPointEmitter3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_TREE: {
			add_to_group(GROUP);
			update_configuration_warnings();
		} break;
		case NOTIFICATION_EXIT_TREE: {
			remove_from_group(GROUP);
		} break;
	}
}

void PhysXFlowPointEmitter3D::set_points(const PackedVector3Array &p_positions, const PackedVector3Array &p_velocities) {
	positions = p_positions;
	velocities = p_velocities;
}

void PhysXFlowPointEmitter3D::clear_points() {
	positions.clear();
	velocities.clear();
	temperatures.clear();
	fuels.clear();
	smokes.clear();
}

void PhysXFlowPointEmitter3D::set_flow_path(const NodePath &p_path) {
	flow_path = p_path;
	update_configuration_warnings();
}

PhysXFlow3D *PhysXFlowPointEmitter3D::get_flow() const {
	if (!is_inside_tree()) {
		return nullptr;
	}
	if (!flow_path.is_empty()) {
		return Object::cast_to<PhysXFlow3D>(get_node_or_null(flow_path));
	}
	const Vector<Node *> flows = get_tree()->get_nodes_in_group(PhysXFlow3D::GROUP);
	return flows.size() == 1 ? Object::cast_to<PhysXFlow3D>(flows[0]) : nullptr;
}

void PhysXFlowPointEmitter3D::set_source_path(const NodePath &p_path) {
	source_path = p_path;
	update_configuration_warnings();
}

PhysXParticleFluid3D *PhysXFlowPointEmitter3D::get_source() const {
	if (!is_inside_tree() || source_path.is_empty()) {
		return nullptr;
	}
	return Object::cast_to<PhysXParticleFluid3D>(get_node_or_null(source_path));
}

void PhysXFlowPointEmitter3D::update_from_source() {
	if (source_path.is_empty()) {
		return;
	}
	velocities.clear();
	PhysXParticleFluid3D *fluid = get_source();
	if (fluid == nullptr) {
		positions.clear();
		return;
	}
	// The fluid's positions are in world space; the points are in this node's.
	fluid->sample_particle_positions(source_max_points, positions);
	const Transform3D xf = get_global_transform();
	if (xf != Transform3D()) {
		const Transform3D inv = xf.affine_inverse();
		Vector3 *w = positions.ptrw();
		for (int i = 0; i < positions.size(); i++) {
			w[i] = inv.xform(w[i]);
		}
	}
}

PackedStringArray PhysXFlowPointEmitter3D::get_configuration_warnings() const {
	PackedStringArray warnings = Node3D::get_configuration_warnings();
	if (is_inside_tree() && !source_path.is_empty() && get_source() == nullptr) {
		warnings.push_back(RTR("\"Source\" doesn't point at a PhysXParticleFluid3D: this emitter has no points."));
	}
	if (is_inside_tree() && get_flow() == nullptr) {
		const int flows = get_tree()->get_nodes_in_group(PhysXFlow3D::GROUP).size();
		if (!flow_path.is_empty()) {
			warnings.push_back(RTR("\"Flow\" doesn't point at a PhysXFlow3D: this emitter feeds nothing."));
		} else if (flows == 0) {
			warnings.push_back(RTR("No PhysXFlow3D in the scene: this emitter has nothing to feed."));
		} else {
			warnings.push_back(RTR("There's more than one PhysXFlow3D: set \"Flow\" to the one this emitter should feed."));
		}
	}
	return warnings;
}

void PhysXFlowPointEmitter3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_enabled", "enabled"), &PhysXFlowPointEmitter3D::set_enabled);
	ClassDB::bind_method(D_METHOD("is_enabled"), &PhysXFlowPointEmitter3D::is_enabled);
	ClassDB::bind_method(D_METHOD("set_velocity", "velocity"), &PhysXFlowPointEmitter3D::set_velocity);
	ClassDB::bind_method(D_METHOD("get_velocity"), &PhysXFlowPointEmitter3D::get_velocity);
	ClassDB::bind_method(D_METHOD("set_temperature", "temperature"), &PhysXFlowPointEmitter3D::set_temperature);
	ClassDB::bind_method(D_METHOD("get_temperature"), &PhysXFlowPointEmitter3D::get_temperature);
	ClassDB::bind_method(D_METHOD("set_fuel", "fuel"), &PhysXFlowPointEmitter3D::set_fuel);
	ClassDB::bind_method(D_METHOD("get_fuel"), &PhysXFlowPointEmitter3D::get_fuel);
	ClassDB::bind_method(D_METHOD("set_burn", "burn"), &PhysXFlowPointEmitter3D::set_burn);
	ClassDB::bind_method(D_METHOD("get_burn"), &PhysXFlowPointEmitter3D::get_burn);
	ClassDB::bind_method(D_METHOD("set_smoke", "smoke"), &PhysXFlowPointEmitter3D::set_smoke);
	ClassDB::bind_method(D_METHOD("get_smoke"), &PhysXFlowPointEmitter3D::get_smoke);
	ClassDB::bind_method(D_METHOD("set_divergence", "divergence"), &PhysXFlowPointEmitter3D::set_divergence);
	ClassDB::bind_method(D_METHOD("get_divergence"), &PhysXFlowPointEmitter3D::get_divergence);
	ClassDB::bind_method(D_METHOD("set_couple_rate", "rate"), &PhysXFlowPointEmitter3D::set_couple_rate);
	ClassDB::bind_method(D_METHOD("get_couple_rate"), &PhysXFlowPointEmitter3D::get_couple_rate);
	ClassDB::bind_method(D_METHOD("set_substeps", "substeps"), &PhysXFlowPointEmitter3D::set_substeps);
	ClassDB::bind_method(D_METHOD("get_substeps"), &PhysXFlowPointEmitter3D::get_substeps);
	ClassDB::bind_method(D_METHOD("set_allocate", "allocate"), &PhysXFlowPointEmitter3D::set_allocate);
	ClassDB::bind_method(D_METHOD("is_allocating"), &PhysXFlowPointEmitter3D::is_allocating);
	ClassDB::bind_method(D_METHOD("set_flow_path", "path"), &PhysXFlowPointEmitter3D::set_flow_path);
	ClassDB::bind_method(D_METHOD("get_flow_path"), &PhysXFlowPointEmitter3D::get_flow_path);
	ClassDB::bind_method(D_METHOD("get_flow"), &PhysXFlowPointEmitter3D::get_flow);
	ClassDB::bind_method(D_METHOD("set_source_path", "path"), &PhysXFlowPointEmitter3D::set_source_path);
	ClassDB::bind_method(D_METHOD("get_source_path"), &PhysXFlowPointEmitter3D::get_source_path);
	ClassDB::bind_method(D_METHOD("set_source_max_points", "count"), &PhysXFlowPointEmitter3D::set_source_max_points);
	ClassDB::bind_method(D_METHOD("get_source_max_points"), &PhysXFlowPointEmitter3D::get_source_max_points);
	ClassDB::bind_method(D_METHOD("get_source"), &PhysXFlowPointEmitter3D::get_source);
	ClassDB::bind_method(D_METHOD("set_points", "positions", "velocities"), &PhysXFlowPointEmitter3D::set_points, DEFVAL(PackedVector3Array()));
	ClassDB::bind_method(D_METHOD("get_points"), &PhysXFlowPointEmitter3D::get_points);
	ClassDB::bind_method(D_METHOD("get_point_velocities"), &PhysXFlowPointEmitter3D::get_point_velocities);
	ClassDB::bind_method(D_METHOD("set_point_temperatures", "temperatures"), &PhysXFlowPointEmitter3D::set_point_temperatures);
	ClassDB::bind_method(D_METHOD("get_point_temperatures"), &PhysXFlowPointEmitter3D::get_point_temperatures);
	ClassDB::bind_method(D_METHOD("set_point_fuels", "fuels"), &PhysXFlowPointEmitter3D::set_point_fuels);
	ClassDB::bind_method(D_METHOD("get_point_fuels"), &PhysXFlowPointEmitter3D::get_point_fuels);
	ClassDB::bind_method(D_METHOD("set_point_smokes", "smokes"), &PhysXFlowPointEmitter3D::set_point_smokes);
	ClassDB::bind_method(D_METHOD("get_point_smokes"), &PhysXFlowPointEmitter3D::get_point_smokes);
	ClassDB::bind_method(D_METHOD("clear_points"), &PhysXFlowPointEmitter3D::clear_points);
	ClassDB::bind_method(D_METHOD("get_point_count"), &PhysXFlowPointEmitter3D::get_point_count);

	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "flow", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "PhysXFlow3D"), "set_flow_path", "get_flow_path");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "enabled"), "set_enabled", "is_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "source", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "PhysXParticleFluid3D"), "set_source_path", "get_source_path");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "source_max_points", PROPERTY_HINT_RANGE, "1,20000,1,or_greater"), "set_source_max_points", "get_source_max_points");
	ADD_GROUP("Defaults", "");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "velocity", PROPERTY_HINT_NONE, "suffix:m/s"), "set_velocity", "get_velocity");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "temperature", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater"), "set_temperature", "get_temperature");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "fuel", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater"), "set_fuel", "get_fuel");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "burn", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater"), "set_burn", "get_burn");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "smoke", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater"), "set_smoke", "get_smoke");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "divergence", PROPERTY_HINT_RANGE, "-10,10,0.01"), "set_divergence", "get_divergence");
	ADD_GROUP("Emission", "");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "couple_rate", PROPERTY_HINT_RANGE, "0,500,0.1,or_greater"), "set_couple_rate", "get_couple_rate");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "substeps", PROPERTY_HINT_RANGE, "1,16,1"), "set_substeps", "get_substeps");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "allocate"), "set_allocate", "is_allocating");
}
