/**************************************************************************/
/*  physx_water_source_3d.cpp                                             */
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

#include "physx_water_source_3d.h"

#include "physx_flowing_water_3d.h"

#include "core/config/engine.h"
#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "scene/main/scene_tree.h"
#include "scene/resources/image_texture.h"
#include "scene/resources/material.h"
#include "scene/resources/texture_rd.h"

void PhysXWaterSource3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_water", "path"), &PhysXWaterSource3D::set_water);
	ClassDB::bind_method(D_METHOD("get_water"), &PhysXWaterSource3D::get_water);
	ClassDB::bind_method(D_METHOD("set_rate", "rate"), &PhysXWaterSource3D::set_rate);
	ClassDB::bind_method(D_METHOD("get_rate"), &PhysXWaterSource3D::get_rate);
	ClassDB::bind_method(D_METHOD("set_radius", "radius"), &PhysXWaterSource3D::set_radius);
	ClassDB::bind_method(D_METHOD("get_radius"), &PhysXWaterSource3D::get_radius);
	ClassDB::bind_method(D_METHOD("set_enabled", "enabled"), &PhysXWaterSource3D::set_enabled);
	ClassDB::bind_method(D_METHOD("is_enabled"), &PhysXWaterSource3D::is_enabled);
	ClassDB::bind_method(D_METHOD("find_water"), &PhysXWaterSource3D::find_water);

	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "water", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "PhysXFlowingWater3D"), "set_water", "get_water");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "rate", PROPERTY_HINT_RANGE, U"-100,100,0.01,or_less,or_greater,suffix:m\u00B3/s"), "set_rate", "get_rate");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "radius", PROPERTY_HINT_RANGE, "0.05,50,0.01,or_greater,suffix:m"), "set_radius", "get_radius");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "enabled"), "set_enabled", "is_enabled");
}

void PhysXWaterSource3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_TREE: {
			// Once the whole scene is in: the water may come after this node.
			callable_mp(this, &PhysXWaterSource3D::_attach).call_deferred();
		} break;
		case NOTIFICATION_EXIT_TREE: {
			_detach();
		} break;
		case NOTIFICATION_TRANSFORM_CHANGED: {
			// The gizmo is drawn level in world axes, and the source may have left (or reached) the water's grid.
			update_gizmos();
			if (Engine::get_singleton()->is_editor_hint()) {
				update_configuration_warnings();
			}
		} break;
	}
}

PhysXWaterSource3D::PhysXWaterSource3D() {
	set_notify_transform(true);
}

PhysXFlowingWater3D *PhysXWaterSource3D::find_water() const {
	if (!is_inside_tree()) {
		return nullptr;
	}
	if (!water.is_empty()) {
		return Object::cast_to<PhysXFlowingWater3D>(get_node_or_null(water));
	}
	for (Node *n = get_parent(); n != nullptr; n = n->get_parent()) {
		if (PhysXFlowingWater3D *w = Object::cast_to<PhysXFlowingWater3D>(n)) {
			return w;
		}
	}
	const Vector3 at = get_global_position();
	PhysXFlowingWater3D *first = nullptr;
	for (Node *n : get_tree()->get_nodes_in_group(PhysXFlowingWater3D::group_name())) {
		PhysXFlowingWater3D *w = Object::cast_to<PhysXFlowingWater3D>(n);
		if (w == nullptr || w->get_world_3d() != get_world_3d()) {
			continue;
		}
		const Vector2 c = w->get_grid_center();
		const real_t half = w->get_grid_size() * 0.5;
		if (Math::abs(at.x - c.x) <= half && Math::abs(at.z - c.y) <= half) {
			return w;
		}
		if (first == nullptr) {
			first = w;
		}
	}
	return first;
}

void PhysXWaterSource3D::_attach() {
	_detach();
	if (!is_inside_tree()) {
		return;
	}
	PhysXFlowingWater3D *w = find_water();
	if (w != nullptr) {
		w->attach_source_node(this);
		attached = w->get_instance_id();
	}
	update_configuration_warnings();
}

void PhysXWaterSource3D::_detach() {
	PhysXFlowingWater3D *w = Object::cast_to<PhysXFlowingWater3D>(ObjectDB::get_instance(attached));
	if (w != nullptr) {
		w->detach_source_node(this);
	}
	attached = ObjectID();
}

void PhysXWaterSource3D::set_water(const NodePath &p_path) {
	water = p_path;
	if (is_inside_tree()) {
		_attach();
	}
}

void PhysXWaterSource3D::set_rate(float p_rate) {
	rate = p_rate;
	update_gizmos();
}

void PhysXWaterSource3D::set_radius(float p_radius) {
	radius = MAX(p_radius, 0.01f);
	update_gizmos();
}

void PhysXWaterSource3D::set_enabled(bool p_enabled) {
	enabled = p_enabled;
}

PackedStringArray PhysXWaterSource3D::get_configuration_warnings() const {
	PackedStringArray warnings = Node3D::get_configuration_warnings();
	if (!is_inside_tree()) {
		return warnings;
	}
	const PhysXFlowingWater3D *w = find_water();
	if (w == nullptr) {
		warnings.push_back(RTR("No PhysXFlowingWater3D to feed: set \"water\", or put this node under one or over its grid."));
	} else {
		const Vector3 at = get_global_position();
		const Vector2 c = w->get_grid_center();
		const real_t half = w->get_grid_size() * 0.5;
		if (Math::abs(at.x - c.x) > half || Math::abs(at.z - c.y) > half) {
			warnings.push_back(RTR("This source is outside its PhysXFlowingWater3D's grid: no water comes out."));
		}
	}
	return warnings;
}
