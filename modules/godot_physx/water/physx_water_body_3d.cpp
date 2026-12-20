/**************************************************************************/
/*  physx_water_body_3d.cpp                                               */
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

#include "physx_water_body_3d.h"

#include "core/object/class_db.h"
#include "scene/3d/mesh_instance_3d.h"
#include "scene/main/scene_tree.h"
#include "scene/resources/3d/world_3d.h"

void PhysXWaterBody3D::_update_surface_rendering() {
	MeshInstance3D *surface = _get_surface_mesh();
	if (surface == nullptr) {
		return;
	}
	surface->set_layer_mask(layers);
	surface->set_gi_mode(receive_gi ? GeometryInstance3D::GI_MODE_STATIC : GeometryInstance3D::GI_MODE_DISABLED);
}

void PhysXWaterBody3D::set_layers(uint32_t p_layers) {
	layers = p_layers;
	_update_surface_rendering();
}

void PhysXWaterBody3D::set_receive_gi(bool p_enable) {
	receive_gi = p_enable;
	_update_surface_rendering();
}

void PhysXWaterBody3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_TREE: {
			add_to_group(group_name());
		} break;
		case NOTIFICATION_EXIT_TREE: {
			remove_from_group(group_name());
		} break;
	}
}

PhysXWaterBody3D *PhysXWaterBody3D::find_for(const Node3D *p_node) {
	if (p_node == nullptr || !p_node->is_inside_tree()) {
		return nullptr;
	}
	const Vector3 at = p_node->get_global_position();
	PhysXWaterBody3D *first = nullptr;
	for (Node *n : p_node->get_tree()->get_nodes_in_group(group_name())) {
		PhysXWaterBody3D *w = Object::cast_to<PhysXWaterBody3D>(n);
		if (w == nullptr || w->get_world_3d() != p_node->get_world_3d()) {
			continue;
		}
		if (w->covers(at)) {
			return w;
		}
		if (first == nullptr) {
			first = w;
		}
	}
	return first;
}

float PhysXWaterBody3D::_sample_height_excluding_wake_bind(Vector3 p_world_pos, Object *p_wake) const {
	return sample_height_excluding_wake(p_world_pos, p_wake != nullptr ? p_wake->get_instance_id() : ObjectID());
}

bool PhysXWaterBody3D::covers(Vector3 p_world_pos) const {
	bool inside = true;
	GDVIRTUAL_CALL(_covers, p_world_pos, inside);
	return inside;
}

float PhysXWaterBody3D::sample_height(Vector3 p_world_pos) const {
	float height = 0.0f;
	if (GDVIRTUAL_CALL(_sample_height, p_world_pos, height)) {
		return height;
	}
	return is_inside_tree() ? get_global_position().y : 0.0f;
}

Vector3 PhysXWaterBody3D::sample_velocity(Vector3 p_world_pos) const {
	Vector3 velocity;
	GDVIRTUAL_CALL(_sample_velocity, p_world_pos, velocity);
	return velocity;
}

bool PhysXWaterBody3D::is_wet(Vector3 p_world_pos) const {
	return Math::is_finite(sample_height(p_world_pos));
}

void PhysXWaterBody3D::_bind_methods() {
	GDVIRTUAL_BIND(_sample_height, "world_pos");
	GDVIRTUAL_BIND(_sample_velocity, "world_pos");
	GDVIRTUAL_BIND(_covers, "world_pos");
	ClassDB::bind_method(D_METHOD("sample_height", "world_pos"), &PhysXWaterBody3D::sample_height);
	ClassDB::bind_method(D_METHOD("sample_height_excluding_wake", "world_pos", "wake"), &PhysXWaterBody3D::_sample_height_excluding_wake_bind);
	ClassDB::bind_method(D_METHOD("sample_velocity", "world_pos"), &PhysXWaterBody3D::sample_velocity);
	ClassDB::bind_method(D_METHOD("is_wet", "world_pos"), &PhysXWaterBody3D::is_wet);
	ClassDB::bind_method(D_METHOD("submit_sphere", "owner", "world_pos", "radius", "strength"), &PhysXWaterBody3D::submit_sphere, DEFVAL(1.0f));
	ClassDB::bind_method(D_METHOD("clear_sphere", "owner"), &PhysXWaterBody3D::clear_sphere);
	ClassDB::bind_method(D_METHOD("set_layers", "layers"), &PhysXWaterBody3D::set_layers);
	ClassDB::bind_method(D_METHOD("get_layers"), &PhysXWaterBody3D::get_layers);
	ClassDB::bind_method(D_METHOD("set_receive_gi", "enable"), &PhysXWaterBody3D::set_receive_gi);
	ClassDB::bind_method(D_METHOD("is_receiving_gi"), &PhysXWaterBody3D::is_receiving_gi);

	ADD_GROUP("Surface", "");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "layers", PROPERTY_HINT_LAYERS_3D_RENDER), "set_layers", "get_layers");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "receive_gi"), "set_receive_gi", "is_receiving_gi");
}
