/**************************************************************************/
/*  physx_cloth_grabber_3d.cpp                                            */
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

#include "physx_cloth_grabber_3d.h"

#include "../cloth/cloth_editor_preview.h"
#include "../cloth/physx_skinned_cloth_3d.h"
#include "physx_cloth_3d.h"

#include "core/config/engine.h"
#include "core/object/class_db.h"

Node *PhysXClothGrabber3D::_get_cloth() const {
	if (!is_inside_tree() || cloth_path.is_empty()) {
		return nullptr;
	}
	Node *node = get_node_or_null(cloth_path);
	if (Object::cast_to<PhysXCloth3D>(node) || Object::cast_to<PhysXSkinnedCloth3D>(node)) {
		return node;
	}
	return nullptr;
}

int PhysXClothGrabber3D::_held_now(Node *p_cloth) {
	if (PhysXCloth3D *cloth = Object::cast_to<PhysXCloth3D>(p_cloth)) {
		return cloth->get_grabbed_vertices(this).size();
	}
	if (PhysXSkinnedCloth3D *cloth = Object::cast_to<PhysXSkinnedCloth3D>(p_cloth)) {
		return cloth->get_grabbed_particles(this).size();
	}
	return 0;
}

int PhysXClothGrabber3D::_grab(Node *p_cloth) {
	if (PhysXCloth3D *cloth = Object::cast_to<PhysXCloth3D>(p_cloth)) {
		return cloth->grab(this, radius);
	}
	if (PhysXSkinnedCloth3D *cloth = Object::cast_to<PhysXSkinnedCloth3D>(p_cloth)) {
		return cloth->grab(this, radius);
	}
	return 0;
}

void PhysXClothGrabber3D::_update() {
	if (!grabbing) {
		return;
	}
	if (Engine::get_singleton()->is_editor_hint() && !PhysXClothEditorPreview::is_running()) {
		held = 0; // (the cloth went back to its rest shape, its grabs with it)
		return;
	}
	Node *cloth = _get_cloth();
	if (!cloth) {
		held = 0;
		return;
	}
	// A cloth reset drops its grabs: check, and take hold again when nothing is held.
	held = _held_now(cloth);
	if (held == 0) {
		held = _grab(cloth);
		if (held > 0) {
			emit_signal(SNAME("grabbed"), held);
		}
	}
}

void PhysXClothGrabber3D::_let_go() {
	Node *cloth = _get_cloth();
	if (PhysXCloth3D *flat = Object::cast_to<PhysXCloth3D>(cloth)) {
		flat->release(this);
	} else if (PhysXSkinnedCloth3D *skinned = Object::cast_to<PhysXSkinnedCloth3D>(cloth)) {
		skinned->release(this);
	}
	if (held > 0) {
		held = 0;
		emit_signal(SNAME("released"));
	}
}

// Holding a skinned cloth, the grabber goes no further than the cloth lets the held part go (its particles' tethers to
// the body): moved past that, it's put back at the limit, so it stops where the cloth does.
void PhysXClothGrabber3D::_stop_at_limit() {
	// Not in the editor: moved there by the gizmo (or an animation being edited), its position is the user's to set.
	if (!stop_at_cloth_limit || held == 0 || Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	PhysXSkinnedCloth3D *cloth = Object::cast_to<PhysXSkinnedCloth3D>(_get_cloth());
	if (cloth == nullptr) {
		return;
	}
	const Vector3 here = get_global_position();
	const Vector3 limited = cloth->limit_grab_position(this, here);
	if (!limited.is_equal_approx(here)) {
		set_global_position(limited);
	}
}

void PhysXClothGrabber3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_READY: {
			set_physics_process_internal(true); // (in the editor, for the cloth preview)
			set_process_internal(true);
		} break;
		case NOTIFICATION_INTERNAL_PHYSICS_PROCESS: {
			_update();
			_stop_at_limit();
		} break;
		case NOTIFICATION_INTERNAL_PROCESS: {
			_stop_at_limit();
		} break;
		case NOTIFICATION_EXIT_TREE: {
			_let_go();
		} break;
	}
}

void PhysXClothGrabber3D::set_cloth(const NodePath &p_path) {
	if (cloth_path == p_path) {
		return;
	}
	_let_go();
	cloth_path = p_path;
	update_configuration_warnings();
}

void PhysXClothGrabber3D::set_radius(float p_radius) {
	radius = MAX(p_radius, 0.0f);
}

void PhysXClothGrabber3D::set_grabbing(bool p_grabbing) {
	if (grabbing == p_grabbing) {
		return;
	}
	grabbing = p_grabbing;
	if (grabbing) {
		_update(); // take hold now, not at the next physics frame
	} else {
		_let_go();
	}
}

PackedStringArray PhysXClothGrabber3D::get_configuration_warnings() const {
	PackedStringArray warnings = Node3D::get_configuration_warnings();
	if (cloth_path.is_empty()) {
		warnings.push_back(RTR("Set \"cloth\" to the PhysXCloth3D or PhysXSkinnedCloth3D this node grabs."));
	} else if (is_inside_tree() && !_get_cloth()) {
		warnings.push_back(RTR("\"cloth\" must point to a PhysXCloth3D or PhysXSkinnedCloth3D."));
	}
	return warnings;
}

void PhysXClothGrabber3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_cloth", "path"), &PhysXClothGrabber3D::set_cloth);
	ClassDB::bind_method(D_METHOD("get_cloth"), &PhysXClothGrabber3D::get_cloth);
	ClassDB::bind_method(D_METHOD("set_radius", "radius"), &PhysXClothGrabber3D::set_radius);
	ClassDB::bind_method(D_METHOD("get_radius"), &PhysXClothGrabber3D::get_radius);
	ClassDB::bind_method(D_METHOD("set_grabbing", "grabbing"), &PhysXClothGrabber3D::set_grabbing);
	ClassDB::bind_method(D_METHOD("is_grabbing"), &PhysXClothGrabber3D::is_grabbing);
	ClassDB::bind_method(D_METHOD("set_stop_at_cloth_limit", "stop"), &PhysXClothGrabber3D::set_stop_at_cloth_limit);
	ClassDB::bind_method(D_METHOD("is_stop_at_cloth_limit"), &PhysXClothGrabber3D::is_stop_at_cloth_limit);
	ClassDB::bind_method(D_METHOD("is_holding"), &PhysXClothGrabber3D::is_holding);
	ClassDB::bind_method(D_METHOD("get_held_vertex_count"), &PhysXClothGrabber3D::get_held_vertex_count);

	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "cloth", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "PhysXCloth3D,PhysXSkinnedCloth3D"), "set_cloth", "get_cloth");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "radius", PROPERTY_HINT_RANGE, "0.0,0.25,0.001,or_greater,suffix:m"), "set_radius", "get_radius");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "grabbing"), "set_grabbing", "is_grabbing");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "stop_at_cloth_limit"), "set_stop_at_cloth_limit", "is_stop_at_cloth_limit");

	ADD_SIGNAL(MethodInfo("grabbed", PropertyInfo(Variant::INT, "vertex_count")));
	ADD_SIGNAL(MethodInfo("released"));
}
