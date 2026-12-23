/**************************************************************************/
/*  physx_cloth_preview_plugin.cpp                                        */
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

#include "physx_cloth_preview_plugin.h"

#include "../cloth/cloth_editor_preview.h"
#include "../cloth/physx_skinned_cloth_3d.h"
#include "../nodes/physx_cloth_3d.h"
#include "../nodes/physx_cloth_grabber_3d.h"

#include "core/input/input_event.h"
#include "core/object/callable_mp.h"
#include "core/os/os.h"
#include "editor/editor_node.h"
#include "editor/editor_string_names.h"
#include "editor/scene/3d/node_3d_editor_plugin.h"
#include "scene/3d/camera_3d.h"
#include "scene/3d/mesh_instance_3d.h"
#include "scene/gui/box_container.h"
#include "scene/gui/button.h"
#include "scene/gui/label.h"
#include "scene/gui/separator.h"
#include "scene/gui/spin_box.h"
#include "scene/resources/3d/primitive_meshes.h"
#include "scene/resources/material.h"

PhysXClothPreviewPlugin::PhysXClothPreviewPlugin() {
	toolbar = memnew(HBoxContainer);
	toolbar->hide();
	toolbar->add_child(memnew(VSeparator));
	simulate_button = memnew(Button);
	simulate_button->set_text(TTRC("Simulate Cloth"));
	simulate_button->set_toggle_mode(true);
	simulate_button->set_theme_type_variation("FlatButton");
	simulate_button->set_tooltip_text(TTRC("Run the cloth in this scene in the editor: playing an animation or moving an attachment or a PhysXClothGrabber3D moves it live.\nNothing the preview does is saved; off, every cloth goes back to its rest shape."));
	simulate_button->connect(SceneStringName(toggled), callable_mp(this, &PhysXClothPreviewPlugin::_simulate_toggled));
	toolbar->add_child(simulate_button);
	reset_button = memnew(Button);
	reset_button->set_text(TTRC("Reset"));
	reset_button->set_theme_type_variation("FlatButton");
	reset_button->set_tooltip_text(TTRC("Start the cloth preview over from each cloth's rest shape."));
	reset_button->set_disabled(true);
	reset_button->connect(SceneStringName(pressed), callable_mp(this, &PhysXClothPreviewPlugin::_reset));
	toolbar->add_child(reset_button);
	Label *radius_label = memnew(Label);
	radius_label->set_text(TTRC("Grab Radius"));
	toolbar->add_child(radius_label);
	radius_spin = memnew(SpinBox);
	radius_spin->set_min(0.005);
	radius_spin->set_max(0.25);
	radius_spin->set_step(0.005);
	radius_spin->set_allow_greater(true);
	radius_spin->set_value(0.03);
	radius_spin->set_suffix("m");
	radius_spin->set_tooltip_text(TTRC("While the cloth preview runs, LMB on a cloth grabs it: the part within this distance of the click follows the mouse until the button is let go."));
	toolbar->add_child(radius_spin);
	Node3DEditor::get_singleton()->add_control_to_menu_panel(toolbar);
}

void PhysXClothPreviewPlugin::_simulate_toggled(bool p_on) {
	if (p_on == PhysXClothEditorPreview::running) {
		return;
	}
	_let_go();
	PhysXClothEditorPreview::running = p_on;
	reset_button->set_disabled(!p_on);
	_update_button();
	// The editor redraws only when something changes; the cloth changes every frame, on the GPU where it can't tell.
	if (p_on) {
		saved_low_processor = OS::get_singleton()->is_in_low_processor_usage_mode();
		OS::get_singleton()->set_low_processor_usage_mode(false);
	} else {
		OS::get_singleton()->set_low_processor_usage_mode(saved_low_processor);
	}
}

// Plain to see which way it is: a play icon to start it, a stop icon in the accent color while it runs.
void PhysXClothPreviewPlugin::_update_button() {
	const bool on = simulate_button->is_pressed();
	simulate_button->set_text(on ? TTRC("Stop Simulation") : TTRC("Simulate Cloth"));
	if (simulate_button->is_inside_tree()) {
		simulate_button->set_button_icon(simulate_button->get_editor_theme_icon(on ? SNAME("Stop") : SNAME("Play")));
		if (on) {
			const Color accent = simulate_button->get_theme_color(SNAME("accent_color"), EditorStringName(Editor));
			for (const StringName &name : { SNAME("font_color"), SNAME("font_pressed_color"), SNAME("font_hover_pressed_color"), SNAME("icon_normal_color"), SNAME("icon_pressed_color"), SNAME("icon_hover_pressed_color") }) {
				simulate_button->add_theme_color_override(name, accent);
			}
		} else {
			for (const StringName &name : { SNAME("font_color"), SNAME("font_pressed_color"), SNAME("font_hover_pressed_color"), SNAME("icon_normal_color"), SNAME("icon_pressed_color"), SNAME("icon_hover_pressed_color") }) {
				simulate_button->remove_theme_color_override(name);
			}
		}
	}
}

void PhysXClothPreviewPlugin::_reset() {
	_let_go();
	PhysXClothEditorPreview::resets++;
}

void PhysXClothPreviewPlugin::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_READY: {
			set_process_internal(true);
			_update_button();
		} break;
		case NOTIFICATION_INTERNAL_PROCESS: {
			// Another scene opened (a tab switch, say): the preview stops. (Checked here, not on a signal: the plugins are
			// made before the editor's classes can be connected to.)
			Node *root = EditorNode::get_singleton()->get_edited_scene();
			const ObjectID scene = root != nullptr ? root->get_instance_id() : ObjectID();
			if (scene != previewed_scene) {
				previewed_scene = scene;
				simulate_button->set_pressed(false);
			}
		} break;
		case NOTIFICATION_EXIT_TREE: {
			_let_go();
			simulate_button->set_pressed(false);
		} break;
	}
}

bool PhysXClothPreviewPlugin::handles(Object *p_object) const {
	return Object::cast_to<PhysXCloth3D>(p_object) != nullptr || Object::cast_to<PhysXSkinnedCloth3D>(p_object) != nullptr ||
			Object::cast_to<PhysXClothGrabber3D>(p_object) != nullptr;
}

void PhysXClothPreviewPlugin::make_visible(bool p_visible) {
	// Stays up while the preview runs, so it can be stopped with an attachment or another node selected.
	toolbar->set_visible(p_visible || simulate_button->is_pressed());
}

// The nearest cloth point under the mouse, in any cloth of the edited scene; the hand put there, and the cloth told to
// hold what's within the grab radius of it.
bool PhysXClothPreviewPlugin::_grab_at(Camera3D *p_camera, const Vector2 &p_screen) {
	Node *root = EditorNode::get_singleton()->get_edited_scene();
	if (root == nullptr) {
		return false;
	}
	_let_go();
	const Vector3 from = p_camera->project_ray_origin(p_screen);
	const Vector3 dir = p_camera->project_ray_normal(p_screen);
	Node *best_cloth = nullptr;
	Vector3 best_point;
	float best_t = 1e30f;
	TypedArray<Node> cloths = root->find_children("*", "PhysXCloth3D", true, false);
	cloths.append_array(root->find_children("*", "PhysXSkinnedCloth3D", true, false));
	if (Object::cast_to<PhysXCloth3D>(root) || Object::cast_to<PhysXSkinnedCloth3D>(root)) {
		cloths.push_back(root);
	}
	for (int c = 0; c < cloths.size(); c++) {
		Node *node = Object::cast_to<Node>(cloths[c]);
		PackedVector3Array points;
		if (PhysXCloth3D *flat = Object::cast_to<PhysXCloth3D>(node)) {
			points = flat->get_vertex_positions();
		} else if (PhysXSkinnedCloth3D *skinned = Object::cast_to<PhysXSkinnedCloth3D>(node)) {
			points = skinned->get_particle_positions();
		}
		for (const Vector3 &p : points) {
			const float t = (p - from).dot(dir);
			if (t <= 0.0f || t >= best_t) {
				continue;
			}
			// Within a few pixels' worth of the ray, whatever the distance.
			if ((from + dir * t).distance_to(p) < MAX(0.02f, t * 0.01f)) {
				best_t = t;
				best_point = p;
				best_cloth = node;
			}
		}
	}
	if (best_cloth == nullptr) {
		return false;
	}

	const float radius = radius_spin->get_value();
	MeshInstance3D *hand = memnew(MeshInstance3D);
	Ref<SphereMesh> sphere;
	sphere.instantiate();
	sphere->set_radius(radius);
	sphere->set_height(radius * 2.0f);
	sphere->set_radial_segments(16);
	sphere->set_rings(8);
	Ref<StandardMaterial3D> material;
	material.instantiate();
	material->set_shading_mode(BaseMaterial3D::SHADING_MODE_UNSHADED);
	material->set_transparency(BaseMaterial3D::TRANSPARENCY_ALPHA);
	material->set_flag(BaseMaterial3D::FLAG_DISABLE_DEPTH_TEST, true);
	material->set_albedo(Color(1.0, 0.75, 0.2, 0.35));
	sphere->set_material(material);
	hand->set_mesh(sphere);
	hand->set_cast_shadows_setting(GeometryInstance3D::SHADOW_CASTING_SETTING_OFF);
	root->add_child(hand, false, Node::INTERNAL_MODE_BACK); // no owner: never saved, not in the Scene dock
	hand->set_global_position(best_point);
	hand->reset_physics_interpolation();

	int held = 0;
	if (PhysXCloth3D *flat = Object::cast_to<PhysXCloth3D>(best_cloth)) {
		held = flat->grab(hand, radius);
	} else if (PhysXSkinnedCloth3D *skinned = Object::cast_to<PhysXSkinnedCloth3D>(best_cloth)) {
		held = skinned->grab(hand, radius);
	}
	if (held == 0) {
		hand->queue_free();
		return false;
	}
	hand_id = hand->get_instance_id();
	hand_cloth = best_cloth->get_instance_id();
	hand_depth = (best_point - p_camera->get_global_position()).dot(-p_camera->get_global_basis().get_column(2));
	return true;
}

MeshInstance3D *PhysXClothPreviewPlugin::_hand() const {
	return ObjectDB::get_instance<MeshInstance3D>(hand_id);
}

// The hand under the mouse at the depth it was grabbed at, no further than the cloth lets the held part go.
void PhysXClothPreviewPlugin::_carry(Camera3D *p_camera, const Vector2 &p_screen) {
	MeshInstance3D *hand = _hand();
	if (hand == nullptr) {
		return;
	}
	const Vector3 from = p_camera->project_ray_origin(p_screen);
	const Vector3 dir = p_camera->project_ray_normal(p_screen);
	const float along = dir.dot(-p_camera->get_global_basis().get_column(2));
	if (along <= 0.001f) {
		return;
	}
	Vector3 p = from + dir * (hand_depth / along);
	if (PhysXSkinnedCloth3D *skinned = ObjectDB::get_instance<PhysXSkinnedCloth3D>(hand_cloth)) {
		p = skinned->limit_grab_position(hand, p);
	}
	hand->set_global_position(p);
}

void PhysXClothPreviewPlugin::_let_go() {
	MeshInstance3D *hand = _hand();
	hand_id = ObjectID();
	if (hand == nullptr) {
		hand_cloth = ObjectID(); // freed with its scene; the cloths hold it by ID too
		return;
	}
	if (PhysXCloth3D *flat = ObjectDB::get_instance<PhysXCloth3D>(hand_cloth)) {
		flat->release(hand);
	} else if (PhysXSkinnedCloth3D *skinned = ObjectDB::get_instance<PhysXSkinnedCloth3D>(hand_cloth)) {
		skinned->release(hand);
	}
	hand->queue_free();
	hand_cloth = ObjectID();
}

EditorPlugin::AfterGUIInput PhysXClothPreviewPlugin::forward_3d_gui_input(Camera3D *p_camera, const Ref<InputEvent> &p_event) {
	if (!PhysXClothEditorPreview::running) {
		return EditorPlugin::AFTER_GUI_INPUT_PASS;
	}
	Ref<InputEventMouseButton> mb = p_event;
	if (mb.is_valid() && mb->get_button_index() == MouseButton::LEFT) {
		if (mb->is_pressed()) {
			// A click off the cloth selects as usual.
			return _grab_at(p_camera, mb->get_position()) ? EditorPlugin::AFTER_GUI_INPUT_STOP : EditorPlugin::AFTER_GUI_INPUT_PASS;
		}
		if (_hand() != nullptr) {
			_let_go();
			return EditorPlugin::AFTER_GUI_INPUT_STOP;
		}
	}
	Ref<InputEventMouseMotion> mm = p_event;
	if (mm.is_valid() && _hand() != nullptr) {
		_carry(p_camera, mm->get_position());
		return EditorPlugin::AFTER_GUI_INPUT_STOP;
	}
	return EditorPlugin::AFTER_GUI_INPUT_PASS;
}
