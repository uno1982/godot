/**************************************************************************/
/*  physx_cloth_preview_plugin.h                                          */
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

#include "editor/plugins/editor_plugin.h"

class Button;
class Camera3D;
class HBoxContainer;
class MeshInstance3D;
class SpinBox;

// The cloth preview in the 3D toolbar: Simulate Cloth runs every PhysXCloth3D and PhysXSkinnedCloth3D in the edited
// scene in the editor (PhysXClothGrabber3D grabs too), so an AnimationPlayer's preview or a node moved with the gizmo
// moves the cloth live; Reset starts them over from their rest shape. Shown with a cloth or grabber selected (and while
// it runs). Nothing it does is saved; switching scenes stops it.
// While it runs, LMB on a cloth grabs it there (as PhysXClothGrabber3D would, through the cloth's grab API) and dragging
// carries it, on a plane facing the camera; letting go of the button lets go of the cloth.
class PhysXClothPreviewPlugin : public EditorPlugin {
	GDCLASS(PhysXClothPreviewPlugin, EditorPlugin);

	HBoxContainer *toolbar = nullptr;
	Button *simulate_button = nullptr;
	Button *reset_button = nullptr;
	bool saved_low_processor = false;
	SpinBox *radius_spin = nullptr;

	// The mouse grab: an unsaved helper node (a see-through sphere of the grab radius) the cloth holds on to.
	// By ID: the hand is a child of the edited scene, and goes with it if that scene is closed or reloaded mid-drag.
	ObjectID hand_id;
	ObjectID hand_cloth;
	float hand_depth = 0.0f; // along the camera's view direction

	MeshInstance3D *_hand() const;
	ObjectID previewed_scene; // the scene open when last checked

	void _simulate_toggled(bool p_on);
	void _reset();
	void _update_button();
	bool _grab_at(Camera3D *p_camera, const Vector2 &p_screen);
	void _carry(Camera3D *p_camera, const Vector2 &p_screen);
	void _let_go();

protected:
	void _notification(int p_what);

public:
	virtual String get_plugin_name() const override { return "PhysXClothPreview"; }
	virtual bool has_main_screen() const override { return false; }
	virtual bool handles(Object *p_object) const override;
	virtual void make_visible(bool p_visible) override;
	virtual EditorPlugin::AfterGUIInput forward_3d_gui_input(Camera3D *p_camera, const Ref<InputEvent> &p_event) override;

	PhysXClothPreviewPlugin();
};
