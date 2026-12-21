/**************************************************************************/
/*  physx_cloth_grabber_3d.h                                              */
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

class PhysXCloth3D;
class PhysXSkinnedCloth3D;

// Holds the part of a PhysXCloth3D or PhysXSkinnedCloth3D near it while
// grabbing is on: the cloth vertices (particles) within radius follow this
// node until it lets go. Put it under a
// hand, a camera or a pickup point and switch grabbing from code or keyframe
// it in an AnimationPlayer.
class PhysXClothGrabber3D : public Node3D {
	GDCLASS(PhysXClothGrabber3D, Node3D);

	NodePath cloth_path;
	float radius = 0.1f;
	bool grabbing = false;
	bool stop_at_cloth_limit = true;
	int held = 0; // vertices held at the last check

	Node *_get_cloth() const; // a PhysXCloth3D or PhysXSkinnedCloth3D, or null
	int _held_now(Node *p_cloth);
	int _grab(Node *p_cloth);
	void _update();
	void _let_go();
	void _stop_at_limit();

protected:
	void _notification(int p_what);
	static void _bind_methods();

public:
	void set_cloth(const NodePath &p_path);
	NodePath get_cloth() const { return cloth_path; }
	void set_radius(float p_radius);
	float get_radius() const { return radius; }
	void set_grabbing(bool p_grabbing);
	bool is_grabbing() const { return grabbing; }
	void set_stop_at_cloth_limit(bool p_stop) { stop_at_cloth_limit = p_stop; }
	bool is_stop_at_cloth_limit() const { return stop_at_cloth_limit; }

	bool is_holding() const { return held > 0; }
	int get_held_vertex_count() const { return held; }

	PackedStringArray get_configuration_warnings() const override;

	// After scripts that move it (priority 0), before the cloth reads where it is (PhysXSkinnedCloth3D: 100).
	PhysXClothGrabber3D() { set_process_priority(50); }
};
