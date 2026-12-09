/**************************************************************************/
/*  physx_water_source_3d.h                                               */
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

class PhysXFlowingWater3D;

// A spring, pipe or drain for a PhysXFlowingWater3D, placed in the scene: water comes in (rate > 0) or goes out
// (rate < 0) over a disc of radius meters around the node, every physics step, wherever the node is now.
class PhysXWaterSource3D : public Node3D {
	GDCLASS(PhysXWaterSource3D, Node3D);

	NodePath water;
	float rate = 1.0f;
	float radius = 1.0f;
	bool enabled = true;
	ObjectID attached;

	void _attach();
	void _detach();

protected:
	void _notification(int p_what);
	static void _bind_methods();

public:
	void set_water(const NodePath &p_path);
	NodePath get_water() const { return water; }
	void set_rate(float p_rate);
	float get_rate() const { return rate; }
	void set_radius(float p_radius);
	float get_radius() const { return radius; }
	void set_enabled(bool p_enabled);
	bool is_enabled() const { return enabled; }

	// The water it feeds: water if set, else the nearest PhysXFlowingWater3D above it in the tree, else the one in
	// the scene whose grid it's over.
	PhysXFlowingWater3D *find_water() const;
	PackedStringArray get_configuration_warnings() const override;

	PhysXWaterSource3D();
};
