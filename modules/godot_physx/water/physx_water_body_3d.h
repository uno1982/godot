/**************************************************************************/
/*  physx_water_body_3d.h                                                 */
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

#include "core/object/gdvirtual.gen.h"
#include "core/templates/local_vector.h"
#include "scene/3d/node_3d.h"

class MeshInstance3D;
class Texture2D;

// What floats on water (PhysXBuoyancy3D, PhysXBoat3D, PhysXWaterSpray3D, PhysXWaterWake3D) asks of it: its surface's
// height and velocity, and whether a body may disturb it. PhysXWaterSurface3D (still water with ripples and an ocean)
// and PhysXFlowingWater3D (water flowing over terrain) both are one. A script can extend it for water of its own.
class PhysXWaterBody3D : public Node3D {
	GDCLASS(PhysXWaterBody3D, Node3D);

	uint32_t layers = 1;
	bool receive_gi = false;

protected:
	// The mesh a water draws its surface with, null when it has none (yet). _update_surface_rendering() hands it the
	// settings below; a water calls it when it makes the mesh.
	virtual MeshInstance3D *_get_surface_mesh() const { return nullptr; }
	void _update_surface_rendering();

	static void _bind_methods();
	void _notification(int p_what);
	float _sample_height_excluding_wake_bind(Vector3 p_world_pos, Object *p_wake) const;

	GDVIRTUAL1RC(float, _sample_height, Vector3)
	GDVIRTUAL1RC(Vector3, _sample_velocity, Vector3)
	GDVIRTUAL1RC(bool, _covers, Vector3)

public:
	void set_layers(uint32_t p_layers);
	uint32_t get_layers() const { return layers; }
	// Whether the surface is lit by VoxelGI and SDFGI. Off by default: it's alpha blended, so under SDFGI (and PXTGI) it
	// would reflect the blurry sky of SDFGI's grid near the camera and the real one past it, with a seam between them.
	void set_receive_gi(bool p_enable);
	bool is_receiving_gi() const { return receive_gi; }

	static StringName group_name() { return SNAME("_physx_water_body"); }
	// The water a node floating with no water set floats on: in its world, the first whose area holds the node
	// (covers()), else the first in its world; null when there is none.
	static PhysXWaterBody3D *find_for(const Node3D *p_node);

	// Whether p_world_pos is over this water's area (a flowing water's grid); unbounded water covers everything.
	virtual bool covers(Vector3 p_world_pos) const;
	// The height of the water's surface over (or under) p_world_pos; -INF where there is none. A script's water without
	// _sample_height() is flat, at the node.
	virtual float sample_height(Vector3 p_world_pos) const;
	// The same without the wake p_wake draws (a body's own wake mustn't lift it).
	virtual float sample_height_excluding_wake(Vector3 p_world_pos, ObjectID p_wake) const { return sample_height(p_world_pos); }
	// The water's own velocity there (a current), horizontal; zero for still water.
	virtual Vector3 sample_velocity(Vector3 p_world_pos) const;
	virtual bool is_wet(Vector3 p_world_pos) const;

	// A body in the water, as a sphere, every physics tick while it's there (p_strength 0 to 1: how hard it
	// disturbs the water); clear_sphere() when it leaves. Water that a body can't disturb ignores both.
	virtual void submit_sphere(int p_owner, Vector3 p_world_pos, float p_radius, float p_strength = 1.0f) {}
	virtual void clear_sphere(int p_owner) {}

	// Wake grids (PhysXWaterWake3D) the water draws: register_wake() returns a slot, -1 when the water has no slot
	// left. A water that draws none (draws_wakes() false) never gets a wake: the wake doesn't simulate on it.
	virtual bool draws_wakes() const { return false; }
	virtual int register_wake(ObjectID p_wake) { return -1; }
	virtual void unregister_wake(int p_slot) {}
	virtual void set_wake_slot(int p_slot, const Ref<Texture2D> &p_height, const Vector4 &p_rect) {}

	// Water that makes the wake itself, in its own waves, instead of drawing a wake's grid (makes_wakes()):
	// PhysXWaterWake3D submits its hull every physics tick.
	struct WakePiece {
		Vector2 world_xz;
		float radius = 0.5f;
		float depth = 0.0f; // m the surface is pressed down
		float foam = 0.0f; // per second
		bool drift = true; // the foam drifts out with the hull's, or stays put
	};
	struct WakeHull {
		Vector2 bow, stern; // world xz
		float half_beam = 0.5f;
		float foam = 0.0f; // per second along the sides, at the bow
		float foam_push = 0.0f; // m/s foam is pushed out from the hull's line
		float foam_reach = 2.0f; // m, over what distance
		float profile[8] = { 1, 1, 1, 1, 1, 1, 1, 1 }; // the half-beam at 8 stations bow to stern, as fractions
		LocalVector<WakePiece> pieces;
	};
	virtual bool makes_wakes() const { return false; }
	// submit_sphere() for a body longer than it is wide: p_half_axis from its center to near its end (world xz), p_half_width
	// beside that line. Water that only knows round bodies takes the sphere of p_radius.
	virtual void submit_long_body(int p_owner, const Vector3 &p_world_pos, const Vector2 &p_half_axis, float p_half_width, float p_radius, float p_strength) {
		submit_sphere(p_owner, p_world_pos, p_radius, p_strength);
	}
	virtual void submit_wake(const WakeHull &p_hull) {}
};
