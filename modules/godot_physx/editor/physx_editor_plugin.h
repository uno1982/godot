/**************************************************************************/
/*  physx_editor_plugin.h                                                 */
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

#include "editor/inspector/editor_inspector.h"
#include "editor/plugins/editor_plugin.h"
#include "editor/scene/3d/gizmos/gizmo_3d_helper.h"
#include "editor/scene/3d/node_3d_editor_gizmos.h"

// Viewport gizmo for PhysXParticleFluid3D: a wireframe box for the spawn region
// (with drag handles), a ring for the emission radius and an arrow for the
// emission velocity.
class PhysXParticleFluid3DGizmoPlugin : public EditorNode3DGizmoPlugin {
	GDCLASS(PhysXParticleFluid3DGizmoPlugin, EditorNode3DGizmoPlugin);

	Ref<Gizmo3DHelper> helper;

public:
	bool has_gizmo(Node3D *p_spatial) override;
	String get_gizmo_name() const override;
	int get_priority() const override;
	bool is_selectable_when_hidden() const override;
	void redraw(EditorNode3DGizmo *p_gizmo) override;

	String get_handle_name(const EditorNode3DGizmo *p_gizmo, int p_id, bool p_secondary) const override;
	Variant get_handle_value(const EditorNode3DGizmo *p_gizmo, int p_id, bool p_secondary) const override;
	void begin_handle_action(const EditorNode3DGizmo *p_gizmo, int p_id, bool p_secondary) override;
	void set_handle(const EditorNode3DGizmo *p_gizmo, int p_id, bool p_secondary, Camera3D *p_camera, const Point2 &p_point) override;
	void commit_handle(const EditorNode3DGizmo *p_gizmo, int p_id, bool p_secondary, const Variant &p_restore, bool p_cancel) override;

	PhysXParticleFluid3DGizmoPlugin();
};

// Viewport gizmo for PhysXCloth3D: the rest grid outline with drag handles for
// its size, dots on the pinned vertices, and an arrow for the wind direction.
class PhysXCloth3DGizmoPlugin : public EditorNode3DGizmoPlugin {
	GDCLASS(PhysXCloth3DGizmoPlugin, EditorNode3DGizmoPlugin);

	Ref<Gizmo3DHelper> helper;

public:
	bool has_gizmo(Node3D *p_spatial) override;
	String get_gizmo_name() const override;
	int get_priority() const override;
	bool is_selectable_when_hidden() const override;
	void redraw(EditorNode3DGizmo *p_gizmo) override;

	String get_handle_name(const EditorNode3DGizmo *p_gizmo, int p_id, bool p_secondary) const override;
	Variant get_handle_value(const EditorNode3DGizmo *p_gizmo, int p_id, bool p_secondary) const override;
	void begin_handle_action(const EditorNode3DGizmo *p_gizmo, int p_id, bool p_secondary) override;
	void set_handle(const EditorNode3DGizmo *p_gizmo, int p_id, bool p_secondary, Camera3D *p_camera, const Point2 &p_point) override;
	void commit_handle(const EditorNode3DGizmo *p_gizmo, int p_id, bool p_secondary, const Variant &p_restore, bool p_cancel) override;

	PhysXCloth3DGizmoPlugin();
};

// Viewport gizmo for PhysXVehicleWheel3D: a line for the full suspension
// travel range (node origin = max compression, down to full droop) plus a
// wireframe ring showing where the wheel will actually settle at rest --
// computed from the parent PhysXVehicle3D's mass and this wheel's own
// suspension_stiffness, the same sprung-mass-per-wheel assumption
// configure_vehicle4w() itself uses. Lets a scene author judge ride height/
// ground clearance directly in the editor instead of only finding out once
// the suspension settles in Play.
class PhysXVehicleWheel3DGizmoPlugin : public EditorNode3DGizmoPlugin {
	GDCLASS(PhysXVehicleWheel3DGizmoPlugin, EditorNode3DGizmoPlugin);

public:
	bool has_gizmo(Node3D *p_spatial) override;
	String get_gizmo_name() const override;
	int get_priority() const override;
	bool is_selectable_when_hidden() const override;
	void redraw(EditorNode3DGizmo *p_gizmo) override;

	PhysXVehicleWheel3DGizmoPlugin();
};

// Simulate / Bake / Clear on a PhysXFlowingWater3D's inspector: run the water in the editor until it settles, then
// save it (next to the scene, as LightmapGI saves its data) for the game to start from.
class EditorInspectorPluginPhysXFlowingWater : public EditorInspectorPlugin {
	GDCLASS(EditorInspectorPluginPhysXFlowingWater, EditorInspectorPlugin);

	void _simulate_toggled(bool p_on, ObjectID p_water);
	void _bake(ObjectID p_water);
	void _clear(ObjectID p_water);

public:
	virtual bool can_handle(Object *p_object) override;
	virtual void parse_begin(Object *p_object) override;
};

// Viewport gizmo for PhysXWaterSource3D: the level disc the water comes in over (blue, an arrow coming down into it)
// or goes out through (orange, an arrow leaving it downward, for a drain).
class PhysXWaterSource3DGizmoPlugin : public EditorNode3DGizmoPlugin {
	GDCLASS(PhysXWaterSource3DGizmoPlugin, EditorNode3DGizmoPlugin);

public:
	bool has_gizmo(Node3D *p_spatial) override;
	String get_gizmo_name() const override;
	int get_priority() const override;
	bool is_selectable_when_hidden() const override;
	void redraw(EditorNode3DGizmo *p_gizmo) override;

	PhysXWaterSource3DGizmoPlugin();
};

// Viewport gizmo for PhysXFlowingWater3D: the grid's square at the node (in world axes: the grid doesn't turn with the
// node), and the level water fills to on start (fill_on_start).
class PhysXFlowingWater3DGizmoPlugin : public EditorNode3DGizmoPlugin {
	GDCLASS(PhysXFlowingWater3DGizmoPlugin, EditorNode3DGizmoPlugin);

public:
	bool has_gizmo(Node3D *p_spatial) override;
	String get_gizmo_name() const override;
	int get_priority() const override;
	bool is_selectable_when_hidden() const override;
	void redraw(EditorNode3DGizmo *p_gizmo) override;

	PhysXFlowingWater3DGizmoPlugin();
};

#ifdef GODOT_PHYSX_BLAST
class PhysXBlastFractureDialog;

// Viewport gizmo for PhysXDestructible3D -- registers real per-triangle
// collision geometry (PhysXDestructible3D::generate_triangle_mesh(), same
// mechanism MeshInstance3DGizmoPlugin uses) so it can be clicked directly in
// the viewport like a real mesh, not just via the Scene dock. Also draws the
// selection-box outline itself (PhysXDestructible3D::get_aabb()) -- normally
// a VisualInstance3D gets this automatically from the editor, but this class
// deliberately isn't one (see its own class doc comment on why), so the
// gizmo has to do it manually here instead.
class PhysXDestructible3DGizmoPlugin : public EditorNode3DGizmoPlugin {
	GDCLASS(PhysXDestructible3DGizmoPlugin, EditorNode3DGizmoPlugin);

public:
	bool has_gizmo(Node3D *p_spatial) override;
	String get_gizmo_name() const override;
	int get_priority() const override;
	bool is_selectable_when_hidden() const override;
	void redraw(EditorNode3DGizmo *p_gizmo) override;

	PhysXDestructible3DGizmoPlugin();
};
#endif

class PhysXEditorPlugin : public EditorPlugin {
	GDCLASS(PhysXEditorPlugin, EditorPlugin);

#ifdef GODOT_PHYSX_BLAST
	PhysXBlastFractureDialog *blast_fracture_dialog = nullptr;
#endif

public:
	PhysXEditorPlugin();
};
