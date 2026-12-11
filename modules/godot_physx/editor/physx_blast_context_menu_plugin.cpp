/**************************************************************************/
/*  physx_blast_context_menu_plugin.cpp                                   */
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

#include "physx_blast_context_menu_plugin.h"

#ifdef GODOT_PHYSX_BLAST

#include "physx_blast_fracture_dialog.h"

#include "core/io/resource_loader.h"
#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "core/object/object.h"
#include "scene/3d/mesh_instance_3d.h"
#include "scene/main/node.h"
#include "scene/resources/texture.h"

void PhysXBlastFractureMenuPlugin::get_options(const OptionsData &p_data) {
	// The base stores p_data; the manager hands it to the callback of the
	// item that gets clicked.
	EditorContextMenuPlugin::get_options(p_data);

	if (target_slot == CONTEXT_SLOT_SCENE_TREE) {
		const Array nodes = p_data.get("selected_nodes", Array());
		if (nodes.size() != 1) {
			return;
		}
		MeshInstance3D *mi = Object::cast_to<MeshInstance3D>((Object *)nodes[0]);
		if (!mi || mi->get_mesh().is_null()) {
			return;
		}
		add_context_menu_item(TTR("Fracture with Blast..."), callable_mp(this, &PhysXBlastFractureMenuPlugin::_on_scene_tree_option), Ref<Texture2D>());
	} else if (target_slot == CONTEXT_SLOT_FILESYSTEM) {
		const PackedStringArray files = p_data.get("selected_files", PackedStringArray());
		if (files.size() != 1) {
			return;
		}
		const String type = ResourceLoader::get_resource_type(files[0]);
		if (type.is_empty() || !ClassDB::is_parent_class(type, "Mesh")) {
			return;
		}
		add_context_menu_item(TTR("Fracture with Blast..."), callable_mp(this, &PhysXBlastFractureMenuPlugin::_on_filesystem_option), Ref<Texture2D>());
	}
}

void PhysXBlastFractureMenuPlugin::_on_scene_tree_option(const Dictionary &p_data) {
	const Array nodes = p_data.get("selected_nodes", Array());
	if (nodes.is_empty() || !dialog) {
		return;
	}
	Node *node = Object::cast_to<Node>((Object *)nodes[0]);
	if (!node) {
		return;
	}
	dialog->open_for_node(node);
}

void PhysXBlastFractureMenuPlugin::_on_filesystem_option(const Dictionary &p_data) {
	const PackedStringArray files = p_data.get("selected_files", PackedStringArray());
	if (files.is_empty() || !dialog) {
		return;
	}
	dialog->open_for_mesh_resource(files[0]);
}

PhysXBlastFractureMenuPlugin::PhysXBlastFractureMenuPlugin(ContextMenuSlot p_target_slot, PhysXBlastFractureDialog *p_dialog) :
		target_slot(p_target_slot), dialog(p_dialog) {
}

#endif // GODOT_PHYSX_BLAST
