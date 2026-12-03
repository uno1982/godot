/**************************************************************************/
/*  physx_aerial_perspective_effect.h                                     */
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

#include "core/os/mutex.h"
#include "core/templates/hash_map.h"
#include "scene/resources/compositor.h"
#include "servers/rendering/rendering_device.h"

class RenderData;

// PhysXSkyAtmosphere3D's aerial perspective on geometry (Unreal's): before the transparent pass, each opaque pixel's
// distance and direction (from depth) look up the sky's aerial perspective table, and the frame sinks into the air in
// front of it: frame * transmittance + the air's light (a blended fullscreen triangle, into the multisampled color
// buffer with MSAA so the resolve keeps it). Transparent objects are drawn after it and don't get it. One view at a
// time on its own slice.
class PhysXAerialPerspectiveEffect : public CompositorEffect {
	GDCLASS(PhysXAerialPerspectiveEffect, CompositorEffect);

public:
	struct Params {
		RID aerial; // render-thread RID: the sky's table (3D)
		Vector3 origin; // the sky node's position (sea level), world meters
		float planet_radius = 6360.0f; // km
		float depth_km = 160.0f; // the table's depth
		float start_km = 0.1f;
		float distance_scale = 1.0f; // 0: nothing drawn
		float sky_intensity = 1.0f; // the sky shader's scale on the table's light
		Color night; // the night sky's glow, added to the air's light
	};
	void set_params(const Params &p_params);

	PhysXAerialPerspectiveEffect();
	~PhysXAerialPerspectiveEffect();

private:
	Mutex mutex;
	Params params;

	bool failed = false;
	RID shader;
	RID sampler;
	HashMap<int64_t, RID> pipelines; // per framebuffer format

	bool _ensure(RenderingDevice *p_rd);
	void _render(int p_callback_type, const RenderData *p_render_data);

protected:
	static void _bind_methods() {}
};
