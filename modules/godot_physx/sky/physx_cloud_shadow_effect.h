/**************************************************************************/
/*  physx_cloud_shadow_effect.h                                           */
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

// PhysXSkyAtmosphere3D's cloud shadows on the scene: after the transparent pass, each pixel's world position (from
// depth) looks up the cloud shadow map where its way to the sun crosses the cloud layer's bottom, and the frame is
// darkened there (a blended fullscreen triangle: the Mobile renderer's color buffer can't be a storage image). One
// view at a time on its own slice, as the light shafts.
class PhysXCloudShadowEffect : public CompositorEffect {
	GDCLASS(PhysXCloudShadowEffect, CompositorEffect);

public:
	struct Params {
		RID shadow_map; // render-thread RID, may be invalid until the first trace
		Vector3 origin; // the sky node's position (sea level), world meters
		Vector2 center_km; // the shadow map's center, km from the origin over x and z
		float half_extent_km = 10.0f;
		float bottom_km = 2.0f; // the cloud layer's bottom above sea level
		Vector3 to_sun = Vector3(0, 1, 0);
		float strength = 0.0f; // 0: nothing drawn
		float camera_transmittance = 1.0f; // the clouds' at the camera: the sun light is already dimmed by it
	};
	void set_params(const Params &p_params);

	PhysXCloudShadowEffect();
	~PhysXCloudShadowEffect();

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
