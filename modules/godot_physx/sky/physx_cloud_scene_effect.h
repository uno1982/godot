/**************************************************************************/
/*  physx_cloud_scene_effect.h                                            */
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

#include "core/math/projection.h"
#include "core/os/mutex.h"
#include "core/templates/hash_map.h"
#include "scene/resources/compositor.h"
#include "servers/rendering/rendering_device.h"

class RenderData;

// PhysXSkyAtmosphere3D's volumetric clouds in front of geometry (cloud_depth_aware): before the transparent pass, a
// compute pass at a fraction of the frame's size marches each pixel's way from the camera to the surface it sees when
// that surface is inside the cloud layer's reach (the sky's own march, its noise and tables), a temporal pass blends it
// with the last frame's (reprojected by world position), and a blended fullscreen triangle lays it over the frame,
// matched to each pixel by distance. Geometry beyond the layer's far side takes the sky's own clouds for its
// direction, and the sky's pixels are the sky's: one method on both sides of the horizon. One view at a time, each
// with its own history.
class PhysXCloudSceneEffect : public CompositorEffect {
	GDCLASS(PhysXCloudSceneEffect, CompositorEffect);

public:
	struct Params {
		// Render-thread RIDs, the sky's (made once): the cloud parameters (a uniform buffer), the noise, the tables.
		RID cloud_params;
		RID base_noise;
		RID detail_noise;
		RID weather;
		RID transmittance;
		RID sky_view;
		RID aerial; // the sky's aerial perspective table (3D)
		Vector3 origin; // the sky node's position (sea level), world meters
		float sky_intensity = 1.0f; // the sky shader's scale on what the march returns
		float resolution = 0.5f; // of the frame's size, each way
		// The layer, as the march's parameters have it (km from the planet's center): the composite matches pixels to
		// texels by where their rays stop counting cloud.
		float ground_radius = 6360.0f;
		float layer_bottom = 6362.0f;
		float layer_top = 6364.5f;
		float max_march = 80.0f;
		uint32_t epoch = 0; // a change drops the histories
		// The sky's clouds (its trace, indexed by direction through sky_clouds_vp): what geometry beyond the layer gets.
		RID sky_clouds;
		Projection sky_clouds_vp;
		bool enabled = false;
	};
	void set_params(const Params &p_params);

	PhysXCloudSceneEffect();
	~PhysXCloudSceneEffect();

private:
	Mutex mutex;
	Params params;

	struct View {
		RID current; // this frame's march: light (rgb), transmittance (a)
		RID position; // the world position each texel marched to (xyz, meters), where it stopped counting cloud (w, km)
		RID history;
		RID history_position;
		RID result; // blended with the history: what the composite reads
		Size2i size;
		RID composite_params; // a uniform buffer
		Projection prev_view_proj; // world -> last frame's clip space
		Vector3 prev_camera;
		bool valid = false;
	};
	View views[2];
	uint32_t epoch = 0;

	bool failed = false;
	RID march_shader, march_pipeline;
	RID temporal_shader, temporal_pipeline;
	RID composite_shader;
	RID linear_sampler, repeat_sampler, nearest_sampler;
	HashMap<int64_t, RID> composite_pipelines; // per framebuffer format

	bool _ensure(RenderingDevice *p_rd);
	void _ensure_view(RenderingDevice *p_rd, View &r_view, const Size2i &p_size);
	static void _free_view(RenderingDevice *p_rd, View &r_view);
	void _render(int p_callback_type, const RenderData *p_render_data);

protected:
	static void _bind_methods() {}
};
