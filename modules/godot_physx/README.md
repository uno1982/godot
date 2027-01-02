# PhysX 3D physics module

A [PhysX 5](https://github.com/NVIDIA-Omniverse/PhysX) implementation of Godot's
`PhysicsServer3D`, in the same shape as the built-in Jolt and Godot Physics
backends. It is selected per project and every 3D physics node
(`RigidBody3D`, `CharacterBody3D`, `Area3D`, the joints, `RayCast3D`, …) works
against it unchanged.

The reason to use it over Jolt is **GPU rigid-body dynamics** on NVIDIA
hardware, and the room that a built-in backend leaves for GPU particle,
destruction and fluid effects that have no representation in the stock physics
interface. On the CPU alone, Jolt is the better choice.

## Godot version

This branch is the module on **Godot 4.8** (rebased onto `4.8-stable`). For
Godot 4.7 use the `physx5-4.7` branch, here and in the example project; it gets
fixes only.

## Example project and tests

Scenes and a regression-test suite for the module live in a separate Godot
project: [godot-physx-example](https://github.com/uno1982/godot-physx-example).
`demo/...` paths referenced in this document (such as the demo boat,
`demo/common/boat/boat.tscn`) are relative to that repository. Its `test/`
directory holds per-feature tests that run against a custom build: `test/cpu/`
headless, `test/gpu/` and `test/flow/` in a window (they need the renderer). See
the project's README for the run instructions. Its `master` branch goes with
this one; its `physx5-4.7` branch with Godot 4.7.

## Building

The PhysX 5 SDK is **not vendored** — it is built out of tree and linked in. The
module is skipped (with a one-line notice) unless an SDK is configured, so a
stock Godot build is unaffected.

### Prerequisites

On top of everything a normal Godot Windows editor build needs (Python, SCons,
Visual Studio with the C++ workload and Windows SDK, the D3D12 Agility SDK):

- **Python's `zstandard` package** — Godot 4.8's build needs it:
  `python -m pip install zstandard`, with the Python SCons runs on (Linux too:
  `python3 -m pip install --user zstandard`).
- **CMake** and **git** — the PhysX SDK builds with its own CMake.
- **CUDA Toolkit** — only for a GPU build (`--gpu`); built and tested against
  12.8. On Windows: `winget install Nvidia.CUDA --version 12.8` (installs to
  `C:\Program Files\NVIDIA GPU Computing Toolkit\CUDA\v12.8` and sets
  `CUDA_PATH`; open a fresh terminal afterwards). The end-user machine only
  needs an NVIDIA driver (`nvcuda.dll` / `libcuda.so.1`), not the toolkit.
  CUDA 13 works too, but needs a newer driver (R580+) and drops `sm_70`, so
  stick with 12.8.
- **Visual Studio 2026** works without Visual Studio 2022: add its individual
  component **"MSVC v143 – VS 2022 C++ x64/x86 build tools"**. The PhysX SDK
  and Flow are then built with v143 as on VS 2022 (so CUDA 12.8 still works;
  Blast brings its own compiler either way), and Godot builds with VS 2026's
  own compiler; they link together fine. It needs a CMake that knows VS 2026
  (the one VS 2026 installs does).

On **Linux**, on top of a normal Godot Linux editor build: **CMake**, **git**
and **clang** (the PhysX SDK is built with clang even when Godot itself is built
with GCC, the two link together fine). Tested with clang 18 and 22, and GCC
13 and 16 for Blast. For GPU builds nvcc might want an older GCC, point it
there with `NVCC_CCBIN` (Arch's `cuda` package already does).

Win64 / MSVC and Linux x86-64 are built and tested, CPU and GPU, with and
without Blast and Flow. On Linux `SCsub` copies `libPhysXGpu_64.so` and the
Blast and Flow `.so` files next to the binary and sets an `$ORIGIN` rpath so
they're found.

The `.so` files need the glibc of the machine that built them (or newer), so
build release SDKs on an older distro, not a rolling one. The
`nvidia/cuda:12.8.1-devel-ubuntu24.04` docker image works for both the GPU
and Blast builds.

### Step 1 — build the PhysX SDK

```
python modules/godot_physx/misc/build_physx.py            # CPU only
python modules/godot_physx/misc/build_physx.py --gpu      # + GPU dynamics / fluid
```

`--platform` defaults to the host OS (`windows` on Windows, `linuxbsd`
elsewhere) — pass it explicitly to be sure, e.g. `--platform linuxbsd --gpu`.
Run it on the machine you're building for.

This clones NVIDIA's PhysX repo (pinned) into a `physx-sdk/` folder next to the
Godot repo, applies the Godot-tuned preset, builds and installs it, then prints
the exact `scons` command for step 2. Pass `--src <dir>` to reuse an existing
PhysX checkout instead of cloning.

To build the SDK by hand instead: static libraries, static CRT
(`NV_USE_STATIC_WINCRT=True`, i.e. `/MT` on Windows), `release` config. Then
point scons at the install directory (the one containing `include/` and `bin/`)
with `physx_sdk=<path>` or the `PHYSX_SDK` environment variable.

### Step 2 — build the editor

```
scons platform=windows target=editor physx_sdk=<path from step 1>            # CPU
scons platform=windows target=editor physx_sdk=<path> physx_gpu=yes          # GPU
scons platform=linuxbsd target=editor physx_sdk=<path from step 1>           # Linux (CPU)
scons platform=linuxbsd target=editor physx_sdk=<path> physx_gpu=yes         # Linux (GPU)
```

For a **GPU** build, `SCsub` also copies `PhysXGpu_64.dll` (`libPhysXGpu_64.so`
on Linux) next to the built binary automatically (a real SCons dependency,
keyed on `physx_sdk=`'s own library — it only re-copies when that changes,
not on every build).

At startup a GPU build logs `PhysX: CUDA context ready on device '...'`; if no
usable CUDA device is found it warns and falls back to CPU simulation.

`build_physx.py` compiles native GPU code (SASS) for `sm_75` (Turing) through
`sm_120` (Blackwell), plus a PTX fallback the driver JITs for anything newer.
Older cards (Pascal `sm_61` and below) aren't targeted; widen the SASS list in
`misc/physx_patches/0002-gpu-turing-sm75-arch.patch` if you need one. A card
with no matching SASS still runs, but every kernel is JIT-compiled at load and
GPU dynamics is several times slower.

To confirm a stock build is unaffected, build with
`module_godot_physx_enabled=no` (or simply without an SDK configured).

### Optional — Blast SDK (`PhysXDestructible3D`)

Runtime mesh fracture/destruction (`PhysXDestructible3D`, the in-editor
fracture dialog) needs a second, separate SDK on top of PhysX: NVIDIA's
[NvBlast](https://github.com/NVIDIA-Omniverse/PhysX/tree/main/blast). It lives
in the *same* checkout `build_physx.py` clones for PhysX itself (a `blast/`
subdirectory of that monorepo, version-locked to the same release), builds
with its own premake5-based build system, and is entirely optional — the
module is skipped (again with a one-line notice) unless `blast_sdk=` is also
set, so a PhysX build without it is unaffected.

```
python modules/godot_physx/misc/build_physx.py --blast          # + CPU-only PhysX
python modules/godot_physx/misc/build_physx.py --gpu --blast    # + GPU PhysX
```

This builds PhysX as usual, then also runs Blast's own `build.bat`/`build.sh`
and prints the resulting SDK path plus the exact `scons` command for step 2.
Unlike PhysX's static libraries, Blast ships as DLLs (`.so` on Linux):
`NvBlast`, `NvBlastGlobals`, `NvBlastExtAuthoring`, `NvBlastExtShaders`.
`SCsub` copies all four next to the built binary when `blast_sdk=` is set,
same as the GPU library above.

On Linux Blast is built with your own GCC instead of NVIDIA's build
container (`build.sh --no-docker`, patch 0005 makes that work). The first run
downloads about 3 GB of deps into `~/.cache/packman`.

```
scons platform=windows target=editor physx_sdk=<path> blast_sdk=<path from --blast>            # CPU
scons platform=windows target=editor physx_sdk=<path> physx_gpu=yes blast_sdk=<path from --blast>  # GPU
scons platform=linuxbsd target=editor physx_sdk=<path> blast_sdk=<path from --blast>           # Linux (CPU)
scons platform=linuxbsd target=editor physx_sdk=<path> physx_gpu=yes blast_sdk=<path from --blast> # Linux (GPU)
```

To build the SDK by hand instead: point scons at the Blast install directory
(the one containing `include/` and `bin/`) with `blast_sdk=<path>` or the
`BLAST_SDK` environment variable.

To confirm a Blast-less build still works, build with `physx_sdk=` set but no
`blast_sdk=` — `PhysXDestructible3D` and the fracture dialog simply won't be
registered.

### Optional — NVIDIA Flow (`PhysXFlow3D`)

Smoke, fire and dust (`PhysXFlow3D`, `PhysXFlowEmitter3D`) need NVIDIA Flow,
the `flow/` subdirectory of the same PhysX monorepo. Like Blast it is entirely
optional: without `flow_sdk=` the Flow nodes simply aren't registered, and
scenes that use them open with placeholders.

```
python modules/godot_physx/misc/build_physx.py --flow                  # + CPU-only PhysX
python modules/godot_physx/misc/build_physx.py --gpu --blast --flow    # everything
```

This runs Flow's own `build.bat`/`build.sh` after PhysX (and Blast), and ends
with one `scons` command for everything built, e.g.:

```
scons platform=windows target=editor physx_sdk=<path> physx_gpu=yes blast_sdk=<path> flow_sdk=<PhysX checkout>/flow
```

`flow_sdk=` is the checkout's `flow/` directory itself. To build Flow by hand,
run its script from that directory; MSVC 14.44 needs warning C4756 silenced
(the script does this for you):

```
cd <PhysX checkout>/flow
set CL=/wd4756
build.bat
```

Nothing is linked: Flow's loader opens `nvflow.dll` and `nvflowext.dll`
(`libnvflow.so` and `libnvflowext.so` on Linux) at run time, and `SCsub`
copies both next to the built binary. Without them the Flow
nodes show a configuration warning and stay inert.

### Optional — Alembic (`PhysXGroom` importer)

Hair grooms are imported from Alembic (`.abc`) files, which takes the Alembic
and Imath libraries. Only the **editor** needs them: an imported groom is an
ordinary resource, so export templates and exported games build and run
without them. Without `alembic_sdk=` the editor just has no `.abc` importer;
`PhysXGroom3D` and already-imported grooms still work.

```
python modules/godot_physx/misc/build_physx.py --gpu --blast --flow --alembic
```

`--alembic` clones Alembic 1.8.12 and Imath 3.2.3 into an `alembic-sdk`
directory beside the PhysX checkout, builds both as static libraries (Ogawa
only, the static CRT on Windows as Godot links it) and adds
`alembic_sdk=<that directory>/install` to the printed `scons` command. To
build them by hand, use the same CMake options: see `build_alembic()` in
`misc/build_physx.py`. Alembic 1.8.12 needs **CMake 3.29 or newer**; Ubuntu
22.04 ships 3.22, so there install a newer one first (for example
`python3 -m pip install --user "cmake>=3.29"`, with `~/.local/bin` on `PATH`).
Both are BSD-3-Clause, and `SCsub` copies their notice,
`ALEMBIC-LICENSE.md`, next to the editor (see License below).

## Exporting a game

Godot's downloadable export templates don't contain this module, so a game
exports with a template you build yourself, **with the same options as the
editor** (`physx_gpu`, `blast_sdk`, `flow_sdk`):

```
scons platform=windows target=template_release physx_sdk=<path> physx_gpu=yes blast_sdk=<path> flow_sdk=<path>
scons platform=windows target=template_debug   physx_sdk=<path> physx_gpu=yes blast_sdk=<path> flow_sdk=<path>
```

(`platform=linuxbsd` for Linux.) Both land in `bin/` next to the editor, and
`SCsub` copies the module's libraries there too. In the export preset, set
**Custom Template → Release / Debug** to those binaries. Until you do, the
export dialog reports that no export template was found: there are no
official templates for this build, and the custom path is what replaces them.

Alternatively, install them as this version's templates: copy them into the
editor's export templates folder (**Editor → Manage Export Templates → Open
Folder**, then the `<version>` folder, e.g. `4.8.stable`; create it if missing) named
`windows_release_x86_64.exe` / `windows_debug_x86_64.exe` (Linux:
`linux_release.x86_64` / `linux_debug.x86_64`), **with the module's libraries
next to them**. Presets then need no custom path.

The editor then ships the libraries with the game by itself: when exporting
for Windows or Linux it copies them from the **folder of the export template**
the preset uses (the custom template's, or else the editor's templates folder
for this version) next to the exported executable, along with
`PHYSX-LICENSE.txt` (the BSD-3-Clause notice the binaries must carry). Because
they come from the template's folder, a Windows editor exporting with a Linux
template folder ships the Linux `.so` files. If one is missing there, the
export warns and says what the game loses:

| Library | Without it |
| --- | --- |
| `NvBlast.dll`, `NvBlastGlobals.dll`, `NvBlastExtAuthoring.dll`, `NvBlastExtShaders.dll` (`libNvBlast*.so`) | the game doesn't start (Blast is linked at load time) |
| `PhysXGpu_64.dll` (`libPhysXGpu_64.so`, ~350 MB) | PhysX runs on the CPU; the game logs which file is missing |
| `nvflow.dll`, `nvflowext.dll` (`libnvflow*.so`) | the Flow nodes stay inert |

On Linux the binary looks for the `.so` files next to itself (`SCsub` sets an
`$ORIGIN` rpath). macOS and web aren't supported by the module yet.

### Android (arm64, CPU only)

Android games use the CPU PhysX SDK, Blast and Flow, built for Android with
the NDK Godot's Android build uses: install the Android SDK, the NDK version
`platform/android/detect.py` names and CMake + Ninja (the Android SDK
manager's `cmake` package has both), set `ANDROID_HOME`, then:

```
python modules/godot_physx/misc/build_physx.py --platform android --blast --flow --src <a separate PhysX checkout>
(cd platform/android/java && ./gradlew clean)   # before scons: it empties the folder scons fills
scons platform=android target=template_debug   arch=arm64 <the printed physx_sdk= blast_sdk= flow_sdk=>
scons platform=android target=template_release arch=arm64 <the printed physx_sdk= blast_sdk= flow_sdk=>
cd platform/android/java && ./gradlew generateGodotTemplates
```

Blast's and Flow's own builds have no Android target, so `--blast` and
`--flow` build them with `misc/blast_android` and `misc/flow_android` instead:
Blast as static libraries linked into the game, Flow's `libnvflow.so` and
`libnvflowext.so` packed into the templates by `SCsub`. Flow's shaders come
from its own build for the machine you build on, which `--flow` runs first
(the module only uses their SPIR-V, which is the same everywhere). The last
step packs the templates into `bin/android_debug.apk`, `bin/android_release.apk`
and `bin/android_source.zip`. Point the Android export preset's **Custom
Template → Debug / Release** at the two `.apk` files (or install them as this
version's templates), and enable **Project Settings → Rendering → Textures →
VRAM Compression → Import ETC2 ASTC**, which Android export needs. The module is
linked into the game's library, so nothing else is shipped.

Tested there (an Android 15 emulator and a Fire HD 8 tablet: Mali-G52, Fire OS 8
/ Android 11): rigid bodies, sleeping, joints, areas, ray
casts, `PhysXVehicle3D` and `PhysXTank3D` on the Compatibility and Mobile
renderers, the MPM fluid on the Mobile renderer (Vulkan compute; it matched
the desktop step for step), and Blast: `PhysXBlastAuthoring.fracture_mesh` and
`fracture_mesh_async` in the game, and a `PhysXDestructible3D` breaking into
pieces; and Flow on the Mobile renderer (simulated on Godot's RenderingDevice,
read back, and ray marched the same as on the desktop). Flow takes at most one
step per rendered frame, so on a slow device (8 fps on that tablet) the smoke
runs behind game time; MPM fluid at desktop particle counts is far too heavy
for a low-end mobile GPU. Other CPU-path
features (character bodies, motorcycles, CPU cloth and soft bodies, the other
compositor effects) are built in but untried there. Not available: GPU
dynamics and the PBD fluid (CUDA) and the Alembic importer. Only `arm64` is
built.

## Selecting the backend

**Project Settings → Physics → 3D → Physics Engine → `PhysX`**, or in
`project.godot`:

```
[physics]
3d/physics_engine="PhysX"
```

The choice is project-wide and applied at startup; it cannot be changed per
scene or at runtime.

## Project settings

Under `physics/physx_3d/simulation/`:

| Setting | Default | Meaning |
| --- | --- | --- |
| `solver_type` | `PGS` | `PGS` is PhysX's classic solver and matches the other backends' feel in large rigid-body scenes. `TGS` is steadier for joint chains under sustained external forces (wind, thrusters) but can be looser on joints in big mixed piles. GPU soft bodies need `TGS` for firm soft-vs-soft contact. |
| `enhanced_determinism` | `false` | Makes the CPU simulation reproducible across runs on the same binary and platform, independent of worker-thread count and API call order. It is **not** cross-platform deterministic and has a performance cost. Enabling it forces the CPU solver even when a CUDA device is present, because the GPU solver is never deterministic. |
| `gpu_dynamics` | `true` | GPU builds only. When off, no CUDA context is made and the scene runs on the CPU solver, as on a machine without CUDA (`PhysX.is_gpu_available()` is `false`). Every step waits for the GPU's results, so the CPU solver can be faster when the GPU is busy with other work (heavy rendering, a voice or language model on the same card) or the scene has few awake bodies but many joints, such as ragdolls. The GPU features fall back as they do without CUDA: `PhysXParticleFluid3D` and `PhysXGranular3D` on `Auto` use the MPM solver (compute shaders, any GPU), `PhysXCloth3D` on `Auto` uses its CPU solver, `SoftBody3D` on `Auto` runs on the CPU, and `PhysXSkinnedCloth3D` never needed CUDA. On the example project's playground (RTX 5070) the GPU path stepped a ball pile in 8–9.5 ms against the CPU's 11 ms with the GPU idle, but 21–23 ms against 7.6 ms with another program keeping the GPU about 90% busy. Measure both in your own scene. |
| `allow_sleep` | `true` | When off, no rigid body ever sleeps — the same as turning `RigidBody3D.can_sleep` off on every body. Useful for debugging or setups that need every body integrated every step. |
| `stabilization` | `true` | `PxSceneFlag::eENABLE_STABILIZATION` — damps low-mass stacked bodies toward rest so piles settle and sleep instead of jittering. Turn it off if it causes visible drift on very light bodies. |
| `max_depenetration_velocity` | `0.0` | The fastest (m/s) overlapping rigid bodies are pushed apart. `0` (the default) = unlimited, PhysX's own default. A cap (around `4`) lets bodies that start inside each other (spawns, a growing shape) ease apart instead of popping, but stacks and piles then sink into each other and slump: tall stacks of loose boxes no longer hold. Applies to `RigidBody3D`-style bodies, not to vehicles, cloth or fluids. |
| `max_linear_velocity`, `max_angular_velocity` | `500` m/s, `2700` °/s | The fastest a rigid body moves and spins, as Jolt's `limits/max_linear_velocity` and `max_angular_velocity` (same defaults), so a scene made on Jolt reaches the same top speeds. Applies to `RigidBody3D`-style bodies, not to vehicles, cloth or fluids. |
| `jointed_position_iterations`, `jointed_velocity_iterations` | `8`, `2` | Solver iterations of a body with joints (ragdoll bones, hinged props); a body without joints runs at 4 and 1. Fewer are cheaper but let joints stretch more: 16 collapsing ragdolls stepped about 34 % faster at 4 and 1 on the GPU path and about 19 % on the CPU path. On the GPU path the highest count of any body applies to the whole scene, so a scene with one jointed body pays for these counts on all of its bodies. |
| `cpu_worker_threads` | `0` (auto) | Size of the PhysX CPU task pool. `0` picks a value based on the active path: a small pool (2–4) when GPU dynamics is running, since the CPU mostly waits on the GPU each step; most of the machine otherwise. A fixed value overrides this in both cases — setting it high while on the GPU path will usually cost performance, not gain it. |

And `physics/physx_3d/soft_body/mode` — `Auto` / `CPU` / `GPU` for the stock
`SoftBody3D` node (see [Soft bodies](#soft-bodies--stock-softbody3d)).

The standard `physics/3d/sleep_threshold_linear`, `sleep_threshold_angular` and
`time_before_sleep` project settings also apply — they are mapped onto PhysX's
sleep energy threshold and wake counter.

### Physics on its own thread

The standard `physics/3d/run_on_separate_thread` setting is supported: the
PhysX step runs on the physics server's thread while the main thread processes
and renders the next frame. The module's own nodes (vehicles, `PhysXCloth3D`,
`PhysXParticleFluid3D`, `PXTGI3D`) follow the same rules as the stock bodies:
what they change outside `_physics_process()` reaches PhysX in order before
the next step, and the vehicles' getters read outside it return the state as
of the end of the last `_physics_process()`, as `RigidBody3D`'s do. Inside
`_physics_process()` everything reads and writes the live simulation.

### What a step costs

`PhysX.space_get_step_stats(get_world_3d().space)` returns what the last physics
step of a space cost and did: the time of each stage (force integration, area
overrides and overlaps, the solve, reading bodies back, signals and scripts) in
microseconds, and counts of bodies, contact pairs, triggers, joints and actors
added or removed. Read it from `_physics_process()` to see every step. It costs
nothing measurable. With GPU dynamics the contact-pair counts only cover the
pairs left to the CPU. In an engine built with a profiler (Tracy or Perfetto) the
same stages show up as zones named `PhysX: ...`.

## Lens dirt — `PhysXLensDirt3D`

Dust, smudges and droplet marks on the lens that light up where bright light
reaches it, the way other engines' bloom dirt masks do: the frame's bright
light, spread wide as a lens scatters it, multiplies a dirt texture and is
added on top. Any bright light lights it (sky, sun, fire, headlights, the
light shafts, Flow flames); clean (black) parts of the texture and dark parts
of the frame stay untouched. Add the node, give it a dirt texture (bright on
black, at the screen's aspect ratio: it's stretched to fit).

- `threshold` `0` (default): all light counts, brighter light more. Godot's
  default sky sits around `0.5` and only the sun's disk goes past `1`, so a
  threshold near `1` keeps the dirt to the brightest sources.
- Unlike `Environment.glow_map`, which multiplies Godot's glow by a texture
  (dimming it where the texture is dark), this only adds light.
- Forward+ and Mobile, about 0.05 ms at 1080p. Demo: the light shafts demos,
  key `3`; example texture `demo/common/textures/lens_dirt.png`.

## Lens flare — `PhysXLensFlare3D`

A camera lens flare: every bright part of the frame (sun, fire, headlights,
Flow flames) is reflected back over the screen as a row of soft, tinted
ghosts through the screen's center, plus a faint halo ring. It's image-based,
so no light needs tagging, and a light that's covered or leaves the frame
stops flaring. Add the node; that's all.

- The look is a `PhysXLensFlareSettings` resource (`settings`): ghost colors
  and scales (up to 8), chroma split, halo width / mask / fisheye
  compression, threshold, tint. Save it from the Inspector to reuse a look as
  a preset; with none, the node draws the default warm eight-ghost flare.
- Drawn after the light shafts and before `PhysXLensDirt3D`, so the flare
  lights a dirty lens too.
- Forward+ and Mobile, about 0.05 ms at 1080p. Demo: the light shafts demos,
  key `4`.

## Global illumination — `PXTGI3D` (experimental)

PXTGI: real-time bounce light with nothing to bake. Light from the sun, omni
and spot lights and emissive surfaces bounces off what it reaches, every
frame, and moving bodies take part as they move. Add the node anywhere in the
scene; hide it to turn it off (Godot's own lighting comes back).

Rays from the visible surfaces first follow what's on screen; where they
leave it, they continue against the scene's collision shapes, which stand in
for the geometry (a body's color comes from its mesh's material). Light
reaching off-screen surfaces is kept in a radiance cache, which also gives
multiple bounces.

- Only what has collision shapes bounces light off screen: box, sphere,
  capsule, cylinder, convex, concave (trimesh) and heightmap shapes.
  `Area3D` shapes are trigger volumes and take no part. Emissive meshes
  without a body count as their bounding box (not with `gi_mode` Disabled).
  `WorldBoundaryShape3D` and Blast chunks (`PhysXDestructible3D`) don't take
  part yet, except as what's on screen. Radiance-cache rays that leave the
  scene see the sky (or the background color).
- A body's look comes from the mesh under it, or else the mesh it sits
  under (a model with its collision body as a child), or else the first
  mesh beside it in a small group (up to 8 children): its albedo the colors
  of its surfaces averaged by their areas (a wall's thin colored trim tints
  it only as much as it covers; a surface PXTGI can't read is left out), its
  glow from its brightest surface, given off only where that surface is on
  the shape (a pot's thin light strip glows as a band, not the whole pot;
  a glow given in a node's metadata covers the whole shape). PXTGI reads a
  `StandardMaterial3D`'s albedo color but not its albedo texture's colors,
  and can't read a `ShaderMaterial` at all; give one a `pxtgi_albedo` and/or
  `pxtgi_emission` Color in its metadata (or put them on the
  `MeshInstance3D` or the physics body), or off screen it bounces as its
  albedo color (neutral gray for a `ShaderMaterial`) with no glow. The tags
  are read only by PXTGI: they don't change how the material draws.
- Glass lets the light through even when it has a collision shape: a body
  whose meshes are all drawn see-through (alpha transparency, less than half
  opaque on average, or an add, subtract or multiply blend) and don't glow is
  left out of the GI. Where the collision is a trimesh made from the drawn
  mesh, only the triangles on its glass surfaces are, so a door with a glass
  panel or a wall with its window can be one mesh; with any other shape, give
  the glass its own body. A glass `ShaderMaterial` needs a `pxtgi_albedo` with a
  low alpha to say so (Measure Materials tags it as solid), or hide its
  collision shape. The glass doesn't tint the light, and traced reflections
  don't show it.
- A `pxtgi_emission` Color must say how bright the material actually draws.
  It's read as sRGB, like an albedo color; its linear value is the glow's
  strength in the material's own units (nits with physical light units on):
  for a glow of `L`, use `Color(L, L, L).linear_to_srgb()`. PXTGI lights the
  scene from it, but the camera, reflection probes and PXTGI's own screen
  rays see what the shader draws. If the two differ (a shader that scales its
  `EMISSION` by a hidden factor, say, as some importers' converted materials
  do), probes and reflections disagree with PXTGI's light: a probe capturing
  far brighter lamps than the tag says blows out what it lights.
- **Measure Materials** (a button on a `PXTGI3D`'s inspector) does the
  tagging for a scene: it lists the materials PXTGI can't read in full
  (`ShaderMaterial`s with no `pxtgi_emission` tag on the material or its
  mesh, and `ShaderMaterial`s or textured `StandardMaterial3D`s with no
  `pxtgi_albedo`), each measured by drawing it (`PXTGIEmissionMeter`): with
  no light, so the glow shown is what the shader really draws, hidden
  multipliers included; then under an even white light and in a white sky's
  reflections, so the albedo shown is the share of light it bounces,
  textures and tints averaged over the surface: a dielectric's diffuse color,
  a metal's reflection (about its color when glossy, dimmer when rough, as
  Godot draws it). The ones that
  glow come ticked for a glow tag, and every one for an albedo tag; edit a
  glow to override it, untick what you don't want, and Tag Selected writes
  the tags (undoable) and saves materials kept in their own files.
  Double-click a row to go to a mesh using it. A glow that changes over time
  is tagged with its mean; a material inside an imported file can't be
  tagged (the tag would be lost on reimport), make it unique or save it to a
  file first. The tags are measured once: measure again after changing a
  material's textures or glow. Nothing is measured at run time, so the tags
  cost nothing in a game.
- A material's `AO` output above 1 multiplies all of its indirect light
  (PXTGI's included) instead of darkening it; keep it within 0–1.
  Converted materials can carry intensities far above 1 that their source
  engine clamps.
- **Characters** off screen (a character seen in a mirror, its shadow from a
  light behind the camera): by default PXTGI sees a character only through
  its collision shapes, which for a character with physical bones (a ragdoll)
  are the bones' capsules, following the animation while it isn't limp, in
  neutral gray (a bone isn't next to the character's mesh, so it takes no
  color from it). They shadow and block bounce light roughly; a character
  without physical bones isn't seen at all. To trace the character as
  itself, give its skinned `MeshInstance3D` a `pxtgi_traced` of `true` in
  its metadata (Inspector > Metadata; on a mesh inside an imported model,
  turn on Editable Children first): PXTGI then traces that mesh's own
  triangles, skinned to its pose every frame, and leaves out the capsules of
  that mesh's skeleton (the physics still uses them). Each triangle has
  its surface's color (its albedo color times its albedo texture at the
  triangle's middle, or a `pxtgi_albedo` tag), so a mirror shows the
  character's shape and colors, not its texture's fine detail or normal
  maps. It also shadows and blocks bounce light by its shape. Reflections
  don't take the screen's view inside its bounds (the side of the character
  the camera sees, its back from a camera behind it): they trace the mesh
  there, so a mirror in front of a third-person character shows its front.
  Its glow, if it has one, isn't traced. With reflections set to traced +
  probes, what a mirror shows of static surfaces takes its color from the
  probes' captures, which don't have a moving character where it is now:
  there a character's shadow doesn't show on the floor in the mirror (leave
  moving characters out of a probe's `cull_mask`, or the capture keeps them
  where they stood when it was made).
- Which triangles a traced mesh uses: its own **LODs**, the ones Godot's
  importer generates (the Import dock's *Generate LODs*, on by default for
  meshes in glTF, FBX and other scenes). PXTGI doesn't simplify meshes
  itself. For each surface it takes the coarsest LOD that still has that
  surface's share of a triangle budget: about 3000 for `true`, or the number
  given as `pxtgi_traced` (an int, e.g. `1500`); if every LOD has fewer, it
  uses the full surface. A LOD only drops triangles, so the vertices, bone
  weights and UVs stay the mesh's own and the skinning is exact. A mesh
  with no LODs (imported with Generate LODs off, or built in code) is traced
  at full detail: correct, but more triangles to trace and more vertices to
  skin each frame. The demo's mannequin has 13744 triangles; a budget of
  1000 lands on a 1716-triangle LOD, about the same shape in a mirror.
- Cost: the mesh is read once (its LODs, vertices, bone weights,
  textures; a GPU readback, so a brief hitch when it is first tagged), then
  each frame its vertices are skinned on the CPU and only its part of the
  geometry is uploaded. Tracing it costs GPU time where rays reach it (on
  an RTX 5070, about 0.3 ms more than its capsules with the character
  filling a large mirror, of which about 0.08 ms is tracing triangle meshes
  at all, which a scene with trimesh colliders pays already); the triangle
  budget changes that little.
- Lights: the sun is the brightest visible `DirectionalLight3D` that lights
  surfaces; of omni and spot lights, the 8 of each Godot draws that come
  nearest the camera, chosen every frame. Nodes added or removed are picked
  up within a few frames, from the scene tree's signals (no periodic walk
  of the whole scene).
- With physical light units on, lights and emission are taken at the
  strength Godot renders them (lumens, lux, `emission_intensity`, the
  camera's exposure).
- Forward+ only. It uses SDFGI as its switch: while visible it turns SDFGI on
  in the scene's `Environment` at cheap settings (two cascades) and replaces
  its light; hidden or removed, the environment's own SDFGI settings are back.
  Alpha-blended materials and volumetric fog can't take PXTGI's light and are
  lit by those two cascades, about 25 m around the camera.
  The module's water keeps out of them and reflects the real sky: no hard
  edge where they end. Under a roof, turn on its `receive_gi` or place a
  reflection probe there.
  The scene needs an `Environment`. While visible, Godot's SDFGI step is
  replaced in every world, so another `World3D` can't use SDFGI at the same
  time (VoxelGI alone is fine). Each viewport keeps its own history.
- Reflections: surfaces at or below `reflection_roughness_cutoff` (`0.5`)
  get traced reflections; rougher ones reflect the light PXTGI's rays found
  there, and the sky only as far as they saw it (probes still draw over it).
  Raising the cutoff into common materials' roughness costs a lot.
  `reflection_mode` picks Godot's own, traced on screen only, traced on
  screen and then against the collision shapes (the default), or that plus
  reflection probes.
- Reflection probes override PXTGI inside their box, as they do SDFGI and
  VoxelGI: a probe's cubemap replaces the traced reflections (any
  `intensity` above 0) and its ambient replaces the bounce light (any
  `ambient_mode` but `Disabled`). PXTGI skips tracing what a probe
  replaces (its box less its `blend_distance`), so probe-lit areas cost
  little. A probe with `ambient_mode` `Disabled` keeps PXTGI's bounce light
  and only supplies reflections; `intensity` 0 keeps the traced ones.
- Cost (RTX 5070, 1920×1080): about 0.5–0.8 ms in the demo rooms; in the
  physics playground (2,000 boxes being blown apart) about 2 ms with
  `rays_per_texel` `2`. `rays_per_texel` and `world_ray_distance` trade
  quality for speed.
- PXTGI writes Godot's GI buffers at the size Godot keeps them: full size by
  default, half with the project setting
  `rendering/global_illumination/gi/use_half_resolution`. At half size the last
  pass, which writes them, takes 0.07 ms instead of 0.20–0.24 ms at 1920×1080
  (the rest is traced at a quarter and half size either way): the frame's GPU
  time goes from 1.33 to 1.21 ms in the Cornell box demo and from 1.65 to
  1.45 ms in the reflections demo (RTX 5070). The saving grows with the
  screen's size: that pass works per pixel. The bounce light and reflections
  look the same; the cost is a thin line of light along the edges of objects
  in front of lit surfaces, where Godot's upscale takes light from the other
  side of the edge. Godot reads a half-size GI buffer the same way for VoxelGI
  and SDFGI, so they show the same line.
- `emissive_candidates` (default `6`) steadies the light from emissives: each
  point weighs that many and traces one, so light beside a strip doesn't crawl
  in a scene with many of them. More is steadier and costs a little more of the
  trace pass; a scene with no emissives pays nothing.
- The bounce light (light from surfaces and the sky; not direct light, not
  reflections) is averaged over frames: about 20 with the camera still, growing
  to 128 where it's steady (which calms the noise), down to 6 while the camera
  moves at 1 m/s or turns at 45 degrees a second (walking into a dark tunnel,
  the light from where it was fades faster). Where a light switches, flickers
  or moves, that part of the screen drops to the last 4 frames.
  `light_update_speed` (default `1.0`, `0.5` to `4`) divides the frame counts
  for a still camera: at `0.5` it's 40 growing to 256 and a change keeps 8, so
  the shade is smoother and changes show later; above `1` it follows changes
  sooner and is noisier. While the camera moves it changes little: 6 frames
  at `1` and below, 4 from `1.5` up. The cost is the same at any value. Light
  from off screen fades through
  the radiance cache over a second or two. At a camera cut or a teleport,
  `reset_history()` starts over from the new view (`reset_history(true)`
  empties the cache too).
- `debug_view` draws what PXTGI traces over the view: the rays of the
  surface point at `debug_point`, colored by how each ended (on screen, a
  collision shape, the sky, out of reach), or the radiance cache's cells;
  Stats draws nothing and `get_debug_stats()` returns the frame's counters
  (how many rays hit, the hit fraction this frame and accumulated). They
  read the GPU's results back every frame: a debugging aid.
- Demos: `demo/editor/rendering/gi_courtyard.tscn`, `gi_courtyard_night.tscn`,
  `gi_cornell_box.tscn`, `demo/cpu/physx_playground_gi.tscn` (key `G`),
  `gi_mirror_character.tscn` (a traced character in a mirror, first person).

## Mirrors — `PhysXMirror3D`

A flat mirror drawn by a scene capture, as Unreal's `SceneCaptureComponent2D`
draws one: a second camera renders the world into a texture, and the mirror's
glass shows it. It shows the real render (textures, normal maps, Godot's
lights and shadows, characters as drawn), at the cost of rendering what the
mirror sees again.

- Add a `PhysXMirror3D` on the mirror's surface: the glass is a rectangle of
  `size` in the node's XY plane, facing its +Z, and the node draws it. Each
  frame the capture camera sits at the viewing camera's eye mirrored through
  the glass, its near plane on the glass, so nothing behind the mirror is
  drawn into it. It renders in linear HDR and the glass shows it unshaded:
  the viewing camera tone maps it with the rest of the frame.
- It renders only while the glass is seen (in the camera's frustum, from its
  front), at `resolution_scale` of the camera's height (at most
  `max_resolution`), every `update_interval` frames. `cull_mask`, `far` and
  `lod_threshold` keep what it draws down.
- `gi`: with a `PXTGI3D` in the scene, PXTGI lights the capture as it lights
  the room, which costs PXTGI again at the capture's resolution. Off, the
  capture has direct light only and PXTGI doesn't run for it. The lens
  effects (flare, dirt, shafts) aren't drawn in the capture.
- `material`: a `ShaderMaterial` for the glass gets the capture as its
  `mirror_texture` uniform (sample it at `vec2(1.0 - UV.x, UV.y)`), to tint
  it, dim it or add dirt.
- The glass is on its own render layer (`glass_layers`) that the capture
  leaves out. In the editor the glass is a plain mirror-like surface: the
  capture follows the game's camera. One camera, not one per eye (XR shows
  both eyes the same view).

**Which to use** for a character in a mirror:

| | PXTGI traced (`pxtgi_traced`) | `PhysXMirror3D` |
| --- | --- | --- |
| Looks | The character's LOD, one color per triangle, lit by PXTGI | The real render |
| Surfaces | Any smooth surface, any number (curved metal, glossy floors) | One flat rectangle |
| Costs | Rays that reach the character | Drawing what the mirror sees again |
| Also | The character shadows and bounces PXTGI's light | Shows things without collision shapes |

In the demo's mirror room (`demo/editor/rendering/gi_mirror_character.tscn`,
P switches between them) on an RTX 5070 at 1280×720, the mannequin dancing
1.4 m from a 2.4 × 2.2 m mirror, GPU time for the frame including the capture:
PXTGI traced 1.3–1.4 ms; `PhysXMirror3D` lit by PXTGI 2.2–2.4 ms at the view's
full height, 1.7 ms at half, 1.55 ms at a quarter; without PXTGI in the capture
1.2 ms at full height (but what only bounce light lights reads dark). A
larger scene costs the capture more (it draws what the mirror sees), not
PXTGI's traced reflection. Both can be in one scene: a `PhysXMirror3D` for a
mirror to look into, `pxtgi_traced` for the character in glossy floors and
for its shadows.

## Optimize Shaders (editor tool)

**Project > Tools > Optimize Shaders...** finds the shaders a project's
materials use that could be one shader, and merges them. Every shader Godot
compiles is a set of render pipelines the graphics driver keeps in system
memory (tens of MB for a big one) that take time to compile and to free, and
two `Shader` resources with the same code are compiled twice. Exporters that
write a shader per material leave many: an Unreal project's material
instances, each baked into its own `VisualShader`, came to 313 shaders in a
test scene where 192 do the same.

- It reads the `ShaderMaterial`s saved in their own files (`.tres`, `.res`)
  under `res://` and groups the shaders whose code is the same, or differs
  only in its parameters' default values. Each group keeps the shader most
  of its materials use; the others' materials are moved onto it.
- Nothing looks different: a material that relied on a default the kept
  shader doesn't share gets that value set on itself. (Godot writes every
  parameter's value when it saves a material, so materials it saved don't
  rely on defaults.)
- Not merged: shaders whose code differs in anything else, a differing
  `instance uniform` or `global uniform` default (it can't be set on a
  material), shaders whose default textures differ (a `VisualShader`'s
  texture nodes: Godot hides those parameters from materials, so a material
  can't be given its own; shaders with the same textures still merge; the
  dialog counts these, as changing those nodes to Texture2D Parameter nodes
  would let them merge), and groups with no shader in its own file (one
  built into a file can't be used from another; save one as a `.tres`).
- Merge Selected moves the ticked groups' materials as one undoable action
  and saves them, keeping their UIDs. The changes are written to disk and can
  touch many files: back up the project or track it in version control first.
- The shaders no longer used stay on disk unless **Delete the shaders left
  unused** is ticked: then, after merging, a confirmation lists those no
  other file in the project depends on, and Delete moves them (and their
  `.uid` files) to the system trash; Keep Unused leaves them. Once they're
  deleted, undoing the merge needs them restored from the trash.
- Double-click a shader to find it in the FileSystem dock.
- Scripts can do the same with `PhysXShaderOptimizer` (`find_materials`,
  `find_groups`, `merge_group`); it needs a rendering device (not
  `--headless`), and a save made outside the editor may drop the files' UIDs.

## Collision layers and masks

As on Jolt and Godot Physics, a body is pushed by a contact only when its
`collision_mask` includes the other body's layer. If only one of two bodies
scans the other, the contact pushes that one and leaves the other as it is:
a crate whose mask leaves out the debris layer, while the debris scans the
crate's layer, pushes debris aside without being pushed back. To have two
bodies push each other, include each one's layer in the other's mask. This
applies between rigid bodies and vehicles; cloth, soft volumes and particles
collide with a body when either mask matches. (Up to 0.6.0 both bodies were
pushed when either mask matched.)

Use one-way contacts for pushing things around, not for piles: bodies resting
on bodies that don't scan them never feel settled (the ones below don't carry
their weight), so such a pile keeps moving and never sleeps. Jolt behaves the
same.

## Characters on debris piles

A `CharacterBody3D` rides the floor it stands on: the body's velocity at the
character's origin, spin included (as on Jolt and Godot Physics). On a pile
of loose boxes or rubble that reads as being shoved around whenever a box
shifts or tips underfoot. Put the debris on its own collision layer, include
that layer in the character's `collision_mask` and leave it out of its
`platform_floor_layers`: the character stands on, walks over and kicks the
debris, but doesn't ride its motion. Props and platforms on other layers
still carry it. The playground demo (`demo/cpu/physx_playground.tscn`) does
this with a `debris` layer.

## Area3D overrides

Areas detect rigid, kinematic and static bodies (`body_entered`,
`get_overlapping_bodies()`), as Godot Physics and Jolt do, moving areas
included.

A passive area (`monitoring` off and no gravity, damping or wind override:
interaction volumes, hurtboxes) costs the physics step nothing. Its shapes are
PhysX triggers only while something uses them; otherwise they're query-only.
Raycasts and shape queries with `collide_with_areas` still find it, and
monitoring areas still see it. Turning `monitoring` on reports the bodies
already inside, as usual. An override switched on at runtime on such an area
acts from the step after (its overlaps are found during that step).

`Area3D` gravity, damping and wind overrides are applied to the rigid bodies
that overlap the area, each physics step, folded across overlapping areas in
`priority` order (`COMBINE` adds, `REPLACE` replaces):

- **Gravity** — directional or point (`gravity_point`), with the optional
  `gravity_point_unit_distance` falloff.
- **Linear / angular damp** — applied as a velocity-proportional drag on top of
  each body's own damping.
- **Wind** — `wind_force_magnitude` along the `wind_source_path` node's −Z, with
  `wind_attenuation_factor` falloff over downwind distance. Note that stock Godot
  and Jolt apply area wind only to `SoftBody3D`; this backend also applies it to
  rigid bodies.

A body resting in an area can fall asleep; changing the area's gravity or wind,
or an area moving onto or off it, wakes it.

The PhysX vehicles (`PhysXVehicle3D`, `PhysXMotorcycle3D`, `PhysXTank3D`) take
part too: areas report them (the vehicle node is the body), and an area's
gravity and wind act on them. Area damping doesn't: a vehicle keeps its own
handling.

## GPU fluid — `PhysXParticleFluid3D`

A `GeometryInstance3D`-derived node that fills a box region with GPU position-
based fluid particles (PhysX 5 `PxPBDParticleSystem`). The particles collide with
the rigid bodies in the same space and are drawn as a `MultiMesh` of spheres
(`material_override` applies). Tunables: `particle_count`, `particle_size`,
`viscosity`, `surface_tension`, `cohesion`, `vorticity`, and against the
surfaces it touches `adhesion` and `surface_friction` (too little friction and a
pool frays into single droplets that creep across the floor).

Set `emitting` to stream particles in over time instead of spawning them all at
once — a faucet or hose. Particles spawn near the node origin at `emission_rate`
per second within `emission_radius` and with `emission_velocity` (node-local),
and once `particle_count` is reached the oldest particles are recycled.

Set `foam_enabled` to have the solver spawn diffuse particles — foam, spray and
bubbles — where the fluid is agitated (`PxParticleAndDiffuseBuffer`). They render
to match `render_mode` (see below), do not affect the fluid, and are tuned with
`foam_particle_count`, `foam_lifetime`, `foam_threshold`, `foam_buoyancy`.

`get_submersion(world_aabb)` returns the 0..1 fraction of a box currently filled
with fluid — a primitive for script-side buoyancy.

Rigid-body interaction is collision only: bodies splash and displace the fluid,
but PhysX PBD does not produce accurate density-based buoyancy (a light body
does not cleanly float, a dense one does not cleanly sink through). Use
`get_submersion()` to apply your own buoyant force where that matters.

`solver` picks the backend: `PBD (CUDA)` is the above; `MPM (compute)` is a
cross-vendor MLS-MPM fluid on plain `RenderingDevice` compute (no CUDA);
`Auto` uses PBD when a CUDA device is present, else MPM. The MPM path runs on
the engine's main render device and reads back asynchronously, so visuals and
the collider reaction land a few frames later.

The MPM fluid grid is **block-sparse and boundless** — it allocates only the
4³-cell blocks the fluid touches and follows the fluid as it flows, so
`mpm_domain_size` no longer confines it (it's now just the `spawn()` box, the
`mpm_auto_colliders` scan volume, and — via its Y — the implicit floor height).
Fluid runs off ledges and spreads freely; add a `WorldBoundaryShape3D` to
`mpm_colliders` or lower the domain for a true drop. The grid cell size is
`2 × particle_size` (`mpm_grid_resolution` is `PhysXGranular3D`-only — its dense
box grid still uses it). Cost is at parity with the old fixed-box grid.

`mpm_colliders` takes sphere, box, capsule, cylinder and world boundary shapes, from a
body's first shape; anything else collides as a rough sphere, and the node warns
about it. For a mesh, like a statue, add a `GPUParticlesCollisionSDF3D` around it
(the stock node for GPU particles), press **Bake SDF** in the 3D editor's toolbar,
and list that node in `mpm_colliders`:

- It's about as cheap as a box: with a 100,000-particle pool on an RTX 5070, a solve
  took 1.66 ms on one field against 1.63 ms on a box, and 1.77 ms on four. A field
  outside its box costs almost nothing, and fields share their memory (4 bytes a
  voxel) when they share a texture.
- It bakes the meshes visible inside its box, so keep the floor out with `bake_mask`.
- It bakes a mesh's stored vertices and ignores its skeleton, so a skinned mesh is
  baked in its bind pose, which can differ from the pose you see (by 10 cm on average
  on the demo's retargeted mannequin). For a skinned statue, freeze the pose first:
  save what `MeshInstance3D.bake_mesh_from_current_skeleton_pose()` returns, draw that
  instead, and bake it.
- A closed mesh is solid, and so is one whose openings are under about two voxels
  wide. A mesh with a wider opening, like a bell, stays hollow, and only its walls
  hold the fluid: bake them at least as thick as the fluid's grid cell
  (`2 × particle_size`). A wall's thickness is the voxel size times `thickness`, so
  a higher `resolution` makes walls *thinner*. A fast stream still leaks a little
  (1-2% at 15 m/s through 5 cm walls). A warning is printed if a hollow mesh's walls
  are too thin.
- The node can move and turn, and takes a uniform scale. Detail thinner than a grid
  cell is lost, and a mesh that deforms isn't followed.

A dynamic `RigidBody3D` in `mpm_colliders` is pushed back by the fluid: it
floats or sinks by its density (a ball half as dense as water floats, one twice
as dense rests on the bottom). Its push arrives a few frames late, so a very
light body (around 135 kg/m³) can be thrown out of the fluid when it falls in:
make it heavier, or leave it out and drive its buoyancy from `get_submersion()`.
`PhysXGranular3D` (MPM sand/snow) runs the original dense box grid, unchanged.

GPU-only: the node is inert unless the active physics engine is PhysX and the
build has GPU/compute support (`PBD` additionally needs a CUDA device). See the
class reference for details.

### Editor

`PhysXParticleFluid3D` has a viewport gizmo: a wireframe box for `spawn_region_size`
(with drag handles), a ring for `emission_radius` and an arrow for
`emission_velocity`. The node shows configuration warnings when the 3D physics
engine is not PhysX, when `surface_anisotropy` is set without `surface_mesh` or
while emitting, or at very high particle counts. The GPU sim does not run in the
editor — press Play to see the fluid.

### Surface rendering

`render_mode` picks how the fluid is drawn:

- **Particles** (default) — the sphere `MultiMesh`; foam is a second sphere cloud.
- **Isosurface** — a smooth liquid mesh: the particles are smoothed and
  marching-cubed into a triangle mesh (PBD: `PxIsosurfaceExtractor` on the GPU;
  MPM: a compute march), rendered as an `ArrayMesh` through the normal material
  pipeline. Give it a water look with `material_override` (transparency +
  refraction). It's a real mesh — it casts shadows and shows in reflections and
  other cameras — but the most expensive mode, re-meshed every few steps.
  `surface_anisotropy` optionally feeds PhysX per-particle anisotropy to the PBD
  extractor for sharper crests — off by default; leave it off while emitting,
  where fast particles along the stream can mesh as spikes. Foam is its own
  coarser froth mesh. (Scenes saved with the older `surface_mesh = true` load as
  Isosurface.)
- **Screen Space** — the surface is built on the screen each frame instead: the
  particles are splatted as spheres into a depth and thickness buffer, the depth
  is smoothed, and the scene lights the result: a quad drawn first in Godot's
  transparent pass puts the surface where the particles are (`LIGHT_VERTEX`,
  `NORMAL`), so every light and its shadows, ambient light, sky and probe
  reflections light it like any surface -- it darkens in shadow and at night
  instead of glowing. What's behind shows through it refracted, tinted by
  `screen_space_tint` over its thickness. The cost follows the pixels the fluid covers, not its volume,
  and nothing is read back — on the debris showcase (30k particles, 1080p, RTX
  5070) a physics frame costs 1.5 ms on MPM and 4.6 ms on PBD, against 4.0 and
  13.5 ms for Isosurface. `screen_space_resolution` (Full / Half / Quarter,
  default Half) is the splat and smoothing resolution; the shading and the edge
  against geometry stay full resolution. A `StandardMaterial3D`
  `material_override` sets the look as it does on a mesh (albedo and alpha: the
  fluid's own lit color, mixed with what's behind -- the material's alpha wherever
  there's fluid, as on a mesh, and denser where it's thicker; roughness, metallic, refraction, emission); any other
  material falls back to the `screen_space_*` settings. PBD foam draws as soft white flecks over
  the surface, fading with depth below it.

  It draws just before transparent geometry, in the camera that renders it, and
  writes the liquid's depth into the frame: transparent objects in front of the
  liquid draw over it, those behind it are hidden where it's solid (they aren't
  seen through clear liquid), and Flow's smoke and fire sort against it the
  same way. It casts no shadow, isn't fogged, isn't seen in reflections, and a
  material that reads the screen (refractive glass) doesn't see it; all screen-space fluids in
  view merge into one surface (shaded with the nearest one's look). It installs
  itself as a compositor effect the same way `PhysXFlow3D` does (see below).

## Granular — `PhysXGranular3D`

A `PhysXParticleFluid3D` subclass whose particles behave as grains — sand, gravel,
snow — rather than a liquid: they pile up, hold a slope up to `friction` (the
angle of repose, in degrees), and get plowed and cratered by bodies moving
through them. `density`, `hardness` and `grain_cohesion` tune the material;
emission, colliders, the domain and the sphere `MultiMesh` render are all
inherited. There is no isosurface.

Only the MPM compute solver holds a real angle of repose (PhysX PBD particle
friction cannot pile), so `solver = Auto` always resolves to MPM here — which
also means it runs on any GPU, no CUDA needed. Pick `PBD (CUDA)` explicitly only
for a pour or cascade that never has to hold a shape. Granular uses the dense
box grid, so unlike the fluid it *is* confined to `mpm_domain_size`.

## Smoke, fire and dust — `PhysXFlow3D` (NVIDIA Flow)

`PhysXFlow3D` runs NVIDIA Flow: a sparse, unbounded grid that grows wherever
the gas goes, with pressure projection, vorticity confinement and combustion
(fuel, temperature, burn). It runs on Godot's own `RenderingDevice` (Vulkan or
Direct3D 12), not CUDA, so it works on any GPU the Forward+ or Mobile renderer
does. Nothing goes through the CPU unless `cpu_readback` is on (for
`sample_smoke()` and `sample_temperature()`, e.g. heat damage from a fire).
What burning makes is per flow, in the Combustion subgroup: how fast fuel burns
and how much of it each burn uses, and the heat, smoke and expansion each burn
adds (`combustion_*`, the Flow SDK's defaults). A clean gas flame lowers
`combustion_smoke_per_burn`, a flame whose hot cap shouldn't linger lowers
`combustion_temperature_per_burn`, and a negative
`combustion_buoyancy_per_smoke` makes heavy smoke sink.

Gas comes from `PhysXFlowEmitter3D` nodes: a sphere or box with `velocity`,
`temperature`, `fuel`, `burn`, `smoke`, `divergence` and `couple_rate`. An
emitter feeds the flow its `flow` path names, or with it empty, the scene's
only flow — so emitters can live inside other scenes (a vehicle's wheels, a
weapon's nozzle). With `collision` on, an emitter is a solid instead. Physics
bodies within `collision_range` of the emitters are solids already (box,
sphere, capsule and cylinder shapes), and moving bodies push the gas: a fast
one (a fan's blades) carries the smoke and heat it sweeps through rather than
erasing them.

`PhysXFlowPointEmitter3D` feeds gas from a cloud of points instead of one
shape (NVIDIA Flow's point emitter): hand it positions each step with
`set_points()`, and optionally per-point velocities, temperatures, fuels and
smokes. Each point writes only the cells nearest to it, so points about a cell
apart (or moving, with `substeps`) make a continuous source. Or set its
`source` to a `PhysXParticleFluid3D` (PBD or MPM): it then takes its points
from the fluid's particles every step by itself, at most `source_max_points`,
without a script and without waiting for the GPU (on MPM it reads the copy the
solver already brings back for drawing). The demo's
`demo/editor/flow/burning_stream.tscn` sets the MPM liquid flamethrower on fire
this way: 3,000 particles of the stream become hot fuel points, so the fire
follows the arc and keeps burning where the liquid lands (RTX 5070: ~0.6 ms of
GPU frame for the fire).

`PhysXFlowRenderEffect` draws every flow with Flow's own ray marcher after
transparent geometry, self-shadowed by the scene's first `DirectionalLight3D`,
back to front. It installs itself: with no `Compositor` in the world it puts
one on the `World3D`, and a user's own `Compositor` gets the effect at the
rendering-server level only — its effects array is never modified — and all
of it is undone when the last flow leaves. A screen-space `PhysXParticleFluid3D`
installs the same way (the two never displace each other) and writes its
surface into the depth before transparent geometry, so the gas is marched only
up to a liquid surface in front of the scene. `transparent_sorting` (off by
default) sorts a flow with transparent geometry instead:

- **Gas Depth** draws the gas before transparent geometry and writes its depth
  where it turns mostly opaque: a transparent object in front of the gas (a
  window, a force field) draws over it, one behind dense gas is hidden by it.
  An object inside the gas is cut off sharply at that depth, and one behind
  thin gas draws over it. About 0.15 ms at 1080p on an RTX 5070.
- **Split** splits the gas at the nearest transparent surface, the gas in front
  drawn over it and the gas behind under it, so fire wrapping round a force
  field or glass inside smoke fades smoothly. The transparent materials must
  write depth (`depth_draw_always`; a double-sided shell can do it from a
  depth-only `next_pass` with `cull_back` and a higher `render_priority`, so it
  draws after the shell). Behind gas that's all but opaque they're
  hidden; elsewhere it sorts one layer (overlapping transparent surfaces are
  all taken to be at the nearest one). Added light should use
  `blend_premul_alpha` with `ALPHA = 0.0` rather than `blend_add` (Split reads
  the transparent geometry's coverage from the frame's alpha). About 1.35 ms
  at 1080p.

A screen-space liquid is also drawn in the transparent pass and covers sorting
gas in front of it: leave sorting off where gas is over a liquid. The look is
per flow:
`smoke_density`, `smoke_color` / `smoke_ramp`, `heat_ramp`,
`temperature_range`, `emission_strength`, `shadow_steps`, and
`ray_march_step_scale` (coarser steps are cheaper, for big or distant gas).

**Point and spot lights in the gas.** Flow's renderer only lights gas with the
directional light. Turn on `light_scattering` and nearby `OmniLight3D` /
`SpotLight3D` nodes glow in it too, each in its own color and with its own
range, attenuation and spot cone, dimmed by the gas between it and each point
(`scattering_shadow_steps`). With `scattering_receive_shadows` (Omni and Spot
by default), scene objects block that glow using the lights' own shadow maps,
so pillars in front of a lamp cut dark shafts through fog. A light's
`light_volumetric_fog_energy` scales its glow, as it does for Godot's
volumetric fog; set it to 0 to keep a light out of the gas. To light gas from a
lamp inside an object, put the object on a render layer of its own and leave
that layer out of the light's `shadow_caster_mask`. It's an extra pass over the
pixels the gas covers, worked out at `scattering_resolution` (Quarter by
default: the glow is soft, and that reads the same as full) and scaled up
depth-aware — about 0.7 ms at 1080p with one shadowed light over a screen of
ground fog in the demo (`demo/editor/flow/light_scattering.tscn`, which also
shows the frame and Flow timings).

With `scattering_directional`, a `DirectionalLight3D` scatters too, on top of
Flow's own sun lighting, which is the same from every side: with
`scattering_anisotropy` above 0, dust and smoke between the camera and the sun
glow, brightest at their thin edges (`demo/editor/flow/tornado.tscn`; about
0.9 ms over a big dust column at quarter resolution). Its `light_volumetric_fog_energy` scales
that glow (0 leaves it out). Its scene shadows don't reach the gas yet (only
the gas shades it, `scattering_shadow_reach` toward the sun), nor do GI or
area lights.

Things worth knowing:
- `max_blocks` is a GPU memory budget: Flow reserves textures for all of it
  when the grid starts (about 0.45 MB a block; the default 1024 is about
  0.5 GB). A small plume uses a few hundred; `get_stats()` reports
  `active_blocks`, and gas that needs more is cut off with a warning.
- Nozzle-like emitters need a high `couple_rate` (~100-250): the default 2
  only nudges the gas toward the emitter's velocity.
- An emitter keeps every block inside its bounds active, every step, so its
  volume, not its shape, sets the cost: a thin box over the floor for ground
  fog is cheap, a sphere wide enough to cover the same floor is just as tall
  and keeps about three times the blocks. A low `couple_rate` (~0.1-0.3) on a
  wide emitter lets the gas drift and streak instead of being held in place.
- With `allocate` off, an emitter keeps no blocks of its own: it acts only
  where there's gas already. A wide box with only a `velocity` (and
  `temperature` 0, cooling what it carries at `couple_rate`) is a wind over
  the whole scene at no cost where the air is empty; `force_field.tscn` in the
  demo uses one to carry a flamethrower's fire around a shield.
- Heightmap and trimesh terrain isn't a solid for the gas yet
  ([#41](https://github.com/uno1982/godot/issues/41)): `floor_enabled`
  keeps it above `floor_height`. Cold gas (`temperature` below 0, with
  `buoyancy`) slumps and spreads along a floor like dry-ice fog.
- A solid moves the gas with its own velocity where it is, spin included, so
  a fan, a rotor, a door or a sweeping arm stirs and pushes it. The velocity
  is the body's, or, for a body that reports none (a `StaticBody3D` or
  `AnimatableBody3D` moved by setting its transform from an animation or a
  script), worked out from how it moved. A box or cylinder on a spinning body
  (a fan's blade) is cut into a few slices, each with the velocity where it
  is; a shape that isn't spinning stays one solid. A body's collision
  shapes must be its direct children (a `CollisionShape3D` under a plain
  `Node3D` isn't part of the body).
- Burning fuel adds a lot of heat, so a fuel jet rises fast at the default
  `buoyancy`; lower it for flame throwers. Negative `divergence` keeps a jet
  tight.
- A grid can't resolve a crisp blowtorch or rocket cone (the flame front is
  far thinner than a cell); pair Flow with a glowing mesh for the sharp core
  — an opaque one, since Flow composites around depth.
- Shaders compile the first time each is used and are kept in Godot's shader
  cache folder; the editor's flows pause while the project runs from the
  editor.

## Light shafts — `PhysXLightShafts3D`

Screen-space sun shafts ("god rays"), the light shafts other engines offer
as a post effect: add a `PhysXLightShafts3D` as a child of the
`DirectionalLight3D` and the sun's light streams outward through the gaps in
whatever stands in front of it (bloom), with the open air darkened along the
rays it blocks (occlusion; the blockers themselves aren't, so a wall hiding
the sun is no darker for it). It works on the rendered frame, so no fog is needed and
it costs the same at any distance (a few tenths of a millisecond at 1080p),
unlike Godot's volumetric fog, whose shafts are soft, end at
`volumetric_fog_length` and need fog across the whole scene.
Its "shaft bloom" isn't the Environment's glow: glow
blurs every bright pixel into a halo, shaft bloom smears only the unblocked sky
around the sun outward along lines from it (the two stack).

- `mode` picks bloom, occlusion or both; `shaft_bloom_threshold` is relative to the
  light's energy, so only the sun and the sky right around it stream by
  default; `ray_length` and `edge_fade` set how far the rays reach and how
  fast they fade as the sun leaves the screen.
- Geometry and a screen-space `PhysXParticleFluid3D` block the light; a
  `PhysXFlow3D` gas blocks it by how much it darkens what's behind it (smoke
  does, fire doesn't), and glowing gas never streams like the sun (the light
  comes from the frame before the gas was drawn).
- Forward+ and Mobile renderers (the same look and cost, ~0.1 ms at 1080p on
  an RTX 5070); not Compatibility, which has no compositor effects. On Mobile,
  where Godot has no volumetric fog, this is the way to get sun shafts.
- Nothing is drawn with the sun behind the camera or an orthogonal camera.
  One shafts node per frame is drawn.
- Demos: `demo/editor/rendering/light_shafts.tscn` (keys to compare against
  Godot's volumetric fog), and `demo/editor/flow/light_shafts.tscn`, the same
  with a `PhysXFlow3D` fire in front of the sun.

## Sky and day/night — `PhysXSkyAtmosphere3D`

A physically based sky: add a `PhysXSkyAtmosphere3D`, set its `sun` to the
scene's `DirectionalLight3D`, and the sky comes from the light scattered in an
Earth-like atmosphere, by the method Unreal's SkyAtmosphere uses (Hillaire
2020). Small lookup tables are computed on the GPU, and a sky shader samples
them. Blue noon skies, white haze at the horizon, orange and red sunsets,
twilight and night all follow from where the sun is. The sky goes into the
scene's `WorldEnvironment` (its background mode on Sky), so Godot's ambient
light and reflections come from it. The `Environment` resource saved with the
scene isn't changed.

- `drive_sun_color` (on) sets the sun light's color and energy from the air it
  shines through, and hides the light below the horizon (no shadow cost at
  night).
- `drive_sun_direction` places the sun from `time_of_day`, `day_of_year`,
  `latitude` and `north_heading`. `day_length` (real minutes per day) runs the
  clock in game.
- The sun's disk takes the sun light's `light_angular_distance` (the angle
  that also softens its shadows) when it's above 0, else `sun_disk_size`; it
  stays brighter than the sky down to the horizon. A halo around it is
  painted into the sky (`sun_halo_size`, `sun_halo_intensity`,
  `sun_halo_curve`, as `ProceduralSkyMaterial`'s `sun_angle_max` and
  `sun_curve`), so the glow stays at the screen's edge once the disk has left
  it, where the `Environment`'s glow, made from what's on screen, goes with
  the disk. It takes the sunlight's color and fades as the sun sets.
- An optional `moon` light, with a `moon_phase`, gives moonlight at night. The
  moon's disk shows its phase. Stars come out at dusk and turn with the sky.
  For a night with no day, set only `moon`: the sky follows that light, with
  the sun as far below the horizon as the moon is above it.
- `clouds_enabled` adds a cheap cloud layer in the sky shader:
  - one layer of noise at `cloud_altitude`, drifting with `wind`;
  - lit by the sun through the atmosphere (orange at sunset) and by the sky
    above;
  - also in the radiance map, so overcast skies dim the ambient light.

  The layer is part of the sky: it doesn't shadow the ground or pass in front
  of geometry.
- `volumetric_clouds` ray marches real clouds instead (Unreal's VolumetricCloud
  method): weather map, 3D noise, shadow rays toward the sun, multiple
  scattering. They're traced at half resolution and blended over frames, then
  drawn by the sky shader, so they sit behind all geometry. `cloud_depth_aware`
  also draws them in front of geometry, for flying through them or mountains
  reaching into them: a surface inside the cloud layer's reach is marched from
  the camera to it, one beyond the layer takes the sky's clouds for its
  direction, so the clouds match across silhouettes and the horizon. Only
  surfaces inside the layer are marched, so it adds no measurable time (under
  0.02 ms in `sky_flight.tscn`).
  `cloud_shadows`
  adds their shadows, from the sun by day and the moon by night: the cloud
  over the camera dims that light itself (its shadows fade under a cloud),
  and distant ground more shadowed than that is darkened from a shadow map.
  `cloud_type` picks a kind of cloud (cumulus, stratocumulus, stratus,
  altocumulus, altostratus, cumulonimbus) by filling in the cloud properties,
  which stay editable. About 0.9 ms at 1080p on an RTX 5070 (0.45 ms at
  `volumetric_resolution` 0.25); shadows add under 0.1 ms.
- `cirrus_coverage` adds high cirrus as a cheap layer above everything, as
  streaks, small puffs or a thin veil with a halo (`cirrus_type`): 0.05 to
  0.09 ms.
- Aerial perspective, as Unreal's sky atmosphere: geometry sinks into the same
  air the sky is drawn from, by its distance, so distant mountains turn blue
  and pale and the far ground meets the horizon in the sky's color. The
  volumetric clouds use the same air, so a cloud and the ground behind it fade
  alike. It's on by default, with or without clouds:
  `aerial_perspective_distance_scale` thickens or thins it (0 turns it off),
  `aerial_perspective_start_depth` (0.1 km) keeps nearby geometry exact. A
  pass before the transparent pass applies it (too cheap to measure), so
  transparent objects don't get it. Godot's fog and volumetric fog still work
  on top for ground fog and local fog; turn the `Environment`'s distance fog
  off to avoid hazing the distance twice.
- The atmosphere's coefficients (Rayleigh, Mie, ozone, planet size) default to
  Earth's, in kilometers, and can be changed for other skies. `sky_intensity`
  sets the sky's brightness against the sunlight. Physically the sky is a few
  percent of sunlit ground; the default of 4 matches Godot's usual look
  without physical light units.
- Cost on an RTX 5070 at 1080p, with the sun moving every frame: about 0.13 ms
  over no sky, the same as `PhysicalSkyMaterial`. The cloud layer adds
  about 0.05 ms. Forward+ and Mobile renderers; not Compatibility.
- Limitations: with several 3D views open in the editor, the volumetric clouds
  are traced for the last one used (the others show them misplaced); cloud
  shadows fade out while the sun or moon is low; the volumetric clouds and
  their shadows have only had a quick check in XR; the passes over geometry (aerial
  perspective, cloud shadows, `cloud_depth_aware`) run before the transparent
  pass, so transparent objects get none of them; the Mobile renderer with MSAA
  gives compositor effects no depth, so those passes draw nothing there.
- Demos in `demo/editor/sky/`: `sky_cheap.tscn` (the cheap cloud layer),
  `sky_courtyard_day.tscn`, `sky_courtyard_night.tscn` (moon only) and
  `sky_courtyard_cycle.tscn` (a full day and night), `sky_flight.tscn` (fly
  through the clouds past mountains reaching into them).

## Cloth — `PhysXCloth3D`

A cloth patch: a generated grid or a supplied triangle mesh, simulated and drawn
as an `ArrayMesh` with a standard `material_override`. `simulation_mode` picks the
solver:

- **GPU** — a PhysX `PxDeformableSurface` (its own XPBD solver on CUDA). High
  vertex counts, proper draping and two-way rigid-body contact. Needs a
  `physx_gpu=yes` build and a CUDA device.
- **CPU** — a built-in extended position-based-dynamics solver (`cloth/`). No
  PhysX dependency, so it runs on any platform. Collision goes through
  `PhysicsDirectSpaceState3D` queries and works regardless of the active engine.

`Auto` (the default) uses the GPU path when it can and falls back to the CPU one
otherwise, transparently — the same node either way. `is_gpu_accelerated()`
reports which ran.

Pin an edge, the corners or explicit vertex indices with `pin_mode` /
`pinned_vertices`, or attach the pins to a moving `Node3D` with `anchor_path`.
Wind comes from an assigned `wind_area` (`Area3D`) plus a constant `wind` vector,
with `drag` / `lift` / `wind_turbulence` shaping the response. The node has a
viewport gizmo: the rest-grid outline with size handles, a marker on each pinned
vertex and a wind arrow.

## Character cloth — `PhysXSkinnedCloth3D`

Clothing on a character: a robe, cape or skirt that moves with the animation
and swings and drapes on its own. Point `mesh_instance_path` at the skinned
`MeshInstance3D` (it needs a `Skin` and a `Skeleton3D`) and pick its `surface`;
that surface becomes the cloth, and the source mesh is hidden and drawn from
the simulated positions instead, straight from GPU textures.

Each vertex has a **max distance** it may stray from where the animation puts
it: `0` follows the animation exactly (shoulders, a waistband), larger values
swing freely (a hem, the tail of a cape). Paint them in the viewport — select
the node and press **Paint Cloth**: the garment shows as a heat map, left drag
paints toward the brush value, `Shift` toward `0`, `Ctrl` smooths, with
**Fill** and **Ramp** buttons and undo per stroke. Or take them from the mesh's
vertex colors (`use_vertex_color`, painted in a modeling tool), or let
`pin_height` / `max_distance` ramp them automatically from the waist down.

It collides with the character's physical bones: run **Skeleton3D > Create
Physical Skeleton** and every enabled capsule, sphere or box shape on the
`PhysicalBone3D`s is a collider (the bones don't need to simulate). Without a
physical skeleton, capsules are placed automatically between the hips, spine,
legs and arms, fitted to `body_mesh_path` if set. `use_physical_bones` off
uses the automatic capsules even with a physical skeleton,
`physical_bone_skip` leaves bones out, and `set_body_capsules()` adds your own
capsules (world space, read every step: a held shield, a body proxy; they
collide even with `collide_with_body` off); changing them takes effect live,
without a rebuild. Collisions are swept across substeps so fast limbs don't
jump through, and they win over the max distances; `backstop` keeps the cloth
from sinking into the body, and free vertices are tethered to their nearest
pinned one so long garments don't stretch. `animation_drive` pulls the cloth
back toward its authored shape (useful for long robes), and `self_collision`
is available, off by default. `collision_radius_scale` grows or shrinks the
body's colliders when limbs poke through.

Wind comes from a `wind` vector (m/s) and an `Area3D`'s wind (`wind_area`), with
gusts from `wind_turbulence`: cloth facing it billows, cloth edge-on barely
moves. It falls with the world's gravity, or with its own (`use_world_gravity`
off, `fixed_gravity`), and `extra_acceleration` adds a force field of your own.

It runs on compute shaders (no CUDA, any GPU the renderer supports), only in a
running game, and after the animation each frame (`process_priority` 100).

By default the cloth is drawn with a built-in material that takes the source
material's albedo texture, albedo color and roughness. To draw it your own
way (your character shader, normal maps, vertex colors), set
`render_material` to a `ShaderMaterial` whose shader places the vertices from
the simulation: `CUSTOM0.x` is the vertex's particle, and the cloth sets
`cloth_positions` / `cloth_normals` (one texel per particle, source mesh
space), `texture_width` and `normal_sign` on it. The class reference has a
`vertex()` to start from. The source surface's UV, UV2, COLOR, TANGENT and
CUSTOM1-3 come along (CUSTOM0 is the particle index). Each build draws with its
own copy of the material, so one can be shared by several garments; setting
it on a built cloth swaps the look without a rebuild.

A build (on entering the tree, `rebuild()`, or a new `mesh_instance_path` /
`body_mesh_path`) prepares the garment on the CPU and gives it a new render
copy: about 9 ms for the demo's 2048-particle skirt. The shaders are compiled
once per run and shared by every cloth, so only the first build pays for that.
A script that draws the garment itself finds the render copy with
`get_render_instance()`, and the particle each of its vertices is drawn from
with `get_vertex_particles()`.

## Grabbing cloth and the editor preview

Both cloth nodes can be held by other nodes. `grab(node, radius)` makes a node
hold the free vertices within `radius` of it until `release(node)`: a hand
picking up a sheet, a pickup point carrying a cape. A `PhysXClothGrabber3D`
does the same from properties (`cloth`, `radius`, `grabbing`), so it can be
keyframed in an `AnimationPlayer`. `PhysXSkinnedCloth3D` also has
`attachments`: nodes that hold the garment from the moment it's built, such as
a marker lifting a hem.

In the editor, **Simulate Cloth** in the 3D viewport toolbar runs every cloth in
the scene in place: playing an animation or moving an attachment or a grabber
moves it live, and a left click on a cloth grabs it with the mouse (the toolbar's
**Grab Radius**). **Reset** starts over from the rest shape. Nothing the preview
does is saved.

## Hair — `PhysXGroom3D` (experimental)

Hair and fur as real strands, from the Alembic grooms Blender, Houdini and
Maya export (the kind Unreal Engine imports). Experimental: its look,
settings, simulation and cost may still change.

Drop an Alembic (`.abc`) groom into the project (it imports as a
`PhysXGroom`, see the Alembic build option above), add a `PhysXGroom3D` and
set its `groom`. Every open curve in the file becomes a
strand, with its widths; `scale` and `default_width` in the Import dock cover
files in other units or without widths.

The importer also bakes the groom's **self-shadowing**: from each point, how
many of the groom's other strands lie toward every direction (Indiana Jones
and the Great Circle's approach, SIGGRAPH 2025). Lights and ambient light are
dimmed by the strands in their way, so the hair is dark inside and near the
roots and bright on the surface, at no cost per frame. It takes 13-20 seconds
on import for a full head of hair; `self_shadow/rays` = 0 skips it, and
`self_shadow` on the node sets how strongly it darkens.

Two ways to draw it (`render_mode`):

- **Mesh** (default): a ribbon per strand, turned toward the camera, at least a
  pixel wide; an ordinary mesh that works in every renderer and with every
  effect. Strands thinner than a pixel are dithered in a fine, even pattern
  (shifted per strand); any antialiasing smooths it (TAA, SMAA, FXAA, or
  MSAA 2x with SMAA). The cheaper mode: 0.7-1.4 ms of GPU time for
  a head filling a 1280×720 view (11-29 thousand strands, RTX 5070).
- **Screen Space**: the module's own compute passes draw each strand with its
  exact share of every pixel it crosses, and Godot lights the two nearest
  strands in each pixel with the scene's lights and shadows. Smooth, thin
  hair with no anti-aliasing at all, and hair that stays whole when
  `width_scale` makes it very fine. 1.8-3.0 ms in the same view close up,
  about the same as Mesh at a distance. The mesh still casts the hair's
  shadows. Under an XR camera each eye gets its own hair (one pass over both
  eyes; the strands drawn once per eye).

Which to use:

- **Mobile renderer** (phones, standalone VR): **Mesh**, with MSAA, SMAA or
  FXAA (the Mobile renderer has no TAA). Screen Space's compute passes are
  heavy for mobile GPUs, and with MSAA on the Mobile renderer it gets no
  depth to test against, so it draws over what's in front of it.
- **Forward+**: either. **Screen Space** for the smoothest hair without TAA,
  when the extra GPU time is there (about 1.2-1.5 ms more than Mesh for two
  heads close up at 1280×720); **Mesh** with TAA, SMAA or FXAA when it has to
  be cheap.

Two shading models (`shading_model`), a choice of look more than of cost:
**Kajiya-Kay** (default), stylized, bright and saturated with a crisp
highlight; **Marschner** (Karis's real-time approximation, as Unreal Engine
uses), realistic, a softer and more neutral sheen, and the glow of light
through backlit hair. `roughness` widens the highlights in both,
`root_color` / `tip_color` color the strands along their length. In Screen
Space each groom keeps its own look, and the two models cost the same; in
Mesh, Marschner costs about 0.1 ms more per frame with four lights on a
close-up head.

Lights only stop at the head if their **shadows are on**: a light without
shadows reaches every strand, so hair on the far side of the head still
lights up (with Marschner, it glows).

At a distance the node draws **fewer, wider strands** (about half a segment per
pixel of the groom on screen), so a far-off head costs a fraction of a close
one: the importer shuffles the strands so any count drawn is an even sample.
`GeometryInstance3D.lod_bias` keeps more of them, `max_strands` caps them (a
quality setting), and `get_drawn_strand_count()` reports the current count.

In a running game the hair **moves** (`simulate`, on by default): every
strand is simulated on the GPU (similar to AMD's TressFX), in both render modes.
The roots follow the node, so on a character put the groom under a
`BoneAttachment3D` on the head bone. The rest of each strand swings with the
head, falls under gravity (`gravity_scale` times the project's gravity) and
blows in the `wind` (m/s), or in an `Area3D`'s wind (`wind_area`), while
`stiffness` pulls it back toward the groomed shape (most at the roots) and
`bend_stiffness` keeps its curls and waves; `damping` settles it. The strands
stay off a sphere fitted to their roots (`collide_with_head`) and off the
capsule and sphere shapes in `colliders`: a `CollisionShape3D`, a body's
shapes, or a `Skeleton3D`'s physical bones (shoulders, neck, hands; placed
from the bones' poses, ragdoll simulating or not). A teleport (the node moved
further than the hair could swing) starts it over from the groomed shape, as
does `reset_simulation()`. It costs about 0.16 ms of GPU time a frame for
11 thousand strands and 0.28 ms for 22 thousand (RTX 5070). The grooms must
be in meters, life size, for gravity and wind to look right (`scale` in the
Import dock). Hidden grooms and grooms in the editor aren't simulated.

**Hair shadows on skin.** The hair casts shadows like any mesh, but under
Godot's default light settings (a sun's shadow reaching 100 m, its bias and
normal bias) a shadow-map texel is about a centimeter, and the shadow test is
pushed out by about as much. Hair lying 0-2 cm off the scalp and face falls
inside that, so its shadow on the skin doesn't show; on the shoulders, the
body or the floor it does.

- **Gameplay** (the default settings): hair shadows the body and the world,
  not the skin under it.
- **Close-ups and cinematics:** fit the light's shadow to the shot. The demo's
  sun uses `directional_shadow_max_distance` 5 m, `shadow_bias` 0.03,
  `shadow_normal_bias` 0.5 and `shadow_blur` 1.5 (the omni backlight bias
  0.02 and normal bias 0.5), and the hair shadows the face and neck.

The editor demo `demo/editor/hair/hair_styles.tscn` in the example project
shows two of Blender's demo hairstyles on heads that turn, nod, tilt and sway
(keys 1-5), with gusts of wind (G); Tab switches between the two render
modes.

## Soft bodies — stock `SoftBody3D`

The stock `SoftBody3D` node works on this backend (the `soft_body_*`
`PhysicsServer3D` API is implemented) — its gizmo for painting pinned vertices
and its inspector (`total_mass`, `pressure_coefficient`, `linear_stiffness`,
`simulation_precision`, `damping_coefficient`, `drag_coefficient`,
`shrinking_factor`) all apply, no module-specific node.

Each soft body resolves independently to one of two paths:

- **GPU** — a PhysX `PxDeformableVolume` (tetrahedral FEM on CUDA). Cooked from
  the render mesh with a conforming tet mesh, so the collision surface lines up
  with the render vertices and reads straight back each step. GPU volumes also
  collide with **each other** (firmly under the TGS solver; on PGS the contact
  is soft and transient — a stack slowly compacts). Speeds are capped at 30 m/s,
  and a fast body can pass through a thin floor: use the CPU path for those.
- **CPU** — the same XPBD solver as CPU cloth (`cloth/`), over the welded render
  mesh. Edge constraints hold the shape; `pressure_coefficient > 0` adds a
  gas pressure that keeps a closed mesh from collapsing. Each vertex collides
  with the rigid body surface nearest to it. Soft bodies do
  **not** collide with each other on this path (same as Jolt and Godot Physics).

By default the CPU path acts as Godot's Jolt soft bodies do: a hollow skin with
`pressure_coefficient` as a gas pressure, points of 1 cm in radius that take the
friction (1 at most) and `bounce` of the surface they touch, and rigid bodies that are pushed
by it. Bodies step in parallel on the worker threads. One difference: vertices that
only a rounding error keeps apart are joined. Jolt's aren't, so a subdivided
`BoxMesh` splits along its edges there. Turn `physics/physx_3d/soft_body/weld_seams`
off for that exact behavior (GPU and solid bodies always join them).

A hollow skin has nothing inside, so its thin parts fold into the rest when it's
squeezed. `physics/physx_3d/soft_body/cpu_solid` (off by default) goes further than
Jolt: it fills every CPU soft body with a closed mesh with tetrahedra, as on the
GPU. A solid body

- keeps its shape and springs back, with the GPU body's softness at low stiffness
  (at a high `linear_stiffness` it gets firmer than the GPU one);
- lands like a stuffed toy: `damping_coefficient` acts inside it and doesn't slow
  its fall. 0 makes it springy, 0.05 dull;
- is carried along by moving surfaces (a conveyor of `AnimatableBody3D` rollers).

Open meshes, such as sheets, stay as they are. The node metadata
`physx_soft_solid` = `true` or `false` overrides the setting for one body (a balloon
wants to stay hollow). A solid body costs about 40 % more. The GPU path ignores both.

A surface's `bounce` does little for a soft body. On the CPU path each vertex bounces
by itself, as in Jolt: a hollow body comes back up from fast landings (drops of about
20 m and more), not from slow ones, and a solid body's damping takes the bounce away.
PhysX has no bounce for GPU soft bodies. For a trampoline, give the body an upward
impulse when it lands.

On both paths a body at rest falls asleep. It wakes for an impulse, a changed
property, a body moving at it, or its support moving or going away.

`physics/physx_3d/soft_body/mode` picks the path: `Auto` (default — GPU when the
mesh tetrahedralizes and CUDA is present, else CPU, decided per body), `CPU`, or
`GPU`. A per-body override is the node metadata `physx_soft_mode` = `"cpu"` or
`"gpu"`. `enhanced_determinism` or `gpu_dynamics` off forces every soft body to CPU (no CUDA context).

## Chunk bursts — `PhysXChunkEmitter3D`

Call `spawn_at(position, direction)` — typically from a raycast hit — and a burst
of small rigid-body chunks flies out, bounces and settles. Real `PhysicsServer3D`
bodies, not a particle effect, so they land on slopes and pile up convincingly;
drawn as one `MultiMesh`. General-purpose: impact debris (the "shoot the ground
and chunks fly everywhere" effect from PhysX-sponsored titles of the GameWorks
era — Borderlands 2's debris system, for one), an exploding crate (`spread_degrees
= 180` scatters a burst in every direction instead of a cone), a rockslide or
falling debris (`emitting` + `emission_rate` for a continuous stream instead of a
one-off burst), confetti that actually collides — anything that wants many small
solid things flying and settling for real. `chunk_shape` picks box or sphere
chunks; `chunk_mesh` overrides the default box/sphere with any mesh.

Needs no PhysX-specific code (it talks to `PhysicsServer3D` generically, so it
works on any backend), but on this module with a `physx_gpu=yes` build and a
CUDA device it automatically rides the same GPU rigid-body dynamics as the rest
of the scene — the whole space is GPU-accelerated, not individual actors — which
is what makes a high `chunk_count` / `max_active` affordable. Lower them on the
CPU path, the same way PhysX-era games scaled debris down without a supporting
GPU.

`max_active` is a hard budget shared across every chunk this emitter has spawned,
burst or continuous: past it, the oldest chunks are freed to make room. `lifetime`
additionally recycles a chunk after it's been alive that long even under budget,
so chunks never linger forever.

## Destruction — `PhysXDestructible3D`

Real runtime mesh fracture via NVIDIA's [NvBlast](https://github.com/NVIDIA-Omniverse/PhysX/tree/main/blast)
(needs the separate `blast_sdk=` build — see Building above). Right-click a
`MeshInstance3D` in the Scene tree dock, or a `Mesh` resource in the
FileSystem dock, and pick **Fracture with Blast...** to open a live
in-viewport authoring dialog: pick a fracture pattern, tune it, drag **Explode**
to pull the preview's pieces apart and see their shapes, and Accept replaces the
node with a `PhysXDestructible3D` using the result. (The same pipeline is
script-callable headless as `PhysXBlastAuthoring.fracture_mesh()`.)

Three fracture patterns: **Voronoi** (random cells, the default), **Slicing**
(brick-like, evenly spaced planes per axis), and **Cutout** (a caller-supplied
grayscale pattern texture extruded through the mesh — glass/tile-style
breaks; needs cracks that reach the image edge, like a real broken pane, or
the fracture is rejected before ever touching the native SDK).

While intact, a `PhysXDestructible3D` renders and collides as the whole
unfractured mesh. `apply_radial_damage(world_position, damage, min_radius,
max_radius)` breaks it explicitly (an explosion, a weapon hit). A break splits
it into connected pieces: whatever is still held together moves as one body
(one convex hull per chunk), so a small hit chips a few chunks off and the rest
stands; a single loose chunk becomes debris with a `shatter_speed`-scaled
outward kick from the damage origin. `dynamic = true`
additionally makes the intact object fall/collide like any other rigid body
and auto-fractures it from a hard enough physical impact
(`impact_strength`/`impact_damage_scale`), the way stacked destructible props
behave in Unreal's own Blast integration; `dynamic = false` (the default)
keeps it a fixed prop that only ever breaks from an explicit
`apply_radial_damage()` call. For a fixed prop, `anchor` decides which pieces
stay put once it breaks (debris always falls): **Framed** (the default) keeps
any piece still touching the bottom, top, left or right edge of the intact
mesh — a wall in a building, a door, a window: the part above a cut hangs from
the frame, a chunk punched out of the middle drops; **Grounded** keeps only
pieces touching the bottom — a freestanding wall or pillar: cut through, the
top is let go; **None** lets everything go at the first break. Edges are the
mesh's local X (left/right) and Y (bottom/top). Debris that falls below
`kill_y` is removed for good. `mass` auto-computes from the mesh's volume
(uncheck `auto_mass` for a true override) and is distributed across split
pieces proportional to each one's own volume. `gi_mode` controls VoxelGI
static/dynamic baking per piece (defaults to Static, matching a plain
`MeshInstance3D`'s default — opt into Dynamic per-node, since a single
fracture can spawn many pieces at once and a VoxelGI's dynamic-object
tracking cost scales with how many it has to follow).

Every surface of the mesh is fractured, and each piece draws its faces with
their own surface's material (stored in the asset; the fracture dialog takes the
`MeshInstance3D`'s surface override materials where it has them). Pieces keep the source mesh's
UVs and normals through the cuts, and have tangents for normal maps.
`material_override` replaces all the materials, and `interior_material` gives
the cut faces their own: rock inside a painted wall, splinters inside a plank. Cut-face UVs are
in mesh units, 1 UV to 1 unit, so the material's `uv1_scale` sets the tiling. They
don't stretch, every piece has the same texture density, and the two faces of a
crack show the same part of the texture, while each flat cut gets its own
projection, so the pattern doesn't line up from one face of a piece to the next.
An asset saved before these were kept still works, flat-shaded, without UVs and
with its first surface only: fracture the mesh again to get them.

Fracturing also cooks each piece's collision hull and stores it in the asset,
so a break doesn't cook them on the main thread. A destructible whose asset was
fractured before that shows a warning, and the asset's Inspector has a **Cook
Hulls** button. Fracturing runs in
the background: the dialog shows which of its six stages it is on, with a
**Stop** button, and `PhysXBlastAuthoring.fracture_mesh_async()` does the same
from a script. Fracturing a detailed mesh takes seconds, most of it cleaning
the mesh up first (Godot's `SphereMesh` and `TorusMesh` repeat vertices along
their UV seams, so they always get the cleanup).

## Vehicles — `PhysXVehicle3D`, `PhysXMotorcycle3D`, `PhysXTank3D`

Vehicle nodes backed by PhysX's `PxVehicle2`. The stock `VehicleBody3D` /
`VehicleWheel3D` already work on this backend and remain the right choice for a
project that may switch engines; these nodes exist for what that model can't
offer: an engine torque response, Ackermann steering, a slip-based tire friction
curve (grip peaks at small slip and falls off when sliding), and per-wheel drive.

The node layout mirrors `VehicleBody3D`: a `CollisionShape3D` child with a
`BoxShape3D` for the chassis, plus `PhysXVehicleWheel3D` children. Like
`VehicleBody3D`, a vehicle faces its local **+Z** (`Vector3.MODEL_FRONT`, the
front of an imported model), with +X on its left; `get_forward()` returns that
axis and `get_forward_speed()` is positive driving forward. A wheel's own
`position` is where it rests under static load, so a mesh parented under it
follows the live suspension, steering and roll with no syncing code, and already
sits at the right height in the editor. Wheels carry the suspension
(`suspension_stiffness` / `_damping` / `_travel`) and tire
(`tire_rest_grip`, `tire_slide_grip`, stiffnesses) parameters.

All three extend `PhysXVehicleBase3D`, which holds what they share: mass, center
of mass, sleeping, collision layers, the chassis material, `tire_grip`, the
`RigidBody3D`-style forces, impulses, velocities and `teleport()`, the readouts,
collision exceptions and `get_rid()`. It can't be added to a scene itself; in a
script, `body is PhysXVehicleBase3D` matches any PhysX vehicle.

- **`PhysXVehicle3D`** — 4 wheels, exactly 2 with `use_as_steering` (the front
  axle). Drive with `throttle` / `brake` (0..1), `steer` (−1..1) and `reverse`.
  Front/rear anti-roll bars, `ackermann_strength`, custom `center_of_mass`.
  `drivetrain` picks how throttle reaches the wheels:
  - **Direct** (the default): throttle is wheel torque up to `max_engine_torque`,
    forward or in reverse.
  - **Engine**: PhysX's engine drive. An engine (`engine_peak_torque`,
    `engine_max_rpm`, `engine_idle_rpm`, an optional `engine_torque_curve`)
    drives the traction wheels through a clutch and a gearbox (`gear_ratios`
    first to top, `reverse_gear_ratio`, `final_drive_ratio`, `gear_switch_time`).
    With `automatic_transmission` on, the autobox shifts up and down
    (`autobox_up_ratio` / `_down_ratio` of max RPM, `autobox_latency`), and
    holds its gear while the clutch is pressed past halfway, so revving
    against the clutch for a launch doesn't climb the gears standing still.
    Otherwise the gearbox goes to `gear` (−1 reverse, 0 neutral, 1..). `reverse`
    selects the reverse gear either way, and `clutch` (0 engaged .. 1 pressed)
    is read every tick. With `clutch_assist` off, a manual gearbox only changes
    gear while the clutch is pressed past halfway. `differential` is **Open** (the torque is split evenly)
    or **Limited Slip** (torque moves off a wheel spinning faster than its
    partner; `limited_slip_*` biases per axle and between axles).
    `get_current_gear()`, `get_target_gear()` and `get_engine_rpm()` report the
    state. Every setting defaults to PhysX's own vehicle samples, which make a
    quick car; `engine_peak_torque` and the gear ratios tame it.

  `tire_force_point` (0..1) sets the height where the tires push on the
  chassis. At 0 (the default, PhysX's own) that's the suspension mount, usually
  above the center of mass, so the body barely pitches or rolls under the tire
  forces. At 1 it's the contact patch on the ground, like `VehicleBody3D`'s
  wheels: hard acceleration squats the rear and can lift the front (a wheelie
  with a high, rear-set center of mass and rear grip), and braking dives the
  nose. Cornering gets the same lever, so a grippy car with a high center of
  mass can roll over in a hard turn. Less front grip than rear, a lower center
  of mass, or anti-roll bars keep it on its wheels.
- **`PhysXMotorcycle3D`** — 2 wheels, front steering, rear traction. `PxVehicle2`
  has no balance mechanism, so staying upright is the script's job: read
  `get_roll_angle()` / `get_angular_velocity()` each tick and correct with
  `apply_torque_impulse()`, like a rider would. `drivetrain` works as on
  `PhysXVehicle3D` (Direct, or Engine with the same engine, gearbox, clutch and
  `clutch_assist` settings, and no differential: one wheel is driven). The
  engine settings default to a sport bike's: 110 N·m to 12000 RPM, six close
  gears, about 115 km/h in first. A bike without a rider carries little load on
  its rear tire, so it needs more `tire_friction` there than a road tire's, or
  the engine just spins it.
- **`PhysXTank3D`** — 2–16 wheels, skid-steer. Each wheel is assigned to the left
  or right track from the sign of its local X (+X is the left side). Drive with signed `left_ratio` /
  `right_ratio` (−1..1): the sign is the direction, so opposite signs pivot in
  place without a gear change.

All three sleep when parked (`can_sleep`) and only simulate in a running game,
never in the editor. `collision_mask` applies to the chassis and to the wheels:
like a `RayCast3D`, a wheel only rests on shapes whose layer is in the mask, and
never on an `Area3D`. `physics_material_override` sets the chassis box's contact
material — how it grips or slides when the body itself touches something, on
its roof after a flip or along a wall (default friction 0.5); tire grip is the
wheels' own.

Scripts can push and place a vehicle as they would a `RigidBody3D` (an
autopilot, a ferry ramp, a respawn): `apply_force()` / `apply_impulse()` /
`apply_torque()` and their central variants, `set_linear_velocity()` /
`set_angular_velocity()`, and `teleport(transform)`, which moves the vehicle
without rebuilding it. `tire_grip` scales every tire's grip live, for ice or
mud, and the car and motorcycle have a rear-wheel `handbrake`.

To the rest of the physics world a vehicle looks like a body. Raycasts, shape
queries and `CharacterBody3D` motion hit its chassis and report the vehicle node
as the collider, with `get_rid()` as its RID: put that in a query's `exclude` to
see past the vehicle, and a character can stand on a moving car's roof.
`add_collision_exception_with()` stops a vehicle colliding with a body or another
vehicle, chassis and wheels both; from the body's side,
`PhysicsServer3D.body_add_collision_exception(body.get_rid(), vehicle.get_rid())`
does the same. `Area3D` detects vehicles, and its gravity and wind act on them
(see [Area3D overrides](#area3d-overrides)).

## Water — `PhysXWaterSurface3D`

An animated water surface with two GPU compute layers summed into one displaced
mesh (created automatically as a child): a Tessendorf FFT ocean with a
fetch-limited JONSWAP wind spectrum (`wind_speed`, `wind_direction`, `fetch`,
over `ocean_domain_size`; heights in meters at `wave_amplitude` 1) and a local
ripple layer — a damped shallow-water wave equation over `domain_size` whose
wave speed follows `depth` — that bodies disturb.

The water is a square by default. Set `surface_mesh` to any flat mesh (a disc
baked from `CSGCylinder3D`, a kidney bean, a lake with an island) and its X/Z
footprint becomes the water: the ripple grid fits itself to the outline, waves
reflect off the shoreline, and the rendered surface is the footprint resampled
into an even grid, so a coarse or fan-triangulated mesh still animates
everywhere. With `fetch` left at 0 the footprint also sets the fetch, so an
enclosed pool only gets small, short wind ripples while an open square is a
developed sea. The simulation is centered on the node's position; keep the node
unrotated and unscaled.

`choppiness` adds the ocean waves' horizontal displacement, so crests come
to a point and troughs flatten. Where it squeezes the surface past
`foam_threshold` whitecap foam forms; it's kept with the water, not the wave,
and fades over `foam_persistence` seconds, so crests leave streaks that break
into lace. A strong wind gets whitecaps and a light one doesn't. `normal_mode` picks how normals and foam are shaded: Per Pixel
(default) uses exact slopes from the FFT, so crests stay smooth at any mesh
density; Per Vertex follows the mesh, for a softer or faceted, stylized look.

Set `seabed_from_floor` for water over uneven ground, like a beach or a lake
bed: each ripple cell's depth is measured once from the floor (static bodies in
`seabed_collision_mask`). Waves then travel at the local shallow-water speed,
slowing over shallows, the shoreline falls wherever the ground rises above the
water, and the ocean chop fades out over the last `shallow_fade_depth` meters.
Without it, the constant `depth` applies everywhere. On a beach, each arriving
crest also leaves a thin foam sheet at the waterline (`shore_foam_band`) that
surges in with the wave and slides back out with the backwash and undertow
(`shore_undertow`), the shallows turn milky, and the surface feathers out onto
the sand along a waterline that scallops with the arriving waves rather than
following the depth contour. That edge is measured in meters of water
(`swash_reach`, `shore_edge_softness` in the material), so it behaves the same
whatever `shallow_fade_depth` is. The bigger waves also run up past the
still-water line as a thin film on the sand (`swash_run_up`,
`swash_drain_speed`), and the sand they cover stays dark and glossy while it
dries (`wet_sand_dry_time`). The material's `shore_detail_scale` sets how fine
the swash edge, the rim lace and the wet-sand line are. The shore patterns
mirror-repeat past the simulated square, so the beach keeps its variation all
along the shore.

For open water, `render_extent` renders the surface out to the horizon: the FFT
ocean tiles seamlessly past the simulated square and ripples settle to still
water there. The surface draws only the side facing the camera (the top from
above, the underside from below), and its shaders take their clock from the
node's `water_time` parameter rather than `TIME`, so an open scene doesn't
keep the editor redrawing (and competing with Play Scene for the GPU).

**An endless sea that follows the player.** The FFT ocean is periodic and
fixed to the world (it's sampled at world X/Z, by the shader and by
`sample_height()` alike), so it has no edge: it covers the whole world by
itself. Only the ripple square is bounded — the interactive patch where
floaters splash — so keep it with the player: call `recenter(position)` when
the player gets some distance from the node (the ocean storm demo uses 10 m).
It moves the square without rebuilding the surface: the mesh, the textures and
the ocean carry on, the waves don't move, and only the square's ripples are
cleared (a surface with a `surface_mesh` footprint or a measured seabed still
rebuilds, since its depths depend on where the square is). Together with
`render_extent` that's an endless ocean out to the horizon. The one limit is
ordinary floating-point precision far from the world origin — at hundreds of
kilometers rendering and physics start to jitter, as for any Godot scene; large
worlds shift their origin or use a double-precision build. Over a coastline,
turn on `open_sea_beyond` so the sea past a moving square stays open deep water
instead of carrying the square's edge — its seabed, shore foam and wet sand —
outward.

A custom water material must sample the ocean textures at world X/Z too
(`world_xz / ocean_domain_size`, not relative to `grid_center`), or its drawn
waves slide by the re-center distance on every `recenter()` while the physics
stays put.

The sea state can change during play: setting `wind_speed`, `wind_direction`,
`wave_amplitude` or `fetch` on a running surface (or all four at once with
`set_sea_state()`) regenerates the wave spectrum in place — every wave keeps its
phase and grows, calms or turns, and ripples, wakes and foam carry on — so a
storm can build smoothly, every frame if needed. Changing `ocean_domain_size`
still rebuilds the surface.

`sample_height(position)` returns the same combined surface height on the CPU,
for buoyancy scripts. Over dry cells (outside a `surface_mesh` footprint, or
where the seabed is above the water) it returns `-INF` and `is_wet()` is false,
so floaters on dry land don't float. The heights are read back from the GPU every
physics tick while something samples them, and every eighth while nothing does
(`readback_interval`, `idle_readback_interval`; 0 for the idle one reads nothing back
for water that is only scenery). Call `submit_sphere()` once per physics tick per floating
body so it actually pushes the water (`ripple_amplitude` scales the wake), or
`submit_impulse()` for one-off splashes.

`caustics_enabled` (off by default -- the pass draws every frame, so turn it on
where a floor shows through shallow water) renders a light-space caustic map
with a direct `RenderingDevice` draw pass along `caustics_sun_direction`. Any material — the
floor, walls, submerged props — can sample it by projecting its world position
with `get_caustics_texture()`, `get_caustics_origin()`,
`get_caustics_light_right()` / `_up()` and `get_caustics_half_extent()`, so the
light pattern lands on anything under the water rather than only a flat floor.
The map's green channel marks where sunlight actually came through the water
(multiply by it, or a pool wall's outside picks up caustics), and the pattern
repeats every `ocean_domain_size` (`get_caustics_tile_size()`), so a receiver
can fold its position into one tile and light a whole seabed.

More for games that push it further:

- `step_mode` **Per Frame** runs the whole GPU step once per rendered frame
  instead of every physics tick, with the same waves and ripples: cheaper when
  several ticks run per frame (a high tick rate, or a frame that ran long).
- `ripple_rest_threshold` above 0 stops solving the ripples while the water is
  calm, until something disturbs it.
- `remeasure_seabed()` measures the floor again after it changed (a dug channel,
  a raised sandbar) and keeps the ripples and foam.
- `sample_vertical_speed(position)` says how fast the surface is rising there.
- `cull_margin` keeps the water drawn when a custom material displaces it
  further than its waves do (a whirlpool, a tsunami wall).

Runs on any GPU with compute support, no CUDA needed. Without compute (e.g.
headless) the surface stays flat and `sample_height()` returns `water_level`.

## Flowing water — `PhysXFlowingWater3D` (experimental)

Water that flows over terrain which can change while the game runs: rivers
running down a valley, lakes filling hollows, a flood finding its way through
a channel the moment one is dug. A square grid of `grid_resolution` cells of
`cell_size` (centered on the node) holds a depth of water per cell over the
ground, stepped on the GPU every physics tick: the shallow water equations on a
staggered grid (after Chentanez and Müller 2010) with momentum-conserving
advection (Stelling and Duinmeijer 2003), so water runs out over dry ground at
the right speed (a dam break's front, and the depth at the dam, follow Ritter's
solution). Water is never made or lost, depth never goes negative, and the cost
depends on the grid, not on how much water there is: about 0.04 ms a tick at
256 by 256 cells and 0.3 ms at 1024 by 1024 (RTX 5070).

The ground comes from the static collision under the water by default
(`terrain_collision_mask`): the top of the first static body straight down at
each cell, so any terrain system with collision works (mesh terrains, a terrain
plugin's, CSG), and buildings and walls hold the water back; moving bodies
aren't ground. Call `refresh_terrain()` after changing it. Or set `terrain` to
a `CollisionShape3D` with a `HeightMapShape3D`: the shape is read again
whenever it changes, so digging is just editing its `map_data`: each cell keeps
its water, ground raised under water lifts it and it runs off, a channel cut
through a ridge drains the lake behind it. `set_terrain_heights()` sets the
ground directly instead (a voxel world's top surface, say).

Water comes from `water_level` (`fill_on_start`), `PhysXWaterSource3D` nodes
(springs, pipes and drains placed in the scene: `rate` in cubic meters a second,
negative drains, over a disc of `radius`; they feed the water above them in the
tree, or the one whose grid they're over, and can be moved or animated),
`add_source()` (the same from a script), `add_water()`, `fill()` and the edges
(`edge_mode`: walls, a sea at `water_level` beyond them, or open). `friction`
is the bed's roughness (quadratic, as in Manning's law) and `damping` lets still
water settle. The water renders as a mesh with a vertex per cell, raised to the
surface, with `water_material` (the default: light through the water fading
with depth, the sky's reflection, a soft clear edge at the shore, and wet
ground where the water has been, drying over `wet_ground_dry_time`; wind waves
from the same FFT wind sea as `PhysXWaterSurface3D` (`wind_speed`,
`wind_direction`, `wind_fetch`, on a repeating `wind_tile_size` tile; light
only, they don't move what floats), and on running water ripples carried by
the current, with a fine chop rolling down shallow sheets and freshly poured
water). Foam forms
where the water churns (shear, currents meeting, drops; `foam_amount`), is
carried downstream by the current and fades over `foam_lifetime`, so still
water such as a lake's shore stays clear. `sample_height()`, `sample_depth()`
and `sample_velocity()` read it on the CPU a frame or two behind
(`cpu_readback`).

In the editor the inspector's **Simulate** button runs the water in place
(`set_editor_simulating()`), so a river can be laid out by moving sources and
ground while it flows. **Bake** saves the water as it is
(`capture_state()`) to `<scene>_<node>_water.res` next to the scene and sets
`baked_state`: the game then starts with the river already running instead of
filling from `water_level`. **Clear Bake** goes back to the fill. A bake is
only used while `grid_resolution` matches it. The node's gizmo outlines the grid (and the
level it fills to), and configuration warnings flag a grid with no ground
under it or a bake that no longer fits.

One water surface per column of cells: no water under overhangs or in caves.
Needs a `RenderingDevice` (Forward+ or Mobile); headless, the water stays as it
started.

`PhysXBuoyancy3D` and `PhysXBoat3D` float on it as on a `PhysXWaterSurface3D`
(both are `PhysXWaterBody3D`s): the buoyancy's drag works on a body's speed
through the water, so a river carries what floats on it downstream. What
floats makes ripples (`submit_sphere()`, as on `PhysXWaterSurface3D`): they
spread from it at the speed waves have in water that deep, are carried along by
the current and die away (`body_ripple_amplitude`, `body_ripple_damping`), in a
window `body_ripple_window` meters across that follows the camera,
`body_ripple_cell_size` apart (`body_ripples` off: none); a log, longer than it
is wide, makes them along its whole length. Short ripples travel
slower than long ones, as on real water (`body_ripple_dispersion`; off, all go
at the long waves' speed), which is what lets a slow boat leave a wake.

A boat's `PhysXWaterWake3D` makes its wake in those same ripples: the hull
presses down along its keel, raises a ridge at the bow and leaves foam lines and
propeller foam, so the wake drifts with the current, stops at the banks and
shows in the caustics. It lasts as long as the ripples do
(`body_ripple_damping`), and the water takes up to four hulls at a time.
Floaters don't ride these ripples: `sample_height()` is the flow's surface.

`caustics_enabled` (off by default) draws caustics as `PhysXWaterSurface3D`
does: a light-space map along `caustics_sun_direction`, over a square
`caustics_window` meters wide ahead of the camera, focused by the flow's own
slopes, the bodies' ripples and the wind's waves (calmed in shallow and running
water, as the material calms them), `caustics_reference_depth` below the
surface. A ground material samples it with the same uniforms as the lake demo's
receiver; `add_caustics_receiver()` keeps a material's up to date, or read
`get_caustics_texture()` and its basis (`get_caustics_origin()`,
`get_caustics_light_right()` / `_up()`, `get_caustics_half_extent()`)
yourself. Green says whether a spot's sunlight came through water: multiply by
it, or a bank beside the water gets light that never went through it. The
pass costs too little to measure in the flowing water demo (RTX 5070). The
current's procedural ripples don't focus light yet, so a running river shows
fewer caustics than still water.

## Boats — `PhysXBuoyancy3D`, `PhysXBoat3D`, `PhysXWaterWake3D`, `PhysXWaterSpray3D`

Four nodes, each a child of a `RigidBody3D`, that float and drive it on a
`PhysXWaterSurface3D` (or a `PhysXFlowingWater3D`: `water_surface_path` takes
either; left empty, the buoyancy floats on the water the body is in, so a boat
scene dropped into any level with water floats without wiring). Buoyancy and the boat only apply `RigidBody3D` forces,
so they work with whichever physics engine is selected, Jolt included.

- **`PhysXBuoyancy3D`** floats the body: sample points on the hull (from its
  collision shapes by default) each carry a share of `hull_area`
  and are pushed up by the water they displace, so the body settles at its
  real draft, pitches and rolls with the waves and rights itself. By
  default a crate or the like is filled with blocks, each pushed from its lowest
  side, so it floats on its side or upside down too; a boat's hull (next to a
  `PhysXBoat3D` or `PhysXWaterWake3D`) gets six points on its bottom. A body that
  is a single ball, capsule or cylinder is pushed on its lowest side instead, by
  its shape's own volume, so balls, logs and barrels float as deep as real ones
  however they roll. `draft` sets how deep it sits whatever its mass. It reads the
  water with `sample_height()`, refreshed every physics tick, waves and other
  bodies' wakes included.
- **`PhysXBoat3D`** drives it: thrust from a propeller at `propeller_position`
  (only while it's in the water) that `steering` turns like an outboard, the
  water across the propeller's leg (it steers with flow and holds the stern on
  course), and hull drag in the boat's frame — low along the keel, high
  sideways and vertically, at the bow and stern so the hull's length resists
  turning and pitching. `hull_drag.z` with `max_thrust` sets the top speed.
  With `follow_current` on, a river carries it and it has to steer against the
  current; off (the default), it handles in a river as on still water.
- **`PhysXWaterWake3D`** leaves a wake: a small GPU ripple grid that slides
  with the boat (fixed to the water, so the wake stays where it was made) and
  that the hull pushes down, plus foam — two bands peeling off the hull's
  sides and a propeller band down the middle, fading over `foam_persistence`.
  The water material draws it and `sample_height()` includes it, so other
  floaters ride it. A grid big enough to hold a turning circle (`size`, with
  `cells` for about 0.25 m cells) and a `foam_persistence` of about a lap let
  the wake close into a ring. `hull_profile` gives the hull's shape seen from
  above (8 half-beam widths, bow to stern), so a pointed bow's foam hugs its
  sides; left empty, the hull is treated as a box.
- **`PhysXWaterSpray3D`** drives ordinary `GPUParticles3D` nodes authored in
  the editor: bow emitters with speed, stern emitters with thrust, one-shot
  slam emitters when the hull drops back onto the water. Emitters are held at
  the water under their place on the hull. The spray leaves foam where it
  lands (worked out from the emitters' launch geometry, no particle collision
  needed); `water_collision` adds a collider on the water for spray that
  should land and skid. Save the emitters with `emitting` off — the node
  starts them — or the editor redraws every frame for them.

The wake and the spray take the propeller's thrust from a `PhysXBoat3D` beside
them, or from a script (`propeller_thrust`, 0 to 1) for a body driven another way.
With a `hull_length` set by hand, `hull_offset` moves the wake's hull for a body
that isn't centered on it.

For water of your own (an ocean another shader draws, or the sea with a whirlpool
in it), extend `PhysXWaterBody3D` in a script: its `_sample_height()`, and
`_sample_velocity()` for a current, are what bodies float on.

The demo boat is `demo/common/boat/boat.tscn`, in the beach, ocean storm and
flowing water demos.

## Active ragdolls — joint drives

Godot's joint API has no room for the drives an active ragdoll needs, so the
`PhysX` singleton adds them. Each call takes a joint's RID
(`Joint3D.get_rid()`, or `PhysX.physical_bone_get_joint(bone)` for a
`PhysicalBone3D`) and works on pin, hinge, cone twist and Generic6DOF joints:

| Call | What it does |
| --- | --- |
| `joint_set_slerp_drive(joint, enabled, stiffness, damping, torque_limit = INF)` | One spring that turns body B toward the drive target's rotation along the shortest path, all three angles at once, in place of the 6DOF's per-axis angular springs and motors. It works through the joint's angular limits (a 6DOF axis without a valid limit range is freed, as for its springs). On a hinge it drives the hinge angle; the hinge is rebuilt as a PhysX D6 joint the first time, with the same limits and motor. |
| `joint_set_drive_acceleration(joint, enabled)` | The joint's spring stiffness and damping are accelerations, not forces: the same gains drive a light and a heavy bone alike. Motors keep their force units. |
| `joint_set_linear_spring_force_limit(joint, axis, limit)`, `joint_set_angular_spring_torque_limit(joint, axis, limit)` | The most force or torque a 6DOF spring may use (infinite by default), so a stiff spring can't snap a body around. |
| `joint_set_drive_target(joint, target, delta = 0)` | The pose the drives pull toward: body B's joint frame relative to body A's. One call that only moves the target, cheap enough for every bone every frame. With `delta` (the time since the last target, e.g. the physics frame's) the drives also move at the target's own velocity; without it they damp toward standing still and trail a moving target. A 6DOF joint's springs pull toward their equilibrium points (or `Generic6DOFJoint3D.set_angular_target_rotation()`'s rotation) until it's set; setting a new equilibrium point or an angular target rotation takes over again. |
| `joint_set_drive_target_from_poses(joint, pose_a, pose_b, delta = 0)` | The target that puts body A at global transform `pose_a` and body B at `pose_b`; no need to know the joint's frames. |
| `physical_bone_get_joint(bone)` | The RID of the joint between a `PhysicalBone3D` and its parent bone (empty for the root bone or `JOINT_TYPE_NONE`). |

The settings read back with matching getters (`joint_is_slerp_drive_enabled`,
`joint_get_drive_target`, …). To make a simulated skeleton follow an animation,
drive each bone toward the pose an animated copy of the skeleton is in (a
`PhysicalBone3D`'s body sits at `bone pose * body_offset`):

```gdscript
func _physics_process(delta: float) -> void:
	for bone: PhysicalBone3D in bones:
		var joint := PhysX.physical_bone_get_joint(bone)
		if joint.is_valid():
			var parent: PhysicalBone3D = parent_of[bone]
			PhysX.joint_set_drive_target_from_poses(joint,
					animated.get_bone_global_pose(parent.get_bone_id()) * parent.body_offset,
					animated.get_bone_global_pose(bone.get_bone_id()) * bone.body_offset, delta)
```

with `PhysX.joint_set_slerp_drive(joint, true, 2000.0, 80.0)` and
`PhysX.joint_set_drive_acceleration(joint, true)` once at the start. Only the
two poses relative to each other matter, so skeleton-space poses do. An
acceleration drive only counts the two bones at its joint, so a joint that
carries more of the body (the spine holds up the torso, arms and head) needs
its stiffness scaled up by about the mass it carries over its own bone's mass,
or it sags to its limit. The drives act at the joints only: they hold the
limbs' shape, while keeping the whole body upright (balance) stays up to the
game, as in other engines. A pose a joint can't reach (past its limits, or a
knee bent about another axis than its hinge's) is held as close as it goes, and
every bone beyond it inherits the miss: a physical skeleton made for a limp
ragdoll often has tighter limits than the animations need.

A bone between two physical bones that has no `PhysicalBone3D` of its own (a
clavicle between the chest and the upper arm, if Create Physical Skeleton
skipped it) is still posed by the animation, while the arm hangs from the
socket of the pose the joints were made in (the skeleton's rest pose). If those
differ -- a retargeted rig's rest is usually a T-pose -- the mesh tears open at
that bone. Give such a bone a physical bone too, so it's driven like the rest.
Bones past the last physical bone (head, fingers) can keep their animation:
play the same clip on the ragdoll's skeleton in step with the source.

The example project's `demo/editor/joints/active_ragdoll.tscn` does this with
the demo mannequin, its hips held where the animation has them by a
`Generic6DOFJoint3D` to a static anchor (whose target is set the same way).

## Determinism and multiplayer

- **GPU dynamics is never deterministic** — GPU solver scheduling varies run to
  run. Not usable for lockstep netcode or replays.
- **CPU simulation is deterministic only with `enhanced_determinism`** enabled,
  and only for the same binary on the same platform.

For deterministic lockstep multiplayer, use the Jolt backend.

## Known limitations

- **Long joint chains under a strong sustained force.** With the default `PGS`
  solver a long chain of pin/6DOF joints can come apart under a force many times
  its links' weight, such as area wind: 16 links pulled sideways at five times
  their weight opened meters wide, while the same chain at twice their weight,
  and 8 links at five times, settled with gaps of about 2 cm. `TGS` (the
  `solver_type` setting) held all of them within about 2 cm. Or add a
  `Generic6DOFJoint3D` linear/angular spring on each link to pull it back toward
  its rest pose (PhysX 5 removed joint projection, so a spring is the closest
  substitute).
- **Not yet implemented:** joint softness / bias / restitution parameters, and a
  shape's `custom_solver_bias` (it warns and is ignored, as on Jolt).
  (6DOF linear and angular springs and motors are supported, mapped onto PhysX
  joint drives; a motor's force limit is a force or torque, as in Jolt, and a
  running motor keeps its bodies awake. As in Jolt, a motor limit of 0 (a 6DOF
  motor's force limit, a hinge motor's max impulse) is no force; use `INF` for
  an unlimited motor. Once set, `PARAM_LINEAR_DRIVE_FORCE_LIMIT`
  and `PARAM_ANGULAR_DRIVE_TORQUE_LIMIT` limit the motor and the spring alike,
  over the deprecated motor force limits and the `PhysX` spring limits, as in
  Jolt. SLERP and acceleration drives, spring
  force limits and drive targets are on the `PhysX` singleton, see
  [Active ragdolls](#active-ragdolls--joint-drives).)
- **Bounce between two bouncy bodies.** Godot Physics and Jolt combine two
  bodies' `bounce` as their sum, clamped to 0..1. PhysX can only pick one
  side's value, so this backend uses the larger one: exact whenever one side's
  bounce is 0 (a bouncy ball on an ordinary floor), but two bouncy bodies bounce
  less than the sum, and an `absorbent` material counts as 0 instead of
  canceling the other side's bounce. Friction matches Godot's rule (`rough`
  wins), except that a `rough` material against a higher-friction one gets the
  higher friction.
- **Flowing water (`PhysXFlowingWater3D`)** is experimental. What floats on it
  makes ripples but doesn't hold the water back or push it aside: logs can't dam
  a river (static bodies and raised ground do). Floaters ride its surface, not
  the ripples, boat wakes or wind waves drawn on it. The grid doesn't follow the camera, and the water ends at its edge.
- **`PhysXWaterSurface3D`** has one flat water level and no currents: use
  `PhysXFlowingWater3D` for rivers.
- **Vehicles** (`PhysXVehicle3D`, `PhysXMotorcycle3D`, `PhysXTank3D`) don't
  dent or break ([#26](https://github.com/uno1982/godot/issues/26)).
- **Hair (`PhysXGroom3D`)** simulation keeps strands off capsules and
  spheres only (no boxes, meshes or the floor) and off at most 16 of them,
  and the strands don't collide with each other. Screen Space hair writes its
  depth before transparent objects are drawn, where it covers at least half a
  pixel: transparent objects, Flow's gas, the light shafts and depth of field
  sort against it, but thinner edges and stray strands count as what's behind
  them, and what's worked out before it (SSAO, SSR, volumetric fog) doesn't
  see it. On the Mobile renderer with MSAA the effects that read depth (the
  hair's own test against the scene, Flow, the light shafts) get none, and
  draw over what's in front of them. Unreal's groom attributes (per-strand
  color, root UVs, guide strands) aren't read.
- **`SeparationRayShape3D`** has no PhysX geometry: it's cast as a ray. In
  `move_and_slide` it lifts a character until its tip sits on what it hits
  (stairs), as on Godot Physics and Jolt. On a rigid body it's applied before
  each step as a frictional contact at the tip, not inside the PhysX solver,
  so a body on rays settles a little differently from Jolt (it loses more
  energy crossing bumps).
- **Area-to-area detection** (`Area3D` monitoring another `Area3D`) costs some
  time every step, unlike every other collision pair in this module: PhysX never
  reports trigger-trigger pairs (only trigger-vs-rigid), so it's polled. The
  cost grows with the monitoring areas and what is near them: 930 monitoring
  areas among 9,300 take about 0.7 ms a step, all 9,300 monitoring about 6 ms
  (CPU, dev machine). `monitoring` defaults to `true`, so turn it off on areas
  that don't need `area_entered` / `body_entered`: a passive area (monitoring
  off, no override) costs the step nothing (see
  [Area3D overrides](#area3d-overrides)).
- **`HeightMapShape3D`** works — a `PxHeightField` quantized to 16 bits over the
  map's height range (so vertical resolution is `(max_height − min_height) /
  65535`). A `NaN` height is a hole, as on Jolt: the triangles that touch it are
  left out, and bodies, rays and PXTGI's light go through. Like concave (trimesh) shapes, it is static/kinematic only. The GPU
  build requires the bundled PhysX patch
  (`misc/physx_patches/0001-heightfield-gpu-boundary-crash.patch`, upstream
  [PR #503](https://github.com/NVIDIA-Omniverse/PhysX/pull/503)) — without it a
  body straddling the height-field boundary faults the GPU narrowphase and kills
  the CUDA context. `build_physx.py` applies it automatically.
- **Node scale** is baked into the collision geometry when the actor is built
  (PhysX actor poses carry no scale): box per-axis, convex and trimesh via
  `PxMeshScale`, height field via row/column/height scale — full non-uniform
  scale on all of those, like Jolt. **Sphere and capsule are uniform-only**;
  non-uniform scale on them collapses to the mean axis and logs a warning once
  (a PhysX capsule/sphere can't be an ellipsoid), again matching Jolt. Changing
  a body's scale at runtime re-cooks its shapes.
- **`PhysicalBone3D`** (physics-driven skeleton bones / ragdolls) simulates —
  bodies, joints, `omit_force_integration` (Custom Integrator bones / active
  ragdolls) and the per-step transform sync all work. The Bullet-era joint
  softness / bias / relaxation / ERP parameters are ignored (as they are on
  Jolt), so joint stiffness itself can't be dialed in; PhysX's `PxD6` cone
  defaults sit a little softer than Jolt's. For bones driven toward a pose
  (active ragdolls), see [Active ragdolls](#active-ragdolls--joint-drives). `SkeletonModifier3D` spring bones
  (`SpringBoneSimulator3D`,
  for hair and clothing) are engine-side and unaffected — they work identically
  on any backend.
- **Cylinder shapes** are approximated by a 16-sided convex prism.
- **Concave (trimesh) shapes** are supported on static and kinematic bodies
  only, as in most engines. They collide on their front faces only unless
  `backface_collision` is on, as on Jolt; with it on, the mesh is cooked with a
  flipped copy of every triangle (PhysX has no two-sided contact option), so
  it takes twice the memory and triangle tests. One difference from Jolt:
  overlap queries (`intersect_shape`, `collide_shape`, `get_rest_info`) see a
  one-sided mesh from behind too.
- **`SoftBody3D`** doesn't collide with itself on the CPU path, and CPU soft bodies
  don't collide with each other (as on Jolt). A rigid body lying on a CPU soft body
  doesn't fall asleep (Jolt's doesn't either). GPU soft bodies react little to
  `linear_stiffness`, ignore `bounce`, and can pass through thin floors when they
  fall fast.
- **`PhysXCloth3D` self-collision** is disabled; that cloth can pass through
  itself (`PhysXSkinnedCloth3D` has opt-in `self_collision`). Cloth tearing is
  not implemented. `PhysXCloth3D` pins follow a single shared
  `anchor_path` (while the game runs, `grab()` or a `PhysXClothGrabber3D` can
  hold other parts of it); for cloth driven by a skeleton (a cape or robe on a
  character), use `PhysXSkinnedCloth3D`, or stock `SoftBody3D` with
  per-vertex pins.
- **NVIDIA Flow** (`PhysXFlow3D`):
  - only box, sphere, capsule and cylinder shapes are solids for the gas;
    convex, concave and height-field shapes aren't yet
    ([#41](https://github.com/uno1982/godot/issues/41));
  - it needs the Forward+ or Mobile renderer (not Compatibility, not
    headless);
  - each flow is its own grid, drawn back to front by distance: flows that
    share the same space can still sort wrongly;
  - it draws after transparent geometry by default, so an additive mesh
    inside the gas is painted over — use an opaque glowing mesh for a flame
    core, or set `transparent_sorting` (Gas Depth cuts at one depth, Split
    sorts one transparent layer that writes depth; with either, a screen-space
    liquid covers the gas in front of it);
  - NanoVDB (volume) emitters aren't supported;
  - creating a grid (a flow entering the scene) holds up the main thread while
    Flow sets up: about 5 ms for the first grid of a session and 2 ms for later
    ones here, but 290 ms while its shaders compile the first time, and 65–91 ms
    reported for each session's first grid on another machine
    ([#33](https://github.com/uno1982/godot/issues/33));
  - it takes at most one step per rendered frame, so below 60 fps the gas
    falls behind game time (at 8 fps on a low-end tablet, about a third as
    fast);
  - Flow doesn't build on macOS.
- **XR (stereo):** `PXTGI3D` doesn't work in a stereo viewport yet: it prints
  errors there and adds no light
  ([#30](https://github.com/uno1982/godot/issues/30)). The light shafts, lens
  effects, Flow gas, screen-space fluid surface and Screen Space hair are per
  eye. `PhysXMirror3D` shows both eyes the same view, and the sky's volumetric
  clouds and their shadows have only had a quick check in XR.
- **Not yet implemented:** articulations (`PxArticulation`), per-actor solver
  iteration counts and PhysX collision groups
  ([#8](https://github.com/uno1982/godot/issues/8)).
- **Concave (trimesh) collision is cooked on the main thread** when the shape
  is created: a large mesh holds up that frame
  ([#22](https://github.com/uno1982/godot/issues/22)).
- **Re-adding bodies or areas to a space** (moving them between worlds,
  toggling them in and out of the tree) puts them back one actor at a time:
  about 22 ms for 9,300 areas in one frame. Sleeping bodies come back asleep
  ([#35](https://github.com/uno1982/godot/issues/35)).
- **`PhysXSkyAtmosphere3D`:** on the Mobile renderer with MSAA, compositor
  effects get no depth, so the aerial perspective and the depth-aware clouds
  (`cloud_depth_aware`) draw nothing there. In the editor, split 3D views share
  one volumetric cloud trace (the last-used view's camera).
- Windows and Linux x86-64 are the platforms built and tested. Android arm64
  builds CPU-only (see [Android](#android-arm64-cpu-only)) and has been run on an
  emulator and one low-end tablet so far.

## Layout

| Path | Contents |
| --- | --- |
| `godot_physx_server_3d.*` | `PhysicsServer3D` implementation; owns the PhysX foundation, physics, CPU dispatcher and CUDA context |
| `godot_physx_project_settings.*` | registers and reads the `physics/physx_3d/*` settings |
| `godot_physx_conversions.h` | `Vector3` / `Quaternion` / `Transform3D` ↔ PhysX conversions |
| `objects/` | rigid bodies, areas, the GPU fluid, the GPU cloth surface and GPU soft bodies |
| `shapes/` | collision shape wrappers and mesh cooking |
| `spaces/` | the `PxScene` wrapper, direct space/body state, area-override application |
| `joints/` | all `Joint3D` types |
| `cloth/` | the CPU (XPBD) cloth solver, and `PhysXSkinnedCloth3D` with its compute-shader solver — no PhysX dependency |
| `nodes/` | `PhysXParticleFluid3D`, `PhysXGranular3D`, `PhysXCloth3D`, `PhysXChunkEmitter3D`; the rendering nodes `PXTGI3D` (with its GI passes and `PXTGIEmissionMeter`), `PhysXMirror3D`, `PhysXLightShafts3D`, `PhysXLensFlare3D`, `PhysXLensDirt3D`; `PhysXShaderOptimizer` |
| `sky/` | `PhysXSkyAtmosphere3D`: the atmosphere's lookup tables, the sky shader, clouds and aerial perspective |
| `groom/` | `PhysXGroom3D` hair: drawing, simulation, self-shadowing, and the Alembic importer (gated on `alembic_sdk=`, see Building above) |
| `particles/` | the MPM fluid/granular compute solvers and their GLSL shaders |
| `vehicle/` | `PhysXVehicleBase3D`, `PhysXVehicle3D`, `PhysXMotorcycle3D`, `PhysXTank3D`, `PhysXVehicleWheel3D` and the `PxVehicle2` glue |
| `water/` | `PhysXWaterSurface3D` and its ripple / FFT ocean / caustics compute and draw passes; `PhysXFlowingWater3D` (the shallow water solver, its ripples and caustics) and `PhysXWaterSource3D`; `PhysXBuoyancy3D`, `PhysXBoat3D`, `PhysXWaterWake3D` (and its wake compute pass) and `PhysXWaterSpray3D` |
| `flow/` | `PhysXFlow3D`, `PhysXFlowEmitter3D`, `PhysXFlowPointEmitter3D`, `PhysXFlowRenderEffect`, and Flow's context on Godot's `RenderingDevice` — optional, gated on `flow_sdk=` (see Building above) |
| `blast/` | `PhysXDestructible3D`, `PhysXBlastAsset`, and the NvBlast fracture-authoring bridge — optional, gated on `blast_sdk=` (see Building above) |
| `editor/` | viewport gizmos; the Blast fracture dialog and its FileSystem/Inspector plugins; cloth painting; the Measure Materials and Optimize Shaders dialogs; the export plugin that ships the module's libraries with a game |
| `misc/` | `build_physx.py` and the SDK presets and patches it applies, the Android builds of Blast and Flow, `package_release.py` |

## License

The module's own source is under the MIT License — see [`LICENSE`](LICENSE).
Copyright (c) 2026 Wild Ox Studios.

It links **NVIDIA PhysX 5** (<https://github.com/NVIDIA-Omniverse/PhysX>),
which is distributed under the BSD-3-Clause license — a full copy is in
[`PHYSX-LICENSE.md`](PHYSX-LICENSE.md). The PhysX SDK is *not* vendored here;
`SCsub` links it from an out-of-tree build pointed at by `physx_sdk=` /
`PHYSX_SDK`. The static PhysX libraries are compiled into the Godot binary, so
any binary you distribute must carry the PhysX copyright notice and disclaimer
(e.g. by shipping `PHYSX-LICENSE.md` alongside it or adding a stanza to the
engine's `COPYRIGHT.txt`).

With `physx_gpu=yes` the build also depends on `PhysXGpu_64.dll` /
`libPhysXGpu_64.so` (same PhysX SDK, same BSD-3-Clause license, built from its
GPU source) and, at runtime, on an NVIDIA driver's CUDA library (`nvcuda.dll` /
`libcuda.so.1`) — the CUDA toolkit is only needed to *build* the SDK, not to
ship it.

With `blast_sdk=` set, the build also links **NvBlast**
(<https://github.com/NVIDIA-Omniverse/PhysX/tree/main/blast>) — the same
`NVIDIA-Omniverse/PhysX` repository as PhysX itself, so the same
BSD-3-Clause license in `PHYSX-LICENSE.md` covers it too. Unlike PhysX's
static libraries, Blast ships as shared libraries (`NvBlast`, `NvBlastGlobals`,
`NvBlastExtAuthoring`, `NvBlastExtShaders`) that must ship next to the Godot
binary — see Building above.

With `flow_sdk=` set, the build loads **NVIDIA Flow**
(<https://github.com/NVIDIA-Omniverse/PhysX/tree/main/flow>) at run time —
again the same repository and BSD-3-Clause license. `nvflow.dll` and
`nvflowext.dll` (`.so` on Linux) must ship next to the Godot binary.

With `alembic_sdk=` set, an **editor** build links **Alembic**
(<https://github.com/alembic/alembic>) and **Imath**
(<https://github.com/AcademySoftwareFoundation/Imath>) statically, for
`PhysXGroom`'s `.abc` importer. Both are BSD-3-Clause; their notices are in
[`ALEMBIC-LICENSE.md`](ALEMBIC-LICENSE.md), which the build copies to `bin/`
next to the editor. Ship that file with any editor binary you distribute that
was built this way. Export templates never link them (a game loads the
imported groom resource, not the `.abc`), so exported games need nothing extra.
