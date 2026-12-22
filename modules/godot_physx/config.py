import os

from SCons.Script import ARGUMENTS

_notified = False


def _physx_sdk_path():
    return ARGUMENTS.get("physx_sdk", os.environ.get("PHYSX_SDK", ""))


def can_build(env, platform):
    global _notified

    if env["disable_physics_3d"]:
        return False

    # The module links against an out-of-tree PhysX 5 SDK (it is not vendored).
    # With no SDK configured, quietly skip it so a stock build still succeeds.
    if not _physx_sdk_path():
        if not _notified:
            print(
                "godot_physx: no PhysX SDK configured, module disabled. "
                "Pass physx_sdk=<path> or set PHYSX_SDK, or run "
                "modules/godot_physx/misc/build_physx.py. See modules/godot_physx/README.md."
            )
            _notified = True
        return False

    return True


def configure(env):
    pass


def get_doc_classes():
    return [
        "PhysX",
        "PhysXParticleFluid3D",
        "PhysXGranular3D",
        "PhysXCloth3D",
        "PhysXClothGrabber3D",
        "PhysXSkinnedCloth3D",
        "PhysXChunkEmitter3D",
        "PhysXGroom",
        "PhysXGroom3D",
        "PhysXDestructible3D",
        "PhysXBlastAsset",
        "PhysXBlastAuthoring",
        "PhysXBlastFractureTask",
        "PhysXFlow3D",
        "PhysXFlowEmitter3D",
        "PhysXFlowPointEmitter3D",
        "PhysXFlowRenderEffect",
        "PhysXLensDirt3D",
        "PhysXLensFlare3D",
        "PhysXLensFlareSettings",
        "PhysXLightShafts3D",
        "PhysXMirror3D",
        "PhysXSkyAtmosphere3D",
        "PXTGI3D",
        "PXTGIEmissionMeter",
        "PhysXShaderOptimizer",
        "PhysXVehicle3D",
        "PhysXVehicleBase3D",
        "PhysXVehicleWheel3D",
        "PhysXMotorcycle3D",
        "PhysXTank3D",
        "PhysXWaterBody3D",
        "PhysXWaterSurface3D",
        "PhysXFlowingWater3D",
        "PhysXWaterSource3D",
        "PhysXBuoyancy3D",
        "PhysXBoat3D",
        "PhysXWaterWake3D",
        "PhysXWaterSpray3D",
    ]


def get_doc_path():
    return "doc_classes"
