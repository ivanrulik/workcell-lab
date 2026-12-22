load("//intrinsic/assets/build_defs:solution.bzl", "intrinsic_solution")
load("//intrinsic_sdk/intrinsic/assets/build_defs:asset.bzl", "intrinsic_asset_instance")
load("//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")
load("//intrinsic_sdk/intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")

intrinsic_solution(
    name = "workcell_lab",
    assets = [
        ":vgc10_proxy",
        "//intrinsic/simulation/gazebo/asset:gazebo_simulator_type",
        "//intrinsic_control/intrinsic/icon/hardware_modules/kuka_rsi:kr10_r1100_2_hardware_module",
        "//intrinsic_control/intrinsic/icon/machines/common:generic_icon_mainloop_type",
    ],
    default_operation_mode = "sim",
    instances = [
        ":gazebo_simulator",
        ":icon",
        ":kuka_rsi_hal_module",
        ":vgc10",
    ],
    object_world_updates = ["mount.updates.pbtxt"],
)

intrinsic_asset_instance(
    name = "gazebo_simulator",
    asset = "ai.intrinsic.gazebo_simulator",
)

intrinsic_asset_instance(
    name = "icon",
    asset = "ai.intrinsic.generic_realtime_control_service",
    service_config = "icon_config.textproto",
)

intrinsic_asset_instance(
    name = "kuka_rsi_hal_module",
    asset = "ai.intrinsic.kuka_kr10_hardware_module",
    service_config = "kuka_rsi_config.textproto",
)

intrinsic_asset_instance(
    name = "vgc10",
    asset = "io.github.ivanrulik.workcell_lab.vgc10_proxy",
)

sdf_scene_object(
    name = "vgc10_scene_object",
    src = "vgc10_proxy.sdf",
)

intrinsic_scene_object(
    name = "vgc10_proxy",
    manifest = "manifest.textproto",
    scene_object = ":vgc10_scene_object",
)
