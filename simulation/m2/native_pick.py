#!/usr/bin/env python3
"""Use native Intrinsic RGB-D pose estimates for the managed single-part cycle."""

from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
import time
import uuid

import run as cell

MAX_AGE_SECONDS = 10.0
SOLUTION_ADDRESS = "localhost:17080"
ESTIMATOR_POD = "rs-nvidia-pose-estimator-service-0"


def estimator_instance():
    pod = cell.ready_pod(ESTIMATOR_POD)
    if pod["spec"]["nodeName"] != "workcell-lab-m1":
        raise RuntimeError("Native estimator must run on the isolated guest node")
    container, = pod["status"]["containerStatuses"]
    uid, container_id = cell.instance(pod)
    if not uid or not container_id:
        raise RuntimeError("Native estimator pod or container identity is missing")
    return uid, container_id, container["name"]


def require_estimator(expected):
    if estimator_instance() != tuple(expected):
        raise RuntimeError("Native estimator changed since resident warmup")


@dataclass(frozen=True)
class SourceEstimate:
    yaw: float
    point: tuple[float, float, float]
    outside_source: bool


def pose_components(pose):
    if not pose.HasField("position") or not pose.HasField("orientation"):
        raise ValueError("Native pose is incomplete")
    xyz = tuple(getattr(pose.position, axis) for axis in "xyz")
    xyzw = tuple(getattr(pose.orientation, axis) for axis in "xyzw")
    if not all(map(math.isfinite, (*xyz, *xyzw))) or abs(math.hypot(*xyzw) - 1) > 0.001:
        raise ValueError("Native pose has invalid translation or orientation")
    return xyz, xyzw


def classify_source(estimates, destination_yaw):
    if not estimates:
        raise ValueError("Native estimator returned no workpiece poses")
    if len(estimates) != 1:
        raise ValueError("Expected exactly one native workpiece estimate")
    point, rotation = pose_components(estimates[0].root_t_target)
    yaw = math.atan2(-point[1], point[0])
    source = cell.station_point(yaw)
    destination = cell.station_point(destination_yaw)
    if math.hypot(*rotation[:2]) > math.sin(math.radians(3) / 2):
        raise ValueError("Native estimate exceeds the upright orientation tolerance")
    outside_source = (not -0.10 <= yaw <= 0.10 or source[1] - destination[1] < 0.245
                      or math.dist(point, source) > cell.POSE_TOLERANCE / 2)
    return SourceEstimate(yaw, point, outside_source)


def verify_capture(capture, location, calibration):
    returned = capture.capture_result_location
    if ((returned.store, returned.key) != (location.store, location.key)
            or not capture.HasField("world_t_camera")):
        raise ValueError("Native capture did not return this request's calibrated root frame")
    xyz, rotation = pose_components(capture.world_t_camera)
    expected_xyz, expected_rotation = calibration["position"], calibration["orientation"]
    if (len(expected_xyz) != 3 or len(expected_rotation) != 4
            or not all(map(math.isfinite, (*expected_xyz, *expected_rotation)))
            or abs(math.hypot(*expected_rotation) - 1) > 0.001
            or math.dist(xyz, expected_xyz) > 0.002
            or abs(sum(a * b for a, b in zip(rotation, expected_rotation)))
            < math.cos(math.radians(1) / 2)):
        raise ValueError("ObjectWorld camera pose disagrees with the surveyed Gazebo calibration")


def verify_streams(images, calibration, pixel_types):
    expected_ids = (calibration["rgb_id"], calibration["depth_id"])
    if sorted(image.sensor_config.id for image in images) != sorted(expected_ids):
        raise ValueError("Native capture must contain exactly one RGB and one depth stream")
    dimensions = tuple(calibration["dimensions"])
    expected_intrinsics = tuple(calibration["intrinsics"])
    for image in images:
        sensor_id = image.sensor_config.id
        params = image.sensor_config.camera_params.intrinsic_params
        buffer = image.buffer
        intrinsics = (params.focal_length_x, params.focal_length_y,
                      params.principal_point_x, params.principal_point_y)
        if (buffer.pixel_type != pixel_types[expected_ids.index(sensor_id)]
                or (buffer.dimensions.cols, buffer.dimensions.rows) != dimensions
                or (params.dimensions.cols, params.dimensions.rows) != dimensions
                or any(not math.isclose(value, expected, rel_tol=0, abs_tol=0.01)
                       for value, expected in zip(intrinsics, expected_intrinsics, strict=True))):
            raise ValueError(f"Native stream {sensor_id} disagrees with the surveyed RGB-D calibration")


def read_capture(location, timeout):
    import grpc
    from intrinsic.perception.proto.v1 import capture_result_pb2
    from intrinsic.platform.pubsub.kvstore_grpc import kvstore_pb2, kvstore_pb2_grpc

    # The Core gRPC KVStore exposes the default kv_store prefix.
    with grpc.insecure_channel(SOLUTION_ADDRESS) as channel:
        try:
            value = kvstore_pb2_grpc.KVStoreStub(channel).Get(
                kvstore_pb2.GetRequest(key=location.key), timeout=timeout).value
        except grpc.RpcError as exc:
            raise RuntimeError("Could not retrieve the native capture from Core KVStore") from exc
    result = capture_result_pb2.CaptureResult()
    if not value.Unpack(result):
        raise ValueError("Core KVStore value is not a native CaptureResult")
    return result


def add_arguments(parser):
    parser.add_argument("--camera", required=True, help="managed CameraService resource")
    parser.add_argument("--perception", required=True, help="native pose estimation resource")
    parser.add_argument("--estimator", required=True, help="configured estimator package.name")
    parser.add_argument("--rgb-id", type=int, required=True)
    parser.add_argument("--depth-id", type=int, required=True)
    parser.add_argument("--fixture-yaw", type=float, help="simulated fixture start on the source arc")
    parser.add_argument("--estimator-instance", nargs=3, required=True,
                        metavar=("POD_UID", "CONTAINER_ID", "CONTAINER_NAME"))
    parser.add_argument("--camera-calibration", type=Path, required=True)


def select_source(args, arm, gazebo, icon, destination_yaw):
    from intrinsic.perception.proto.v1 import image_buffer_pb2, pose_estimator_id_pb2
    from intrinsic.platform.pubsub import storage_location_pb2
    from intrinsic.solutions import behavior_tree as bt, deployments

    calibration = json.loads(args.camera_calibration.read_text())
    if (args.rgb_id, args.depth_id) != (calibration["rgb_id"], calibration["depth_id"]):
        raise ValueError("Requested RGB-D IDs disagree with the surveyed camera calibration")
    require_estimator(args.estimator_instance)
    package, separator, name = args.estimator.rpartition(".")
    if not separator or not package or not name:
        raise ValueError("Expected a fully qualified native pose estimator ID")
    solution = deployments.connect(address=SOLUTION_ADDRESS)
    skills = solution.skills.ai.intrinsic
    location = storage_location_pb2.StorageLocation(store="kv_store", key=f"workcell_lab_m5/{uuid.uuid4().hex}")
    capture = skills.capture_images(camera=solution.resources[args.camera],
                                    sensor_ids=[args.rgb_id, args.depth_id],
                                    capture_result_location=location)
    estimate = skills.estimate_pose_multi_view(
        perception=solution.resources[args.perception],
        pose_estimator=pose_estimator_id_pb2.PoseEstimatorId(package=package, id=name),
        capture_data=[capture.result.capture_data], min_num_instances=0,
        inference_timeout_sec=8,
    )
    started = time.monotonic()
    solution.executive.run(bt.BehaviorTree(root=bt.Sequence(children=[
        bt.Task(action=capture), bt.Task(action=estimate),
    ])))
    blackboard = solution.executive.operation.blackboard
    verify_capture(blackboard.get_value(capture.result).capture_data, location, calibration)
    deadline = started + MAX_AGE_SECONDS
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        raise ValueError("Native perception expired before capture validation")
    result = read_capture(location, remaining)
    verify_streams(result.sensor_images, calibration,
                   (image_buffer_pb2.PIXEL_INTENSITY, image_buffer_pb2.PIXEL_DEPTH))
    require_estimator(args.estimator_instance)
    estimates = blackboard.get_value(estimate.result).estimates
    for name, expected in (("rs-gazebo-simulator-0", gazebo), ("rs-icon-0", icon)):
        if cell.instance(cell.ready_pod(name)) != cell.instance(expected):
            raise ValueError("Managed simulation restarted during native perception")
    cell.require_stationary_home(arm)
    if time.monotonic() >= deadline:
        raise ValueError("Native perception expired before source validation")
    return classify_source(estimates, destination_yaw), deadline


if __name__ == "__main__":
    cell.main(native=sys.modules[__name__])
