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


def add_arguments(parser):
    parser.add_argument("--camera", required=True, help="managed CameraService resource")
    parser.add_argument("--perception", required=True, help="native pose estimation resource")
    parser.add_argument("--estimator", required=True, help="configured estimator package.name")
    parser.add_argument("--rgb-id", type=int, required=True)
    parser.add_argument("--depth-id", type=int, required=True)
    parser.add_argument("--fixture-yaw", type=float, help="simulated fixture start on the source arc")
    parser.add_argument("--camera-calibration", type=Path, required=True)


def select_source(args, arm, gazebo, icon, destination_yaw):
    from intrinsic.perception.proto.v1 import pose_estimator_id_pb2
    from intrinsic.platform.pubsub import storage_location_pb2
    from intrinsic.solutions import behavior_tree as bt, deployments

    if args.rgb_id == args.depth_id:
        raise ValueError("RGB and depth must use distinct sensor IDs")
    calibration = json.loads(args.camera_calibration.read_text())
    package, separator, name = args.estimator.rpartition(".")
    if not separator or not package or not name:
        raise ValueError("Expected a fully qualified native pose estimator ID")
    solution = deployments.connect(address="localhost:17080")
    skills = solution.skills.ai.intrinsic
    location = storage_location_pb2.StorageLocation(store="capture_results", key=uuid.uuid4().hex)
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
    estimates = blackboard.get_value(estimate.result).estimates
    for name, expected in (("rs-gazebo-simulator-0", gazebo), ("rs-icon-0", icon)):
        if cell.instance(cell.ready_pod(name)) != cell.instance(expected):
            raise ValueError("Managed simulation restarted during native perception")
    cell.require_stationary_home(arm)
    deadline = started + MAX_AGE_SECONDS
    if time.monotonic() >= deadline:
        raise ValueError("Native perception expired before source validation")
    return classify_source(estimates, destination_yaw), deadline


if __name__ == "__main__":
    cell.main(native=sys.modules[__name__])
