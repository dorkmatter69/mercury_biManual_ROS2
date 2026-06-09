#!/usr/bin/env python3
import argparse
import json
import math
from pathlib import Path

import numpy as np
import rerun as rr
from rosbags.highlevel import AnyReader


CONTROL_TOPICS = {
    "/aic_controller/controller_state",
    "/aic_controller/pose_commands",
    "/fts_broadcaster/wrench",
    "/joint_states",
    "/scoring/tf",
    "/tf",
    "/tf_static",
}

IMPORTANT_FRAMES = {
    "aic_world",
    "base_link",
    "cable_0",
    "cable_0/sfp_tip_link",
    "cable_0/sfp_module_link",
    "cable_0/sc_tip_link",
    "cable_0/sc_plug_link",
    "cable_0/lc_plug_link",
}


def stamp_to_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def topic_path(value):
    return (
        str(value)
        .replace("/", "_")
        .replace(" ", "_")
        .replace(":", "_")
        .strip("_")
        or "root"
    )


def vec3(point):
    return [float(point.x), float(point.y), float(point.z)]


def quat_xyzw(quat):
    return [float(quat.x), float(quat.y), float(quat.z), float(quat.w)]


def force_norm(wrench):
    f = wrench.wrench.force
    return math.sqrt(float(f.x) ** 2 + float(f.y) ** 2 + float(f.z) ** 2)


def log_scalar(path, value):
    rr.log(path, rr.Scalars(float(value)))


def log_pose(path, pose):
    rr.log(
        path,
        rr.Transform3D(
            translation=vec3(pose.position),
            quaternion=quat_xyzw(pose.orientation),
        ),
    )


def log_transform(path, transform):
    rr.log(
        path,
        rr.Transform3D(
            translation=vec3(transform.translation),
            quaternion=quat_xyzw(transform.rotation),
        ),
    )


def should_log_transform(parent, child, all_transforms):
    if all_transforms:
        return True
    return parent in IMPORTANT_FRAMES or child in IMPORTANT_FRAMES


def convert_mcap(input_path, output_path, *, max_messages=None, tf_stride=25, scalar_stride=5, all_transforms=False):
    input_path = Path(input_path)
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    rr.init("dorkmatters_aic_replay", spawn=False)
    rr.save(output_path)
    rr.log(
        "/aic/session",
        rr.TextLog(
            f"AIC MCAP replay generated from {input_path.name}. "
            "Camera topics were not present in this validation bag; this recording focuses on control, force, TF, and command timelines.",
            level="INFO",
        ),
        static=True,
    )

    counts = {topic: 0 for topic in CONTROL_TOPICS}
    first_stamp = None
    last_stamp = None
    transforms_logged = 0
    messages_seen = 0
    tcp_points = []
    reference_points = []
    command_points = []

    with AnyReader([input_path]) as reader:
        connections = [conn for conn in reader.connections if conn.topic in CONTROL_TOPICS]
        topic_types = {conn.topic: conn.msgtype for conn in connections}

        for conn, timestamp, raw in reader.messages(connections=connections):
            messages_seen += 1
            if max_messages and messages_seen > max_messages:
                break

            msg = reader.deserialize(raw, conn.msgtype)
            counts[conn.topic] = counts.get(conn.topic, 0) + 1

            bag_time = float(timestamp) * 1e-9
            if first_stamp is None:
                first_stamp = bag_time
            last_stamp = bag_time
            rr.set_time("bag_time", timestamp=bag_time - first_stamp)

            if conn.topic == "/aic_controller/controller_state":
                if counts[conn.topic] % scalar_stride != 0:
                    continue
                tcp = msg.tcp_pose
                ref = msg.reference_tcp_pose
                tcp_points.append(vec3(tcp.position))
                reference_points.append(vec3(ref.position))
                log_pose("/aic/controller/tcp_pose", tcp)
                log_pose("/aic/controller/reference_tcp_pose", ref)
                for idx, value in enumerate(np.asarray(msg.tcp_error, dtype=float).tolist()):
                    log_scalar(f"/aic/controller/tcp_error/{idx}", value)
                log_scalar("/aic/controller/target_mode", getattr(msg.target_mode, "mode", 0))
                log_scalar("/aic/controller/fts_tare_force_norm", force_norm(msg.fts_tare_offset))

            elif conn.topic == "/aic_controller/pose_commands":
                command_points.append(vec3(msg.pose.position))
                log_pose("/aic/commands/pose_target", msg.pose)
                log_scalar("/aic/commands/trajectory_generation_mode", getattr(msg.trajectory_generation_mode, "mode", 0))

            elif conn.topic == "/fts_broadcaster/wrench":
                if counts[conn.topic] % scalar_stride != 0:
                    continue
                f = msg.wrench.force
                t = msg.wrench.torque
                log_scalar("/aic/wrench/force_x", f.x)
                log_scalar("/aic/wrench/force_y", f.y)
                log_scalar("/aic/wrench/force_z", f.z)
                log_scalar("/aic/wrench/force_norm", force_norm(msg))
                log_scalar("/aic/wrench/torque_x", t.x)
                log_scalar("/aic/wrench/torque_y", t.y)
                log_scalar("/aic/wrench/torque_z", t.z)

            elif conn.topic == "/joint_states":
                if counts[conn.topic] % scalar_stride != 0:
                    continue
                names = list(getattr(msg, "name", []))
                positions = list(np.asarray(getattr(msg, "position", []), dtype=float))
                velocities = list(np.asarray(getattr(msg, "velocity", []), dtype=float))
                for idx, value in enumerate(positions[:12]):
                    name = topic_path(names[idx]) if idx < len(names) else str(idx)
                    log_scalar(f"/aic/joints/{name}/position", value)
                for idx, value in enumerate(velocities[:12]):
                    name = topic_path(names[idx]) if idx < len(names) else str(idx)
                    log_scalar(f"/aic/joints/{name}/velocity", value)

            elif conn.topic in {"/tf", "/scoring/tf", "/tf_static"}:
                if conn.topic != "/tf_static" and counts[conn.topic] % tf_stride != 0:
                    continue
                for stamped in msg.transforms:
                    parent = stamped.header.frame_id
                    child = stamped.child_frame_id
                    if not should_log_transform(parent, child, all_transforms):
                        continue
                    prefix = "scoring_tf" if conn.topic == "/scoring/tf" else "tf"
                    log_transform(f"/aic/{prefix}/{topic_path(parent)}__to__{topic_path(child)}", stamped.transform)
                    transforms_logged += 1

    rr.set_time("bag_time", timestamp=0.0)
    if tcp_points:
        rr.log("/aic/traces/tcp_points", rr.Points3D(tcp_points, colors=[0x2E7D32FF], radii=0.004))
    if reference_points:
        rr.log("/aic/traces/reference_tcp_points", rr.Points3D(reference_points, colors=[0xF4B24FFF], radii=0.003))
    if command_points:
        rr.log("/aic/traces/command_points", rr.Points3D(command_points, colors=[0xBF4C34FF], radii=0.004))

    duration = (last_stamp - first_stamp) if first_stamp is not None and last_stamp is not None else 0.0
    summary = {
        "input": str(input_path),
        "output": str(output_path),
        "duration_sec": duration,
        "messages_seen": messages_seen,
        "topic_counts": counts,
        "topic_types": topic_types,
        "transforms_logged": transforms_logged,
        "tcp_samples": len(tcp_points),
        "reference_tcp_samples": len(reference_points),
        "command_samples": len(command_points),
    }
    return summary


def main():
    parser = argparse.ArgumentParser(description="Convert an AIC MCAP validation bag into a Rerun .rrd recording.")
    parser.add_argument("--input", required=True, help="Input .mcap file.")
    parser.add_argument("--output", required=True, help="Output .rrd file.")
    parser.add_argument("--summary", default=None, help="Optional summary JSON path.")
    parser.add_argument("--max-messages", type=int, default=None)
    parser.add_argument("--tf-stride", type=int, default=25)
    parser.add_argument("--scalar-stride", type=int, default=5)
    parser.add_argument("--all-transforms", action="store_true")
    args = parser.parse_args()

    summary = convert_mcap(
        args.input,
        args.output,
        max_messages=args.max_messages,
        tf_stride=args.tf_stride,
        scalar_stride=args.scalar_stride,
        all_transforms=args.all_transforms,
    )
    if args.summary:
        Path(args.summary).parent.mkdir(parents=True, exist_ok=True)
        Path(args.summary).write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
