#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import json
import time
from pathlib import Path

from piper_sdk import C_PiperInterface


def read_joint_raw(piper):
    msg = piper.GetArmJointMsgs()
    j = msg.joint_state

    return [
        int(j.joint_1),
        int(j.joint_2),
        int(j.joint_3),
        int(j.joint_4),
        int(j.joint_5),
        int(j.joint_6),
    ]


def read_endpose_raw(piper):
    msg = piper.GetArmEndPoseMsgs()
    ep = msg.end_pose

    return [
        int(ep.X_axis),
        int(ep.Y_axis),
        int(ep.Z_axis),
        int(ep.RX_axis),
        int(ep.RY_axis),
        int(ep.RZ_axis),
    ]


def joint_raw_to_deg(raw):
    return [
        float(v) / 1000.0
        for v in raw
    ]


def endpose_raw_to_mm_deg(raw):
    return [
        float(v) / 1000.0
        for v in raw
    ]


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--id",
        type=int,
        required=True,
        help="试剂 / ArUco ID",
    )

    parser.add_argument(
        "--slave-can",
        default="can1",
    )

    parser.add_argument(
        "--pose-file",
        default="taught_full_grasp_poses.json",
    )

    parser.add_argument(
        "--config",
        default="task_targets.json",
    )

    args = parser.parse_args()

    marker_id = int(args.id)

    pose_name = (
        f"teach_reagent_grasp_pose_id{marker_id}"
    )

    print()
    print("=" * 72)
    print("TEACH GRASP POSE")
    print("=" * 72)

    print(
        "ID =",
        marker_id,
    )

    print(
        "pose_name =",
        pose_name,
    )

    print(
        "slave_can =",
        args.slave_can,
    )

    print()
    print(
        "请先通过主从控制把从臂移动到"
        "该 ID 对应的最终夹取位置。"
    )

    print(
        "这里不要求 ArUco 可见，"
        "只记录从臂关节角和末端位姿。"
    )

    input(
        "\n位置确认无误后按 Enter 读取当前状态..."
    )

    piper = C_PiperInterface(
        args.slave_can
    )

    piper.ConnectPort()

    time.sleep(
        0.8
    )

    joint_raw = read_joint_raw(
        piper
    )

    endpose_raw = read_endpose_raw(
        piper
    )

    joint_deg = joint_raw_to_deg(
        joint_raw
    )

    endpose_mm_deg = (
        endpose_raw_to_mm_deg(
            endpose_raw
        )
    )

    print()
    print("=" * 72)
    print("CURRENT GRASP POSE")
    print("=" * 72)

    print(
        "JOINT RAW:"
    )

    print(
        joint_raw
    )

    print()
    print(
        "JOINT DEG:"
    )

    for i, v in enumerate(
        joint_deg,
        start=1,
    ):
        print(
            f"J{i} = {v:.3f}°"
        )

    print()
    print(
        "ENDPOSE:"
    )

    labels = [
        "X",
        "Y",
        "Z",
        "RX",
        "RY",
        "RZ",
    ]

    units = [
        "mm",
        "mm",
        "mm",
        "deg",
        "deg",
        "deg",
    ]

    for name, value, unit in zip(
        labels,
        endpose_mm_deg,
        units,
    ):
        print(
            f"{name} = "
            f"{value:.3f} {unit}"
        )

    print("=" * 72)

    confirm = input(
        "\n确认这是最终夹取位置，输入 SAVE 保存："
    ).strip()

    if confirm != "SAVE":
        print(
            "[STOP] 未保存"
        )
        return

    pose_path = Path(
        args.pose_file
    )

    if pose_path.exists():
        poses = json.loads(
            pose_path.read_text(
                encoding="utf-8"
            )
        )
    else:
        poses = {}

    poses[
        pose_name
    ] = {
        "pose_name":
            pose_name,

        "marker_id":
            marker_id,

        "source_can":
            args.slave_can,

        "slave_joint_raw":
            joint_raw,

        "slave_joint_deg":
            joint_deg,

        "slave_endpose_raw":
            endpose_raw,

        "slave_endpose_mm_deg":
            endpose_mm_deg,
    }

    pose_path.write_text(
        json.dumps(
            poses,
            ensure_ascii=False,
            indent=2,
        )
        +
        "\n",
        encoding="utf-8",
    )

    print()
    print(
        "[POSE SAVED]"
    )

    print(
        f"{pose_path}: "
        f"{pose_name}"
    )

    # ========================================================
    # 更新 task_targets.json
    # ========================================================

    config_path = Path(
        args.config
    )

    if config_path.exists():
        config = json.loads(
            config_path.read_text(
                encoding="utf-8"
            )
        )
    else:
        config = {}

    targets = config.setdefault(
        "targets",
        {},
    )

    target = targets.setdefault(
        str(marker_id),
        {},
    )

    target[
        "enabled"
    ] = target.get(
        "enabled",
        True,
    )

    target[
        "pose_file"
    ] = args.pose_file

    target[
        "pose_name"
    ] = pose_name

    config_path.write_text(
        json.dumps(
            config,
            ensure_ascii=False,
            indent=2,
        )
        +
        "\n",
        encoding="utf-8",
    )

    print()
    print(
        "[CONFIG UPDATED]"
    )

    print(
        f'targets["{marker_id}"]["pose_name"]'
        f" = {pose_name}"
    )

    print(
        f'targets["{marker_id}"]["pose_file"]'
        f" = {args.pose_file}"
    )

    print()
    print("=" * 72)
    print(
        "TEACH GRASP PASS"
    )
    print("=" * 72)


if __name__ == "__main__":
    main()
