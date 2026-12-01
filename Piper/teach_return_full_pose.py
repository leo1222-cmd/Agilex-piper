#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import json
import re
import time
from pathlib import Path

from piper_sdk import C_PiperInterface


def parse_joint_raw_from_msg(msg):

    text = str(msg)

    vals = re.findall(
        r"Joint\s*\d+\s*:\s*(-?\d+)",
        text,
    )

    if len(vals) < 6:
        raise RuntimeError(
            "无法从 GetArmJointMsgs() 解析 6 个关节角"
        )

    return [
        int(v)
        for v in vals[:6]
    ]


def read_joint_raw(piper):

    msg = (
        piper.GetArmJointMsgs()
    )

    return (
        parse_joint_raw_from_msg(
            msg
        )
    )


def read_endpose_raw(piper):

    msg = (
        piper.GetArmEndPoseMsgs()
    )

    ep = msg.end_pose

    return [
        int(ep.X_axis),
        int(ep.Y_axis),
        int(ep.Z_axis),
        int(ep.RX_axis),
        int(ep.RY_axis),
        int(ep.RZ_axis),
    ]


def joint_deg(q_raw):

    return [
        float(v) / 1000.0
        for v in q_raw
    ]


def joint_readable(q_raw):

    q = joint_deg(
        q_raw
    )

    return (
        f"J1={q[0]:.3f}° | "
        f"J2={q[1]:.3f}° | "
        f"J3={q[2]:.3f}° | "
        f"J4={q[3]:.3f}° | "
        f"J5={q[4]:.3f}° | "
        f"J6={q[5]:.3f}°"
    )


def endpose_readable(p_raw):

    return (
        f"X={p_raw[0]/1000.0:.3f} mm | "
        f"Y={p_raw[1]/1000.0:.3f} mm | "
        f"Z={p_raw[2]/1000.0:.3f} mm | "
        f"RX={p_raw[3]/1000.0:.3f} deg | "
        f"RY={p_raw[4]/1000.0:.3f} deg | "
        f"RZ={p_raw[5]/1000.0:.3f} deg"
    )


def load_json(path):

    p = Path(path)

    if not p.exists():
        return {}

    return json.loads(
        p.read_text(
            encoding="utf-8"
        )
    )


def save_json(path, data):

    Path(path).write_text(
        json.dumps(
            data,
            ensure_ascii=False,
            indent=2,
        )
        +
        "\n",
        encoding="utf-8",
    )


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--id",
        type=int,
        required=True,
        help="对应试剂 / ArUco ID",
    )

    parser.add_argument(
        "--slave-can",
        default="can1",
    )

    parser.add_argument(
        "--pose-file",
        default=(
            "taught_full_grasp_poses.json"
        ),
    )

    parser.add_argument(
        "--config",
        default="task_targets.json",
    )

    parser.add_argument(
        "--pose-name",
        default=None,
    )

    parser.add_argument(
        "--samples",
        type=int,
        default=10,
    )

    parser.add_argument(
        "--sample-dt",
        type=float,
        default=0.05,
    )

    args = parser.parse_args()

    marker_id = int(
        args.id
    )

    if args.pose_name:
        pose_name = (
            args.pose_name
        )
    else:
        pose_name = (
            f"teach_reagent_return_pose_id"
            f"{marker_id}"
        )

    print()
    print("=" * 84)
    print(
        "PiPER RETURN POSE TEACH"
    )
    print("=" * 84)

    print(
        f"ID = {marker_id}"
    )

    print(
        f"slave_can = "
        f"{args.slave_can}"
    )

    print(
        f"pose_name = "
        f"{pose_name}"
    )

    print()
    print(
        "请通过主从把试剂移动到："
    )

    print(
        "1. 对应放回孔正上方"
    )

    print(
        "2. X/Y 已经实际对准"
    )

    print(
        "3. 试剂轴线与孔轴线对齐"
    )

    print(
        "4. 试剂下端距离孔口约 "
        "5~20 mm"
    )

    print(
        "5. 保持夹爪闭合"
    )

    print()
    input(
        "姿态确认无误后按 Enter 记录..."
    )

    piper = C_PiperInterface(
        args.slave_can
    )

    piper.ConnectPort()

    time.sleep(
        0.8
    )

    joints = []
    poses = []

    print()
    print(
        f"[READ] 连续读取 "
        f"{args.samples} 个样本..."
    )

    for i in range(
        args.samples
    ):

        q = read_joint_raw(
            piper
        )

        p = read_endpose_raw(
            piper
        )

        joints.append(
            q
        )

        poses.append(
            p
        )

        time.sleep(
            args.sample_dt
        )

    # --------------------------------------------------------
    # 用最后一次关节读数作为真实关节记录
    # EndPose 同样使用最后一次实时反馈
    #
    # 不做平均，避免姿态角跨 ±180° 时平均出错。
    # 多样本只是确认读取稳定。
    # --------------------------------------------------------

    joint_raw = joints[-1]
    endpose_raw = poses[-1]

    print()
    print(
        "========== CURRENT RETURN POSE =========="
    )

    print(
        "[JOINT]"
    )

    print(
        joint_readable(
            joint_raw
        )
    )

    print()
    print(
        "[ENDPOSE]"
    )

    print(
        endpose_readable(
            endpose_raw
        )
    )

    print(
        "========================================="
    )

    confirm = input(
        "\n确认保存请输入 SAVE："
    ).strip()

    if confirm != "SAVE":

        print(
            "[STOP] 未保存"
        )

        return

    # ========================================================
    # 保存 pose
    # ========================================================

    poses_json = load_json(
        args.pose_file
    )

    record = {
        "type":
            "return_preinsert_pose",

        "marker_id":
            marker_id,

        "source_can":
            args.slave_can,

        "slave_joint_raw":
            [
                int(v)
                for v in joint_raw
            ],

        "slave_joint_deg":
            [
                round(
                    float(v) / 1000.0,
                    6,
                )
                for v in joint_raw
            ],

        "slave_endpose_raw":
            [
                int(v)
                for v in endpose_raw
            ],

        "slave_endpose_mm_deg": {
            "X_mm":
                round(
                    endpose_raw[0]
                    /
                    1000.0,
                    6,
                ),

            "Y_mm":
                round(
                    endpose_raw[1]
                    /
                    1000.0,
                    6,
                ),

            "Z_mm":
                round(
                    endpose_raw[2]
                    /
                    1000.0,
                    6,
                ),

            "RX_deg":
                round(
                    endpose_raw[3]
                    /
                    1000.0,
                    6,
                ),

            "RY_deg":
                round(
                    endpose_raw[4]
                    /
                    1000.0,
                    6,
                ),

            "RZ_deg":
                round(
                    endpose_raw[5]
                    /
                    1000.0,
                    6,
                ),
        },
    }

    poses_json[
        pose_name
    ] = record

    save_json(
        args.pose_file,
        poses_json,
    )

    # ========================================================
    # 自动把 return_pose_name 写回 task_targets
    # ========================================================

    config = load_json(
        args.config
    )

    targets = config.setdefault(
        "targets",
        {},
    )

    sid = str(
        marker_id
    )

    if sid not in targets:

        raise RuntimeError(
            f"{args.config} 中不存在 "
            f"ID={marker_id}，"
            "pose 已保存，但没有更新 config。"
        )

    targets[sid][
        "return_pose_name"
    ] = pose_name

    targets[sid][
        "return_pose_file"
    ] = args.pose_file

    save_json(
        args.config,
        config,
    )

    print()
    print("=" * 84)

    print(
        "[SAVE PASS]"
    )

    print(
        f"pose_file: "
        f"{args.pose_file}"
    )

    print(
        f"pose_name: "
        f"{pose_name}"
    )

    print(
        f"ID={marker_id} "
        "的 return_pose_name "
        "已写入 task_targets.json"
    )

    print("=" * 84)


if __name__ == "__main__":
    main()
