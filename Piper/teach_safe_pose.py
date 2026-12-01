#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
PiPER 全局安全位置示教。

本脚本只读取从臂当前关节角和末端位姿，不发送运动命令。
请先通过现有主从控制或人工方式，将从臂移动到确认过的公共安全位置，
停止机械臂后运行本脚本保存。所有试剂 ID 共用该安全位置。
"""

import argparse
import json
import re
import time
from datetime import datetime, timezone
from pathlib import Path

from piper_sdk import C_PiperInterface


def read_joint_raw(piper):
    msg = str(piper.GetArmJointMsgs())
    values = re.findall(r"Joint\s*\d+\s*:\s*(-?\d+)", msg)
    if len(values) < 6:
        raise RuntimeError(
            "无法读取6个关节角，请检查从臂CAN口及PiPER反馈。"
        )
    return [int(v) for v in values[:6]]


def read_endpose_raw(piper):
    ep = piper.GetArmEndPoseMsgs().end_pose
    return [
        int(ep.X_axis),
        int(ep.Y_axis),
        int(ep.Z_axis),
        int(ep.RX_axis),
        int(ep.RY_axis),
        int(ep.RZ_axis),
    ]


def main():
    parser = argparse.ArgumentParser(
        description="示教并保存所有ID共用的PiPER全局MOVE_J安全位置"
    )
    parser.add_argument(
        "--slave-can",
        default=None,
        help="从臂 CAN 口；不指定时启动交互选择",
    )
    parser.add_argument("--output", default="safe_pose.json")
    parser.add_argument("--samples", type=int, default=10)
    parser.add_argument("--sample-dt", type=float, default=0.05)
    parser.add_argument(
        "--max-joint-spread-deg",
        type=float,
        default=0.5,
        help="采样期间关节最大波动阈值，超过则认为机械臂尚未停止",
    )
    args = parser.parse_args()

    # 交互选择从臂 CAN 口
    if not args.slave_can:
        print()
        print("========== 选择从臂 CAN 口 ==========")
        print("1. can0")
        print("2. can1")
        print("3. 手动输入其他 CAN 口")
        choice = input("请选择 [1/2/3]: ").strip()

        if choice == "1":
            args.slave_can = "can0"
        elif choice == "2":
            args.slave_can = "can1"
        elif choice == "3":
            args.slave_can = input(
                "请输入 CAN 接口名称："
            ).strip()
        else:
            raise ValueError("无效选择，请输入 1、2 或 3")

        if not args.slave_can:
            raise ValueError("CAN 接口名称不能为空")

        print(f"[CAN SELECTED] {args.slave_can}")


    if args.samples < 2:
        raise ValueError("--samples 至少为2")

    print("=" * 76)
    print("PiPER GLOBAL SAFE POSE TEACH")
    print("=" * 76)
    print(f"slave CAN: {args.slave_can}")
    print(f"output: {args.output}")
    print()
    print("请先使用现有主从控制或人工方式，将从臂移动到所有ID共用的安全位置。")
    print("确认该位置不会与桌面、试剂架、相机支架或其他设备发生干涉。")
    print("停止机械臂后按 Enter，脚本只读取反馈，不会发送运动指令。")
    input("准备好后按 Enter 连接并读取...")

    piper = C_PiperInterface(args.slave_can)
    piper.ConnectPort()
    time.sleep(0.8)

    joints = []
    poses = []
    for _ in range(args.samples):
        joints.append(read_joint_raw(piper))
        poses.append(read_endpose_raw(piper))
        time.sleep(args.sample_dt)

    spread_deg = max(
        max(row[i] for row in joints) - min(row[i] for row in joints)
        for i in range(6)
    ) / 1000.0

    joint_raw = joints[-1]
    endpose_raw = poses[-1]

    print()
    print("========== CURRENT SAFE POSE ==========")
    print("Joint (deg):", [round(v / 1000.0, 3) for v in joint_raw])
    print(
        "EndPose (mm/deg):",
        [round(v / 1000.0, 3) for v in endpose_raw],
    )
    print(f"sample joint spread: {spread_deg:.3f} deg")
    print("=======================================")

    if spread_deg > args.max_joint_spread_deg:
        raise RuntimeError(
            f"采样期间关节波动 {spread_deg:.3f}°，"
            "机械臂可能尚未停止；请停稳后重新示教。"
        )

    confirm = input(
        "\n确认这是所有ID共用的安全位置，并已检查实际空间后输入 SAVE："
    ).strip()
    if confirm != "SAVE":
        print("[STOP] 未保存")
        return

    record = {
        "pose_name": "global_safe_pose",
        "timestamp": datetime.now(timezone.utc).isoformat(),
        "source_can": args.slave_can,
        "slave_joint_raw": [int(v) for v in joint_raw],
        "slave_joint_deg": [round(v / 1000.0, 6) for v in joint_raw],
        "slave_endpose_raw": [int(v) for v in endpose_raw],
        "slave_endpose_mm_deg": {
            "X_mm": round(endpose_raw[0] / 1000.0, 6),
            "Y_mm": round(endpose_raw[1] / 1000.0, 6),
            "Z_mm": round(endpose_raw[2] / 1000.0, 6),
            "RX_deg": round(endpose_raw[3] / 1000.0, 6),
            "RY_deg": round(endpose_raw[4] / 1000.0, 6),
            "RZ_deg": round(endpose_raw[5] / 1000.0, 6),
        },
        "sample_count": args.samples,
        "sample_joint_spread_deg": round(spread_deg, 6),
    }

    out = Path(args.output)
    out.write_text(
        json.dumps(record, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(f"[SAVE PASS] 全局安全位置已保存：{out.resolve()}")
    print("所有ID共用该文件；需要更换安全位置时重新运行本脚本。")


if __name__ == "__main__":
    main()
