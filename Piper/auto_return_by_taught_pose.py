#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
PiPER 示教插入准备位 + 固定 TCP MOVE_L 插入。

流程：
当前 HOLD
→ 夹爪闭合
→ MOVE_J 到当前 ID 的示教插入准备位
→ 固定 TCP MOVE_L 垂直下降插入
→ 夹爪打开
→ MOVE_L 沿原直线反向撤回插入准备位
→ MOVE_J 到所有 ID 共用的全局安全位
→ MOVE_J 返回动作开始前的 HOLD
→ HOLD 位置闭合夹爪

MOVE_L 使用 Piper SDK 的 MotionCtrl_2(move_mode=0x02) + EndPoseCtrl；
MOVE_J 使用 MotionCtrl_2(move_mode=0x01) + JointCtrl。
"""

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from piper_sdk import (
    C_PiperInterface,
    C_PiperForwardKinematics,
)

import auto_grasp_by_joint_replay as g
import relative_pull_ik as pull_ik


# ============================================================
# PiPER 关节搜索范围
#
# J5 当前实机示教已经接近 70°，
# 所以这里允许到 70°，但规划时会尽量避免继续顶边界。
# ============================================================

JOINT_MIN_DEG = np.array(
    [
        -150.0,
        0.0,
        -170.0,
        -100.0,
        -70.0,
        -120.0,
    ],
    dtype=float,
)

JOINT_MAX_DEG = np.array(
    [
        150.0,
        180.0,
        0.0,
        100.0,
        70.0,
        120.0,
    ],
    dtype=float,
)


# ============================================================
# 基础工具
# ============================================================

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


def raw_pose_to_float(raw):

    return np.array(
        [
            float(v) / 1000.0
            for v in raw
        ],
        dtype=float,
    )


def pose_readable(p):

    return (
        f"X={p[0]:.3f} mm | "
        f"Y={p[1]:.3f} mm | "
        f"Z={p[2]:.3f} mm | "
        f"RX={p[3]:.3f} deg | "
        f"RY={p[4]:.3f} deg | "
        f"RZ={p[5]:.3f} deg"
    )


def joint_raw_to_deg(raw):

    return np.array(
        [
            float(v) / 1000.0
            for v in raw
        ],
        dtype=float,
    )


def joint_deg_readable(q):

    return (
        f"J1={q[0]:.3f}° | "
        f"J2={q[1]:.3f}° | "
        f"J3={q[2]:.3f}° | "
        f"J4={q[3]:.3f}° | "
        f"J5={q[4]:.3f}° | "
        f"J6={q[5]:.3f}°"
    )


def angle_error_deg(a, b):

    return (
        float(a)
        -
        float(b)
        +
        180.0
    ) % 360.0 - 180.0


def max_joint_delta(a, b):

    return float(
        np.max(
            np.abs(
                np.asarray(a)
                -
                np.asarray(b)
            )
        )
    )


# ============================================================
# FK
# ============================================================

class PiperFK:

    def __init__(self):

        self.fk = (
            C_PiperForwardKinematics(
                dh_is_offset=1
            )
        )

    def solve(self, q_deg):

        q_rad = np.deg2rad(
            np.asarray(
                q_deg,
                dtype=float,
            )
        )

        result = (
            self.fk.CalFK(
                q_rad.tolist()
            )
        )

        arr = np.asarray(
            result,
            dtype=float,
        )

        return (
            arr[-1, :6]
            .astype(float)
        )


# ============================================================
# 局部 IK
# ============================================================

class LocalIK:

    def __init__(self, fk):

        self.fk = fk

    def residual(
        self,
        q_deg,
        target_pose,
    ):

        actual = self.fk.solve(
            q_deg
        )

        xyz = (
            actual[:3]
            -
            target_pose[:3]
        )

        rpy = np.array(
            [
                angle_error_deg(
                    actual[3],
                    target_pose[3],
                ),

                angle_error_deg(
                    actual[4],
                    target_pose[4],
                ),

                angle_error_deg(
                    actual[5],
                    target_pose[5],
                ),
            ],
            dtype=float,
        )

        # XYZ 优先级更高。
        # 姿态允许少量调整。
        return np.concatenate(
            [
                xyz / 1.0,
                rpy / 2.0,
            ]
        )

    def solve(
        self,
        target_pose,
        seed_deg,
        max_nfev=250,
    ):

        seed = np.asarray(
            seed_deg,
            dtype=float,
        )

        # 避免初值刚好超过 scipy bound。
        seed = np.minimum(
            np.maximum(
                seed,
                JOINT_MIN_DEG + 1e-4,
            ),
            JOINT_MAX_DEG - 1e-4,
        )

        result = least_squares(
            lambda q:
                self.residual(
                    q,
                    target_pose,
                ),

            x0=seed,

            bounds=(
                JOINT_MIN_DEG,
                JOINT_MAX_DEG,
            ),

            xtol=1e-10,
            ftol=1e-10,
            gtol=1e-10,

            max_nfev=max_nfev,
        )

        q = np.asarray(
            result.x,
            dtype=float,
        )

        actual = self.fk.solve(
            q
        )

        xyz_error = (
            actual[:3]
            -
            target_pose[:3]
        )

        rpy_error = np.array(
            [
                angle_error_deg(
                    actual[3],
                    target_pose[3],
                ),
                angle_error_deg(
                    actual[4],
                    target_pose[4],
                ),
                angle_error_deg(
                    actual[5],
                    target_pose[5],
                ),
            ]
        )

        return {
            "success":
                bool(result.success),

            "joint_deg":
                q,

            "actual_pose":
                actual,

            "max_xyz_err_mm":
                float(
                    np.max(
                        np.abs(
                            xyz_error
                        )
                    )
                ),

            "max_rpy_err_deg":
                float(
                    np.max(
                        np.abs(
                            rpy_error
                        )
                    )
                ),

            "cost":
                float(result.cost),
        }


# ============================================================
# 一个 Z waypoint 的局部搜索
#
# 第一优先：
#   RX/RY/RZ 完全保持
#
# 如果确实不可达：
#   只给 RX/RY 很小调整空间
#
# X/Y 永远不变。
# ============================================================

def solve_vertical_waypoint(
    ik,
    base_pose,
    target_z,
    seed_q,
    xyz_tol_mm=0.5,
    rpy_tol_deg=0.6,
    max_joint_step_deg=3.0,
):

    # 按姿态变化量从小到大搜索。
    #
    # 绝大多数 waypoint 应该第一组 0/0 就成功。
    orientation_offsets = [
        (0.0, 0.0),

        (0.0, 0.25),
        (0.0, -0.25),

        (0.25, 0.0),
        (-0.25, 0.0),

        (0.0, 0.5),
        (0.0, -0.5),

        (0.5, 0.0),
        (-0.5, 0.0),

        (0.0, 1.0),
        (0.0, -1.0),

        (1.0, 0.0),
        (-1.0, 0.0),

        (0.5, 1.0),
        (-0.5, 1.0),

        (0.5, -1.0),
        (-0.5, -1.0),

        (0.0, 1.5),
        (0.0, -1.5),

        (0.0, 2.0),
        (0.0, -2.0),
    ]

    valid = []

    for drx, dry in orientation_offsets:

        target = (
            base_pose.copy()
        )

        # X/Y 固定。
        target[0] = (
            base_pose[0]
        )

        target[1] = (
            base_pose[1]
        )

        target[2] = float(
            target_z
        )

        # RZ 固定；
        # 只允许 RX / RY 做小范围局部调整。
        target[3] = (
            base_pose[3]
            +
            drx
        )

        target[4] = (
            base_pose[4]
            +
            dry
        )

        target[5] = (
            base_pose[5]
        )

        r = ik.solve(
            target_pose=target,
            seed_deg=seed_q,
        )

        if not r["success"]:
            continue

        if (
            r["max_xyz_err_mm"]
            >
            xyz_tol_mm
        ):
            continue

        if (
            r["max_rpy_err_deg"]
            >
            rpy_tol_deg
        ):
            continue

        q = r["joint_deg"]

        joint_step = (
            max_joint_delta(
                q,
                seed_q,
            )
        )

        if (
            joint_step
            >
            max_joint_step_deg
        ):
            continue

        orientation_adjust = (
            math.sqrt(
                drx * drx
                +
                dry * dry
            )
        )

        valid.append(
            {
                "target_pose":
                    target,

                "joint_deg":
                    q,

                "actual_pose":
                    r[
                        "actual_pose"
                    ],

                "xyz_error":
                    r[
                        "max_xyz_err_mm"
                    ],

                "rpy_error":
                    r[
                        "max_rpy_err_deg"
                    ],

                "joint_step":
                    joint_step,

                "orientation_adjust":
                    orientation_adjust,

                "drx":
                    drx,

                "dry":
                    dry,
            }
        )

    if not valid:
        return None

    # 首选：
    # 1. 姿态变化最小
    # 2. J5 不要继续顶 70°
    # 3. waypoint 关节变化小
    valid.sort(
        key=lambda x: (
            x[
                "orientation_adjust"
            ],

            abs(
                x[
                    "joint_deg"
                ][4]
            ),

            x[
                "joint_step"
            ],
        )
    )

    return valid[0]


# ============================================================
# 一次性规划完整 Z 插入
# ============================================================

def build_vertical_plan(
    start_pose,
    start_q,
    insert_mm,
    dz_mm,
):

    fk = PiperFK()
    ik = LocalIK(
        fk
    )

    base_pose = (
        np.asarray(
            start_pose,
            dtype=float,
        )
    )

    seed_q = (
        np.asarray(
            start_q,
            dtype=float,
        )
    )

    total_mm = abs(
        float(
            insert_mm
        )
    )

    step_mm = abs(
        float(
            dz_mm
        )
    )

    if step_mm <= 0:
        raise RuntimeError(
            "dz_mm 必须 > 0"
        )

    n = int(
        math.ceil(
            total_mm
            /
            step_mm
        )
    )

    plan = []

    print()
    print("=" * 92)
    print(
        "PRECHECK VERTICAL MOVE_L INSERT"
    )
    print("=" * 92)

    print(
        "[START POSE]",
        pose_readable(
            base_pose
        )
    )

    print(
        "[START JOINT]",
        joint_deg_readable(
            seed_q
        )
    )

    print(
        f"insert_mm = "
        f"{total_mm:.1f}"
    )

    print(
        f"dz_mm = "
        f"{step_mm:.1f}"
    )

    print(
        f"waypoints = {n}"
    )

    print("=" * 92)

    for i in range(
        1,
        n + 1,
    ):

        descended = min(
            i * step_mm,
            total_mm,
        )

        target_z = (
            base_pose[2]
            -
            descended
        )

        result = (
            solve_vertical_waypoint(
                ik=ik,
                base_pose=
                    base_pose,
                target_z=
                    target_z,
                seed_q=
                    seed_q,
            )
        )

        if result is None:

            print()
            print(
                f"[PLAN FAIL] "
                f"waypoint {i}/{n}"
            )

            print(
                f"descended = "
                f"{descended:.1f} mm"
            )

            print(
                f"target Z = "
                f"{target_z:.3f} mm"
            )

            raise RuntimeError(
                "没有找到合法的局部 IK，"
                "不会开始真机插入。"
            )

        q = result[
            "joint_deg"
        ]

        plan.append(
            {
                "index":
                    i,

                "descended_mm":
                    descended,

                "target_pose":
                    result[
                        "target_pose"
                    ].copy(),

                "joint_deg":
                    q.copy(),

                "xyz_error":
                    result[
                        "xyz_error"
                    ],

                "rpy_error":
                    result[
                        "rpy_error"
                    ],

                "joint_step":
                    result[
                        "joint_step"
                    ],

                "orientation_adjust":
                    result[
                        "orientation_adjust"
                    ],

                "drx":
                    result[
                        "drx"
                    ],

                "dry":
                    result[
                        "dry"
                    ],
            }
        )

        print(
            f"[PLAN {i:02d}/{n:02d}] "
            f"dZ=-{descended:5.1f} mm | "
            f"Z={target_z:8.3f} | "
            f"J5={q[4]:7.3f}° | "
            f"step={result['joint_step']:.3f}° | "
            f"dRX={result['drx']:+.2f}° | "
            f"dRY={result['dry']:+.2f}°"
        )

        seed_q = q.copy()

    max_xyz = max(
        p["xyz_error"]
        for p in plan
    )

    max_rpy = max(
        p["rpy_error"]
        for p in plan
    )

    max_step = max(
        p["joint_step"]
        for p in plan
    )

    max_j5 = max(
        abs(
            p["joint_deg"][4]
        )
        for p in plan
    )

    max_ori_adjust = max(
        p[
            "orientation_adjust"
        ]
        for p in plan
    )

    print()
    print("=" * 92)
    print(
        "PLAN SUMMARY"
    )
    print("=" * 92)

    print(
        f"waypoints = "
        f"{len(plan)}"
    )

    print(
        f"max XYZ error = "
        f"{max_xyz:.4f} mm"
    )

    print(
        f"max RPY error = "
        f"{max_rpy:.4f}°"
    )

    print(
        f"max joint step = "
        f"{max_step:.4f}°"
    )

    print(
        f"max |J5| = "
        f"{max_j5:.4f}°"
    )

    print(
        f"max orientation adjust = "
        f"{max_ori_adjust:.3f}°"
    )

    print()
    print(
        "[PLAN PASS] "
        "完整插入轨迹已经提前验证。"
    )

    print("=" * 92)

    return plan


# ============================================================
# JSON
# ============================================================

def load_safe_pose(path):
    p = Path(path)
    if not p.exists():
        raise RuntimeError(
            f"全局安全位文件不存在：{path}；"
            "请先运行 teach_safe_pose.py 示教并保存。"
        )
    data = json.loads(p.read_text(encoding="utf-8"))
    joints = data.get("slave_joint_raw")
    endpose = data.get("slave_endpose_raw")
    if not isinstance(joints, list) or len(joints) != 6:
        raise RuntimeError(
            f"{path} 中 slave_joint_raw 必须包含6个关节值；"
            "请先运行 teach_safe_pose.py。"
        )
    if not isinstance(endpose, list) or len(endpose) != 6:
        raise RuntimeError(
            f"{path} 中 slave_endpose_raw 必须包含6个位姿值；"
            "请先运行 teach_safe_pose.py。"
        )
    return [int(v) for v in joints], [int(v) for v in endpose]


def load_return_pose(
    marker_id,
    task_file,
):

    task = json.loads(
        Path(
            task_file
        ).read_text(
            encoding="utf-8"
        )
    )

    sid = str(
        marker_id
    )

    target_cfg = (
        task.get(
            "targets",
            {},
        )
        .get(
            sid
        )
    )

    if target_cfg is None:
        raise RuntimeError(
            f"不存在 ID="
            f"{marker_id}"
        )

    pose_name = (
        target_cfg.get(
            "return_pose_name"
        )
    )

    if not pose_name:
        raise RuntimeError(
            f"ID={marker_id} "
            "没有 return_pose_name"
        )

    pose_file = (
        target_cfg.get(
            "return_pose_file",
            "taught_full_grasp_poses.json",
        )
    )

    data = json.loads(
        Path(
            pose_file
        ).read_text(
            encoding="utf-8"
        )
    )

    if pose_name not in data:
        raise RuntimeError(
            f"{pose_file} "
            f"中不存在 {pose_name}"
        )

    record = data[
        pose_name
    ]

    return (
        target_cfg,
        pose_file,
        pose_name,
        record,
    )


# ============================================================
# 真机 waypoint
# ============================================================

# ============================================================
# main
# ============================================================

def main():

    parser = (
        argparse.ArgumentParser()
    )

    parser.add_argument(
        "--id",
        type=int,
        required=True,
    )

    parser.add_argument(
        "--slave-can",
        default="can1",
    )

    parser.add_argument(
        "--task-file",
        default="task_targets.json",
    )

    parser.add_argument(
        "--insert-mm",
        type=float,
        default=80.0,
    )

    parser.add_argument(
        "--dz-mm",
        type=float,
        default=4.0,
    )

    parser.add_argument(
        "--approach-speed",
        type=int,
        default=2,
    )

    parser.add_argument(
        "--approach-step-deg",
        type=float,
        default=0.5,
    )

    parser.add_argument(
        "--approach-tol-deg",
        type=float,
        default=0.6,
    )

    parser.add_argument(
        "--insert-speed",
        type=int,
        default=1,
    )

    parser.add_argument(
        "--insert-step-deg",
        type=float,
        default=0.2,
    )

    parser.add_argument(
        "--retract-speed",
        type=int,
        default=4,
        help="插入释放后 MOVE_L 反向上撤速度百分比",
    )

    parser.add_argument(
        "--safe-pose-file",
        default="safe_pose.json",
        help="所有ID共用的全局MOVE_J安全位文件",
    )

    parser.add_argument(
        "--insert-tol-deg",
        type=float,
        default=0.25,
    )

    parser.add_argument(
        "--close-mm",
        type=float,
        default=10.0,
    )

    parser.add_argument(
        "--open-mm",
        type=float,
        default=60.0,
    )

    parser.add_argument(
        "--gripper-effort",
        type=int,
        default=1000,
    )

    parser.add_argument(
        "--dry-run-after-approach",
        action="store_true",
        help=(
            "到 RETURN_POSE 后只规划，"
            "不真正向下插。"
        ),
    )


    parser.add_argument(
        "--auto",
        action="store_true",
        help="总控调用模式：跳过 GO / INSERT 人工确认",
    )

    args = parser.parse_args()

    safe_joint_raw, safe_endpose_raw = load_safe_pose(
        args.safe_pose_file
    )

    (
        target_cfg,
        pose_file,
        pose_name,
        record,
    ) = load_return_pose(
        args.id,
        args.task_file,
    )

    return_joint_raw = [
        int(v)
        for v in record[
            "slave_joint_raw"
        ]
    ]

    print()
    print("=" * 92)
    print(
        "AUTO RETURN BY TAUGHT POSE + MOVE_L INSERT / RETRACT / SAFE / HOLD"
    )
    print("=" * 92)

    print(
        f"ID = {args.id}"
    )

    print(
        f"return_pose = "
        f"{pose_name}"
    )

    print(
        f"insert = "
        f"{args.insert_mm:.1f} mm"
    )
    print(f"safe_pose_file = {args.safe_pose_file}")
    print("[GLOBAL SAFE JOINT]", g.joint_readable(safe_joint_raw))
    print("[GLOBAL SAFE POSE]", pose_readable(raw_pose_to_float(safe_endpose_raw)))

    print(
        f"Z waypoint = "
        f"{args.dz_mm:.1f} mm"
    )

    print()
    print(
        "[TAUGHT RETURN JOINT]"
    )

    print(
        g.joint_readable(
            return_joint_raw
        )
    )

    print("=" * 92)

    # ========================================================
    # CONNECT
    # ========================================================

    piper = (
        C_PiperInterface(
            args.slave_can
        )
    )

    piper.ConnectPort()

    time.sleep(
        0.8
    )

    g.enable_arm(
        piper,
        repeat=10,
    )

    time.sleep(
        0.5
    )

    # 当前 HOLD
    hold_raw = (
        g.read_joint_raw(
            piper
        )
    )

    print()
    print(
        "[SAVED HOLD]"
    )

    print(
        g.joint_readable(
            hold_raw
        )
    )

    print()
    print(
        "即将执行："
    )

    print(
        "HOLD -> RETURN_POSE"
    )

    print(
        "然后先对固定 TCP 的 Z 轴直线进行 IK 预检查"
    )

    print(
        "只有整条直线路径可达，"
        "才开始 MOVE_L 插入"
    )

    if args.auto:
        print(
            "\n[AUTO] 总控模式："
            "跳过 GO 人工确认"
        )
    else:
        confirm = input(
            "\n确认现场安全后输入 GO："
        ).strip()

        if confirm != "GO":
            print(
                "[STOP] 未输入 GO"
            )
            return

    # ========================================================
    # CLOSE
    # ========================================================

    print()
    print(
        "[1] CLOSE GRIPPER"
    )

    g.close_gripper(
        piper,
        close_mm=
            args.close_mm,
        effort=
            args.gripper_effort,
    )

    time.sleep(
        1.0
    )

    # ========================================================
    # GO RETURN
    # ========================================================

    print()
    print(
        "[2] HOLD -> RETURN_POSE"
    )

    ok = (
        g.move_joint_slowly(
            piper,
            return_joint_raw,
            speed=
                args.approach_speed,
            step_deg=
                args.approach_step_deg,
            tol_deg=
                args.approach_tol_deg,
            rate=20,
            max_iters=2200,
            name="GO_RETURN_POSE",
        )
    )

    if not ok:
        raise RuntimeError(
            "RETURN_POSE 回放失败"
        )

    time.sleep(
        0.5
    )

    # ========================================================
    # 使用实际到达状态作为插入起点
    # ========================================================

    actual_joint_raw = (
        g.read_joint_raw(
            piper
        )
    )

    actual_q = (
        joint_raw_to_deg(
            actual_joint_raw
        )
    )

    actual_pose_raw = read_endpose_raw(piper)
    actual_pose = raw_pose_to_float(actual_pose_raw)

    print()
    print("=" * 92)
    print(
        "ACTUAL INSERT START"
    )
    print("=" * 92)

    print(
        "[JOINT]",
        joint_deg_readable(
            actual_q
        )
    )

    print(
        "[POSE ]",
        pose_readable(
            actual_pose
        )
    )

    print("=" * 92)

    # ========================================================
    # 先规划完整 80 mm
    # ========================================================

    plan = build_vertical_plan(
        start_pose=
            actual_pose,

        start_q=
            actual_q,

        insert_mm=
            args.insert_mm,

        dz_mm=
            args.dz_mm,
    )

    if args.dry_run_after_approach:

        print()
        print(
            "[DRY RUN AFTER APPROACH PASS]"
        )

        print(
            "不执行插入，"
            "机械臂保持 RETURN_POSE。"
        )

        return

    print()

    if args.auto:
        print(
            "[AUTO] 固定 TCP 直线路径预检查 PASS，"
            "自动开始 MOVE_L 插入。"
        )
    else:
        confirm = input(
            "固定 TCP 直线路径预检查 PASS。"
            "确认试剂仍正对孔口，"
            "输入 INSERT 开始 MOVE_L 下降："
        ).strip()

        if confirm != "INSERT":

            print(
                "[STOP] 不执行下降"
            )

            return

    # ========================================================
    # 真正执行 MOVE_L 直线插入
    #
    # build_vertical_plan 已经完成 20 个采样点的 IK 预检查；
    # 真机不再逐点 JointCtrl，而是一次 MOVE_L 到最终 Z 目标。
    # ========================================================

    max_orientation_adjust = max(
        float(item["orientation_adjust"])
        for item in plan
    )
    if max_orientation_adjust > 0.05:
        raise RuntimeError(
            "当前固定 TCP 插入路径需要改变末端姿态，"
            f"最大姿态调整={max_orientation_adjust:.3f} deg；"
            "为避免 MOVE_L 与预检查轨迹不一致，本次拒绝执行。"
        )

    target_insert_pose_raw = list(actual_pose_raw)
    target_insert_pose_raw[2] -= int(
        round(args.insert_mm * 1000.0)
    )

    print()
    print("=" * 92)
    print("[3] EXECUTE MOVE_L VERTICAL INSERT")
    print(
        f"distance={args.insert_mm:.1f} mm | "
        f"speed={args.insert_speed}% | "
        f"validation_waypoints={len(plan)}"
    )
    print(
        "保持当前 X/Y/RX/RY/RZ，"
        "由控制器执行单段 Z 轴直线插入"
    )
    print("=" * 92)

    insert_result = g.move_linear_to_pose(
        piper=piper,
        target_pose_raw=target_insert_pose_raw,
        speed=args.insert_speed,
        name="INSERT_MOVE_L",
        xyz_tol_mm=5.0,
        rpy_tol_deg=1.5,
    )
    if not insert_result:
        raise RuntimeError(
            "MOVE_L 垂直插入超时或未到位"
        )

    actual_insert_pose_raw = read_endpose_raw(piper)
    inserted_mm = (
        actual_pose_raw[2]
        - actual_insert_pose_raw[2]
    ) / 1000.0
    insert_xy_drift = math.hypot(
        (
            actual_insert_pose_raw[0]
            - actual_pose_raw[0]
        ) / 1000.0,
        (
            actual_insert_pose_raw[1]
            - actual_pose_raw[1]
        ) / 1000.0,
    )
    _, insert_rpy_err = g._endpose_error(
        actual_insert_pose_raw,
        target_insert_pose_raw,
    )
    insert_rpy_drift = max(
        abs(v) for v in insert_rpy_err
    )

    print(
        f"[INSERT RESULT] actual Z down={inserted_mm:.3f} mm | "
        f"XY drift={insert_xy_drift:.3f} mm | "
        f"RPY error={insert_rpy_drift:.3f} deg"
    )

    if abs(inserted_mm - args.insert_mm) > 5.0:
        raise RuntimeError(
            f"插入深度误差超限：{inserted_mm:.3f} mm"
        )
    if insert_xy_drift > 5.0:
        raise RuntimeError(
            f"插入过程中 XY 漂移超限：{insert_xy_drift:.3f} mm"
        )
    if insert_rpy_drift > 1.5:
        raise RuntimeError(
            f"插入过程中 TCP 姿态变化超限：{insert_rpy_drift:.3f} deg"
        )

    # ========================================================
    # RELEASE
    # ========================================================

    print()
    print(
        "[4] OPEN GRIPPER"
    )

    g.open_gripper(
        piper,
        open_mm=
            args.open_mm,
        effort=
            args.gripper_effort,
    )

    time.sleep(
        1.5
    )

    # ========================================================
    # RELEASE 后沿原插入直线 MOVE_L 反向上撤
    #
    # 夹爪保持打开；目标就是插入前记录的真实 RETURN_POSE。
    # ========================================================

    print()
    print("=" * 92)
    print(
        f"[5] MOVE_L REVERSE RETRACT {args.insert_mm:.1f} mm"
    )
    print(
        "夹爪保持打开，"
        "沿插入直线反向上撤回 RETURN_POSE"
    )
    print("=" * 92)

    retract_result = g.move_linear_to_pose(
        piper=piper,
        target_pose_raw=actual_pose_raw,
        speed=args.retract_speed,
        name="RETRACT_MOVE_L",
        xyz_tol_mm=5.0,
        rpy_tol_deg=1.5,
    )
    if not retract_result:
        raise RuntimeError(
            "MOVE_L 反向上撤回 RETURN_POSE 失败"
        )

    actual_retract_pose_raw = read_endpose_raw(piper)
    retract_xyz_err, retract_rpy_err = g._endpose_error(
        actual_retract_pose_raw,
        actual_pose_raw,
    )
    retract_xyz_max = max(
        abs(v) for v in retract_xyz_err
    )
    retract_rpy_max = max(
        abs(v) for v in retract_rpy_err
    )
    print(
        f"[RETRACT RESULT] "
        f"XYZ max error={retract_xyz_max:.3f} mm | "
        f"RPY max error={retract_rpy_max:.3f} deg"
    )
    if retract_xyz_max > 5.0 or retract_rpy_max > 1.5:
        raise RuntimeError(
            "MOVE_L 反向上撤后未准确回到 RETURN_POSE"
        )

    # ========================================================
    # MOVE_J：插入准备位 -> 全局安全位 -> 当前HOLD
    # ========================================================

    print()
    print("=" * 92)
    print("[6] MOVE_J RETURN_POSE -> GLOBAL SAFE")
    print("[SAFE TARGET]", g.joint_readable(safe_joint_raw))
    print("=" * 92)

    safe_ok = g.move_joint_slowly(
        piper,
        safe_joint_raw,
        speed=args.approach_speed,
        step_deg=args.approach_step_deg,
        tol_deg=args.approach_tol_deg,
        rate=20,
        max_iters=2200,
        name="MOVE_J_TO_GLOBAL_SAFE",
    )
    if not safe_ok:
        raise RuntimeError("MOVE_J 到全局安全位失败；不继续返回HOLD")

    print()
    print("=" * 92)
    print("[7] MOVE_J GLOBAL SAFE -> HOLD")
    print("[HOLD TARGET]", g.joint_readable(hold_raw))
    print("=" * 92)

    ok = g.move_joint_slowly(
        piper,
        hold_raw,
        speed=args.approach_speed,
        step_deg=args.approach_step_deg,
        tol_deg=args.approach_tol_deg,
        rate=20,
        max_iters=2200,
        name="MOVE_J_SAFE_TO_HOLD",
    )

    if not ok:
        raise RuntimeError("从全局安全位返回HOLD失败")

    # ========================================================
    # 回到 HOLD 后重新闭合夹爪
    # ========================================================

    print()
    print(
        "[8] CLOSE GRIPPER AT HOLD"
    )

    g.close_gripper(
        piper,
        close_mm=
            args.close_mm,
        effort=
            args.gripper_effort,
    )

    time.sleep(
        0.5
    )

    print()
    print("=" * 92)
    print(
        "[RETURN PASS]"
    )
    print(
        "HOLD -> 插入准备位 -> MOVE_L垂直插入 -> 松夹 -> "
        "MOVE_L返回插入准备位 -> MOVE_J全局安全位 -> "
        "MOVE_J返回HOLD -> HOLD闭夹完成"
    )
    print("=" * 92)


if __name__ == "__main__":
    main()
