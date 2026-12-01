import argparse
import json
import math
import re
import sys
import time
from pathlib import Path

from piper_sdk import C_PiperInterface

from relative_pull_ik import validate_fixed_tcp_line


class AutoFlowAbort(Exception):
    def __init__(
        self,
        code,
        message,
    ):
        super().__init__(
            message
        )

        self.code = int(
            code
        )


def parse_joint_raw_from_msg(
    joint_msg
):
    text = str(
        joint_msg
    )

    vals = re.findall(
        r"Joint\s*\d+\s*:\s*(-?\d+)",
        text,
    )

    if len(vals) >= 6:
        return [
            int(v)
            for v
            in vals[:6]
        ]

    raise RuntimeError(
        "无法解析 6 个关节角，"
        "请检查 GetArmJointMsgs 输出。"
    )


def read_joint_raw(
    piper
):
    return (
        parse_joint_raw_from_msg(
            piper.GetArmJointMsgs()
        )
    )


def read_endpose_raw(
    piper
):
    msg = (
        piper.GetArmEndPoseMsgs()
    )

    ep = msg.end_pose

    return [
        int(
            ep.X_axis
        ),
        int(
            ep.Y_axis
        ),
        int(
            ep.Z_axis
        ),
        int(
            ep.RX_axis
        ),
        int(
            ep.RY_axis
        ),
        int(
            ep.RZ_axis
        ),
    ]


def joint_readable(
    joint_raw
):
    d = [
        v / 1000.0
        for v
        in joint_raw
    ]

    return (
        f"J1={d[0]:.3f}° | "
        f"J2={d[1]:.3f}° | "
        f"J3={d[2]:.3f}° | "
        f"J4={d[3]:.3f}° | "
        f"J5={d[4]:.3f}° | "
        f"J6={d[5]:.3f}°"
    )


def endpose_readable(
    pose_raw
):
    return (
        f"X="
        f"{pose_raw[0]/1000.0:.3f} mm | "

        f"Y="
        f"{pose_raw[1]/1000.0:.3f} mm | "

        f"Z="
        f"{pose_raw[2]/1000.0:.3f} mm | "

        f"RX="
        f"{pose_raw[3]/1000.0:.3f} deg | "

        f"RY="
        f"{pose_raw[4]/1000.0:.3f} deg | "

        f"RZ="
        f"{pose_raw[5]/1000.0:.3f} deg"
    )


def normalize_endpose_raw(
    value
):
    if isinstance(
        value,
        dict,
    ):
        keys = [
            "X_axis",
            "Y_axis",
            "Z_axis",
            "RX_axis",
            "RY_axis",
            "RZ_axis",
        ]

        return [
            int(
                value[k]
            )
            for k
            in keys
        ]

    if (
        isinstance(
            value,
            (
                list,
                tuple,
            ),
        )
        and
        len(value) >= 6
    ):
        return [
            int(v)
            for v
            in value[:6]
        ]

    raise RuntimeError(
        "无法解析 "
        "slave_endpose_raw: "
        f"{value!r}"
    )


def wrapped_angle_error_deg(
    target_raw,
    current_raw,
):
    target_deg = (
        float(
            target_raw
        )
        /
        1000.0
    )

    current_deg = (
        float(
            current_raw
        )
        /
        1000.0
    )

    return (
        (
            target_deg
            -
            current_deg
            +
            180.0
        )
        %
        360.0
    ) - 180.0


def check_grasp_endpose(
    piper,
    target_pose_raw,
    xyz_tol_mm=3.0,
    rpy_tol_deg=2.0,
):
    current = (
        read_endpose_raw(
            piper
        )
    )

    xyz_err = [
        (
            int(
                target_pose_raw[i]
            )
            -
            int(
                current[i]
            )
        )
        /
        1000.0
        for i
        in range(3)
    ]

    rpy_err = [
        wrapped_angle_error_deg(
            target_pose_raw[i],
            current[i],
        )
        for i
        in range(
            3,
            6,
        )
    ]

    max_xyz = max(
        abs(v)
        for v
        in xyz_err
    )

    max_rpy = max(
        abs(v)
        for v
        in rpy_err
    )

    print(
        "\n========== "
        "GRASP POSE CHECK "
        "=========="
    )

    print(
        "[TARGET]",
        endpose_readable(
            target_pose_raw
        )
    )

    print(
        "[ACTUAL]",
        endpose_readable(
            current
        )
    )

    print(
        "XYZ error mm:",
        [
            round(
                v,
                3,
            )
            for v
            in xyz_err
        ],
    )

    print(
        "RPY error deg:",
        [
            round(
                v,
                3,
            )
            for v
            in rpy_err
        ],
    )

    print(
        f"max_xyz_error_mm = "
        f"{max_xyz:.3f}"
    )

    print(
        f"max_rpy_error_deg = "
        f"{max_rpy:.3f}"
    )

    print(
        f"limits: "
        f"XYZ <= "
        f"{xyz_tol_mm:.3f} mm, "
        f"RPY <= "
        f"{rpy_tol_deg:.3f} deg"
    )

    print(
        "======================================"
    )

    ok = (
        max_xyz
        <=
        float(
            xyz_tol_mm
        )
        and
        max_rpy
        <=
        float(
            rpy_tol_deg
        )
    )

    if ok:
        print(
            "[GRASP POSE PASS] "
            "抓取位到位误差合格。"
        )

    else:
        print(
            "[GRASP POSE FAIL] "
            "抓取位到位误差过大。"
        )

    return ok


def max_joint_error_deg(
    current,
    target,
):
    return (
        max(
            abs(
                c - t
            )
            for c, t
            in zip(
                current,
                target,
            )
        )
        /
        1000.0
    )


def enable_arm(
    piper,
    repeat=10,
):
    for _ in range(
        repeat
    ):
        try:
            piper.EnableArm(
                7
            )

        except Exception:
            pass

        time.sleep(
            0.05
        )


def set_can_j(
    piper,
    speed=8,
):
    for _ in range(5):
        piper.MotionCtrl_2(
            0x01,
            0x01,
            int(
                speed
            ),
            0x00,
        )

        time.sleep(
            0.05
        )


def set_can_l(
    piper,
    speed=4,
):
    """
    切换 PiPER 到 MOVE_L（笛卡尔直线）模式。
    speed 为 SDK 的 move_spd_rate_ctrl，范围 0~100。
    """
    enable_arm(piper)
    speed = max(1, min(int(speed), 100))

    for _ in range(5):
        piper.MotionCtrl_2(
            0x01,
            0x02,
            speed,
            0x00,
        )
        time.sleep(0.05)


def _endpose_error(
    current_raw,
    target_raw,
):
    xyz_err_mm = [
        (float(current_raw[i]) - float(target_raw[i])) / 1000.0
        for i in range(3)
    ]

    rpy_err_deg = []
    for i in range(3, 6):
        raw_delta = (
            int(current_raw[i])
            - int(target_raw[i])
            + 180000
        ) % 360000 - 180000
        rpy_err_deg.append(raw_delta / 1000.0)

    return xyz_err_mm, rpy_err_deg


def move_linear_to_pose(
    piper,
    target_pose_raw,
    speed=4,
    name="MOVE_L",
    xyz_tol_mm=3.0,
    rpy_tol_deg=1.5,
    timeout_s=None,
    rate=20,
    stable_samples=5,
):
    """
    使用官方 SDK MOVE_L + EndPoseCtrl 执行一段笛卡尔直线。

    target_pose_raw 单位：
      XYZ: 0.001 mm
      RPY: 0.001 degree

    只发送一个绝对末端目标，不再通过 JointCtrl 做关节插值。
    """
    target = [int(round(v)) for v in target_pose_raw]
    if len(target) != 6:
        raise ValueError("MOVE_L 目标必须包含 6 个末端位姿分量")

    current = read_endpose_raw(piper)
    xyz_delta = [
        (target[i] - current[i]) / 1000.0
        for i in range(3)
    ]
    distance_mm = sum(v * v for v in xyz_delta) ** 0.5

    speed = max(1, min(int(speed), 100))
    if timeout_s is None:
        timeout_s = max(
            20.0,
            15.0 + distance_mm * 1.5 / max(speed, 1),
        )

    print()
    print("=" * 88)
    print(f"[{name}] MOVE_L")
    print(f"[MOVE_L] speed={speed}% | distance={distance_mm:.2f} mm")
    print(f"[MOVE_L] target={endpose_readable(target)}")
    print("=" * 88)

    set_can_l(
        piper,
        speed=speed,
    )
    time.sleep(0.08)

    # MOVE_L 模式下，EndPoseCtrl 的目标由机械臂控制器按笛卡尔直线执行。
    piper.EndPoseCtrl(*target)

    dt = 1.0 / max(float(rate), 1.0)
    deadline = time.monotonic() + float(timeout_s)
    stable = 0
    last_print = 0.0
    latest = current

    while time.monotonic() < deadline:
        latest = read_endpose_raw(piper)
        xyz_err, rpy_err = _endpose_error(
            latest,
            target,
        )

        xyz_ok = max(abs(v) for v in xyz_err) <= float(xyz_tol_mm)
        rpy_ok = max(abs(v) for v in rpy_err) <= float(rpy_tol_deg)

        if xyz_ok and rpy_ok:
            stable += 1
        else:
            stable = 0

        if stable >= int(stable_samples):
            print(
                f"[{name} PASS] "
                f"XYZ err={max(abs(v) for v in xyz_err):.3f} mm | "
                f"RPY err={max(abs(v) for v in rpy_err):.3f} deg"
            )
            return {
                "xyz_error_mm": xyz_err,
                "rpy_error_deg": rpy_err,
                "actual_pose_raw": latest,
                "distance_mm": distance_mm,
            }

        now = time.monotonic()
        if now - last_print >= 1.0:
            print(
                f"[{name} MOVING] "
                f"XYZ err={max(abs(v) for v in xyz_err):.2f} mm | "
                f"RPY err={max(abs(v) for v in rpy_err):.2f} deg"
            )
            last_print = now

        time.sleep(dt)

    xyz_err, rpy_err = _endpose_error(
        latest,
        target,
    )
    print(
        f"[{name} TIMEOUT] "
        f"XYZ err={xyz_err} mm | RPY err={rpy_err} deg"
    )
    return False


def send_joint(
    piper,
    joint_raw,
):
    piper.JointCtrl(
        *[
            int(v)
            for v
            in joint_raw
        ]
    )


def step_towards(
    current,
    target,
    step_raw,
):
    out = []

    for c, t in zip(
        current,
        target,
    ):
        diff = (
            t - c
        )

        if diff > step_raw:
            out.append(
                c + step_raw
            )

        elif diff < -step_raw:
            out.append(
                c - step_raw
            )

        else:
            out.append(
                t
            )

    return out


def move_joint_slowly(
    piper,
    target_raw,
    speed=8,
    step_deg=1.0,
    tol_deg=0.3,
    rate=20,
    max_iters=1500,
    name="MOVE",
):
    step_raw = max(
        1,
        int(
            abs(
                step_deg
            )
            * 1000
        ),
    )

    dt = (
        1.0
        /
        max(
            float(
                rate
            ),
            1.0,
        )
    )

    set_can_j(
        piper,
        speed=speed,
    )

    enable_arm(
        piper
    )

    time.sleep(
        0.3
    )

    print(
        f"\n========== "
        f"{name} "
        f"=========="
    )

    print(
        "[CURRENT]",
        joint_readable(
            read_joint_raw(
                piper
            )
        ),
    )

    print(
        "[TARGET ]",
        joint_readable(
            target_raw
        ),
    )

    for i in range(
        max_iters
    ):
        current = (
            read_joint_raw(
                piper
            )
        )

        err = (
            max_joint_error_deg(
                current,
                target_raw,
            )
        )

        if (
            i % 10
            ==
            0
        ):
            print(
                f"[{name} "
                f"{i:04d}] "
                f"err="
                f"{err:.3f} deg | "
                f"{joint_readable(current)}"
            )

        if (
            err
            <=
            tol_deg
        ):
            print(
                f"[REACHED] "
                f"{name} "
                f"err="
                f"{err:.3f} deg"
            )

            return True

        send_joint(
            piper,
            step_towards(
                current,
                target_raw,
                step_raw,
            ),
        )

        time.sleep(
            dt
        )

    current = (
        read_joint_raw(
            piper
        )
    )

    print(
        f"[FAIL] "
        f"{name} "
        f"final_err="
        f"{max_joint_error_deg(current, target_raw):.3f} deg"
    )

    return False


def gripper_mm_to_raw(
    mm
):
    return int(
        float(
            mm
        )
        * 1000
    )


def open_gripper(
    piper,
    open_mm=60.0,
    effort=1000,
):
    raw = (
        gripper_mm_to_raw(
            open_mm
        )
    )

    print(
        f"\n[GRIPPER] "
        f"open to "
        f"{open_mm:.1f} mm, "
        f"raw={raw}"
    )

    for _ in range(5):
        piper.GripperCtrl(
            raw,
            int(
                effort
            ),
            0x01,
            0x00,
        )

        time.sleep(
            0.15
        )


def close_gripper(
    piper,
    close_mm=10.0,
    effort=1000,
):
    raw = (
        gripper_mm_to_raw(
            close_mm
        )
    )

    print(
        f"\n[GRIPPER] "
        f"close to "
        f"{close_mm:.1f} mm, "
        f"raw={raw}"
    )

    for _ in range(5):
        piper.GripperCtrl(
            raw,
            int(
                effort
            ),
            0x01,
            0x00,
        )

        time.sleep(
            0.15
        )


def load_pose_data(
    pose_file
):
    p = Path(
        pose_file
    )

    if not p.exists():
        raise RuntimeError(
            f"pose_file 不存在: "
            f"{pose_file}"
        )

    return json.loads(
        p.read_text()
    )


def load_target_pose(
    data,
    pose_name,
):
    if pose_name not in data:
        raise RuntimeError(
            f"pose_name="
            f"{pose_name} "
            "不存在"
        )

    record = data[
        pose_name
    ]

    if (
        "slave_joint_raw"
        not in record
    ):
        raise RuntimeError(
            f"{pose_name} "
            "中没有 "
            "slave_joint_raw"
        )

    if (
        "slave_endpose_raw"
        not in record
    ):
        raise RuntimeError(
            f"{pose_name} "
            "中没有 "
            "slave_endpose_raw，"
            "请重新示教该夹取位"
        )

    joint_raw = [
        int(v)
        for v
        in record[
            "slave_joint_raw"
        ]
    ]

    endpose_raw = (
        normalize_endpose_raw(
            record[
                "slave_endpose_raw"
            ]
        )
    )

    return (
        joint_raw,
        endpose_raw,
    )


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



def main():
    parser = (
        argparse.ArgumentParser()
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
        "--pose-name",
        required=True,
    )

    parser.add_argument(
        "--speed",
        type=int,
        default=8,
    )

    parser.add_argument(
        "--step-deg",
        type=float,
        default=1.0,
    )

    parser.add_argument(
        "--tol-deg",
        type=float,
        default=0.3,
    )

    parser.add_argument(
        "--rate",
        type=float,
        default=20,
    )

    parser.add_argument(
        "--open-mm",
        type=float,
        default=60.0,
    )

    parser.add_argument(
        "--close-mm",
        type=float,
        default=10.0,
    )

    parser.add_argument(
        "--gripper-effort",
        type=int,
        default=1000,
    )

    parser.add_argument(
        "--close-wait-s",
        type=float,
        default=2.0,
    )

    parser.add_argument(
        "--grasp-xyz-tol-mm",
        type=float,
        default=3.0,
    )

    parser.add_argument(
        "--grasp-rpy-tol-deg",
        type=float,
        default=2.0,
    )

    # 单段固定 TCP MOVE_L 拔出：默认垂直上升100 mm
    parser.add_argument("--pull-distance-mm", type=float, default=100.0)
    parser.add_argument("--pull-speed", type=int, default=1)
    parser.add_argument("--pull-line-check-step-mm", type=float, default=10.0)
    parser.add_argument("--pull-final-z-tol-mm", type=float, default=5.0)
    parser.add_argument("--pull-max-xy-mm", type=float, default=5.0)
    parser.add_argument("--pull-max-rpy-deg", type=float, default=8.0)
    parser.add_argument("--safe-pose-file", default="safe_pose.json")

    parser.add_argument(
        "--return-speed",
        type=int,
        default=None,
    )

    parser.add_argument(
        "--return-step-deg",
        type=float,
        default=None,
    )

    parser.add_argument(
        "--dry-run-after-plan",
        action="store_true",
        help="移动到 GRASP 并仅检查100 mm MOVE_L；不闭夹、不执行拔出",
    )

    parser.add_argument(
        "--auto",
        action="store_true",
    )

    args = (
        parser.parse_args()
    )

    safe_joint_raw, safe_endpose_raw = load_safe_pose(
        args.safe_pose_file
    )

    pose_data = (
        load_pose_data(
            args.pose_file
        )
    )

    (
        target_joint_raw,
        target_endpose_raw,
    ) = load_target_pose(
        pose_data,
        args.pose_name,
    )

    print(
        "========== "
        "AUTO GRASP / 100MM MOVE_L / SAFE / HOLD "
        "=========="
    )

    print(
        "slave_can:",
        args.slave_can,
    )

    print(
        "pose_name:",
        args.pose_name,
    )

    print(
        "target_joint:",
        joint_readable(
            target_joint_raw
        ),
    )

    print(
        "target_endpose:",
        endpose_readable(
            target_endpose_raw
        ),
    )

    print("pull_distance_mm:", args.pull_distance_mm)
    print("pull_speed:", args.pull_speed)
    print("safe_pose_file:", args.safe_pose_file)
    print("safe_joint:", joint_readable(safe_joint_raw))
    print("safe_endpose:", endpose_readable(safe_endpose_raw))

    print(
        "================================================"
    )

    if not args.auto:
        input(
            "确认从臂、试剂、夹爪"
            "及运动路径安全，"
            "按 Enter 开始..."
        )

    piper = None

    hold_joints = None

    # 只有100 mm MOVE_L拔出及实际位移检查通过后，
    # 才允许 MOVE_J：全局安全位 -> 当前 HOLD。
    hold_return_blocked_after_incomplete_pull = True

    moved = False

    action_ok = False

    return_ok = True

    result_code = 10

    try:
        piper = C_PiperInterface(
            args.slave_can
        )

        piper.ConnectPort()

        time.sleep(
            1.0
        )

        hold_joints = (
            read_joint_raw(
                piper
            )
        )
        print(
            "\n[HOLD_JOINTS] "
            "自动动作开始位置："
        )

        print(
            joint_readable(
                hold_joints
            )
        )

        open_gripper(
            piper,
            args.open_mm,
            args.gripper_effort,
        )

        time.sleep(
            0.5
        )

        moved = True

        if not move_joint_slowly(
            piper,
            target_joint_raw,

            speed=args.speed,

            step_deg=args.step_deg,

            tol_deg=args.tol_deg,

            rate=args.rate,

            name="GO_GRASP",
        ):
            raise AutoFlowAbort(
                2,
                "未到达预设抓取位，"
                "不闭合夹爪",
            )

        print(
            "\n[INFO] "
            "已到预设抓取关节位；"
            "不进行二次 ArUco 检测。"
        )

        if not check_grasp_endpose(
            piper,
            target_endpose_raw,

            xyz_tol_mm=(
                args.grasp_xyz_tol_mm
            ),

            rpy_tol_deg=(
                args.grasp_rpy_tol_deg
            ),
        ):
            raise AutoFlowAbort(
                3,
                "抓取位 EndPose "
                "误差过大，"
                "本次不闭合夹爪",
            )

        # ====================================================
        # 单段固定 TCP MOVE_L 拔出：只上升100 mm
        # ====================================================

        pull_start_joint_raw = read_joint_raw(piper)
        pull_start_pose_raw = read_endpose_raw(piper)

        print("\\n========== SINGLE MOVE_L PULL PLAN ==========")
        print("[START JOINT]", joint_readable(pull_start_joint_raw))
        print("[START POSE ]", endpose_readable(pull_start_pose_raw))
        print(
            f"[PULL PLAN] Z+ {args.pull_distance_mm:.1f} mm "
            f"| speed={args.pull_speed}%"
        )

        if args.pull_distance_mm <= 0:
            raise AutoFlowAbort(2, "拔出距离必须大于0")

        # 只对这100 mm直线进行预检查。
        pull_plan = validate_fixed_tcp_line(
            current_joint_raw=pull_start_joint_raw,
            current_endpose_raw=pull_start_pose_raw,
            distance_mm=args.pull_distance_mm,
            direction=+1,
            step_mm=args.pull_line_check_step_mm,
            rpy_tol_deg=10.0,
        )

        predicted_pose_raw = [
            int(round(v * 1000.0))
            for v in pull_plan["target_pose_mm_deg"]
        ]
        predicted_joint_raw = [
            int(round(v * 1000.0))
            for v in pull_plan["final_joint_deg"]
        ]
        print("[PREDICTED PULL END]", endpose_readable(predicted_pose_raw))
        print("[PREDICTED PULL JOINT]", joint_readable(predicted_joint_raw))

        if args.dry_run_after_plan:
            raise AutoFlowAbort(0, "DRY_RUN_AFTER_PLAN")

        # 发生任何拔出中断时，不自动执行低位返回。
        hold_return_blocked_after_incomplete_pull = True

        close_gripper(
            piper,
            args.close_mm,
            args.gripper_effort,
        )
        print(
            f"[INFO] 夹爪闭合后等待 {args.close_wait_s:.1f} s"
        )
        time.sleep(args.close_wait_s)

        pull_target_pose_raw = list(pull_start_pose_raw)
        pull_target_pose_raw[2] += int(round(args.pull_distance_mm * 1000.0))

        pull_result = move_linear_to_pose(
            piper=piper,
            target_pose_raw=pull_target_pose_raw,
            speed=args.pull_speed,
            name="PULL_MOVE_L_100MM",
            xyz_tol_mm=args.pull_max_xy_mm,
            rpy_tol_deg=args.pull_max_rpy_deg,
        )
        if not pull_result:
            raise AutoFlowAbort(4, "100 mm MOVE_L 拔出超时或未到位")

        final_pose_raw = read_endpose_raw(piper)
        final_dz = (
            final_pose_raw[2] - pull_start_pose_raw[2]
        ) / 1000.0
        final_dx = (
            final_pose_raw[0] - pull_start_pose_raw[0]
        ) / 1000.0
        final_dy = (
            final_pose_raw[1] - pull_start_pose_raw[1]
        ) / 1000.0
        final_xy = math.hypot(final_dx, final_dy)
        _, final_rpy_err = _endpose_error(
            final_pose_raw,
            pull_target_pose_raw,
        )
        final_rpy_max = max(abs(v) for v in final_rpy_err)

        print("\\n========== SINGLE MOVE_L PULL RESULT ==========")
        print("[FINAL POSE]", endpose_readable(final_pose_raw))
        print(f"actual_dz = {final_dz:.3f} mm")
        print(f"actual_xy_drift = {final_xy:.3f} mm")
        print(f"actual_rpy_error = {final_rpy_max:.3f} deg")
        print(f"expected_dz = {args.pull_distance_mm:.3f} mm")
        print("===============================================")

        if abs(final_dz - args.pull_distance_mm) > args.pull_final_z_tol_mm:
            raise AutoFlowAbort(
                7,
                f"拔出高度误差超限：actual={final_dz:.3f} mm, "
                f"expected={args.pull_distance_mm:.3f} mm",
            )
        if final_xy > args.pull_max_xy_mm:
            raise AutoFlowAbort(
                7,
                f"拔出 XY 漂移超限：{final_xy:.3f} mm",
            )
        if final_rpy_max > args.pull_max_rpy_deg:
            raise AutoFlowAbort(
                7,
                f"拔出姿态误差超限：{final_rpy_max:.3f} deg",
            )

        # 完成100 mm拔出后，finally中才允许：
        # MOVE_J -> 全局安全位 -> MOVE_J -> 当前HOLD。
        hold_return_blocked_after_incomplete_pull = False
        action_ok = True
        result_code = 0

        print("\\n[AUTO PASS] 抓取 + 100 mm MOVE_L 拔出完成。")

    except AutoFlowAbort as e:
        result_code = (
            e.code
        )

        if e.code == 0 and str(e) == "DRY_RUN_AFTER_PLAN":
            action_ok = True
            print(
                "\n[DRY RUN PASS] 100 mm MOVE_L直线路径预检查通过；"
                "未闭夹、未执行拔出。"
            )
        else:
            print(
                f"\n[AUTO FAIL] "
                f"{e}"
            )

    except KeyboardInterrupt:
        result_code = 130

        print(
            "\n[USER STOP] "
            "用户中断。"
        )

    except Exception as e:
        result_code = 10

        print(
            "\n[ERROR] "
            "自动夹取流程异常:",
            repr(e),
        )

    finally:
        if (
            piper
            is not None
            and
            hold_joints
            is not None
            and
            moved
        ):
            return_speed = (
                args.return_speed
                if
                args.return_speed
                is not None
                else
                args.speed
            )

            return_step = (
                args.return_step_deg
                if
                args.return_step_deg
                is not None
                else
                args.step_deg
            )

            print("\\n[RETURN] MOVE_J -> GLOBAL SAFE -> MOVE_J -> HOLD")
            print("[SAFE TARGET]", joint_readable(safe_joint_raw))
            print("[HOLD TARGET]", joint_readable(hold_joints))

            try:
                if hold_return_blocked_after_incomplete_pull:
                    print()
                    print("[RETURN BLOCKED]")
                    print(
                        "100 mm MOVE_L拔出或终点检查未完整通过，"
                        "不自动移动到安全位或HOLD。"
                    )
                    print("请先人工确认机械臂位置和周围环境。")
                    return_ok = False
                else:
                    safe_ok = move_joint_slowly(
                        piper,
                        safe_joint_raw,
                        speed=return_speed,
                        step_deg=return_step,
                        tol_deg=args.tol_deg,
                        rate=args.rate,
                        name="MOVE_J_TO_GLOBAL_SAFE",
                    )
                    if not safe_ok:
                        raise RuntimeError("MOVE_J 到全局安全位失败；不继续返回HOLD")

                    return_ok = move_joint_slowly(
                        piper,
                        hold_joints,
                        speed=return_speed,
                        step_deg=return_step,
                        tol_deg=args.tol_deg,
                        rate=args.rate,
                        name="MOVE_J_SAFE_TO_HOLD",
                    )

            except Exception as e:
                print("[RETURN PATH BLOCKED / ERROR]", repr(e))
                print("未继续发送 MOVE_J 返回HOLD命令。")
                return_ok = False

            print(
                "[RETURN RESULT]",
                (
                    "PASS"
                    if return_ok
                    else "FAIL"
                ),
            )

            print(
                "[ACTION RESULT]",
                (
                    "PASS"
                    if action_ok
                    else "FAIL"
                ),
            )

            if (
                not return_ok
                and
                result_code == 0
            ):
                result_code = 20

    return result_code


if __name__ == "__main__":
    sys.exit(
        main()
    )
