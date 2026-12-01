"""
PiPER 离线运动学规划与路径预检查模块。

- validate_fixed_tcp_line: 固定 TCP 的 MOVE_L 笛卡尔直线 IK 预检查；
- solve_target_pose_ik: 只求解目标末端位姿，不规划/执行中间笛卡尔直线；
- validate_joint_interpolation_path: MOVE_J 抬升关节插值路径 FK 检查；
- validate_joint_return_path: MOVE_J 返回 HOLD 关节插值路径 FK 检查。

本模块不发送机器人运动指令，不执行真实环境碰撞检测。
"""

import math

import numpy as np
from scipy.optimize import least_squares

from piper_sdk import C_PiperForwardKinematics


JOINT_MIN_DEG = np.array(
    [-150.0, 0.0, -170.0, -100.0, -70.0, -120.0],
    dtype=float,
)

JOINT_MAX_DEG = np.array(
    [150.0, 180.0, 0.0, 100.0, 68.0, 120.0],
    dtype=float,
)


def _wrap_deg(v):
    return (
        np.asarray(v, dtype=float)
        + 180.0
    ) % 360.0 - 180.0


def _pose_error(a, b):
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)

    xyz = a[:3] - b[:3]

    rpy = _wrap_deg(
        a[3:6] - b[3:6]
    )

    return xyz, rpy


def _make_fk(dh_is_offset):
    errors = []

    for mode in ("kw", "pos"):
        try:
            if mode == "kw":
                return C_PiperForwardKinematics(
                    dh_is_offset=int(
                        dh_is_offset
                    )
                )

            return C_PiperForwardKinematics(
                int(dh_is_offset)
            )

        except Exception as exc:
            errors.append(
                repr(exc)
            )

    raise RuntimeError(
        "无法创建 C_PiperForwardKinematics；"
        "请确认当前 piper_sdk 支持 dh_is_offset。"
        f" errors={errors}"
    )


def _fk_pose(fk, q_deg):
    """
    PiPER C_PiperForwardKinematics.CalFK()
    返回 6 个连杆的位姿：

        [
            pose_joint1,
            pose_joint2,
            ...
            pose_joint6
        ]

    每一项为：
        [X, Y, Z, RX, RY, RZ]

    我们需要的是最后一行，也就是末端执行器位姿。
    """

    q_rad = np.deg2rad(
        np.asarray(
            q_deg,
            dtype=float,
        )
    ).tolist()

    result = fk.CalFK(
        q_rad
    )

    arr = np.asarray(
        result,
        dtype=float,
    )

    # --------------------------------------------------------
    # 官方 SDK 当前返回：
    # shape = (6, 6)
    #
    # 最后一行才是末端位姿。
    # --------------------------------------------------------
    if (
        arr.ndim == 2
        and
        arr.shape[0] >= 1
        and
        arr.shape[1] >= 6
    ):
        pose = arr[-1, :6]

    # --------------------------------------------------------
    # 兼容未来/其他版本 SDK：
    # 如果直接返回一维 [X,Y,Z,RX,RY,RZ]
    # --------------------------------------------------------
    elif (
        arr.ndim == 1
        and
        arr.size >= 6
    ):
        pose = arr[:6]

    else:
        raise RuntimeError(
            "CalFK 返回格式异常: "
            f"shape={arr.shape}, "
            f"value={result!r}"
        )

    return np.asarray(
        pose,
        dtype=float,
    )

def select_fk_model(
    current_joint_deg,
    current_pose_mm_deg,
):
    current_joint_deg = np.asarray(
        current_joint_deg,
        dtype=float,
    )

    current_pose_mm_deg = np.asarray(
        current_pose_mm_deg,
        dtype=float,
    )

    candidates = []

    for dh in (1, 0):
        try:
            fk = _make_fk(
                dh
            )

            pose = _fk_pose(
                fk,
                current_joint_deg,
            )

            xyz_err, rpy_err = (
                _pose_error(
                    pose,
                    current_pose_mm_deg,
                )
            )

            score = float(
                np.linalg.norm(
                    xyz_err
                )
                +
                2.0
                * np.linalg.norm(
                    rpy_err
                )
            )

            candidates.append(
                (
                    score,
                    dh,
                    fk,
                    pose,
                    xyz_err,
                    rpy_err,
                )
            )

        except Exception:
            continue

    if not candidates:
        raise RuntimeError(
            "FK 初始化失败，"
            "无法进行动态拔出规划。"
        )

    candidates.sort(
        key=lambda x: x[0]
    )

    (
        _,
        dh,
        fk,
        pose,
        xyz_err,
        rpy_err,
    ) = candidates[0]

    max_xyz = float(
        np.max(
            np.abs(
                xyz_err
            )
        )
    )

    max_rpy = float(
        np.max(
            np.abs(
                rpy_err
            )
        )
    )

    if (
        max_xyz > 25.0
        or
        max_rpy > 8.0
    ):
        raise RuntimeError(
            "FK 与机器人当前 EndPose "
            "不一致，拒绝规划。"
            f" dh_is_offset={dh}, "
            f"max_xyz_error="
            f"{max_xyz:.3f} mm, "
            f"max_rpy_error="
            f"{max_rpy:.3f} deg"
        )

    return (
        fk,
        dh,
        pose,
        max_xyz,
        max_rpy,
    )


def validate_fixed_tcp_line(
    current_joint_raw,
    current_endpose_raw,
    distance_mm,
    direction=1,
    step_mm=10.0,
    xyz_tol_mm=1.5,
    rpy_tol_deg=1.0,
    max_joint_step_deg=8.0,
):
    """
    预检查固定 TCP 姿态的笛卡尔直线。

    direction:
        +1 = 沿基坐标系 Z 正方向运动（拔出）
        -1 = 沿基坐标系 Z 负方向运动（插入）

    本函数只做离线 IK 可达性检查，不发送任何机器人运动指令。
    真正执行由 Piper SDK 的 MOVE_L + EndPoseCtrl 完成。
    """
    q_start = (
        np.asarray(current_joint_raw, dtype=float)
        / 1000.0
    )
    start_pose = (
        np.asarray(current_endpose_raw, dtype=float)
        / 1000.0
    )

    distance_mm = float(distance_mm)
    step_mm = abs(float(step_mm))
    direction = 1 if int(direction) >= 0 else -1

    if distance_mm <= 0:
        raise ValueError("distance_mm 必须大于 0")
    if step_mm <= 0:
        raise ValueError("step_mm 必须大于 0")

    fk, dh, fk_start, start_xyz_err, start_rpy_err = (
        select_fk_model(q_start, start_pose)
    )

    if start_xyz_err > 5.0 or start_rpy_err > 3.0:
        raise RuntimeError(
            "当前关节角与末端反馈不一致，拒绝 MOVE_L 直线预检查："
            f"FK XYZ={start_xyz_err:.3f} mm, "
            f"FK RPY={start_rpy_err:.3f} deg"
        )

    count = int(math.ceil(distance_mm / step_mm))
    q_prev = q_start.copy()
    max_xyz_error = 0.0
    max_rpy_error = 0.0
    max_joint_step = 0.0
    last_target = start_pose.copy()

    print()
    print("=" * 88)
    print("FIXED TCP MOVE_L PATH PRECHECK")
    print("=" * 88)
    print(
        f"direction={'Z+' if direction > 0 else 'Z-'} | "
        f"distance={distance_mm:.1f} mm | "
        f"sample_step={step_mm:.1f} mm | "
        f"samples={count}"
    )
    print(
        f"FK model dh_is_offset={dh} | "
        f"start FK error XYZ={start_xyz_err:.3f} mm, "
        f"RPY={start_rpy_err:.3f} deg"
    )

    lower = JOINT_MIN_DEG.copy()
    upper = JOINT_MAX_DEG.copy()

    for i in range(1, count + 1):
        moved = min(i * step_mm, distance_mm)
        target = start_pose.copy()
        target[2] += direction * moved

        def residual(q):
            pose = _fk_pose(fk, q)
            xyz = pose[:3] - target[:3]
            rpy = _wrap_deg(pose[3:6] - target[3:6])
            dq = q - q_prev
            return np.concatenate([
                xyz / 0.5,
                rpy / 0.5,
                dq / 30.0,
            ])

        # 相邻采样点通常只相差 10 mm，优先沿用上一点解；
        # 若局部优化失败，再尝试少量邻近种子，不跨大范围跳解。
        seeds = [q_prev.copy()]
        for joint_index, delta in (
            (1, -2.0), (1, 2.0),
            (2, -2.0), (2, 2.0),
            (4, -2.0), (4, 2.0),
        ):
            seed = q_prev.copy()
            seed[joint_index] += delta
            seeds.append(np.clip(seed, lower + 1e-4, upper - 1e-4))

        best = None
        for seed in seeds:
            try:
                sol = least_squares(
                    residual,
                    x0=np.clip(seed, lower + 1e-4, upper - 1e-4),
                    bounds=(lower, upper),
                    max_nfev=400,
                    xtol=1e-9,
                    ftol=1e-9,
                    gtol=1e-9,
                )
            except Exception:
                continue

            q = np.asarray(sol.x, dtype=float)
            pose = _fk_pose(fk, q)
            xyz_err = float(np.max(np.abs(pose[:3] - target[:3])))
            rpy_err = float(np.max(np.abs(_wrap_deg(pose[3:6] - target[3:6]))))
            joint_step = float(np.max(np.abs(q - q_prev)))

            score = (
                xyz_err * 10.0
                + rpy_err * 5.0
                + joint_step * 0.1
            )
            if best is None or score < best[0]:
                best = (score, q, xyz_err, rpy_err, joint_step)

        if best is None:
            raise RuntimeError(
                f"MOVE_L 直线 IK 无解：sample={i}/{count}, "
                f"Z offset={direction * moved:.1f} mm"
            )

        _, q_next, xyz_err, rpy_err, joint_step = best

        if xyz_err > float(xyz_tol_mm):
            raise RuntimeError(
                f"MOVE_L 直线 IK 位置误差超限："
                f"sample={i}/{count}, "
                f"offset={direction * moved:.1f} mm, "
                f"XYZ error={xyz_err:.3f} mm"
            )

        if rpy_err > float(rpy_tol_deg):
            raise RuntimeError(
                f"MOVE_L 直线 IK 姿态误差超限："
                f"sample={i}/{count}, "
                f"offset={direction * moved:.1f} mm, "
                f"RPY error={rpy_err:.3f} deg"
            )

        if joint_step > float(max_joint_step_deg):
            raise RuntimeError(
                f"MOVE_L 直线 IK 关节变化过大："
                f"sample={i}/{count}, "
                f"joint step={joint_step:.3f} deg"
            )

        max_xyz_error = max(max_xyz_error, xyz_err)
        max_rpy_error = max(max_rpy_error, rpy_err)
        max_joint_step = max(max_joint_step, joint_step)
        q_prev = q_next
        last_target = target

        if i == 1 or i == count or i % max(1, count // 8) == 0:
            print(
                f"[LINE CHECK {i:03d}/{count:03d}] "
                f"dZ={direction * moved:+.1f} mm | "
                f"maxXYZ={xyz_err:.3f} mm | "
                f"maxRPY={rpy_err:.3f} deg | "
                f"jointStep={joint_step:.3f} deg"
            )

    result = {
        "final_joint_deg": q_prev.tolist(),
        "target_pose_mm_deg": last_target.tolist(),
        "dh_is_offset": int(dh),
        "samples": int(count),
        "max_xyz_error_mm": float(max_xyz_error),
        "max_rpy_error_deg": float(max_rpy_error),
        "max_joint_step_deg": float(max_joint_step),
        "distance_mm": float(distance_mm),
        "direction": int(direction),
    }

    print()
    print(
        "[MOVE_L PRECHECK PASS] "
        f"samples={count}, "
        f"maxXYZ={max_xyz_error:.3f} mm, "
        f"maxRPY={max_rpy_error:.3f} deg, "
        f"maxJointStep={max_joint_step:.3f} deg"
    )
    print("=" * 88)
    return result


def validate_joint_interpolation_path(
    current_joint_raw,
    current_endpose_raw,
    target_joint_deg,
    step_deg=0.5,
    max_xy_drift_mm=50.0,
    max_z_drop_mm=3.0,
    max_rpy_drift_deg=15.0,
    min_final_z_rise_mm=0.0,
):
    """
    检查 move_joint_slowly 的理想关节指令路径。

    不发送机器人运动指令。
    通过 FK 检查：
    1. 关节插值过程中末端不能明显向下运动；
    2. 横向漂移不能超过设定值；
    3. 姿态变化不能超过设定值；
    4. 最终末端必须达到要求的上升高度。

    注意：这是运动学路径检查，不等于真实环境碰撞检测。
    """

    q_start = np.asarray(
        current_joint_raw, dtype=float
    ) / 1000.0

    q_target = np.asarray(
        target_joint_deg, dtype=float
    ).reshape(6)

    start_pose = np.asarray(
        current_endpose_raw, dtype=float
    ) / 1000.0

    step_deg = abs(float(step_deg))

    if step_deg <= 0:
        raise ValueError("step_deg 必须大于0")

    if np.any(q_target < JOINT_MIN_DEG) or np.any(
        q_target > JOINT_MAX_DEG
    ):
        raise RuntimeError("MOVE_J 目标关节角超出限位")

    fk, dh, fk_start, start_xyz_err, start_rpy_err = (
        select_fk_model(q_start, start_pose)
    )

    if start_xyz_err > 5.0 or start_rpy_err > 3.0:
        raise RuntimeError(
            "MOVE_J 路径检查起点 FK 不一致："
            f"XYZ={start_xyz_err:.2f} mm, "
            f"RPY={start_rpy_err:.2f} deg"
        )

    q_cmd = q_start.copy()
    last_pose = fk_start.copy()

    max_xy = 0.0
    max_rpy = 0.0
    min_dz = 0.0

    max_samples = int(
        math.ceil(
            np.max(np.abs(q_target - q_start))
            / step_deg
        )
    ) + 2

    print()
    print("=" * 80)
    print("MOVE_J JOINT PATH FK PRECHECK")
    print("=" * 80)
    print("FK model:", dh)
    print("Start joint:", q_start.round(3))
    print("Target joint:", q_target.round(3))
    print("Step:", step_deg, "deg")

    for i in range(max_samples):

        diff = q_target - q_cmd

        if np.max(np.abs(diff)) <= 1e-8:
            break

        # 与 move_joint_slowly 的逐关节步进方式一致
        q_cmd += (
            np.sign(diff)
            * np.minimum(np.abs(diff), step_deg)
        )

        pose = _fk_pose(fk, q_cmd)

        dz = float(pose[2] - start_pose[2])

        xy = float(
            np.linalg.norm(
                pose[:2] - start_pose[:2]
            )
        )

        rpy = _wrap_deg(
            pose[3:6] - start_pose[3:6]
        )

        max_xy = max(max_xy, xy)
        max_rpy = max(
            max_rpy,
            float(np.max(np.abs(rpy)))
        )
        min_dz = min(min_dz, dz)

        # 不允许末端明显低于起始位置
        if dz < -float(max_z_drop_mm):
            raise RuntimeError(
                f"MOVE_J 路径向下偏移超限："
                f"sample={i}, dZ={dz:.2f} mm"
            )

        if xy > float(max_xy_drift_mm):
            raise RuntimeError(
                f"MOVE_J 横向路径偏移超限："
                f"sample={i}, XY={xy:.2f} mm"
            )

        if max_rpy > float(max_rpy_drift_deg):
            raise RuntimeError(
                f"MOVE_J 姿态路径偏移超限："
                f"sample={i}, RPY={max_rpy:.2f} deg"
            )

        last_pose = pose

    else:
        raise RuntimeError("MOVE_J 路径采样未正常结束")

    final_dz = float(
        last_pose[2] - start_pose[2]
    )

    if final_dz < float(min_final_z_rise_mm):
        raise RuntimeError(
            f"MOVE_J 最终上升高度不足："
            f"{final_dz:.2f} mm"
        )

    print(
        f"[MOVE_J PATH PASS] "
        f"samples={i}, "
        f"final_dZ={final_dz:.2f} mm, "
        f"min_dZ={min_dz:.2f} mm, "
        f"maxXY={max_xy:.2f} mm, "
        f"maxRPY={max_rpy:.2f} deg"
    )
    print("=" * 80)

    return {
        "samples": i,
        "final_dz_mm": final_dz,
        "min_dz_mm": min_dz,
        "max_xy_mm": max_xy,
        "max_rpy_deg": max_rpy,
    }


def solve_target_pose_ik(
    current_joint_raw,
    current_endpose_raw,
    target_pose_raw,
    xyz_tol_mm=3.0,
    rpy_tol_deg=5.0,
    max_joint_delta_deg=120.0,
    max_nfev=900,
):
    """
    只求解一个目标 TCP 位姿对应的关节角，不检查/执行中间 MOVE_L 直线。

    输入 raw 单位均为 0.001:
      joint raw: degree * 1000
      endpose raw: mm/degree * 1000

    返回 final_joint_deg、target_pose_mm_deg 等诊断数据。
    """
    q_start = np.asarray(current_joint_raw, dtype=float).reshape(6) / 1000.0
    start_pose = np.asarray(current_endpose_raw, dtype=float).reshape(6) / 1000.0
    target_pose = np.asarray(target_pose_raw, dtype=float).reshape(6) / 1000.0

    xyz_tol_mm = float(xyz_tol_mm)
    rpy_tol_deg = float(rpy_tol_deg)
    max_joint_delta_deg = float(max_joint_delta_deg)

    if xyz_tol_mm <= 0 or rpy_tol_deg <= 0:
        raise ValueError("IK 位置/姿态容差必须大于 0")
    if max_joint_delta_deg <= 0:
        raise ValueError("max_joint_delta_deg 必须大于 0")

    fk, dh, fk_start, start_xyz_err, start_rpy_err = select_fk_model(
        q_start, start_pose
    )
    if start_xyz_err > 5.0 or start_rpy_err > 3.0:
        raise RuntimeError(
            "目标 IK 起点 FK 与机器人反馈不一致："
            f"XYZ={start_xyz_err:.3f} mm, "
            f"RPY={start_rpy_err:.3f} deg"
        )

    lower = JOINT_MIN_DEG.copy()
    upper = JOINT_MAX_DEG.copy()
    if np.any(q_start < lower) or np.any(q_start > upper):
        raise RuntimeError("当前关节角超出 IK 配置的关节限位")

    def residual(q):
        pose = _fk_pose(fk, q)
        xyz = (pose[:3] - target_pose[:3]) / 1.0
        rpy = _wrap_deg(pose[3:6] - target_pose[3:6]) / 1.0
        # 轻度偏好离当前构型较近的解，降低跳到另一构型的概率。
        dq = (q - q_start) / 90.0
        return np.concatenate((xyz, rpy, dq))

    seeds = [q_start.copy()]
    # 少量邻近种子用于避开单一起点的局部极小值，不进行大范围随机跳解。
    for joint_index, delta in (
        (1, -5.0), (1, 5.0),
        (2, -5.0), (2, 5.0),
        (4, -5.0), (4, 5.0),
        (0, -3.0), (0, 3.0),
    ):
        seed = q_start.copy()
        seed[joint_index] += delta
        seeds.append(np.clip(seed, lower + 1e-4, upper - 1e-4))

    best = None
    best_any = None
    for seed in seeds:
        try:
            sol = least_squares(
                residual,
                x0=np.clip(seed, lower + 1e-4, upper - 1e-4),
                bounds=(lower, upper),
                max_nfev=int(max_nfev),
                xtol=1e-9,
                ftol=1e-9,
                gtol=1e-9,
                x_scale="jac",
            )
        except Exception:
            continue

        q = np.asarray(sol.x, dtype=float)
        pose = _fk_pose(fk, q)
        xyz_err = float(np.max(np.abs(pose[:3] - target_pose[:3])))
        rpy_err = float(np.max(np.abs(_wrap_deg(pose[3:6] - target_pose[3:6]))))
        joint_delta = float(np.max(np.abs(q - q_start)))
        score = xyz_err * 20.0 + rpy_err * 10.0 + joint_delta * 0.05
        candidate = (score, q, xyz_err, rpy_err, joint_delta, bool(sol.success))

        if best_any is None or score < best_any[0]:
            best_any = candidate

        if (
            xyz_err <= xyz_tol_mm
            and rpy_err <= rpy_tol_deg
            and joint_delta <= max_joint_delta_deg
        ):
            if best is None or score < best[0]:
                best = candidate

    if best is None:
        if best_any is None:
            raise RuntimeError("目标末端位姿 IK 求解失败：所有优化种子均异常")
        _, _, xyz_err, rpy_err, joint_delta, solver_success = best_any
        raise RuntimeError(
            "目标末端位姿 IK 未找到满足阈值的解："
            f"best XYZ={xyz_err:.3f} mm (limit {xyz_tol_mm:.3f}), "
            f"best RPY={rpy_err:.3f} deg (limit {rpy_tol_deg:.3f}), "
            f"max joint delta={joint_delta:.3f} deg "
            f"(limit {max_joint_delta_deg:.3f}), "
            f"solver_success={solver_success}"
        )

    _, q_best, xyz_err, rpy_err, joint_delta, solver_success = best
    print()
    print("=" * 80)
    print("ENDPOINT IK SOLVE (NO CARTESIAN PATH CONSTRAINT)")
    print("=" * 80)
    print("FK model dh_is_offset:", dh)
    print("Target pose mm/deg:", np.round(target_pose, 4).tolist())
    print("Solved joint deg:", np.round(q_best, 4).tolist())
    print(
        f"endpoint max XYZ error={xyz_err:.3f} mm | "
        f"max RPY error={rpy_err:.3f} deg | "
        f"max joint delta={joint_delta:.3f} deg"
    )
    print("=" * 80)

    return {
        "final_joint_deg": q_best.tolist(),
        "target_pose_mm_deg": target_pose.tolist(),
        "dh_is_offset": int(dh),
        "max_xyz_error_mm": float(xyz_err),
        "max_rpy_error_deg": float(rpy_err),
        "max_joint_delta_deg": float(joint_delta),
        "solver_success": bool(solver_success),
    }


def validate_joint_return_path(
    current_joint_raw,
    current_endpose_raw,
    target_joint_deg,
    target_endpose_raw,
    step_deg=0.5,
    max_xy_deviation_mm=80.0,
    max_z_overshoot_mm=5.0,
    clearance_margin_mm=30.0,
    final_joint_window_deg=15.0,
    max_rpy_drift_deg=45.0,
    endpoint_xyz_tol_mm=5.0,
    endpoint_rpy_tol_deg=3.0,
):
    """
    检查 MOVE_J 从当前安全抬升位置返回原 HOLD 的关节插值轨迹。

    返回允许正常下降，但约束：
    1. 整条路径不能低于 HOLD 末端高度过多；
    2. 进入最后 final_joint_window_deg 前，TCP 应保持在 HOLD 高度以上
       clearance_margin_mm；
    3. XY 轨迹相对 start->HOLD 直线的横向偏离受限；
    4. 姿态变化受限；
    5. 目标关节角 FK 必须与记录的 HOLD EndPose 一致。

    这是 TCP 运动学检查，不是机械臂连杆/夹爪与桌面的完整碰撞检测。
    """
    q_start = np.asarray(current_joint_raw, dtype=float).reshape(6) / 1000.0
    q_target = np.asarray(target_joint_deg, dtype=float).reshape(6)
    start_pose = np.asarray(current_endpose_raw, dtype=float).reshape(6) / 1000.0
    target_pose = np.asarray(target_endpose_raw, dtype=float).reshape(6) / 1000.0

    step_deg = abs(float(step_deg))
    max_xy_deviation_mm = float(max_xy_deviation_mm)
    max_z_overshoot_mm = float(max_z_overshoot_mm)
    clearance_margin_mm = float(clearance_margin_mm)
    final_joint_window_deg = float(final_joint_window_deg)
    max_rpy_drift_deg = float(max_rpy_drift_deg)

    if step_deg <= 0:
        raise ValueError("return path step_deg 必须大于 0")
    if min(
        max_xy_deviation_mm,
        max_z_overshoot_mm,
        clearance_margin_mm,
        final_joint_window_deg,
        max_rpy_drift_deg,
    ) < 0:
        raise ValueError("return path 阈值不能为负数")

    if np.any(q_target < JOINT_MIN_DEG) or np.any(q_target > JOINT_MAX_DEG):
        raise RuntimeError("RETURN_HOLD 目标关节角超出限位")

    fk, dh, fk_start, start_xyz_err, start_rpy_err = select_fk_model(
        q_start, start_pose
    )
    if start_xyz_err > 5.0 or start_rpy_err > 3.0:
        raise RuntimeError(
            "RETURN_HOLD 路径起点 FK 不一致："
            f"XYZ={start_xyz_err:.2f} mm, RPY={start_rpy_err:.2f} deg"
        )

    target_fk = _fk_pose(fk, q_target)
    target_xyz_err = float(np.max(np.abs(target_fk[:3] - target_pose[:3])))
    target_rpy_err = float(
        np.max(np.abs(_wrap_deg(target_fk[3:6] - target_pose[3:6])))
    )
    if (
        target_xyz_err > float(endpoint_xyz_tol_mm)
        or target_rpy_err > float(endpoint_rpy_tol_deg)
    ):
        raise RuntimeError(
            "RETURN_HOLD 目标 FK 与保存的 HOLD EndPose 不一致："
            f"XYZ={target_xyz_err:.2f} mm, RPY={target_rpy_err:.2f} deg"
        )

    total_delta = float(np.max(np.abs(q_target - q_start)))
    if total_delta <= 1e-8:
        print("[RETURN PATH PASS] 当前已经处于 HOLD 关节位附近，无需路径运动")
        return {
            "samples": 0,
            "max_xy_deviation_mm": 0.0,
            "min_z_mm": float(start_pose[2]),
            "max_rpy_drift_deg": 0.0,
        }

    q_cmd = q_start.copy()
    max_samples = int(math.ceil(total_delta / step_deg)) + 2
    max_xy_deviation = 0.0
    max_rpy = 0.0
    min_z = float(start_pose[2])
    last_pose = fk_start.copy()

    # 当前TCP低于HOLD安全高度时，允许先向上运动。
    # 在达到安全高度前，不允许比当前起点明显向下运动。
    clearance_reached = (
        float(start_pose[2])
        >= float(target_pose[2]) + clearance_margin_mm
    )

    print()
    print("=" * 80)
    print("MOVE_J RETURN-TO-HOLD PATH FK PRECHECK")
    print("=" * 80)
    print("FK model:", dh)
    print("Start pose:", np.round(start_pose, 3).tolist())
    print("HOLD pose :", np.round(target_pose, 3).tolist())
    print(
        f"step={step_deg:.3f} deg | "
        f"XY cross-track limit={max_xy_deviation_mm:.1f} mm | "
        f"clearance margin={clearance_margin_mm:.1f} mm"
    )

    for i in range(max_samples):
        diff = q_target - q_cmd
        if np.max(np.abs(diff)) <= 1e-8:
            break

        q_cmd += np.sign(diff) * np.minimum(np.abs(diff), step_deg)
        pose = _fk_pose(fk, q_cmd)

        remaining_joint_error = float(np.max(np.abs(q_target - q_cmd)))
        progress = min(
            1.0,
            max(0.0, 1.0 - remaining_joint_error / total_delta),
        )
        expected_xy = (
            start_pose[:2]
            + progress * (target_pose[:2] - start_pose[:2])
        )
        xy_deviation = float(np.linalg.norm(pose[:2] - expected_xy))
        z = float(pose[2])
        rpy = _wrap_deg(pose[3:6] - start_pose[3:6])
        rpy_drift = float(np.max(np.abs(rpy)))

        max_xy_deviation = max(max_xy_deviation, xy_deviation)
        max_rpy = max(max_rpy, rpy_drift)
        min_z = min(min_z, z)

        if not clearance_reached:

            # 初始位置可能低于HOLD高度，允许先向上爬升。
            # 但不能比当前起点再向下运动超过允许值。
            if z < start_pose[2] - max_z_overshoot_mm:
                raise RuntimeError(
                    "RETURN_HOLD 初始抬升阶段TCP向下偏移超限："
                    f"sample={i}, Z={z:.2f} mm, "
                    f"start Z={start_pose[2]:.2f} mm"
                )

            if z >= target_pose[2] + clearance_margin_mm:
                clearance_reached = True

        elif z < target_pose[2] - max_z_overshoot_mm:
            raise RuntimeError(
                "RETURN_HOLD 越过安全高度后低于HOLD高度下限："
                f"sample={i}, Z={z:.2f} mm, "
                f"HOLD Z={target_pose[2]:.2f} mm"
            )

        # 进入最后15°关节窗口前，必须已经达到HOLD上方安全高度。
        if (
            remaining_joint_error <= final_joint_window_deg
            and not clearance_reached
        ):
            raise RuntimeError(
                "RETURN_HOLD 在进入最终关节窗口前未达到安全高度："
                f"sample={i}, Z={z:.2f} mm, "
                f"要求先达到 HOLD Z+{clearance_margin_mm:.1f} mm"
            )

        if xy_deviation > max_xy_deviation_mm:
            raise RuntimeError(
                "RETURN_HOLD 路径横向偏离参考走廊超限："
                f"sample={i}, deviation={xy_deviation:.2f} mm"
            )

        if rpy_drift > max_rpy_drift_deg:
            raise RuntimeError(
                "RETURN_HOLD 路径姿态变化超限："
                f"sample={i}, RPY={rpy_drift:.2f} deg"
            )

        last_pose = pose
    else:
        raise RuntimeError("RETURN_HOLD 路径采样未正常结束")

    final_xyz_err = float(np.max(np.abs(last_pose[:3] - target_pose[:3])))
    final_rpy_err = float(
        np.max(np.abs(_wrap_deg(last_pose[3:6] - target_pose[3:6])))
    )
    if (
        final_xyz_err > float(endpoint_xyz_tol_mm)
        or final_rpy_err > float(endpoint_rpy_tol_deg)
    ):
        raise RuntimeError(
            "RETURN_HOLD 路径末端 FK 未到达 HOLD 位："
            f"XYZ={final_xyz_err:.2f} mm, RPY={final_rpy_err:.2f} deg"
        )

    print(
        f"[RETURN PATH PASS] samples={i} | "
        f"minZ={min_z:.2f} mm | "
        f"maxXY deviation={max_xy_deviation:.2f} mm | "
        f"maxRPY={max_rpy:.2f} deg"
    )
    print("=" * 80)

    return {
        "samples": int(i),
        "max_xy_deviation_mm": float(max_xy_deviation),
        "min_z_mm": float(min_z),
        "max_rpy_drift_deg": float(max_rpy),
        "final_xyz_error_mm": float(final_xyz_err),
        "final_rpy_error_deg": float(final_rpy_err),
    }
