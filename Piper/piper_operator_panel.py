#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs


BASE_DIR = Path(__file__).resolve().parent


# ============================================================
# JSON
# ============================================================

def resolve_path(path):
    p = Path(path)

    if not p.is_absolute():
        p = BASE_DIR / p

    return p.resolve()


def load_json(path):
    p = resolve_path(path)

    return json.loads(
        p.read_text(
            encoding="utf-8"
        )
    )


def get_target_cfg(
    config,
    marker_id,
):
    target = (
        config.get(
            "targets",
            {},
        )
        .get(
            str(marker_id)
        )
    )

    if target is None:
        return None

    if not target.get(
        "enabled",
        True,
    ):
        return None

    return target


# ============================================================
# ArUco
# ============================================================

def create_aruco_detector(
    dict_name,
):
    aruco = cv2.aruco

    dict_map = {
        "4x4_50":
            aruco.DICT_4X4_50,

        "4x4_100":
            aruco.DICT_4X4_100,

        "4x4_250":
            aruco.DICT_4X4_250,

        "4x4_1000":
            aruco.DICT_4X4_1000,
    }

    if dict_name not in dict_map:
        raise RuntimeError(
            "不支持的 ArUco 字典: "
            f"{dict_name}"
        )

    dictionary = (
        aruco.getPredefinedDictionary(
            dict_map[
                dict_name
            ]
        )
    )

    parameters = (
        aruco.DetectorParameters()
        if hasattr(
            aruco,
            "DetectorParameters",
        )
        else
        aruco.DetectorParameters_create()
    )

    detector = (
        aruco.ArucoDetector(
            dictionary,
            parameters,
        )
        if hasattr(
            aruco,
            "ArucoDetector",
        )
        else
        None
    )

    return (
        dictionary,
        parameters,
        detector,
    )


def detect_markers(
    gray,
    dictionary,
    parameters,
    detector,
):
    if detector is not None:
        return detector.detectMarkers(
            gray
        )

    return cv2.aruco.detectMarkers(
        gray,
        dictionary,
        parameters=parameters,
    )


# ============================================================
# MASTER / SLAVE CAN 选择
# ============================================================

def list_can_interfaces():
    """
    获取系统当前 can0 / can1 / can2 ...
    """

    base = Path(
        "/sys/class/net"
    )

    cans = []

    try:
        for p in base.iterdir():
            if p.name.startswith(
                "can"
            ):
                cans.append(
                    p.name
                )

    except Exception:
        pass

    def sort_key(name):
        try:
            return int(
                name[3:]
            )
        except Exception:
            return 999999

    return sorted(
        cans,
        key=sort_key,
    )


def choose_can_interface(
    title,
    cans,
    default_can=None,
    forbidden_can=None,
):
    while True:

        print()
        print(
            title
        )

        for idx, name in enumerate(
            cans
        ):
            notes = []

            if name == default_can:
                notes.append(
                    "JSON默认"
                )

            if name == forbidden_can:
                notes.append(
                    "已占用"
                )

            suffix = ""

            if notes:
                suffix = (
                    " ["
                    +
                    ", ".join(
                        notes
                    )
                    +
                    "]"
                )

            print(
                f"  [{idx}] "
                f"{name}"
                f"{suffix}"
            )

        if (
            default_can in cans
            and
            default_can
            !=
            forbidden_can
        ):
            text = input(
                f"请输入编号 "
                f"[直接回车={default_can}]："
            ).strip()

            if text == "":
                return default_can

        else:
            text = input(
                "请输入编号："
            ).strip()

        try:
            idx = int(
                text
            )

        except Exception:
            print(
                "[CAN WARN] 输入无效。"
            )
            continue

        if (
            idx < 0
            or
            idx >= len(cans)
        ):
            print(
                "[CAN WARN] 编号超出范围。"
            )
            continue

        selected = cans[
            idx
        ]

        if (
            forbidden_can is not None
            and
            selected == forbidden_can
        ):
            print(
                "[CAN WARN] "
                "主臂和从臂不能选择同一个 CAN。"
            )
            continue

        return selected


def choose_runtime_can_mapping(
    config,
):
    """
    每次运行人工选择：

    MASTER = 主动臂
    SLAVE  = 从动臂

    只修改本次运行 config，
    不写回 task_targets.json。
    """

    cans = (
        list_can_interfaces()
    )

    print()
    print(
        "=========================================="
    )

    print(
        "         PiPER 主从 CAN 选择"
    )

    print(
        "=========================================="
    )

    if len(cans) < 2:
        print(
            "[CAN ERROR] "
            "当前检测到：",
            cans,
        )

        raise RuntimeError(
            "主从控制至少需要两个 CAN 接口。"
        )

    f = config.setdefault(
        "follow",
        {},
    )

    default_master = str(
        f.get(
            "master_can",
            "can0",
        )
    )

    default_slave = str(
        f.get(
            "slave_can",
            "can1",
        )
    )

    print(
        "当前检测到的 CAN：",
        ", ".join(
            cans
        ),
    )

    print()
    print(
        "task_targets.json 默认配置："
    )

    print(
        f"  MASTER 主臂 = "
        f"{default_master}"
    )

    print(
        f"  SLAVE  从臂 = "
        f"{default_slave}"
    )

    print()
    print(
        "说明："
    )

    print(
        "  MASTER = 人工操作的主动臂"
    )

    print(
        "  SLAVE  = 跟随并执行 g / r 的从动臂"
    )

    master_can = (
        choose_can_interface(
            "请选择【主动臂 MASTER】CAN：",
            cans,
            default_can=
                default_master,
        )
    )

    slave_can = (
        choose_can_interface(
            "请选择【从动臂 SLAVE】CAN：",
            cans,
            default_can=
                default_slave,
            forbidden_can=
                master_can,
        )
    )

    print()
    print(
        "========== 本次运行 CAN 映射 =========="
    )

    print(
        f"MASTER 主臂 = "
        f"{master_can}"
    )

    print(
        f"SLAVE  从臂 = "
        f"{slave_can}"
    )

    print(
        "======================================="
    )

    confirm = input(
        "确认这个主从对应关系？[y/N]："
    ).strip().lower()

    if confirm != "y":
        raise RuntimeError(
            "用户取消：主从 CAN 映射未确认。"
        )

    # 仅修改内存中的 config
    f[
        "master_can"
    ] = master_can

    f[
        "slave_can"
    ] = slave_can

    print()
    print(
        "[CAN] 本次配置已生效"
    )

    print(
        f"[CAN] master_can = "
        f"{master_can}"
    )

    print(
        f"[CAN] slave_can  = "
        f"{slave_can}"
    )

    print(
        "[CAN] align / follow / g / r "
        "全部使用本次选择。"
    )


# ============================================================
# FOLLOW
# ============================================================

class FollowProcess:

    def __init__(
        self,
        config,
        show_log=False,
    ):
        self.config = config
        self.show_log = (
            show_log
        )

        self.proc = None
        self.log_file = None

    # --------------------------------------------------------
    # 初次启动才执行
    # --------------------------------------------------------

    def run_align(
        self,
    ):
        align_cfg = (
            self.config.get(
                "align",
                {},
            )
        )

        if not align_cfg.get(
            "enabled",
            True,
        ):
            print(
                "[ALIGN] disabled，"
                "跳过启动对齐"
            )

            return

        f = self.config[
            "follow"
        ]

        cmd = [
            sys.executable,
            "ms.py",
            "align-slave-to-master",

            "--master-can",
            str(
                f.get(
                    "master_can",
                    "can0",
                )
            ),

            "--slave-can",
            str(
                f.get(
                    "slave_can",
                    "can1",
                )
            ),

            "--speed",
            str(
                align_cfg.get(
                    "speed",
                    8,
                )
            ),

            "--rate",
            str(
                align_cfg.get(
                    "rate",
                    20,
                )
            ),

            "--step-deg",
            str(
                align_cfg.get(
                    "step_deg",
                    0.8,
                )
            ),

            "--tol-deg",
            str(
                align_cfg.get(
                    "tol_deg",
                    0.3,
                )
            ),
        ]

        print()
        print(
            "[ALIGN] "
            "启动前先让从臂对齐主动臂"
        )

        input(
            "[ALIGN] "
            "确认路径安全，按 Enter 开始..."
        )

        result = subprocess.run(
            cmd,
            cwd=str(
                BASE_DIR
            ),
        )

        if result.returncode != 0:
            raise RuntimeError(
                "初始主从对齐失败，"
                f"returncode="
                f"{result.returncode}"
            )

        time.sleep(
            0.5
        )

    # --------------------------------------------------------
    # follow 命令
    # --------------------------------------------------------

    def build_cmd(
        self,
    ):
        f = self.config[
            "follow"
        ]

        cmd = [
            sys.executable,
            "ms.py",
            "follow",

            "--master-can",
            str(
                f.get(
                    "master_can",
                    "can0",
                )
            ),

            "--slave-can",
            str(
                f.get(
                    "slave_can",
                    "can1",
                )
            ),

            "--follow-mode",
            str(
                f.get(
                    "follow_mode",
                    "absolute",
                )
            ),

            "--speed",
            str(
                f.get(
                    "speed",
                    12,
                )
            ),

            "--rate",
            str(
                f.get(
                    "rate",
                    25,
                )
            ),

            "--alpha",
            str(
                f.get(
                    "alpha",
                    0.30,
                )
            ),

            "--max-step-deg",
            str(
                f.get(
                    "max_step_deg",
                    2.0,
                )
            ),

            "--cmd-deadband-deg",
            str(
                f.get(
                    "cmd_deadband_deg",
                    0.08,
                )
            ),

            "--gripper-source",
            str(
                f.get(
                    "gripper_source",
                    "fb",
                )
            ),

            "--gripper-min",
            str(
                f.get(
                    "gripper_min",
                    10000,
                )
            ),

            "--gripper-max",
            str(
                f.get(
                    "gripper_max",
                    60000,
                )
            ),

            "--gripper-scale",
            str(
                f.get(
                    "gripper_scale",
                    1.235,
                )
            ),

            "--gripper-offset",
            str(
                f.get(
                    "gripper_offset",
                    -12716,
                )
            ),

            "--gripper-effort",
            str(
                f.get(
                    "gripper_effort",
                    1000,
                )
            ),

            "--mirror",
            str(
                f.get(
                    "mirror",
                    "1,1,1,1,1,1",
                )
            ),

            "--joint-offset-deg",
            str(
                f.get(
                    "joint_offset_deg",
                    "0,0,0,0,0,0",
                )
            ),
        ]

        if f.get(
            "sync_gripper",
            True,
        ):
            cmd.append(
                "--sync-gripper"
            )

        return cmd

    # --------------------------------------------------------
    # start
    # --------------------------------------------------------

    def start(
        self,
        do_align=True,
    ):
        if (
            self.proc is not None
            and
            self.proc.poll() is None
        ):
            return

        if do_align:
            self.run_align()

        else:
            print()
            print(
                "[FOLLOW] "
                "自动动作已回到 HOLD。"
            )

            print(
                "[FOLLOW] "
                "跳过二次对齐，"
                "直接恢复 absolute 主从。"
            )

        cmd = (
            self.build_cmd()
        )

        if self.show_log:
            stdout = None
            stderr = None

        else:
            log_path = (
                BASE_DIR
                /
                "operator_follow.log"
            )

            self.log_file = open(
                log_path,
                "a",
                buffering=1,
            )

            self.log_file.write(
                "\n\n"
                "========== START FOLLOW ==========\n"
            )

            self.log_file.write(
                " ".join(
                    cmd
                )
                +
                "\n"
            )

            stdout = (
                self.log_file
            )

            stderr = (
                self.log_file
            )

        print(
            "[FOLLOW] 启动主从控制"
        )

        self.proc = (
            subprocess.Popen(
                cmd,
                cwd=str(
                    BASE_DIR
                ),
                stdout=stdout,
                stderr=stderr,
                preexec_fn=
                    os.setsid,
            )
        )

        time.sleep(
            1.0
        )

    # --------------------------------------------------------
    # stop
    # --------------------------------------------------------

    def stop(
        self,
    ):
        if self.proc is None:
            return

        if self.proc.poll() is not None:
            self.proc = None
            self._close_log()
            return

        print()
        print(
            "[FOLLOW] 暂停主从控制"
        )

        try:
            os.killpg(
                os.getpgid(
                    self.proc.pid
                ),
                signal.SIGINT,
            )

            self.proc.wait(
                timeout=5
            )

        except Exception:
            try:
                os.killpg(
                    os.getpgid(
                        self.proc.pid
                    ),
                    signal.SIGTERM,
                )

                self.proc.wait(
                    timeout=3
                )

            except Exception:
                try:
                    os.killpg(
                        os.getpgid(
                            self.proc.pid
                        ),
                        signal.SIGKILL,
                    )
                except Exception:
                    pass

        self.proc = None

        self._close_log()

        time.sleep(
            0.5
        )

    def _close_log(
        self,
    ):
        if self.log_file is None:
            return

        try:
            self.log_file.flush()
            self.log_file.close()

        except Exception:
            pass

        self.log_file = None


# ============================================================
# CAMERA
# ============================================================

class CameraPanel:

    def __init__(
        self,
        config,
    ):
        self.config = config

        self.pipeline = None
        self.align = None

        self.dictionary = None
        self.parameters = None
        self.detector = None

    def start(
        self,
    ):
        if self.pipeline is not None:
            return

        cam_cfg = (
            self.config.get(
                "camera",
                {},
            )
        )

        (
            self.dictionary,
            self.parameters,
            self.detector,
        ) = (
            create_aruco_detector(
                cam_cfg.get(
                    "dict",
                    "4x4_50",
                )
            )
        )

        self.pipeline = (
            rs.pipeline()
        )

        rs_cfg = (
            rs.config()
        )

        rs_cfg.enable_stream(
            rs.stream.color,
            640,
            480,
            rs.format.bgr8,
            30,
        )

        rs_cfg.enable_stream(
            rs.stream.depth,
            640,
            480,
            rs.format.z16,
            30,
        )

        self.pipeline.start(
            rs_cfg
        )

        self.align = (
            rs.align(
                rs.stream.color
            )
        )

        print(
            "[CAMERA] "
            "相机已开启；"
            "g / r 执行期间也保持开启"
        )

    def stop(
        self,
    ):
        try:
            if (
                self.pipeline
                is not None
            ):
                self.pipeline.stop()

        except Exception:
            pass

        self.pipeline = None

        cv2.destroyAllWindows()

    def read_frame_and_detect(
        self,
    ):
        if self.pipeline is None:
            return (
                None,
                [],
            )

        frames = (
            self.pipeline
            .wait_for_frames()
        )

        frames = (
            self.align.process(
                frames
            )
        )

        color_frame = (
            frames.get_color_frame()
        )

        if not color_frame:
            return (
                None,
                [],
            )

        color = np.asanyarray(
            color_frame.get_data()
        )

        gray = cv2.cvtColor(
            color,
            cv2.COLOR_BGR2GRAY,
        )

        (
            corners,
            ids,
            _,
        ) = detect_markers(
            gray,
            self.dictionary,
            self.parameters,
            self.detector,
        )

        detected_ids = []

        if (
            ids is not None
            and
            len(ids) > 0
        ):
            detected_ids = [
                int(x)
                for x
                in ids.flatten().tolist()
            ]

            cv2.aruco.drawDetectedMarkers(
                color,
                corners,
                ids,
            )

            for (
                i,
                marker_id,
            ) in enumerate(
                detected_ids
            ):
                c = (
                    corners[i][0]
                )

                cx = int(
                    np.mean(
                        c[:, 0]
                    )
                )

                cy = int(
                    np.mean(
                        c[:, 1]
                    )
                )

                cv2.putText(
                    color,
                    f"ID:{marker_id}",
                    (
                        cx - 25,
                        cy - 10,
                    ),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (
                        0,
                        255,
                        0,
                    ),
                    2,
                )

        return (
            color,
            detected_ids,
        )


# ============================================================
# GRASP COMMAND
#
# 注意：
# 当前真实 auto_grasp_by_joint_replay.py
# 使用 --pose-file / --pose-name。
#
# ID -> JSON -> pose_name -> grasp script
# ============================================================

def build_grasp_cmd(
    config,
    target_id,
    target_cfg,
):
    grasp_cfg = (
        config.get(
            "grasp",
            {},
        )
    )

    grasp_check = (
        target_cfg.get(
            "grasp_check",
            {},
        )
    )

    pull_cfg = (
        target_cfg.get(
            "pull",
            {},
        )
    )

    pose_file = (
        target_cfg.get(
            "pose_file",
            "taught_full_grasp_poses.json",
        )
    )

    pose_name = (
        target_cfg.get(
            "pose_name"
        )
    )

    if not pose_name:
        raise RuntimeError(
            f"ID={target_id} "
            "没有配置 pose_name"
        )

    cmd = [
        sys.executable,
        "auto_grasp_by_joint_replay.py",

        "--slave-can",
        str(
            config[
                "follow"
            ].get(
                "slave_can",
                "can1",
            )
        ),

        "--pose-file",
        str(
            pose_file
        ),

        "--pose-name",
        str(
            pose_name
        ),

        "--speed",
        str(
            grasp_cfg.get(
                "speed",
                8,
            )
        ),

        "--step-deg",
        str(
            grasp_cfg.get(
                "step_deg",
                1.0,
            )
        ),

        "--tol-deg",
        str(
            grasp_cfg.get(
                "tol_deg",
                0.3,
            )
        ),

        "--rate",
        str(
            grasp_cfg.get(
                "rate",
                20,
            )
        ),

        "--pull-distance-mm",
        str(pull_cfg.get("distance_mm", 100.0)),

        "--pull-speed",
        str(pull_cfg.get("speed", pull_cfg.get("slow_speed", 1))),

        "--pull-line-check-step-mm",
        str(pull_cfg.get("waypoint_step_mm", 10.0)),

        "--pull-final-z-tol-mm",
        str(pull_cfg.get("final_z_tol_mm", 5.0)),

        "--pull-max-xy-mm",
        str(pull_cfg.get("max_xy_drift_mm", 5.0)),

        "--pull-max-rpy-deg",
        str(pull_cfg.get("max_rpy_drift_deg", 8.0)),

        "--safe-pose-file",
        str(config.get("safe_pose_file", "safe_pose.json")),

        "--open-mm",
        str(
            target_cfg.get(
                "open_mm",
                60.0,
            )
        ),

        "--close-mm",
        str(
            target_cfg.get(
                "close_mm",
                10.0,
            )
        ),

        "--gripper-effort",
        str(
            target_cfg.get(
                "gripper_effort",
                1000,
            )
        ),

        "--close-wait-s",
        str(
            target_cfg.get(
                "close_wait_s",
                2.0,
            )
        ),

        "--grasp-xyz-tol-mm",
        str(
            grasp_check.get(
                "xyz_tol_mm",
                3.0,
            )
        ),

        "--grasp-rpy-tol-deg",
        str(
            grasp_check.get(
                "rpy_tol_deg",
                2.0,
            )
        ),

        "--auto",
    ]

    return cmd


# ============================================================
# RETURN COMMAND
#
# ID
# -> RETURN_POSE
# -> MOVE_L vertical insert
# -> release and MOVE_L retract to insertion-prep pose
# -> MOVE_J global safe pose
# -> MOVE_J current HOLD
# ============================================================

def build_return_cmd(
    config,
    config_path,
    target_id,
    target_cfg,
):
    return_cfg = (
        target_cfg.get(
            "return",
            {},
        )
    )

    if not return_cfg.get(
        "enabled",
        False,
    ):
        raise RuntimeError(
            f"ID={target_id} "
            "return.enabled != true"
        )

    mode = (
        return_cfg.get(
            "mode",
            "taught_vertical",
        )
    )

    if (
        mode
        !=
        "taught_vertical"
    ):
        raise RuntimeError(
            f"暂不支持 "
            f"return.mode={mode}"
        )

    return_pose_name = (
        target_cfg.get(
            "return_pose_name"
        )
    )

    if not return_pose_name:
        raise RuntimeError(
            f"ID={target_id} "
            "没有 return_pose_name"
        )

    cmd = [
        sys.executable,
        "auto_return_by_taught_pose.py",

        "--id",
        str(
            int(
                target_id
            )
        ),

        "--slave-can",
        str(
            config[
                "follow"
            ].get(
                "slave_can",
                "can1",
            )
        ),

        "--task-file",
        str(
            config_path
        ),

        "--safe-pose-file",
        str(config.get("safe_pose_file", "safe_pose.json")),

        "--insert-mm",
        str(
            return_cfg.get(
                "insert_mm",
                80.0,
            )
        ),

        "--dz-mm",
        str(
            return_cfg.get(
                "dz_mm",
                4.0,
            )
        ),

        "--approach-speed",
        str(
            return_cfg.get(
                "approach_speed",
                2,
            )
        ),

        "--approach-step-deg",
        str(
            return_cfg.get(
                "approach_step_deg",
                0.5,
            )
        ),

        "--approach-tol-deg",
        str(
            return_cfg.get(
                "approach_tol_deg",
                0.6,
            )
        ),

        "--insert-speed",
        str(
            return_cfg.get(
                "insert_speed",
                1,
            )
        ),

        "--insert-step-deg",
        str(
            return_cfg.get(
                "insert_step_deg",
                0.2,
            )
        ),

        "--insert-tol-deg",
        str(
            return_cfg.get(
                "insert_tol_deg",
                0.25,
            )
        ),

        "--retract-speed",
        str(
            return_cfg.get(
                "retract_speed",
                4,
            )
        ),

        "--close-mm",
        str(
            target_cfg.get(
                "close_mm",
                10.0,
            )
        ),

        "--open-mm",
        str(
            target_cfg.get(
                "open_mm",
                60.0,
            )
        ),

        "--gripper-effort",
        str(
            target_cfg.get(
                "gripper_effort",
                1000,
            )
        ),

        "--auto",
    ]

    return cmd


# ============================================================
# PANEL DRAW
# ============================================================

def draw_panel_text(
    img,
    selected_id,
    detected_ids,
    config,
    auto_kind,
):
    visible = [
        mid
        for mid
        in detected_ids
        if (
            get_target_cfg(
                config,
                mid,
            )
            is not None
        )
    ]

    if auto_kind == "grasp":
        mode_text = (
            "AUTO GRASP"
        )

    elif auto_kind == "return":
        mode_text = (
            "AUTO RETURN"
        )

    else:
        mode_text = (
            "MASTER-SLAVE FOLLOW"
        )

    lines = [
        "Piper Operator Panel",

        (
            "0-9: select ID   "
            "i: input ID"
        ),

        (
            "g: grasp   "
            "r: return   "
            "q: exit"
        ),

        f"Detected IDs: "
        f"{detected_ids}",

        f"Configured visible: "
        f"{visible}",

        f"Selected ID: "
        f"{selected_id}",

        f"Mode: "
        f"{mode_text}",
    ]

    y = 25

    for line in lines:
        cv2.putText(
            img,
            line,
            (
                15,
                y,
            ),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (
                255,
                255,
                255,
            ),
            2,
        )

        y += 24

    if selected_id is None:
        return

    target = (
        get_target_cfg(
            config,
            selected_id,
        )
    )

    if target is None:
        info = (
            f"ID {selected_id}: "
            f"NO CONFIG"
        )

        color = (
            0,
            0,
            255,
        )

    else:
        grasp_name = (
            target.get(
                "pose_name",
                "NONE",
            )
        )

        return_name = (
            target.get(
                "return_pose_name",
                "NONE",
            )
        )

        info = (
            f"ID {selected_id} | "
            f"G:{grasp_name} | "
            f"R:{return_name}"
        )

        color = (
            0,
            255,
            0,
        )

    cv2.putText(
        img,
        info,
        (
            15,
            img.shape[0] - 20,
        ),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        color,
        1,
    )


# ============================================================
# MAIN
# ============================================================

def main():
    parser = (
        argparse.ArgumentParser()
    )

    parser.add_argument(
        "--config",
        default=(
            "task_targets.json"
        ),
    )

    parser.add_argument(
        "--show-follow-log",
        action="store_true",
    )

    args = (
        parser.parse_args()
    )

    # --------------------------------------------------------
    # 配置
    # --------------------------------------------------------

    config_path = (
        resolve_path(
            args.config
        )
    )

    config = (
        load_json(
            config_path
        )
    )

    # --------------------------------------------------------
    # 每次启动先选择 MASTER / SLAVE CAN
    # --------------------------------------------------------

    choose_runtime_can_mapping(
        config
    )

    # --------------------------------------------------------
    # 当前人工选择 ID
    # --------------------------------------------------------

    selected_id = None

    # --------------------------------------------------------
    # Processes
    # --------------------------------------------------------

    follow = (
        FollowProcess(
            config,
            show_log=(
                args.show_follow_log
            ),
        )
    )

    camera = (
        CameraPanel(
            config
        )
    )

    auto_proc = None
    auto_kind = None
    auto_target_id = None

    # --------------------------------------------------------
    # INFO
    # --------------------------------------------------------

    print()
    print(
        "=========================================="
    )

    print(
        "       Piper Operator Panel"
    )

    print(
        "=========================================="
    )

    print(
        "0-9 / i : 选择目标 ID"
    )

    print(
        "g        : 自动夹取"
    )

    print(
        "r        : 自动放回"
    )

    print(
        "q / ESC  : 退出"
    )

    print()
    print(
        "g：按下前必须检测到"
        "当前人工选择的 ArUco ID。"
    )

    print(
        "r：不要求 ArUco 可见，"
        "直接使用对应 ID 的 return pose。"
    )

    print()
    print(
        "自动动作期间："
        "只暂停主从，D435i 保持开启。"
    )

    print(
        "自动动作成功后："
        "子脚本已经回到 HOLD，"
        "总控直接恢复主从，"
        "不二次对齐。"
    )

    print(
        "=========================================="
    )

    try:

        # ====================================================
        # 启动时只做一次 ALIGN
        # ====================================================

        follow.start(
            do_align=True
        )

        camera.start()

        # OpenCV 窗口允许鼠标拖动调整大小
        cv2.namedWindow(
            "Piper Operator Panel",
            cv2.WINDOW_NORMAL
        )

        # ====================================================
        # LOOP
        # ====================================================

        while True:

            # ------------------------------------------------
            # 检查自动动作进程
            # ------------------------------------------------

            if (
                auto_proc
                is not None
                and
                auto_proc.poll()
                is not None
            ):
                code = (
                    auto_proc.returncode
                )

                finished_kind = (
                    auto_kind
                )

                finished_id = (
                    auto_target_id
                )

                action_name = (
                    "自动放回"
                    if
                    finished_kind
                    ==
                    "return"
                    else
                    "自动夹取"
                )

                print()
                print(
                    f"[AUTO] "
                    f"{action_name} "
                    f"ID={finished_id} "
                    f"子进程结束，"
                    f"returncode={code}"
                )

                auto_proc = None
                auto_kind = None
                auto_target_id = None

                if code == 0:
                    print(
                        "[AUTO PASS] "
                        "从臂已经回到 HOLD。"
                    )

                    print(
                        "[FOLLOW] "
                        "恢复主从控制，"
                        "不进行二次 ALIGN。"
                    )

                    follow.start(
                        do_align=False
                    )

                else:
                    print()
                    print(
                        "[FOLLOW BLOCKED] "
                        f"{action_name}失败。"
                    )

                    print(
                        "[FOLLOW BLOCKED] "
                        "当前不自动恢复主从。"
                    )

                    print(
                        "[FOLLOW BLOCKED] "
                        "请检查从臂实际位置和现场状态。"
                    )

            # ------------------------------------------------
            # Camera
            # ------------------------------------------------

            (
                img,
                detected_ids,
            ) = (
                camera
                .read_frame_and_detect()
            )

            if img is None:
                continue

            draw_panel_text(
                img,
                selected_id,
                detected_ids,
                config,
                auto_kind,
            )

            cv2.imshow(
                "Piper Operator Panel",
                img,
            )

            key = (
                cv2.waitKey(
                    1
                )
                &
                0xFF
            )

            if key == 255:
                continue

            # ------------------------------------------------
            # Q
            # ------------------------------------------------

            if (
                key == ord(
                    "q"
                )
                or
                key == 27
            ):
                print(
                    "\n[USER] 退出"
                )

                break

            # ------------------------------------------------
            # 自动动作过程中只允许 q
            # ------------------------------------------------

            if (
                auto_proc
                is not None
                and
                auto_proc.poll()
                is None
            ):
                if (
                    key == ord(
                        "g"
                    )
                    or
                    key == ord(
                        "r"
                    )
                ):
                    print(
                        "\n[WARN] "
                        "自动动作正在运行，"
                        "忽略新的 g / r。"
                    )

                continue

            # ------------------------------------------------
            # 0-9
            # ------------------------------------------------

            if (
                ord("0")
                <=
                key
                <=
                ord("9")
            ):
                selected_id = (
                    key
                    -
                    ord("0")
                )

                print()
                print(
                    f"[SELECT] "
                    f"当前选择 "
                    f"ArUco ID="
                    f"{selected_id}"
                )

                continue

            # ------------------------------------------------
            # i
            # ------------------------------------------------

            if key == ord(
                "i"
            ):
                try:
                    selected_id = int(
                        input(
                            "\n请输入 ArUco ID："
                        )
                        .strip()
                    )

                    print(
                        f"[SELECT] "
                        f"当前选择 "
                        f"ArUco ID="
                        f"{selected_id}"
                    )

                except Exception:
                    print(
                        "[WARN] ID 输入无效"
                    )

                continue

            # =================================================
            # G = GRASP
            # =================================================

            if key == ord(
                "g"
            ):

                if selected_id is None:
                    print()
                    print(
                        "[GRASP WARN] "
                        "尚未选择 ID。"
                    )

                    continue

                target_id = int(
                    selected_id
                )

                target_cfg = (
                    get_target_cfg(
                        config,
                        target_id,
                    )
                )

                if target_cfg is None:
                    print()
                    print(
                        f"[GRASP WARN] "
                        f"ID={target_id} "
                        "未配置或已禁用。"
                    )

                    continue

                # ---------------------------------------------
                # g 必须看到目标 ID
                # ---------------------------------------------

                if (
                    target_id
                    not in
                    detected_ids
                ):
                    print()
                    print(
                        f"[GRASP WARN] "
                        f"当前画面没有检测到 "
                        f"ID={target_id}。"
                    )

                    print(
                        "[GRASP WARN] "
                        "不执行自动夹取。"
                    )

                    continue

                pose_name = (
                    target_cfg.get(
                        "pose_name"
                    )
                )

                if not pose_name:
                    print()
                    print(
                        f"[GRASP WARN] "
                        f"ID={target_id} "
                        "没有 pose_name。"
                    )

                    continue

                print()
                print(
                    "=========================================="
                )

                print(
                    f"[GRASP] "
                    f"ID={target_id}"
                )

                print(
                    f"[GRASP] "
                    f"pose_name="
                    f"{pose_name}"
                )

                print(
                    "[GRASP] "
                    "暂停主从；"
                    "D435i 保持开启。"
                )

                print(
                    "=========================================="
                )

                follow.stop()

                try:
                    cmd = (
                        build_grasp_cmd(
                            config,
                            target_id,
                            target_cfg,
                        )
                    )

                except Exception as e:
                    print(
                        "[GRASP ERROR]",
                        e,
                    )

                    # 此时子进程还没启动，
                    # 从臂没有自动运动，可以恢复 follow。
                    follow.start(
                        do_align=False
                    )

                    continue

                print(
                    "[GRASP CMD]",
                    " ".join(
                        cmd
                    ),
                )

                auto_kind = (
                    "grasp"
                )

                auto_target_id = (
                    target_id
                )

                auto_proc = (
                    subprocess.Popen(
                        cmd,
                        cwd=str(
                            BASE_DIR
                        ),
                    )
                )

                continue

            # =================================================
            # R = RETURN
            # =================================================

            if key == ord(
                "r"
            ):

                if selected_id is None:
                    print()
                    print(
                        "[RETURN WARN] "
                        "尚未选择 ID。"
                    )

                    continue

                target_id = int(
                    selected_id
                )

                target_cfg = (
                    get_target_cfg(
                        config,
                        target_id,
                    )
                )

                if target_cfg is None:
                    print()
                    print(
                        f"[RETURN WARN] "
                        f"ID={target_id} "
                        "未配置或已禁用。"
                    )

                    continue

                return_pose_name = (
                    target_cfg.get(
                        "return_pose_name"
                    )
                )

                if not return_pose_name:
                    print()
                    print(
                        f"[RETURN WARN] "
                        f"ID={target_id} "
                        "没有 return_pose_name。"
                    )

                    continue

                # ---------------------------------------------
                # 注意：
                # r 不做 ArUco 可见性检查
                # ---------------------------------------------

                print()
                print(
                    "=========================================="
                )

                print(
                    f"[RETURN] "
                    f"ID={target_id}"
                )

                print(
                    f"[RETURN] "
                    f"return_pose_name="
                    f"{return_pose_name}"
                )

                print(
                    "[RETURN] "
                    "不要求当前检测到 ArUco。"
                )

                print(
                    "[RETURN] "
                    "暂停主从；"
                    "D435i 保持开启。"
                )

                print(
                    "[RETURN] "
                    "RETURN_POSE "
                    "→ MOVE_L 垂直插入 "
                    "→ 松夹 "
                    "→ MOVE_L 返回插入准备位 "
                    "→ MOVE_J 全局安全位 "
                    "→ MOVE_J 回 HOLD"
                )

                print(
                    "=========================================="
                )

                follow.stop()

                try:
                    cmd = (
                        build_return_cmd(
                            config,
                            config_path,
                            target_id,
                            target_cfg,
                        )
                    )

                except Exception as e:
                    print(
                        "[RETURN ERROR]",
                        e,
                    )

                    follow.start(
                        do_align=False
                    )

                    continue

                print(
                    "[RETURN CMD]",
                    " ".join(
                        cmd
                    ),
                )

                auto_kind = (
                    "return"
                )

                auto_target_id = (
                    target_id
                )

                auto_proc = (
                    subprocess.Popen(
                        cmd,
                        cwd=str(
                            BASE_DIR
                        ),
                    )
                )

                continue

    finally:

        # ====================================================
        # 如果用户总控退出时自动动作仍在执行，
        # 停止子进程，避免后台继续控制机械臂。
        # ====================================================

        if (
            auto_proc
            is not None
            and
            auto_proc.poll()
            is None
        ):
            print(
                "\n[AUTO] "
                "总控退出，停止自动动作子进程。"
            )

            try:
                auto_proc.send_signal(
                    signal.SIGINT
                )

                auto_proc.wait(
                    timeout=3
                )

            except Exception:
                try:
                    auto_proc.kill()

                except Exception:
                    pass

        try:
            follow.stop()

        except Exception:
            pass

        try:
            camera.stop()

        except Exception:
            pass

        cv2.destroyAllWindows()

        print()
        print(
            "[DONE] "
            "Piper Operator Panel 已退出"
        )


if __name__ == "__main__":
    main()
