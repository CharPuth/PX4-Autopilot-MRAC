#!/usr/bin/env python3
"""
2026-07-30 Hydro 滑行单向偏航诊断。

本脚本读取 csv/20260730 中 log_161 的控制链话题，并从同名 ULog
读取参数快照，生成可移植报告所需的 artifact.json 和 metrics.json。
"""

from __future__ import annotations

import json
import math
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import numpy as np
import pandas as pd
from pyulog import ULog

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


GRAVITY_M_S2 = 9.80665


def find_topic_csv(csv_dir: Path, topic: str, instance: int = 0) -> Path:
    """
    功能：按 uORB 话题名和实例号定位唯一的 CSV 文件。
    输入参数：csv_dir 为 CSV 目录；topic 为话题名；instance 为多实例编号。
    输出参数：返回匹配到的 CSV Path；匹配数量不是 1 时抛出异常。
    用法：find_topic_csv(Path("csv/20260730"), "input_rc")。
    """
    matches = sorted(csv_dir.glob(f"*_{topic}_{instance}.csv"))

    if len(matches) != 1:
        raise FileNotFoundError(
            f"expected one CSV for topic={topic!r}, instance={instance}, got {len(matches)}"
        )

    return matches[0]


def load_topic(csv_dir: Path, topic: str, instance: int = 0) -> pd.DataFrame:
    """
    功能：读取指定话题 CSV，并按发布时间戳升序排列。
    输入参数：csv_dir 为 CSV 目录；topic 为话题名；instance 为多实例编号。
    输出参数：返回至少包含 timestamp 列的 pandas DataFrame。
    用法：manual = load_topic(csv_dir, "manual_control_setpoint")。
    """
    frame = pd.read_csv(find_topic_csv(csv_dir, topic, instance))

    if "timestamp" not in frame.columns:
        raise ValueError(f"{topic} does not contain timestamp")

    return frame.sort_values("timestamp").reset_index(drop=True)


def interpolate_column(
    target_timestamp_us: np.ndarray,
    source: pd.DataFrame,
    column: str,
) -> np.ndarray:
    """
    功能：把异步话题中的一个数值字段线性插值到目标时间轴。
    输入参数：target_timestamp_us 为目标微秒时间戳；source 为源话题；
             column 为需要插值的字段名。
    输出参数：返回与目标时间轴等长的 float 数组；源范围外返回 NaN。
    用法：yaw_rate = interpolate_column(att_ts, angular_velocity, "xyz[2]")。
    """
    source_timestamp = source["timestamp"].to_numpy(dtype=float)
    source_value = pd.to_numeric(source[column], errors="coerce").to_numpy(dtype=float)
    finite = np.isfinite(source_timestamp) & np.isfinite(source_value)

    if finite.sum() < 2:
        return np.full(target_timestamp_us.shape, np.nan, dtype=float)

    return np.interp(
        target_timestamp_us,
        source_timestamp[finite],
        source_value[finite],
        left=np.nan,
        right=np.nan,
    )


def quaternion_to_euler(frame: pd.DataFrame) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    功能：把 PX4 的 [w,x,y,z] 四元数转换为 roll/pitch/yaw，并展开 yaw 跨 ±pi 跳变。
    输入参数：frame 需包含 q[0]..q[3]。
    输出参数：依次返回 roll、pitch、展开后的 yaw 和四元数模长。
    用法：roll, pitch, yaw, norm = quaternion_to_euler(vehicle_attitude)。
    """
    w, x, y, z = [frame[f"q[{index}]"].to_numpy(dtype=float) for index in range(4)]
    norm = np.sqrt(w * w + x * x + y * y + z * z)
    roll = np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0))
    yaw = np.unwrap(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
    return roll, pitch, yaw, norm


def pearson_correlation(left: np.ndarray, right: np.ndarray) -> float:
    """
    功能：在自动排除 NaN/Inf 后计算两个序列的 Pearson 相关系数。
    输入参数：left、right 为等长数值数组。
    输出参数：有效样本不足或任一序列无方差时返回 NaN，否则返回相关系数。
    用法：correlation = pearson_correlation(command, allocated)。
    """
    finite = np.isfinite(left) & np.isfinite(right)

    if finite.sum() < 3 or np.std(left[finite]) == 0.0 or np.std(right[finite]) == 0.0:
        return float("nan")

    return float(np.corrcoef(left[finite], right[finite])[0, 1])


def round_value(value: Any, digits: int = 6) -> Any:
    """
    功能：把 NumPy 标量转换成可序列化的普通 Python 标量，并限制浮点位数。
    输入参数：value 为任意标量；digits 为浮点保留位数。
    输出参数：返回 JSON 可序列化的标量，非有限浮点返回 None。
    用法：row["yaw_deg"] = round_value(yaw_deg)。
    """
    if isinstance(value, (np.floating, float)):
        numeric = float(value)
        return round(numeric, digits) if math.isfinite(numeric) else None

    if isinstance(value, (np.integer, int)):
        return int(value)

    return value


def records_from_frame(frame: pd.DataFrame, digits: int = 6) -> list[dict[str, Any]]:
    """
    功能：把 DataFrame 转成 artifact snapshot 使用的有界 JSON 行对象。
    输入参数：frame 为待转换表；digits 为浮点保留位数。
    输出参数：返回由普通 Python 标量组成的字典列表。
    用法：datasets["allocation"] = records_from_frame(allocation_frame)。
    """
    records: list[dict[str, Any]] = []

    for raw_row in frame.to_dict(orient="records"):
        records.append({key: round_value(value, digits) for key, value in raw_row.items()})

    return records


def read_parameters(ulg_path: Path) -> dict[str, Any]:
    """
    功能：从与 CSV 同源的 ULog 读取本次运行实际使用的参数快照。
    输入参数：ulg_path 为 .ulg 文件路径。
    输出参数：返回 ULog initial_parameters 字典的普通副本。
    用法：parameters = read_parameters(Path("20260730/log_161_....ulg"))。
    """
    return dict(ULog(str(ulg_path)).initial_parameters)


def build_analysis(csv_dir: Path, ulg_path: Path) -> tuple[dict[str, Any], dict[str, pd.DataFrame]]:
    """
    功能：重建 yaw 输入、协调转弯、控制分配和 PWM 输出四层证据。
    输入参数：csv_dir 为 log_161 CSV 目录；ulg_path 为同源 ULog 参数快照。
    输出参数：返回 metrics 字典和用于报告图表的 DataFrame 字典。
    用法：metrics, datasets = build_analysis(csv_dir, ulg_path)。
    """
    parameters = read_parameters(ulg_path)
    manual = load_topic(csv_dir, "manual_control_setpoint")
    input_rc = load_topic(csv_dir, "input_rc")
    vehicle_status = load_topic(csv_dir, "vehicle_status")
    actuator_armed = load_topic(csv_dir, "actuator_armed")
    attitude = load_topic(csv_dir, "vehicle_attitude")
    mocap = load_topic(csv_dir, "vehicle_mocap_odometry")
    angular_velocity = load_topic(csv_dir, "vehicle_angular_velocity")
    hydro_velocity = load_topic(csv_dir, "hydro_velocity")
    hydro_torque = load_topic(csv_dir, "hydro_torque_setpoint")
    standard_torque = load_topic(csv_dir, "vehicle_torque_setpoint")
    motors = load_topic(csv_dir, "actuator_motors")
    actuator_outputs = load_topic(csv_dir, "actuator_outputs", instance=1)

    topic_frames = [
        manual,
        input_rc,
        vehicle_status,
        actuator_armed,
        attitude,
        mocap,
        angular_velocity,
        hydro_velocity,
        hydro_torque,
        standard_torque,
        motors,
        actuator_outputs,
    ]
    # 报告时间零点采用所有相关话题中最早的发布时间，避免各图时间轴各自归零。
    time_origin_us = min(float(frame["timestamp"].min()) for frame in topic_frames)

    roll_rad, pitch_rad, yaw_rad, attitude_quaternion_norm = quaternion_to_euler(attitude)
    mocap_roll_rad, mocap_pitch_rad, mocap_yaw_rad, mocap_quaternion_norm = quaternion_to_euler(mocap)
    del mocap_roll_rad, mocap_pitch_rad

    attitude_timestamp_us = attitude["timestamp"].to_numpy(dtype=float)
    manual_roll = interpolate_column(attitude_timestamp_us, manual, "roll")
    manual_yaw = interpolate_column(attitude_timestamp_us, manual, "yaw")
    speed_squared = interpolate_column(attitude_timestamp_us, hydro_velocity, "speed_squared")
    actual_yaw_rate = interpolate_column(attitude_timestamp_us, angular_velocity, "xyz[2]")
    hydro_yaw_torque = interpolate_column(attitude_timestamp_us, hydro_torque, "xyz[2]")

    roll_limit_deg = float(parameters["HY_POS_R_MAX"])
    airspeed_min = float(parameters["HY_AIRSPD_STALL"])
    airspeed_max = float(parameters["HY_AIRSPD_MAX"])
    yaw_p = float(parameters["HY_YR_P"])
    yaw_i = float(parameters["HY_YR_I"])
    yaw_d = float(parameters["HY_YR_D"])
    yaw_ff = float(parameters["HY_YR_FF"])
    yaw_roll_ff = float(parameters["HY_RLL_TO_YAW_FF"])
    trim_yaw = float(parameters["TRIM_YAW"])
    yaw_torque_limit = float(parameters["HY_RT_TZ_LIM"])

    roll_setpoint_rad = manual_roll * math.radians(roll_limit_deg)
    speed_used_m_s = np.clip(
        np.sqrt(np.maximum(speed_squared, 0.0)),
        airspeed_min,
        airspeed_max,
    )
    constrained_roll_rad = np.clip(
        roll_rad,
        -np.abs(roll_setpoint_rad),
        np.abs(roll_setpoint_rad),
    )
    # 这是 hydro_yaw_controller 的主要协调转弯项；未包含 -sin(roll)*pitch_euler_rate_setpoint 耦合项。
    coordinated_yaw_rate_approx = (
        np.cos(roll_rad)
        * np.cos(pitch_rad)
        * (
            np.tan(constrained_roll_rad)
            * np.cos(pitch_rad)
            * GRAVITY_M_S2
            / speed_used_m_s
        )
    )

    inference_valid = bool(
        abs(yaw_i) < 1e-12
        and abs(yaw_d) < 1e-12
        and abs(yaw_roll_ff) < 1e-12
        and abs(trim_yaw) < 1e-12
        and abs(yaw_p + yaw_ff) > 1e-12
        and np.nanmax(np.abs(hydro_yaw_torque)) < yaw_torque_limit
    )

    if inference_valid:
        # 由 N=P*(r_sp-r)+FF*r_sp 反解实际 hydro yaw-rate 目标；本次 I/D/trim/roll-FF 均为零。
        inferred_hydro_yaw_rate = (
            hydro_yaw_torque + yaw_p * actual_yaw_rate
        ) / (yaw_p + yaw_ff)
    else:
        inferred_hydro_yaw_rate = np.full(attitude_timestamp_us.shape, np.nan)

    finite_motor = np.isfinite(motors["control[0]"]) & np.isfinite(motors["control[1]"])
    active_motor_timestamp_us = motors.loc[finite_motor, "timestamp"].to_numpy(dtype=float)
    motor0 = motors.loc[finite_motor, "control[0]"].to_numpy(dtype=float)
    motor1 = motors.loc[finite_motor, "control[1]"].to_numpy(dtype=float)
    max_thrust_n = float(parameters["HY_MAX_THRUST"])
    yaw_arm_0_m = float(parameters["HY_VXRT0_YAW_R"])
    yaw_arm_1_m = float(parameters["HY_VXRT1_YAW_R"])
    # HY_RT0_IDX=2、HY_RT1_IDX=1 时，control[1] 是 side0，control[0] 是 side1。
    motor_yaw_equivalent_nm = (
        -yaw_arm_0_m * max_thrust_n * motor1
        - yaw_arm_1_m * max_thrust_n * motor0
    )
    hydro_yaw_at_motor = interpolate_column(
        active_motor_timestamp_us,
        hydro_torque,
        "xyz[2]",
    )
    standard_yaw_at_motor = interpolate_column(
        active_motor_timestamp_us,
        standard_torque,
        "xyz[2]",
    )
    pwm_motor0_us = interpolate_column(
        active_motor_timestamp_us,
        actuator_outputs,
        "output[3]",
    )
    pwm_motor1_us = interpolate_column(
        active_motor_timestamp_us,
        actuator_outputs,
        "output[4]",
    )
    motor_command_difference = motor0 - motor1
    pwm_difference_us = pwm_motor0_us - pwm_motor1_us

    manual_roll_turn_mask = manual["roll"].to_numpy(dtype=float) > 0.01
    turn_start_us = float(manual.loc[manual_roll_turn_mask, "timestamp"].min())
    attitude_turn_mask = attitude_timestamp_us >= turn_start_us
    motor_turn_mask = active_motor_timestamp_us >= turn_start_us
    motor_active_start_us = float(active_motor_timestamp_us.min())
    attitude_active_mask = attitude_timestamp_us >= motor_active_start_us

    valid_attitude_quaternion = (
        np.isfinite(yaw_rad)
        & (attitude_quaternion_norm > 0.9)
        & (attitude_quaternion_norm < 1.1)
    )
    valid_mocap_quaternion = (
        np.isfinite(mocap_yaw_rad)
        & (mocap_quaternion_norm > 0.9)
        & (mocap_quaternion_norm < 1.1)
    )

    rc4_trim_us = float(parameters["RC4_TRIM"])
    rc4_deadzone_us = float(parameters["RC4_DZ"])
    rc4_min_us = float(input_rc["values[3]"].min())
    rc4_max_us = float(input_rc["values[3]"].max())
    rc4_offset_max_us = max(abs(rc4_min_us - rc4_trim_us), abs(rc4_max_us - rc4_trim_us))

    model_compare_mask = (
        attitude_turn_mask
        & np.isfinite(coordinated_yaw_rate_approx)
        & np.isfinite(inferred_hydro_yaw_rate)
    )
    allocation_compare_mask = (
        motor_turn_mask
        & np.isfinite(hydro_yaw_at_motor)
        & np.isfinite(motor_yaw_equivalent_nm)
    )
    pwm_compare_mask = (
        np.isfinite(motor_command_difference)
        & np.isfinite(pwm_difference_us)
    )
    pwm_slope_us_per_unit = float(
        np.polyfit(
            motor_command_difference[pwm_compare_mask],
            pwm_difference_us[pwm_compare_mask],
            1,
        )[0]
    )

    metrics: dict[str, Any] = {
        "source_log": "log_161_2026-7-30-22-55-46",
        "duration_s": round_value(
            (max(float(frame["timestamp"].max()) for frame in topic_frames) - time_origin_us) / 1e6
        ),
        "nav_state_values": sorted(int(value) for value in vehicle_status["nav_state"].unique()),
        "armed_fraction": round_value(float(actuator_armed["armed"].mean())),
        "manual_yaw_min": round_value(float(manual["yaw"].min())),
        "manual_yaw_max": round_value(float(manual["yaw"].max())),
        "manual_yaw_zero_fraction": round_value(float((manual["yaw"] == 0.0).mean())),
        "manual_roll_min": round_value(float(manual["roll"].min())),
        "manual_roll_max": round_value(float(manual["roll"].max())),
        "rc_map_roll": int(parameters["RC_MAP_ROLL"]),
        "rc_map_yaw": int(parameters["RC_MAP_YAW"]),
        "rc1_min_us": round_value(float(input_rc["values[0]"].min())),
        "rc1_max_us": round_value(float(input_rc["values[0]"].max())),
        "rc4_min_us": round_value(rc4_min_us),
        "rc4_max_us": round_value(rc4_max_us),
        "rc4_trim_us": round_value(rc4_trim_us),
        "rc4_deadzone_us": round_value(rc4_deadzone_us),
        "rc4_max_offset_us": round_value(rc4_offset_max_us),
        "rc4_inside_deadzone": bool(rc4_offset_max_us <= rc4_deadzone_us),
        "vehicle_yaw_change_deg": round_value(
            math.degrees(yaw_rad[valid_attitude_quaternion][-1] - yaw_rad[valid_attitude_quaternion][0])
        ),
        "mocap_yaw_change_deg": round_value(
            math.degrees(mocap_yaw_rad[valid_mocap_quaternion][-1] - mocap_yaw_rad[valid_mocap_quaternion][0])
        ),
        "active_mean_yaw_rate_rad_s": round_value(float(np.nanmean(actual_yaw_rate[attitude_active_mask]))),
        "active_positive_yaw_rate_fraction": round_value(
            float(np.nanmean(actual_yaw_rate[attitude_active_mask] > 0.0))
        ),
        "turn_mean_manual_roll": round_value(float(np.nanmean(manual_roll[attitude_turn_mask]))),
        "turn_mean_actual_roll_deg": round_value(
            float(np.degrees(np.nanmean(roll_rad[attitude_turn_mask])))
        ),
        "turn_mean_coord_yaw_rate_approx_rad_s": round_value(
            float(np.nanmean(coordinated_yaw_rate_approx[model_compare_mask]))
        ),
        "turn_mean_inferred_hydro_yaw_rate_rad_s": round_value(
            float(np.nanmean(inferred_hydro_yaw_rate[model_compare_mask]))
        ),
        "coord_vs_inferred_yaw_rate_correlation": round_value(
            pearson_correlation(
                coordinated_yaw_rate_approx[model_compare_mask],
                inferred_hydro_yaw_rate[model_compare_mask],
            )
        ),
        "coord_vs_inferred_yaw_rate_mae_rad_s": round_value(
            float(
                np.mean(
                    np.abs(
                        coordinated_yaw_rate_approx[model_compare_mask]
                        - inferred_hydro_yaw_rate[model_compare_mask]
                    )
                )
            )
        ),
        "turn_mean_hydro_yaw_torque_nm": round_value(
            float(np.nanmean(hydro_yaw_at_motor[allocation_compare_mask]))
        ),
        "turn_mean_motor_yaw_equivalent_nm": round_value(
            float(np.nanmean(motor_yaw_equivalent_nm[allocation_compare_mask]))
        ),
        "turn_mean_standard_yaw_torque_nm": round_value(
            float(np.nanmean(standard_yaw_at_motor[motor_turn_mask]))
        ),
        "allocation_correlation": round_value(
            pearson_correlation(
                hydro_yaw_at_motor[allocation_compare_mask],
                motor_yaw_equivalent_nm[allocation_compare_mask],
            )
        ),
        "allocation_mae_nm": round_value(
            float(
                np.mean(
                    np.abs(
                        hydro_yaw_at_motor[allocation_compare_mask]
                        - motor_yaw_equivalent_nm[allocation_compare_mask]
                    )
                )
            )
        ),
        "pwm_chain_correlation": round_value(
            pearson_correlation(
                motor_command_difference[pwm_compare_mask],
                pwm_difference_us[pwm_compare_mask],
            )
        ),
        "pwm_slope_us_per_normalized_unit": round_value(pwm_slope_us_per_unit),
        "hydro_allocate_mode": int(parameters["HY_ALLOCATE_MODE"]),
        "hydro_rt0_idx": int(parameters["HY_RT0_IDX"]),
        "hydro_rt1_idx": int(parameters["HY_RT1_IDX"]),
        "hydro_max_thrust_n": round_value(max_thrust_n),
        "hydro_yaw_arm_0_m": round_value(yaw_arm_0_m),
        "hydro_yaw_arm_1_m": round_value(yaw_arm_1_m),
        "speed_used_min_m_s": round_value(float(np.nanmin(speed_used_m_s))),
        "speed_used_max_m_s": round_value(float(np.nanmax(speed_used_m_s))),
        "yaw_rate_inference_valid": inference_valid,
        "hydro_yaw_rate_topic_logged": False,
        "hydro_attitude_setpoint_topic_logged": False,
        "hydro_motors_topic_logged": False,
    }

    rc_rows: list[dict[str, Any]] = []

    for _, row in input_rc.iterrows():
        time_s = (float(row["timestamp"]) - time_origin_us) / 1e6
        rc_rows.extend(
            [
                {
                    "time_s": time_s,
                    "series": "RC1（PX4映射为roll）",
                    "pwm_us": float(row["values[0]"]),
                    "mapped_axis": "roll",
                    "channel": 1,
                },
                {
                    "time_s": time_s,
                    "series": "RC4（PX4映射为yaw）",
                    "pwm_us": float(row["values[3]"]),
                    "mapped_axis": "yaw",
                    "channel": 4,
                },
            ]
        )

    stick_rows: list[dict[str, Any]] = []

    for _, row in manual.iterrows():
        time_s = (float(row["timestamp"]) - time_origin_us) / 1e6
        stick_rows.extend(
            [
                {
                    "time_s": time_s,
                    "series": "roll杆量",
                    "normalized": float(row["roll"]),
                    "raw_yaw": float(row["yaw"]),
                    "throttle": float(row["throttle"]),
                },
                {
                    "time_s": time_s,
                    "series": "yaw杆量",
                    "normalized": float(row["yaw"]),
                    "raw_yaw": float(row["yaw"]),
                    "throttle": float(row["throttle"]),
                },
            ]
        )

    heading_rows: list[dict[str, Any]] = []
    vehicle_yaw_relative_deg = np.degrees(yaw_rad - yaw_rad[valid_attitude_quaternion][0])

    for timestamp_us, relative_yaw_deg, valid in zip(
        attitude_timestamp_us,
        vehicle_yaw_relative_deg,
        valid_attitude_quaternion,
    ):
        if valid:
            heading_rows.append(
                {
                    "time_s": (timestamp_us - time_origin_us) / 1e6,
                    "series": "vehicle_attitude",
                    "relative_yaw_deg": relative_yaw_deg,
                    "source_frame": "PX4估计姿态",
                }
            )

    mocap_timestamp_us = mocap["timestamp"].to_numpy(dtype=float)
    mocap_yaw_relative_deg = np.degrees(mocap_yaw_rad - mocap_yaw_rad[valid_mocap_quaternion][0])

    for timestamp_us, relative_yaw_deg, valid in zip(
        mocap_timestamp_us,
        mocap_yaw_relative_deg,
        valid_mocap_quaternion,
    ):
        if valid:
            heading_rows.append(
                {
                    "time_s": (timestamp_us - time_origin_us) / 1e6,
                    "series": "vehicle_mocap_odometry",
                    "relative_yaw_deg": relative_yaw_deg,
                    "source_frame": "动捕姿态（仅比较相对变化）",
                }
            )

    yaw_model_rows: list[dict[str, Any]] = []

    for index, timestamp_us in enumerate(attitude_timestamp_us):
        if not model_compare_mask[index]:
            continue

        context = {
            "time_s": (timestamp_us - time_origin_us) / 1e6,
            "manual_roll_normalized": manual_roll[index],
            "actual_roll_deg": math.degrees(roll_rad[index]),
            "speed_used_m_s": speed_used_m_s[index],
            "actual_yaw_rate_rad_s": actual_yaw_rate[index],
            "hydro_yaw_torque_nm": hydro_yaw_torque[index],
        }
        yaw_model_rows.extend(
            [
                {
                    **context,
                    "series": "协调转弯主项估计",
                    "yaw_rate_rad_s": coordinated_yaw_rate_approx[index],
                },
                {
                    **context,
                    "series": "由hydro力矩反解的yaw-rate目标",
                    "yaw_rate_rad_s": inferred_hydro_yaw_rate[index],
                },
            ]
        )

    allocation_frame = pd.DataFrame(
        {
            "time_s": (active_motor_timestamp_us - time_origin_us) / 1e6,
            "hydro_yaw_cmd_nm": hydro_yaw_at_motor,
            "motor_diff_equiv_nm": motor_yaw_equivalent_nm,
            "standard_yaw_cmd_nm": standard_yaw_at_motor,
            "motor0_normalized": motor0,
            "motor1_normalized": motor1,
            "motor_diff_normalized": motor_command_difference,
            "pwm_motor1_us": pwm_motor0_us,
            "pwm_motor2_us": pwm_motor1_us,
            "pwm_diff_us": pwm_difference_us,
            "turn_interval": np.where(motor_turn_mask, "roll>0.01阶段", "此前"),
        }
    )
    allocation_frame = allocation_frame.loc[
        np.isfinite(allocation_frame["hydro_yaw_cmd_nm"])
        & np.isfinite(allocation_frame["motor_diff_equiv_nm"])
    ].reset_index(drop=True)

    evidence_frame = pd.DataFrame(
        [
            {
                "层级": "遥控器输入",
                "直接证据": f"RC4={rc4_min_us:.0f}..{rc4_max_us:.0f} us；yaw杆量=0",
                "判定": "yaw信号未进入manual_control_setpoint",
            },
            {
                "层级": "姿态/yaw-rate生成",
                "直接证据": (
                    f"协调转弯估计与反解目标 r={metrics['coord_vs_inferred_yaw_rate_correlation']:.3f}"
                ),
                "判定": "roll输入触发了正向协调偏航目标",
            },
            {
                "层级": "Hydro控制分配",
                "直接证据": f"期望N与电机差动等效N r={metrics['allocation_correlation']:.4f}",
                "判定": "分配器没有吞掉yaw指令",
            },
            {
                "层级": "PWM输出",
                "直接证据": f"归一化差动与PWM差动 r={metrics['pwm_chain_correlation']:.4f}",
                "判定": "固件输出链把差动送到MAIN 4/5",
            },
            {
                "层级": "机械/电气硬件",
                "直接证据": "日志无推力、电流、转速和舵机温度",
                "判定": "不能完全排除不对称，但不是本次现象的首要解释",
            },
        ]
    )

    datasets = {
        "summary": pd.DataFrame([metrics]),
        "rc_channels": pd.DataFrame(rc_rows),
        "normalized_sticks": pd.DataFrame(stick_rows),
        "relative_heading": pd.DataFrame(heading_rows),
        "yaw_model": pd.DataFrame(yaw_model_rows),
        "allocation": allocation_frame,
        "evidence": evidence_frame,
    }
    return metrics, datasets


def build_artifact(
    metrics: dict[str, Any],
    datasets: dict[str, pd.DataFrame],
    generated_at: str,
) -> dict[str, Any]:
    """
    功能：把诊断结果组织成 Data Analytics 可移植技术报告的 canonical artifact。
    输入参数：metrics 为汇总指标；datasets 为图表数据；generated_at 为 UTC 生成时间。
    输出参数：返回可通过 validate_artifact 的 report 字典。
    用法：artifact = build_artifact(metrics, datasets, generated_at)。
    """
    source_csv = {
        "id": "log161_csv",
        "label": "2026-07-30 log_161 CSV 话题",
        "path": "csv/20260730",
        "query": {
            "engine": "python/pandas",
            "description": "按微秒时间戳对齐遥控器、姿态、Hydro力矩、执行器和PWM话题。",
            "language": "python",
            "executed_at": generated_at,
            "tables_used": [
                "manual_control_setpoint",
                "input_rc",
                "vehicle_attitude",
                "vehicle_mocap_odometry",
                "vehicle_angular_velocity",
                "hydro_velocity",
                "hydro_torque_setpoint",
                "vehicle_torque_setpoint",
                "actuator_motors",
                "actuator_outputs",
            ],
            "filters": [
                "仅使用 log_161_2026-7-30-22-55-46",
                "控制分配比较阶段定义为 manual_control_setpoint.roll > 0.01",
                "排除 NaN 执行器样本和无效四元数样本",
            ],
            "metric_definitions": [
                "相对yaw角=unwrap(yaw)-各姿态源首个有效yaw，单位deg",
                "电机差动等效yaw力矩=-r0*Tmax*control[1]-r1*Tmax*control[0]，单位N*m",
                "Pearson r 使用同一发布时间轴插值后的有限样本",
            ],
        },
    }
    source_model = {
        "id": "log161_model",
        "label": "log_161 CSV 与 ULog 参数快照的代码模型复算",
        "path": "analysis/20260730_yaw_diagnosis/analyze_yaw.py",
        "query": {
            "engine": "python/pyulog/pandas",
            "description": "用本次 ULog 参数和当前 Hydro 控制公式反解 yaw-rate 目标并复算协调转弯项。",
            "language": "python",
            "executed_at": generated_at,
            "tables_used": [
                "20260730/log_161_2026-7-30-22-55-46.ulg.initial_parameters",
                "csv/20260730/log_161_*",
            ],
            "filters": [
                "yaw-rate反解仅在HY_YR_I=HY_YR_D=HY_RLL_TO_YAW_FF=TRIM_YAW=0且力矩未限幅时成立",
                "协调转弯估计省略 -sin(roll)*pitch_euler_rate_setpoint 耦合项",
            ],
            "metric_definitions": [
                "反解yaw-rate目标=(N_cmd+HY_YR_P*r_actual)/(HY_YR_P+HY_YR_FF)",
                "协调转弯主项=cos(roll)*cos(pitch)*tan(constrained_roll)*cos(pitch)*g/speed",
                "speed=clip(sqrt(hydro_velocity.speed_squared),HY_AIRSPD_STALL,HY_AIRSPD_MAX)",
            ],
        },
    }

    manual_yaw_span = metrics["manual_yaw_max"] - metrics["manual_yaw_min"]
    technical_summary = f"""## 技术结论

- **yaw 杆没有进入控制器。** `RC_MAP_YAW=4`，但 RC4 全程只有 **{metrics['rc4_min_us']:.0f}–{metrics['rc4_max_us']:.0f} us**；相对 `RC4_TRIM={metrics['rc4_trim_us']:.0f} us` 的最大偏移只有 **{metrics['rc4_max_offset_us']:.0f} us**，仍在 `RC4_DZ={metrics['rc4_deadzone_us']:.0f} us` 内。因此 34 帧 `manual_control_setpoint.yaw` 全部为 **0**，代码中“加到 yaw-rate”这一项实际加的是 0。
- **单向偏航是上游主动命令，不是分配器自己偏。** 同一时段 RC1 从 **{metrics['rc1_min_us']:.0f}** 变化到 **{metrics['rc1_max_us']:.0f} us**，PX4 把它映射为 roll；归一化 roll 最大 **{metrics['manual_roll_max']:.3f}**。当前协调转弯控制把正 roll 转成正 yaw-rate。roll>0.01 阶段，协调转弯主项均值 **{metrics['turn_mean_coord_yaw_rate_approx_rad_s']:.3f} rad/s**，由实际 Hydro yaw 力矩反解的 yaw-rate 目标均值 **{metrics['turn_mean_inferred_hydro_yaw_rate_rad_s']:.3f} rad/s**，二者相关系数 **{metrics['coord_vs_inferred_yaw_rate_correlation']:.3f}**。
- **分配与 PWM 链路在正确执行这个正 yaw 请求。** Hydro yaw 力矩与左右电机差动等效力矩的相关系数为 **{metrics['allocation_correlation']:.4f}**、平均绝对误差 **{metrics['allocation_mae_nm']:.4f} N·m**；归一化电机差动与 MAIN 4/5 PWM 差动的相关系数为 **{metrics['pwm_chain_correlation']:.4f}**。
- **实际航向确实同向变化。** `vehicle_attitude` 的相对 yaw 增加 **{metrics['vehicle_yaw_change_deg']:.1f}°**，独立的动捕姿态增加 **{metrics['mocap_yaw_change_deg']:.1f}°**。这支持“执行器在响应正 yaw 命令”，不支持“控制分配吞掉 yaw”。

结论排序：**首要问题是遥控器通道/映射层；第二个设计问题是滑行阶段仍启用了固定翼式协调转弯 yaw；控制分配不是根因。** 如果这段日志对应你拨动物理 yaw 杆，那么它最可能被发成了 RC1/roll，而不是 RC4/yaw。"""

    rc_section = f"""## yaw 杆信号在控制器之前就丢失了

下图直接比较原始 RC1 和 RC4。RC4 几乎是一条水平线，且始终在 yaw 通道死区内；RC1 却随操作明显变化。参数快照为 `RC_MAP_ROLL=1`、`RC_MAP_YAW=4`，所以 PX4 把变化解释成 roll，而不是 yaw。

这不能仅凭飞控日志区分“发射机通道顺序错误、发射机 mixer 配置错误、接收机通道映射错误或物理 yaw 摇杆故障”。但它已经排除了姿态控制器和 HydroAllocator 对 yaw 杆量的吞噬：它们收到的 yaw 本来就是 0。"""

    coordinated_section = f"""## 正 roll 通过协调转弯公式生成了持续正 yaw-rate

HydroPositionControl 用 `manual_control_setpoint.roll × HY_POS_R_MAX` 生成 roll 角目标；HydroAttitudeControl 随后按 `tan(roll)·cos(pitch)·g/airspeed` 生成协调转弯 yaw-rate，并再叠加 yaw 杆项。本次速度虽然低于 1 m/s，但分母被 `HY_AIRSPD_STALL=1.0 m/s` 下限夹住，因此协调转弯项没有被关闭。

下图把协调转弯主项与由 `hydro_torque_setpoint.xyz[2]` 反解的实际 Hydro yaw-rate 目标放在一起。两者在 roll>0.01 阶段的相关系数为 **{metrics['coord_vs_inferred_yaw_rate_correlation']:.3f}**，平均绝对差 **{metrics['coord_vs_inferred_yaw_rate_mae_rad_s']:.3f} rad/s**。这说明单向 yaw 目标主要来自协调转弯，而不是硬件随机偏置。"""

    heading_section = f"""## 两套姿态源都记录到同向航向变化

下图只比较各自首帧后的相对 yaw，以消除 PX4 姿态系和动捕坐标系的固定零位差。两套独立姿态源都显示正向转动；差值来自采样窗口、坐标变换和首帧有效性，不影响方向判断。"""

    allocation_section = f"""## Hydro 分配器把正 yaw 力矩转换成了正确方向的电机差动

本次 `HY_ALLOCATE_MODE=1`，`HY_RT0_IDX=2`、`HY_RT1_IDX=1`，左右 yaw 力臂为 ±0.1 m、单电机归一化尺度为 30 N。由这些参数可把 `actuator_motors.control[0]-control[1]` 换算成等效 yaw 力矩。

在 roll>0.01 阶段，Hydro yaw 命令均值 **{metrics['turn_mean_hydro_yaw_torque_nm']:.3f} N·m**，电机差动等效值均值 **{metrics['turn_mean_motor_yaw_equivalent_nm']:.3f} N·m**，而标准 PX4 `vehicle_torque_setpoint` 的 yaw 均值仅 **{metrics['turn_mean_standard_yaw_torque_nm']:.3f} N·m**。散点几乎落在 y=x 附近，说明输出差动主要由 Hydro 正 yaw 命令决定。"""

    scope_section = f"""## 数据范围、定义与复算方法

- 数据：`log_161_2026-7-30-22-55-46`，约 **{metrics['duration_s']:.2f} s**，全程已解锁、`nav_state=15`（STAB），ULog 报告无 dropout。
- yaw 输入证据：`input_rc.values[3]`、`manual_control_setpoint.yaw` 和本次 `RC_MAP_*`/校准参数。
- 实际转动证据：`vehicle_attitude`、`vehicle_mocap_odometry`、`vehicle_angular_velocity.xyz[2]`。
- 控制输出证据：`hydro_torque_setpoint.xyz[2]`、合并后的 `actuator_motors.control[0:2]` 和 `actuator_outputs.output[3:5]`。
- yaw-rate 目标未直接记录。由于本次 `HY_YR_I=HY_YR_D=HY_RLL_TO_YAW_FF=TRIM_YAW=0` 且未触及 ±5 N·m 限幅，使用 `r_sp=(N_cmd+P·r)/(P+FF)` 反解。
- 协调转弯复算保留主要项，但省略 `-sin(roll)·pitch_euler_rate_setpoint` 耦合项；因此这里只把高相关性作为机制验证，不把两条曲线的逐点差异解释为硬件误差。"""

    limitations_section = """## 限制、硬件边界与稳健性

- CSV 没有记录 `hydro_rates_setpoint`、`hydro_attitude_setpoint` 和分配器原始 `hydro_motors`，所以报告对 yaw-rate 目标和 Hydro 独立电机输出使用了代码公式反解；结论由原始 RC、最终电机/PWM以及两套姿态源交叉验证。
- `actuator_outputs` 证明飞控驱动命令已到 PWM 层，但不测量电机转速、螺旋桨推力、电流或机械安装。左右推进器推力不一致、旋向/桨型错误、ESC 校准差或结构阻力仍需台架检查。
- 日志没有“操作者开始拨 yaw 杆”的人工事件标记。只有在你确认 RC1 变化阶段确实拨的是物理 yaw 杆时，才能把“通道顺序错位”从高概率提升为直接确认。
- 当前现象不需要硬件故障就能解释：上游已经生成正 yaw 目标，分配/PWM和实际航向都沿该方向变化。"""

    recommendations_section = """## 修复和复测顺序

1. **先修遥控通道，不要先改 allocator 或加大 yaw 增益。** 在 QGC Radio 页面或 PX4 shell 同时观察 `listener input_rc` 与 `listener manual_control_setpoint`。物理 yaw 杆必须让 `values[3]` 跨越约 1000–2000 us，并让 `manual_control_setpoint.yaw` 覆盖接近 -1..1。
2. **若物理 yaw 杆实际改变 RC1，优先修发射机通道顺序或重新做 Radio Calibration。** 也可调整 `RC_MAP_ROLL/RC_MAP_YAW`，但必须确认真实的物理 roll 通道后成对修改；不能让 roll 和 yaw 都映射到同一个 RC 通道。
3. **明确滑行模式是否需要协调转弯。** 如果滑行时 yaw 应只由 yaw 杆控制，应在代码中按模式/有效速度关闭协调转弯项，而不是靠提高 `HY_AIRSPD_STALL` 或调小 allocator 力臂来掩盖。
4. **复测日志补齐自定义 topics。** 加入 `hydro_attitude_setpoint`、`hydro_rates_setpoint` 和 `hydro_motors`，即可直接看到每一层，无需反解。
5. **最后做硬件台架检查。** 修好输入后，用小油门分别给正/负 yaw，确认两侧电机方向、PWM、转速/电流和推力差都对称，再下水。"""

    questions_section = """## 仍需确认

- 这段日志中 RC1 从约 1493 增至 1549 us 的动作，是否就是你认为的“拨 yaw 杆”？如果是，通道错位已直接确认。
- 你的滑行控制意图是“roll 杆造成倾斜并自动协调偏航”，还是“滑行时 roll 与 yaw 完全解耦”？当前代码实现的是前者。
- 修好映射后，正/负 yaw 指令能否在空载台架上产生方向相反且近似对称的 PWM、转速和电流？这一步才能最终排除硬件不对称。"""

    source_objects = [source_csv, source_model]
    artifact = {
        "surface": "report",
        "manifest": {
            "version": 1,
            "surface": "report",
            "title": "2026-07-30 滑行单向偏航与 yaw 杆失效诊断",
            "description": "基于 log_161 的遥控输入、协调转弯、Hydro控制分配和PWM输出链诊断。",
            "generatedAt": generated_at,
            "cards": [
                {
                    "id": "yaw_input_span",
                    "description": "34帧 manual_control_setpoint 中 yaw 的最大值减最小值，归一化量纲。",
                    "dataset": "summary",
                    "sourceId": "log161_csv",
                    "metrics": [
                        {"label": "yaw杆量范围", "field": "manual_yaw_span", "format": "number"},
                    ],
                },
                {
                    "id": "heading_change",
                    "description": "vehicle_attitude 首末有效四元数的展开 yaw 差，单位 deg。",
                    "dataset": "summary",
                    "sourceId": "log161_csv",
                    "metrics": [
                        {"label": "PX4相对yaw变化(°)", "field": "vehicle_yaw_change_deg", "format": "number"},
                    ],
                },
                {
                    "id": "allocation_match",
                    "description": "roll>0.01 阶段 Hydro yaw 命令与电机差动等效yaw力矩的Pearson相关系数。",
                    "dataset": "summary",
                    "sourceId": "log161_model",
                    "metrics": [
                        {"label": "分配链相关系数", "field": "allocation_correlation", "format": "number"},
                    ],
                },
            ],
            "charts": [
                {
                    "id": "rc_channel_chart",
                    "title": "原始 RC1 与 RC4 输入",
                    "subtitle": "RC4始终在yaw死区内；可见变化发生在PX4映射为roll的RC1。",
                    "showDescription": True,
                    "type": "line",
                    "dataset": "rc_channels",
                    "sourceId": "log161_csv",
                    "encodings": {
                        "x": {"field": "time_s", "type": "quantitative", "label": "日志时间", "unit": "s"},
                        "y": {"field": "pwm_us", "type": "quantitative", "label": "RC脉宽", "unit": "us"},
                        "color": {"field": "series", "type": "nominal", "label": "通道"},
                        "tooltip": [
                            {"field": "mapped_axis", "type": "text", "label": "PX4映射轴"},
                            {"field": "channel", "type": "number", "label": "RC通道"},
                        ],
                    },
                    "xAxisTitle": "日志时间 (s)",
                    "yAxisTitle": "RC输入 (us)",
                    "valueFormat": "number",
                    "layout": "full",
                },
                {
                    "id": "yaw_model_chart",
                    "title": "协调转弯 yaw-rate 与反解 Hydro yaw-rate 目标",
                    "subtitle": "roll>0.01阶段；两条曲线同向且高度相关，单位rad/s。",
                    "showDescription": True,
                    "type": "line",
                    "dataset": "yaw_model",
                    "sourceId": "log161_model",
                    "encodings": {
                        "x": {"field": "time_s", "type": "quantitative", "label": "日志时间", "unit": "s"},
                        "y": {
                            "field": "yaw_rate_rad_s",
                            "type": "quantitative",
                            "label": "yaw-rate",
                            "unit": "rad/s",
                        },
                        "color": {"field": "series", "type": "nominal", "label": "目标来源"},
                        "tooltip": [
                            {
                                "field": "manual_roll_normalized",
                                "type": "quantitative",
                                "label": "roll杆量",
                            },
                            {"field": "actual_roll_deg", "type": "quantitative", "label": "实际roll", "unit": "deg"},
                            {"field": "speed_used_m_s", "type": "quantitative", "label": "公式速度", "unit": "m/s"},
                        ],
                    },
                    "xAxisTitle": "日志时间 (s)",
                    "yAxisTitle": "yaw-rate (rad/s)",
                    "valueFormat": "number",
                    "layout": "full",
                },
                {
                    "id": "heading_chart",
                    "title": "PX4姿态与动捕的相对 yaw 变化",
                    "subtitle": "各自首个有效样本归零；两套姿态源均记录到正向转动。",
                    "showDescription": True,
                    "type": "line",
                    "dataset": "relative_heading",
                    "sourceId": "log161_csv",
                    "encodings": {
                        "x": {"field": "time_s", "type": "quantitative", "label": "日志时间", "unit": "s"},
                        "y": {
                            "field": "relative_yaw_deg",
                            "type": "quantitative",
                            "label": "相对yaw",
                            "unit": "deg",
                        },
                        "color": {"field": "series", "type": "nominal", "label": "姿态源"},
                        "tooltip": [
                            {"field": "source_frame", "type": "text", "label": "说明"},
                        ],
                    },
                    "xAxisTitle": "日志时间 (s)",
                    "yAxisTitle": "相对 yaw (deg)",
                    "valueFormat": "number",
                    "layout": "full",
                },
                {
                    "id": "allocation_chart",
                    "title": "Hydro yaw 力矩命令与电机差动等效力矩",
                    "subtitle": "每点为一帧有效actuator_motors；接近y=x表示分配器保持了yaw命令。",
                    "showDescription": True,
                    "type": "scatter",
                    "dataset": "allocation",
                    "sourceId": "log161_model",
                    "encodings": {
                        "x": {
                            "field": "hydro_yaw_cmd_nm",
                            "type": "quantitative",
                            "label": "Hydro yaw命令",
                            "unit": "N·m",
                        },
                        "y": {
                            "field": "motor_diff_equiv_nm",
                            "type": "quantitative",
                            "label": "电机差动等效yaw力矩",
                            "unit": "N·m",
                        },
                        "tooltip": [
                            {"field": "time_s", "type": "quantitative", "label": "日志时间", "unit": "s"},
                            {
                                "field": "standard_yaw_cmd_nm",
                                "type": "quantitative",
                                "label": "标准PX4 yaw命令",
                                "unit": "N·m",
                            },
                            {
                                "field": "pwm_diff_us",
                                "type": "quantitative",
                                "label": "PWM差动",
                                "unit": "us",
                            },
                            {"field": "turn_interval", "type": "text", "label": "阶段"},
                        ],
                    },
                    "xAxisTitle": "Hydro yaw命令 (N·m)",
                    "yAxisTitle": "电机差动等效yaw力矩 (N·m)",
                    "valueFormat": "number",
                    "layout": "full",
                },
            ],
            "tables": [
                {
                    "id": "evidence_table",
                    "title": "控制链分层判定",
                    "subtitle": "从遥控器输入到PWM输出逐层定位；硬件结论保留测量边界。",
                    "showDescription": True,
                    "dataset": "evidence",
                    "sourceId": "log161_model",
                    "defaultSort": {"field": "层级", "direction": "asc"},
                    "density": "spacious",
                    "layout": "full",
                    "columns": [
                        {"field": "层级", "label": "层级", "type": "text"},
                        {"field": "直接证据", "label": "直接证据", "type": "text"},
                        {"field": "判定", "label": "判定", "type": "text"},
                    ],
                }
            ],
            "sources": source_objects,
            "blocks": [
                {
                    "id": "title",
                    "type": "markdown",
                    "body": "# 2026-07-30 滑行单向偏航与 yaw 杆失效诊断",
                },
                {
                    "id": "technical_summary",
                    "type": "markdown",
                    "body": technical_summary,
                },
                {
                    "id": "summary_metrics",
                    "type": "metric-strip",
                    "cardIds": ["yaw_input_span", "heading_change", "allocation_match"],
                },
                {
                    "id": "rc_finding",
                    "type": "markdown",
                    "body": rc_section,
                },
                {
                    "id": "rc_chart_block",
                    "type": "chart",
                    "chartId": "rc_channel_chart",
                    "layout": "full",
                },
                {
                    "id": "coordinated_finding",
                    "type": "markdown",
                    "body": coordinated_section,
                },
                {
                    "id": "yaw_model_chart_block",
                    "type": "chart",
                    "chartId": "yaw_model_chart",
                    "layout": "full",
                },
                {
                    "id": "heading_finding",
                    "type": "markdown",
                    "body": heading_section,
                },
                {
                    "id": "heading_chart_block",
                    "type": "chart",
                    "chartId": "heading_chart",
                    "layout": "full",
                },
                {
                    "id": "allocation_finding",
                    "type": "markdown",
                    "body": allocation_section,
                },
                {
                    "id": "allocation_chart_block",
                    "type": "chart",
                    "chartId": "allocation_chart",
                    "layout": "full",
                },
                {
                    "id": "evidence_table_block",
                    "type": "table",
                    "tableId": "evidence_table",
                    "layout": "full",
                },
                {
                    "id": "scope",
                    "type": "markdown",
                    "body": scope_section,
                },
                {
                    "id": "limitations",
                    "type": "markdown",
                    "body": limitations_section,
                },
                {
                    "id": "recommendations",
                    "type": "markdown",
                    "body": recommendations_section,
                },
                {
                    "id": "questions",
                    "type": "markdown",
                    "body": questions_section,
                },
            ],
        },
        "snapshot": {
            "version": 1,
            "generatedAt": generated_at,
            "status": "ready",
            "datasets": {
                "summary": [
                    {
                        **metrics,
                        "manual_yaw_span": round_value(manual_yaw_span),
                    }
                ],
                **{
                    dataset_name: records_from_frame(dataset_frame)
                    for dataset_name, dataset_frame in datasets.items()
                    if dataset_name != "summary"
                },
            },
        },
        "sources": source_objects,
        "package_info": {
            "analysis": "20260730_yaw_diagnosis",
            "sourceLog": metrics["source_log"],
        },
    }
    return artifact


def generate_static_figure(
    metrics: dict[str, Any],
    datasets: dict[str, pd.DataFrame],
    output_path: Path,
) -> None:
    """
    功能：把四层关键证据绘制为一个可独立审查的 2×2 静态图。
    输入参数：metrics 为汇总指标；datasets 为图表数据；output_path 为 PNG 输出路径。
    输出参数：无；函数写出 PNG 文件。
    用法：generate_static_figure(metrics, datasets, output_dir / "yaw_diagnosis_charts.png")。
    """
    plt.rcParams["font.family"] = "DejaVu Sans"

    plt.rcParams.update(
        {
            "axes.edgecolor": "#374151",
            "axes.labelcolor": "#24292F",
            "figure.facecolor": "#FAFAF8",
            "axes.facecolor": "#FFFFFF",
            "grid.color": "#D8DCE2",
            "grid.linewidth": 0.7,
            "text.color": "#24292F",
            "xtick.color": "#4B5563",
            "ytick.color": "#4B5563",
        }
    )
    blue = "#3566A8"
    orange = "#D9822B"
    charcoal = "#374151"

    figure, axes = plt.subplots(2, 2, figsize=(16, 10.5))
    figure.suptitle("2026-07-30 Taxi Yaw Control-Chain Diagnosis", fontsize=20, fontweight="bold", y=0.985)
    figure.text(
        0.5,
        0.951,
        "log_161: RC input -> coordinated-turn target -> Hydro allocation -> measured heading",
        ha="center",
        fontsize=11,
        color="#4B5563",
    )

    rc_axis = axes[0, 0]
    rc_data = datasets["rc_channels"]

    for series, label, color, style in [
        ("RC1（PX4映射为roll）", "RC1 (mapped to roll)", orange, "-"),
        ("RC4（PX4映射为yaw）", "RC4 (mapped to yaw)", blue, "--"),
    ]:
        subset = rc_data.loc[rc_data["series"] == series]
        rc_axis.plot(
            subset["time_s"].to_numpy(dtype=float),
            subset["pwm_us"].to_numpy(dtype=float),
            label=label,
            color=color,
            linestyle=style,
            marker="o",
            markersize=4,
            linewidth=2.0,
        )

    rc_axis.axhspan(
        metrics["rc4_trim_us"] - metrics["rc4_deadzone_us"],
        metrics["rc4_trim_us"] + metrics["rc4_deadzone_us"],
        color=blue,
        alpha=0.09,
        label="RC4 yaw dead zone",
    )
    rc_axis.axhline(metrics["rc4_trim_us"], color=charcoal, linewidth=1.0, linestyle=":")
    rc_axis.set_title("A. Raw RC1 and RC4 input", loc="left", fontweight="bold")
    rc_axis.set_xlabel("Log time (s)")
    rc_axis.set_ylabel("RC pulse width (us)")
    rc_axis.grid(True, alpha=0.8)
    rc_axis.legend(frameon=False, fontsize=9, loc="upper left")

    heading_axis = axes[0, 1]
    heading_data = datasets["relative_heading"]

    for series, color, style in [
        ("vehicle_attitude", blue, "-"),
        ("vehicle_mocap_odometry", orange, "--"),
    ]:
        subset = heading_data.loc[heading_data["series"] == series]
        heading_axis.plot(
            subset["time_s"].to_numpy(dtype=float),
            subset["relative_yaw_deg"].to_numpy(dtype=float),
            label=series,
            color=color,
            linestyle=style,
            linewidth=2.1,
        )

    heading_axis.axhline(0.0, color=charcoal, linewidth=0.9)
    heading_axis.set_title("B. Relative yaw from two attitude sources", loc="left", fontweight="bold")
    heading_axis.set_xlabel("Log time (s)")
    heading_axis.set_ylabel("Relative yaw (deg)")
    heading_axis.grid(True, alpha=0.8)
    heading_axis.legend(frameon=False, fontsize=9, loc="upper left")
    heading_axis.text(
        0.98,
        0.05,
        (
            f"PX4: +{metrics['vehicle_yaw_change_deg']:.1f}°\n"
            f"Mocap: +{metrics['mocap_yaw_change_deg']:.1f}°"
        ),
        transform=heading_axis.transAxes,
        ha="right",
        va="bottom",
        fontsize=10,
        bbox={"facecolor": "white", "edgecolor": "#D8DCE2", "alpha": 0.9},
    )

    model_axis = axes[1, 0]
    model_data = datasets["yaw_model"]

    for series, label, color, style in [
        ("协调转弯主项估计", "Coordinated-turn main term", orange, "--"),
        ("由hydro力矩反解的yaw-rate目标", "Yaw-rate target inferred from Hydro torque", blue, "-"),
    ]:
        subset = model_data.loc[model_data["series"] == series]
        model_axis.plot(
            subset["time_s"].to_numpy(dtype=float),
            subset["yaw_rate_rad_s"].to_numpy(dtype=float),
            label=label,
            color=color,
            linestyle=style,
            linewidth=2.0,
        )

    model_axis.axhline(0.0, color=charcoal, linewidth=0.9)
    model_axis.set_title("C. Coordinated-turn term vs Hydro yaw-rate target", loc="left", fontweight="bold")
    model_axis.set_xlabel("Log time (s)")
    model_axis.set_ylabel("yaw-rate (rad/s)")
    model_axis.grid(True, alpha=0.8)
    model_axis.legend(frameon=False, fontsize=9, loc="upper left")
    model_axis.text(
        0.98,
        0.05,
        (
            f"r={metrics['coord_vs_inferred_yaw_rate_correlation']:.3f}\n"
            f"MAE={metrics['coord_vs_inferred_yaw_rate_mae_rad_s']:.3f} rad/s"
        ),
        transform=model_axis.transAxes,
        ha="right",
        va="bottom",
        fontsize=10,
        bbox={"facecolor": "white", "edgecolor": "#D8DCE2", "alpha": 0.9},
    )

    allocation_axis = axes[1, 1]
    allocation_data = datasets["allocation"]
    before_turn = allocation_data["turn_interval"] == "此前"
    during_turn = allocation_data["turn_interval"] == "roll>0.01阶段"
    allocation_axis.scatter(
        allocation_data.loc[before_turn, "hydro_yaw_cmd_nm"].to_numpy(dtype=float),
        allocation_data.loc[before_turn, "motor_diff_equiv_nm"].to_numpy(dtype=float),
        label="roll <= 0.01",
        facecolors="none",
        edgecolors=charcoal,
        s=42,
        linewidths=1.2,
    )
    allocation_axis.scatter(
        allocation_data.loc[during_turn, "hydro_yaw_cmd_nm"].to_numpy(dtype=float),
        allocation_data.loc[during_turn, "motor_diff_equiv_nm"].to_numpy(dtype=float),
        label="roll > 0.01",
        color=blue,
        s=42,
        alpha=0.85,
    )
    compared_values = np.concatenate(
        [
            allocation_data["hydro_yaw_cmd_nm"].to_numpy(dtype=float),
            allocation_data["motor_diff_equiv_nm"].to_numpy(dtype=float),
        ]
    )
    diagonal_min = float(np.nanmin(compared_values))
    diagonal_max = float(np.nanmax(compared_values))
    diagonal_padding = max((diagonal_max - diagonal_min) * 0.08, 0.01)
    diagonal_min -= diagonal_padding
    diagonal_max += diagonal_padding
    allocation_axis.plot(
        [diagonal_min, diagonal_max],
        [diagonal_min, diagonal_max],
        color=orange,
        linestyle="--",
        linewidth=1.6,
        label="Ideal y=x",
    )
    allocation_axis.set_xlim(diagonal_min, diagonal_max)
    allocation_axis.set_ylim(diagonal_min, diagonal_max)
    allocation_axis.set_title("D. Hydro yaw command vs motor-difference equivalent", loc="left", fontweight="bold")
    allocation_axis.set_xlabel("Hydro yaw command (N·m)")
    allocation_axis.set_ylabel("Motor-difference equivalent yaw moment (N·m)")
    allocation_axis.grid(True, alpha=0.8)
    allocation_axis.legend(frameon=False, fontsize=9, loc="upper left")
    allocation_axis.text(
        0.98,
        0.05,
        (
            f"turn r={metrics['allocation_correlation']:.4f}\n"
            f"PWM chain r={metrics['pwm_chain_correlation']:.4f}"
        ),
        transform=allocation_axis.transAxes,
        ha="right",
        va="bottom",
        fontsize=10,
        bbox={"facecolor": "white", "edgecolor": "#D8DCE2", "alpha": 0.9},
    )

    figure.text(
        0.01,
        0.012,
        (
            "Source: csv/20260730/log_161_*; parameters: 20260730/log_161_*.ulg. "
            "Panel C infers the yaw-rate target from the controller equation; "
            "Panel D uses the logged +/-0.1 m yaw arms and 30 N motor scale."
        ),
        ha="left",
        fontsize=9,
        color="#4B5563",
    )
    figure.tight_layout(rect=(0.015, 0.04, 0.985, 0.93), h_pad=2.5, w_pad=2.0)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output_path, dpi=180, bbox_inches="tight", facecolor=figure.get_facecolor())
    plt.close(figure)


def write_markdown_report(metrics: dict[str, Any], output_path: Path) -> None:
    """
    功能：写出不依赖浏览器运行时的中文技术诊断摘要，并嵌入静态图链接。
    输入参数：metrics 为汇总指标；output_path 为 Markdown 输出路径。
    输出参数：无；函数写出 diagnosis.md。
    用法：write_markdown_report(metrics, output_dir / "diagnosis.md")。
    """
    body = f"""# 2026-07-30 滑行单向偏航与 yaw 杆失效诊断

![yaw控制链诊断图](yaw_diagnosis_charts.png)

## 结论

这不是控制分配丢失 yaw，也没有证据表明硬件是首要原因。首要问题发生在遥控输入层：

- `RC_MAP_YAW=4`，但 RC4 只有 {metrics['rc4_min_us']:.0f}–{metrics['rc4_max_us']:.0f} us，相对 `RC4_TRIM={metrics['rc4_trim_us']:.0f} us` 的最大偏移为 {metrics['rc4_max_offset_us']:.0f} us，仍在 `RC4_DZ={metrics['rc4_deadzone_us']:.0f} us` 内。
- 34 帧 `manual_control_setpoint.yaw` 全部为 0，所以代码叠加到 yaw-rate 上的手动项也是 0。
- 同期 RC1 从 {metrics['rc1_min_us']:.0f} 变到 {metrics['rc1_max_us']:.0f} us，并被 PX4 映射成 roll。若这正是你拨物理 yaw 杆的时段，则发射机/接收机通道顺序与 PX4 映射错位。
- 正 roll 触发固定翼式协调转弯 yaw。协调转弯主项与反解的 Hydro yaw-rate 目标相关系数为 {metrics['coord_vs_inferred_yaw_rate_correlation']:.3f}。
- Hydro yaw 力矩与电机差动等效力矩相关系数为 {metrics['allocation_correlation']:.4f}；归一化电机差动与 MAIN 4/5 PWM 差动相关系数为 {metrics['pwm_chain_correlation']:.4f}。分配和 PWM 链路在执行上游正 yaw 命令。
- 实际相对 yaw：`vehicle_attitude` +{metrics['vehicle_yaw_change_deg']:.1f}°，动捕 +{metrics['mocap_yaw_change_deg']:.1f}°。

## 修复顺序

1. 在 QGC Radio 或 shell 中确认物理 yaw 杆究竟改变 `input_rc.values[]` 的哪个通道；它应让 `values[3]` 跨越大部分 1000–2000 us，并让 `manual_control_setpoint.yaw` 接近 -1..1。
2. 如果物理 yaw 杆改变 RC1，修正发射机通道顺序或成对修改 `RC_MAP_ROLL/RC_MAP_YAW`；不要把两轴映射到同一通道。
3. 如果滑行时 yaw 应仅由 yaw 杆控制，按模式或有效速度关闭协调转弯项；不要通过修改 allocator 力臂或加大 yaw 增益掩盖输入错误。
4. 复测时记录 `hydro_attitude_setpoint`、`hydro_rates_setpoint`、`hydro_motors`。
5. 输入修好后再台架检查左右电机方向、PWM、转速、电流和推力对称性。

## 数据边界

分析窗口约 {metrics['duration_s']:.2f} s，全程 STAB、已解锁，ULog 无 dropout。CSV 未记录自定义 yaw-rate 目标和 Hydro 独立电机话题，因此两者按当前代码和本次参数反解；机械推力、电流与转速没有测量，不能完全排除硬件不对称。
"""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(body, encoding="utf-8")


def write_json(path: Path, payload: dict[str, Any]) -> None:
    """
    功能：以 UTF-8 和可审查缩进格式写出 JSON。
    输入参数：path 为输出路径；payload 为待序列化字典。
    输出参数：无；函数创建父目录并写入文件。
    用法：write_json(output_dir / "metrics.json", metrics)。
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )


def main() -> None:
    """
    功能：执行完整诊断并生成指标、artifact、静态图和Markdown摘要。
    输入参数：无；路径按仓库根目录相对位置解析。
    输出参数：无；在 analysis/20260730_yaw_diagnosis 下生成文件并打印摘要。
    用法：在仓库根目录运行 `python3 analysis/20260730_yaw_diagnosis/analyze_yaw.py`。
    """
    repository_root = Path(__file__).resolve().parents[2]
    csv_dir = repository_root / "csv" / "20260730"
    ulg_path = repository_root / "20260730" / "log_161_2026-7-30-22-55-46.ulg"
    output_dir = Path(__file__).resolve().parent
    generated_at = datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")

    metrics, datasets = build_analysis(csv_dir, ulg_path)
    artifact = build_artifact(metrics, datasets, generated_at)
    write_json(output_dir / "metrics.json", metrics)
    write_json(output_dir / "artifact.json", artifact)
    generate_static_figure(metrics, datasets, output_dir / "yaw_diagnosis_charts.png")
    write_markdown_report(metrics, output_dir / "diagnosis.md")
    print(
        json.dumps(
            {
                "metrics": str(output_dir / "metrics.json"),
                "artifact": str(output_dir / "artifact.json"),
                "chart": str(output_dir / "yaw_diagnosis_charts.png"),
                "diagnosis": str(output_dir / "diagnosis.md"),
                "manual_yaw_range": [metrics["manual_yaw_min"], metrics["manual_yaw_max"]],
                "allocation_correlation": metrics["allocation_correlation"],
            },
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
