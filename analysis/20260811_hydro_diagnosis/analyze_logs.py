#!/usr/bin/env python3
"""分析 2026-08-11 两次 Hydro 水面/水下试验日志。"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import pandas as pd
from pyulog import ULog
from scipy.signal import find_peaks
from scipy.spatial.transform import Rotation


LOG_IDS = ("220", "221")
CSV_DIRECTORY = Path("csv/20260811")
ULOG_DIRECTORY = Path("20260811")
OUTPUT_DIRECTORY = Path("analysis/20260811_hydro_diagnosis")


def find_topic_csv(log_id: str, topic: str, instance: int = 0) -> Path:
    """
    功能：按日志编号、uORB 话题名和实例号定位唯一 CSV 文件。
    输入参数：log_id 为日志编号；topic 为话题名；instance 为多实例编号。
    输出参数：返回唯一匹配的 CSV Path；匹配数量异常时抛出异常。
    用法：find_topic_csv("221", "actuator_outputs", 1)。
    """
    matches = sorted(CSV_DIRECTORY.glob(f"log_{log_id}_*_{topic}_{instance}.csv"))

    if len(matches) != 1:
        raise FileNotFoundError(
            f"expected one CSV for log={log_id}, topic={topic}, instance={instance}; got {len(matches)}"
        )

    return matches[0]


def find_ulog(log_id: str) -> Path:
    """
    功能：按日志编号定位唯一 ULog 文件。
    输入参数：log_id 为日志编号。
    输出参数：返回唯一匹配的 ULog Path；匹配数量异常时抛出异常。
    用法：find_ulog("220")。
    """
    matches = sorted(ULOG_DIRECTORY.glob(f"log_{log_id}_*.ulg"))

    if len(matches) != 1:
        raise FileNotFoundError(f"expected one ULog for log={log_id}; got {len(matches)}")

    return matches[0]


def load_topic(log_id: str, topic: str, instance: int = 0) -> pd.DataFrame:
    """
    功能：读取指定日志中的一个 uORB CSV，并按时间戳升序排列。
    输入参数：log_id 为日志编号；topic 为话题名；instance 为多实例编号。
    输出参数：返回至少包含 timestamp 列的 DataFrame。
    用法：manual = load_topic("221", "manual_control_setpoint")。
    """
    frame = pd.read_csv(find_topic_csv(log_id, topic, instance))

    if "timestamp" not in frame.columns:
        raise ValueError(f"{topic} does not contain timestamp")

    return frame.sort_values("timestamp").reset_index(drop=True)


def attach_nearest(
    target: pd.DataFrame,
    source: pd.DataFrame,
    columns: list[str],
    tolerance_us: int,
    direction: str = "nearest",
) -> pd.DataFrame:
    """
    功能：按 PX4 微秒时间戳把异步话题字段对齐到目标表。
    输入参数：target 为目标时间轴；source 为源话题；columns 为源字段；
             tolerance_us 为最大时间误差；direction 为 merge_asof 方向。
    输出参数：返回保留 target 行数并附加源字段的 DataFrame。
    用法：attach_nearest(rate, torque, ["xyz[2]"], 10000)。
    """
    source_view = source[["timestamp", *columns]].sort_values("timestamp")
    return pd.merge_asof(
        target.sort_values("timestamp"),
        source_view,
        on="timestamp",
        direction=direction,
        tolerance=tolerance_us,
    )


def quaternion_euler(frame: pd.DataFrame) -> np.ndarray:
    """
    功能：把 PX4 [w,x,y,z] 四元数转换为 FRD/NED 的 roll、pitch、yaw 欧拉角。
    输入参数：frame 需包含 q[0]..q[3]。
    输出参数：返回 N×3 数组，列顺序为 roll、pitch、展开后的 yaw，单位 rad。
    用法：euler = quaternion_euler(vehicle_attitude)。
    """
    quaternion_xyzw = frame[["q[1]", "q[2]", "q[3]", "q[0]"]].to_numpy(dtype=float)
    quaternion_norm = np.linalg.norm(quaternion_xyzw, axis=1)
    valid = np.isfinite(quaternion_xyzw).all(axis=1) & (quaternion_norm > 0.5)
    euler = np.full((len(frame), 3), np.nan, dtype=float)

    if valid.any():
        euler[valid] = Rotation.from_quat(quaternion_xyzw[valid]).as_euler("xyz")
        euler[valid, 2] = np.unwrap(euler[valid, 2])

    return euler


def reconstruct_controller_depth(log_id: str, parameters: dict[str, Any]) -> pd.DataFrame:
    """
    功能：按当前 HydroPositionControl 坐标变换和杆臂公式复算控制器深度。
    输入参数：log_id 为日志编号；parameters 为同源 ULog 初始参数。
    输出参数：返回 mocap 约 20 Hz 时间轴上的 depth、throttle 和相对时间。
    用法：depth = reconstruct_controller_depth("221", parameters)。
    """
    mocap = load_topic(log_id, "vehicle_mocap_odometry")
    attitude = load_topic(log_id, "vehicle_attitude")
    attitude_euler = quaternion_euler(attitude)
    del attitude_euler  # 这里只需要四元数；显式丢弃避免把欧拉角误用于杆臂旋转。

    merged = pd.merge_asof(
        mocap.sort_values("timestamp"),
        attitude.sort_values("timestamp"),
        on="timestamp",
        direction="backward",
        tolerance=100_000,
        suffixes=("_mocap", "_attitude"),
    )
    quaternion_xyzw = merged[["q[1]_attitude", "q[2]_attitude", "q[3]_attitude", "q[0]_attitude"]].to_numpy(
        dtype=float
    )
    quaternion_norm = np.linalg.norm(quaternion_xyzw, axis=1)
    valid = np.isfinite(quaternion_xyzw).all(axis=1) & (quaternion_norm > 0.5)
    merged = merged.loc[valid].copy()
    rotation_nb = Rotation.from_quat(quaternion_xyzw[valid])

    # 接收位置到真正 NED 的项目约定为 [-z_received,-y_received,-x_received]。
    rigid_position_ned = np.column_stack(
        (
            -merged["position[2]"].to_numpy(dtype=float),
            -merged["position[1]"].to_numpy(dtype=float),
            -merged["position[0]"].to_numpy(dtype=float),
        )
    )
    # r_RI_B 表示从动捕刚体原点指向 IMU 原点、表达在 Body FRD 的杆臂。
    lever_arm_body = np.array(
        [parameters["HY_KF_LEV_X"], parameters["HY_KF_LEV_Y"], parameters["HY_KF_LEV_Z"]],
        dtype=float,
    )
    imu_position_ned = rigid_position_ned + rotation_nb.apply(np.tile(lever_arm_body, (len(merged), 1)))
    result = pd.DataFrame({"timestamp": merged["timestamp"].to_numpy(), "depth": imu_position_ned[:, 2]})
    manual = load_topic(log_id, "manual_control_setpoint")
    result = attach_nearest(result, manual, ["throttle"], 400_000, direction="backward")
    result["time_s"] = (result["timestamp"] - result["timestamp"].iloc[0]) / 1e6
    return result


def profile_topic(log_id: str, topic: str, instance: int = 0) -> dict[str, Any]:
    """
    功能：汇总一个 CSV 话题的行数、时长、有效采样率和时间戳异常。
    输入参数：log_id 为日志编号；topic 为话题名；instance 为多实例编号。
    输出参数：返回可 JSON 序列化的数据质量字典。
    用法：profile_topic("220", "debug_array")。
    """
    timestamp = load_topic(log_id, topic, instance)["timestamp"].to_numpy(dtype=np.int64)
    delta_s = np.diff(timestamp) / 1e6
    duration_s = float((timestamp[-1] - timestamp[0]) / 1e6) if len(timestamp) > 1 else 0.0
    effective_rate_hz = float((len(timestamp) - 1) / duration_s) if duration_s > 0.0 else math.nan
    return {
        "log": f"log_{log_id}",
        "topic": topic,
        "rows": int(len(timestamp)),
        "duration_s": round(duration_s, 6),
        "effective_rate_hz": round(effective_rate_hz, 3),
        "median_interval_s": round(float(np.median(delta_s)), 6) if len(delta_s) else None,
        "non_increasing_timestamps": int((delta_s <= 0.0).sum()),
    }


def estimate_yaw_integral(log_id: str, parameters: dict[str, Any]) -> pd.DataFrame:
    """
    功能：由角速度、目标和力矩反解 Hydro yaw 角速度环的积分输出。
    输入参数：log_id 为日志编号；parameters 为同源 ULog 参数字典。
    输出参数：返回 vehicle_angular_velocity 时间轴上的 r、r_sp、N_cmd、I_est 和 throttle。
    用法：yaw = estimate_yaw_integral("221", parameters)。

    反解只在本次 D=0、roll-to-yaw FF=0、yaw trim=0 且 N_cmd 未触及力矩限幅时成立：
    I_est = N_cmd - P*(r_sp-r) - FF*r_sp。
    """
    angular_velocity = load_topic(log_id, "vehicle_angular_velocity")
    result = angular_velocity[["timestamp", "xyz[2]"]].rename(columns={"xyz[2]": "yaw_rate_rad_s"})
    result = attach_nearest(
        result,
        load_topic(log_id, "hydro_rates_setpoint"),
        ["yaw"],
        30_000,
    ).rename(columns={"yaw": "yaw_rate_sp_rad_s"})
    result = attach_nearest(
        result,
        load_topic(log_id, "hydro_torque_setpoint"),
        ["xyz[2]"],
        10_000,
    ).rename(columns={"xyz[2]": "yaw_torque_nm"})
    result = attach_nearest(
        result,
        load_topic(log_id, "manual_control_setpoint"),
        ["throttle"],
        400_000,
        direction="backward",
    )
    yaw_error = result["yaw_rate_sp_rad_s"] - result["yaw_rate_rad_s"]
    result["yaw_integral_est_nm"] = (
        result["yaw_torque_nm"]
        - float(parameters["HY_YR_P"]) * yaw_error
        - float(parameters["HY_YR_FF"]) * result["yaw_rate_sp_rad_s"]
    )
    result["controller_opposes_rotation"] = result["yaw_torque_nm"] * result["yaw_rate_rad_s"] < 0.0
    result["time_s"] = (result["timestamp"] - result["timestamp"].iloc[0]) / 1e6
    return result


def longest_equal_pwm_interval(log_id: str) -> tuple[dict[str, Any], pd.DataFrame]:
    """
    功能：找出两推进器已转动且 MAIN4/MAIN5 PWM 基本相等的最长连续区间。
    输入参数：log_id 为日志编号。
    输出参数：返回区间指标和该区间逐点表；找不到时返回空结果。
    用法：metrics, rows = longest_equal_pwm_interval("220")。
    """
    outputs = load_topic(log_id, "actuator_outputs", 1)[["timestamp", "output[3]", "output[4]"]]
    outputs = attach_nearest(
        outputs,
        load_topic(log_id, "manual_control_setpoint"),
        ["throttle"],
        400_000,
        direction="backward",
    )
    outputs = attach_nearest(
        outputs,
        load_topic(log_id, "vehicle_angular_velocity"),
        ["xyz[2]"],
        30_000,
    ).rename(columns={"xyz[2]": "yaw_rate_rad_s"})
    attitude = load_topic(log_id, "vehicle_attitude")
    attitude_euler = quaternion_euler(attitude)
    attitude_yaw = pd.DataFrame(
        {"timestamp": attitude["timestamp"], "yaw_deg": np.rad2deg(attitude_euler[:, 2])}
    )
    outputs = attach_nearest(outputs, attitude_yaw, ["yaw_deg"], 30_000)
    outputs["pwm_difference_us"] = outputs["output[3]"] - outputs["output[4]"]
    outputs["time_s"] = (outputs["timestamp"] - outputs["timestamp"].iloc[0]) / 1e6

    equal_mask = (
        (outputs["output[3]"] > 1050.0)
        & (outputs["output[4]"] > 1050.0)
        & (outputs["pwm_difference_us"].abs() <= 5.0)
    ).to_numpy()
    indexes = np.flatnonzero(equal_mask)

    if len(indexes) == 0:
        return {}, outputs.iloc[0:0].copy()

    groups: list[tuple[int, int]] = []
    group_start = previous = int(indexes[0])

    for index in indexes[1:]:
        index = int(index)

        if index == previous + 1:
            previous = index
        else:
            groups.append((group_start, previous))
            group_start = previous = index

    groups.append((group_start, previous))
    start_index, end_index = max(groups, key=lambda pair: pair[1] - pair[0])
    interval = outputs.iloc[start_index : end_index + 1].copy()
    metrics = {
        "duration_s": float(interval["time_s"].iloc[-1] - interval["time_s"].iloc[0]),
        "yaw_change_deg": float(interval["yaw_deg"].iloc[-1] - interval["yaw_deg"].iloc[0]),
        "yaw_rate_start_rad_s": float(interval["yaw_rate_rad_s"].iloc[0]),
        "yaw_rate_end_rad_s": float(interval["yaw_rate_rad_s"].iloc[-1]),
        "yaw_rate_mean_rad_s": float(interval["yaw_rate_rad_s"].mean()),
        "pwm_min_us": float(interval[["output[3]", "output[4]"]].min().min()),
        "pwm_max_us": float(interval[["output[3]", "output[4]"]].max().max()),
    }
    return metrics, interval


def count_sign_reversals(values: pd.Series, deadband: float) -> int:
    """
    功能：统计超过死区的数值序列正负方向反转次数。
    输入参数：values 为数值序列；deadband 为忽略小量的绝对阈值。
    输出参数：返回相邻非零符号反转次数。
    用法：count_sign_reversals(force, 1.0)。
    """
    sign = np.sign(values.where(values.abs() > deadband, 0.0)).replace(0.0, np.nan).ffill()
    return int(((sign * sign.shift(1)) < 0.0).sum())


def summarize_depth_and_actuation(log_id: str, parameters: dict[str, Any]) -> dict[str, Any]:
    """
    功能：汇总深度误差、振荡周期、力指令翻转、分配残差和舵面饱和。
    输入参数：log_id 为日志编号；parameters 为同源 ULog 参数。
    输出参数：返回 powered 与 near_max 阶段的嵌套指标字典。
    用法：summary = summarize_depth_and_actuation("221", parameters)。
    """
    depth = reconstruct_controller_depth(log_id, parameters)
    thrust = load_topic(log_id, "hydro_thrust_setpoint")[["timestamp", "xyz[0]", "xyz[2]"]].rename(
        columns={"xyz[0]": "fx_cmd_n", "xyz[2]": "fz_cmd_n"}
    )
    thrust = attach_nearest(
        thrust,
        load_topic(log_id, "manual_control_setpoint"),
        ["throttle"],
        400_000,
        direction="backward",
    )
    residual = load_topic(log_id, "hydro_allocation_residual")
    residual = attach_nearest(
        residual,
        load_topic(log_id, "manual_control_setpoint"),
        ["throttle"],
        400_000,
        direction="backward",
    )
    servos = load_topic(log_id, "actuator_servos")[["timestamp", "control[2]", "control[3]", "control[4]"]].rename(
        columns={"control[2]": "tail", "control[3]": "right_wing", "control[4]": "left_wing"}
    )
    servos = attach_nearest(
        servos,
        load_topic(log_id, "manual_control_setpoint"),
        ["throttle"],
        400_000,
        direction="backward",
    )
    attitude = load_topic(log_id, "vehicle_attitude")
    attitude_euler = quaternion_euler(attitude)
    attitude_phase_data = pd.DataFrame(
        {
            "timestamp": attitude["timestamp"],
            "roll_deg": np.rad2deg(attitude_euler[:, 0]),
            "pitch_deg": np.rad2deg(attitude_euler[:, 1]),
        }
    )
    attitude_phase_data = attach_nearest(
        attitude_phase_data,
        load_topic(log_id, "manual_control_setpoint"),
        ["throttle"],
        400_000,
        direction="backward",
    )
    rates_setpoint = load_topic(log_id, "hydro_rates_setpoint")[["timestamp", "roll", "pitch"]]
    rates_setpoint = attach_nearest(
        rates_setpoint,
        load_topic(log_id, "manual_control_setpoint"),
        ["throttle"],
        400_000,
        direction="backward",
    )
    torque_setpoint = load_topic(log_id, "hydro_torque_setpoint")[["timestamp", "xyz[0]", "xyz[1]"]]
    torque_setpoint = attach_nearest(
        torque_setpoint,
        load_topic(log_id, "manual_control_setpoint"),
        ["throttle"],
        400_000,
        direction="backward",
    )

    result: dict[str, Any] = {}

    for phase, threshold in (("powered", -0.5), ("near_max", 0.9)):
        depth_phase = depth[depth["throttle"] > threshold].copy()
        thrust_phase = thrust[thrust["throttle"] > threshold].copy()
        residual_phase = residual[residual["throttle"] > threshold].copy()
        servos_phase = servos[servos["throttle"] > threshold].copy()
        attitude_phase = attitude_phase_data[attitude_phase_data["throttle"] > threshold].copy()
        rates_phase = rates_setpoint[rates_setpoint["throttle"] > threshold].copy()
        torque_phase = torque_setpoint[torque_setpoint["throttle"] > threshold].copy()

        if len(depth_phase) == 0:
            continue

        target_depth_m = float(parameters["HY_DEPTH_SP"])
        depth_values = depth_phase["depth"].to_numpy(dtype=float)
        peak_indexes, _ = find_peaks(depth_values, prominence=0.01, distance=10)
        trough_indexes, _ = find_peaks(-depth_values, prominence=0.01, distance=10)
        peak_period_s = (
            float(np.median(np.diff(depth_phase["time_s"].iloc[peak_indexes]))) if len(peak_indexes) > 1 else math.nan
        )
        residual_ratio = residual_phase["residual_fz"].abs() / residual_phase["fz_cmd"].abs().clip(lower=1.0)
        result[phase] = {
            "duration_s": float((depth_phase["timestamp"].iloc[-1] - depth_phase["timestamp"].iloc[0]) / 1e6),
            "depth_target_m": target_depth_m,
            "depth_min_m": float(depth_phase["depth"].min()),
            "depth_max_m": float(depth_phase["depth"].max()),
            "depth_mean_m": float(depth_phase["depth"].mean()),
            "depth_mean_abs_error_m": float((depth_phase["depth"] - target_depth_m).abs().mean()),
            "depth_within_5mm_fraction": float(((depth_phase["depth"] - target_depth_m).abs() <= 0.005).mean()),
            "oscillation_peak_to_peak_m": float(depth_phase["depth"].max() - depth_phase["depth"].min()),
            "oscillation_period_s": peak_period_s,
            "oscillation_frequency_hz": 1.0 / peak_period_s if math.isfinite(peak_period_s) and peak_period_s > 0.0 else math.nan,
            "fz_lower_limit_fraction": float((thrust_phase["fz_cmd_n"] <= -49.9).mean()),
            "fz_sign_reversals": count_sign_reversals(thrust_phase["fz_cmd_n"], 1.0),
            "fx_lower_limit_fraction": float((thrust_phase["fx_cmd_n"] <= -4.9).mean()),
            "fx_upper_limit_fraction": float((thrust_phase["fx_cmd_n"] >= 29.9).mean()),
            "median_unallocated_fz_fraction": float(residual_ratio.median()),
            "right_wing_endpoint_fraction": float((servos_phase["right_wing"].abs() >= 0.75).mean()),
            "left_wing_endpoint_fraction": float((servos_phase["left_wing"].abs() >= 0.75).mean()),
            "tail_endpoint_fraction": float((servos_phase["tail"].abs() >= 0.99).mean()),
            "roll_min_deg": float(attitude_phase["roll_deg"].min()),
            "roll_max_deg": float(attitude_phase["roll_deg"].max()),
            "roll_rms_deg": float(np.sqrt(np.nanmean(attitude_phase["roll_deg"] ** 2))),
            "pitch_min_deg": float(attitude_phase["pitch_deg"].min()),
            "pitch_max_deg": float(attitude_phase["pitch_deg"].max()),
            "pitch_error_rms_deg": float(
                np.sqrt(np.nanmean((attitude_phase["pitch_deg"] - float(parameters["HY_P_SP"])) ** 2))
            ),
            "mean_abs_roll_rate_sp_rad_s": float(rates_phase["roll"].abs().mean()),
            "mean_abs_pitch_rate_sp_rad_s": float(rates_phase["pitch"].abs().mean()),
            "mean_abs_roll_torque_nm": float(torque_phase["xyz[0]"].abs().mean()),
            "mean_abs_pitch_torque_nm": float(torque_phase["xyz[1]"].abs().mean()),
        }

    return result


def round_json(value: Any, digits: int = 6) -> Any:
    """
    功能：递归把 NumPy/pandas 标量转换为稳定、可序列化的 JSON 值。
    输入参数：value 为任意嵌套对象；digits 为浮点保留位数。
    输出参数：返回仅含字典、列表和普通 Python 标量的对象。
    用法：json.dump(round_json(metrics), file)。
    """
    if isinstance(value, dict):
        return {str(key): round_json(item, digits) for key, item in value.items()}

    if isinstance(value, (list, tuple)):
        return [round_json(item, digits) for item in value]

    if isinstance(value, (np.floating, float)):
        numeric = float(value)
        return round(numeric, digits) if math.isfinite(numeric) else None

    if isinstance(value, (np.integer, int)):
        return int(value)

    if isinstance(value, (np.bool_, bool)):
        return bool(value)

    return value


def records(frame: pd.DataFrame) -> list[dict[str, Any]]:
    """
    功能：把 DataFrame 转成 artifact snapshot 可用的有界 JSON 行列表。
    输入参数：frame 为待转换的数据表。
    输出参数：返回普通 Python 标量组成的字典列表。
    用法：dataset_rows = records(depth_chart)。
    """
    return [round_json(row) for row in frame.to_dict(orient="records")]


def build_analysis() -> tuple[dict[str, Any], dict[str, list[dict[str, Any]]]]:
    """
    功能：完成两次日志的数据质量、偏航、深度和执行器诊断并构造报告数据集。
    输入参数：无；使用文件顶部声明的日志目录和编号。
    输出参数：返回 metrics 字典和 artifact snapshot 数据集字典。
    用法：metrics, datasets = build_analysis()。
    """
    metrics: dict[str, Any] = {"logs": {}, "data_quality": {}}
    yaw_chart_parts: list[pd.DataFrame] = []
    quality_rows: list[dict[str, Any]] = []

    for log_id in LOG_IDS:
        ulog = ULog(str(find_ulog(log_id)))
        parameters = dict(ulog.initial_parameters)
        yaw = estimate_yaw_integral(log_id, parameters)
        equal_metrics, equal_rows = longest_equal_pwm_interval(log_id)
        depth_summary = summarize_depth_and_actuation(log_id, parameters)
        manual = load_topic(log_id, "manual_control_setpoint")
        powered_yaw = yaw[(yaw["throttle"] > -0.5) & (yaw["yaw_rate_rad_s"].abs() > 0.05)]
        near_max_yaw = yaw[(yaw["throttle"] > 0.9) & (yaw["yaw_rate_rad_s"].abs() > 0.05)]
        initial_integral = yaw[yaw["time_s"] <= 0.5]["yaw_integral_est_nm"]

        metrics["logs"][f"log_{log_id}"] = {
            "ulog_duration_s": float((ulog.last_timestamp - ulog.start_timestamp) / 1e6),
            "ulog_dropouts": int(len(ulog.dropouts)),
            "manual_yaw_max_abs": float(manual["yaw"].abs().max()),
            "throttle_max": float(manual["throttle"].max()),
            "initial_yaw_integral_est_median_nm": float(initial_integral.median()),
            "powered_yaw_rate_mean_rad_s": float(powered_yaw["yaw_rate_rad_s"].mean()),
            "powered_controller_opposition_fraction": float(powered_yaw["controller_opposes_rotation"].mean()),
            "near_max_yaw_rate_mean_rad_s": float(near_max_yaw["yaw_rate_rad_s"].mean()) if len(near_max_yaw) else math.nan,
            "near_max_yaw_integral_est_median_nm": float(near_max_yaw["yaw_integral_est_nm"].median())
            if len(near_max_yaw)
            else math.nan,
            "near_max_controller_opposition_fraction": float(near_max_yaw["controller_opposes_rotation"].mean())
            if len(near_max_yaw)
            else math.nan,
            "equal_pwm_interval": equal_metrics,
            "depth_and_actuation": depth_summary,
            "parameters": {
                key: parameters[key]
                for key in (
                    "HY_CTRL_METHOD",
                    "HY_ALLOCATE_MODE",
                    "HY_DEPTH_SP",
                    "HY_SPEED_SP",
                    "HY_P_SP",
                    "HY_DP_PID_P",
                    "HY_DV_PID_P",
                    "HY_DV_PID_I",
                    "HY_V_PID_P",
                    "HY_V_PID_I",
                    "HY_VEL_METHOD",
                    "HY_VEL_WIN",
                    "HY_YR_P",
                    "HY_YR_I",
                    "HY_YR_D",
                    "HY_YR_FF",
                    "HY_YR_IMAX",
                    "HY_RT_TZ_LIM",
                    "HY_RT0_IDX",
                    "HY_RT1_IDX",
                    "HY_VXRT0_YAW_R",
                    "HY_VXRT1_YAW_R",
                    "HY_MAX_THRUST",
                    "HY_MIN_THRUST",
                    "PWM_MAIN_FUNC4",
                    "PWM_MAIN_FUNC5",
                    "PWM_MAIN_MIN4",
                    "PWM_MAIN_MIN5",
                    "PWM_MAIN_MAX4",
                    "PWM_MAIN_MAX5",
                )
            },
        }

        for topic, instance in (
            ("debug_array", 0),
            ("vehicle_mocap_odometry", 0),
            ("hydro_thrust_setpoint", 0),
            ("hydro_rates_setpoint", 0),
            ("vehicle_angular_velocity", 0),
            ("hydro_torque_setpoint", 0),
            ("hydro_motors", 0),
            ("actuator_outputs", 1),
        ):
            profile = profile_topic(log_id, topic, instance)
            quality_rows.append(profile)

        yaw_chart = yaw[
            [
                "time_s",
                "yaw_rate_rad_s",
                "yaw_rate_sp_rad_s",
                "yaw_torque_nm",
                "yaw_integral_est_nm",
                "throttle",
            ]
        ].copy()
        yaw_chart["log"] = f"log_{log_id}"
        yaw_chart_parts.append(yaw_chart)

        if len(equal_rows):
            equal_rows = equal_rows.assign(log=f"log_{log_id}")
            metrics["logs"][f"log_{log_id}"]["equal_pwm_first_rows"] = records(equal_rows.head(10))

    metrics["data_quality"] = {
        "required_topics_present": True,
        "debug_array_rate_hz": float(
            np.mean([row["effective_rate_hz"] for row in quality_rows if row["topic"] == "debug_array"])
        ),
        "mocap_rate_hz": float(
            np.mean([row["effective_rate_hz"] for row in quality_rows if row["topic"] == "vehicle_mocap_odometry"])
        ),
        "all_timestamps_strictly_increasing": all(row["non_increasing_timestamps"] == 0 for row in quality_rows),
        "limitation": "每次仅约7.7秒；debug_array约2Hz，低于约1.5Hz深度振荡的可靠重建要求。",
    }

    depth_221 = reconstruct_controller_depth("221", dict(ULog(str(find_ulog("221"))).initial_parameters))
    depth_actual = depth_221[["time_s", "depth", "throttle"]].rename(columns={"depth": "depth_m"})
    depth_actual["series"] = "实际深度"
    depth_target = depth_actual.copy()
    depth_target["depth_m"] = float(metrics["logs"]["log_221"]["parameters"]["HY_DEPTH_SP"])
    depth_target["series"] = "目标深度"

    thrust_221 = load_topic("221", "hydro_thrust_setpoint")[["timestamp", "xyz[0]", "xyz[2]"]]
    thrust_221["time_s"] = (thrust_221["timestamp"] - thrust_221["timestamp"].iloc[0]) / 1e6
    # 100 Hz 原始力指令每 5 点取一帧，保留约 20 Hz 形状并控制报告快照体积。
    thrust_221 = thrust_221.iloc[::5].copy()
    force_fx = thrust_221[["time_s", "xyz[0]"]].rename(columns={"xyz[0]": "force_n"})
    force_fx["series"] = "纵向 Fx"
    force_fz = thrust_221[["time_s", "xyz[2]"]].rename(columns={"xyz[2]": "force_n"})
    force_fz["series"] = "垂向 Fz"

    near_max = metrics["logs"]["log_221"]["depth_and_actuation"]["near_max"]
    saturation = pd.DataFrame(
        [
            {"metric": "Fz=-50 N", "value_pct": 100.0 * near_max["fz_lower_limit_fraction"]},
            {"metric": "右水翼端点", "value_pct": 100.0 * near_max["right_wing_endpoint_fraction"]},
            {"metric": "左水翼端点", "value_pct": 100.0 * near_max["left_wing_endpoint_fraction"]},
            {"metric": "尾翼端点", "value_pct": 100.0 * near_max["tail_endpoint_fraction"]},
            {"metric": "Fz未分配中位数", "value_pct": 100.0 * near_max["median_unallocated_fz_fraction"]},
        ]
    )

    evidence = pd.DataFrame(
        [
            {
                "层级": "1 输入/目标",
                "直接证据": "两次 manual yaw 全为0；hydro yaw-rate目标均为0",
                "判定": "没有人为右偏目标，也不是航向角保持",
            },
            {
                "层级": "2 角速度控制",
                "直接证据": "起始 I_est=+0.72/+0.81 N·m；高油门中位数仍约+0.75 N·m",
                "判定": "控制器已运行，但带着解锁前/无权阶段积分偏置",
            },
            {
                "层级": "3 分配/PWM",
                "直接证据": "左右PWM完全相等时仍向右转；随后MAIN4通常高于MAIN5进行反向修正",
                "判定": "右偏扰动力来自PWM之后的实体系统；软件修正存在但被削弱",
            },
            {
                "层级": "4 深度/姿态",
                "直接证据": "高油门深度峰峰值约6.2 cm；Fz约一半时间卡在-50 N；水翼约68%在端点",
                "判定": "闭环进入饱和和约1.5 Hz极限环，不是控制器未执行",
            },
        ]
    )

    datasets = {
        "yaw_response": records(pd.concat(yaw_chart_parts, ignore_index=True)),
        "depth_response": records(pd.concat([depth_actual, depth_target], ignore_index=True)),
        "force_response": records(pd.concat([force_fx, force_fz], ignore_index=True)),
        "saturation": records(saturation),
        "evidence": records(evidence),
        "data_quality": records(pd.DataFrame(quality_rows)),
    }
    return round_json(metrics), datasets


def main() -> None:
    """
    功能：执行完整诊断并写出 metrics.json 与 datasets.json。
    输入参数：无；路径由文件顶部常量定义。
    输出参数：无返回值；生成两个可审查 JSON 文件并打印关键结论。
    用法：python3 analysis/20260811_hydro_diagnosis/analyze_logs.py。
    """
    metrics, datasets = build_analysis()
    OUTPUT_DIRECTORY.mkdir(parents=True, exist_ok=True)
    (OUTPUT_DIRECTORY / "metrics.json").write_text(
        json.dumps(metrics, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    (OUTPUT_DIRECTORY / "datasets.json").write_text(
        json.dumps(datasets, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )

    log_220 = metrics["logs"]["log_220"]
    log_221 = metrics["logs"]["log_221"]
    near_max = log_221["depth_and_actuation"]["near_max"]
    print(
        json.dumps(
            {
                "initial_yaw_integral_nm": [
                    log_220["initial_yaw_integral_est_median_nm"],
                    log_221["initial_yaw_integral_est_median_nm"],
                ],
                "equal_pwm_yaw_change_deg": [
                    log_220["equal_pwm_interval"]["yaw_change_deg"],
                    log_221["equal_pwm_interval"]["yaw_change_deg"],
                ],
                "near_max_depth_peak_to_peak_m": near_max["oscillation_peak_to_peak_m"],
                "near_max_depth_frequency_hz": near_max["oscillation_frequency_hz"],
                "near_max_fz_lower_limit_fraction": near_max["fz_lower_limit_fraction"],
            },
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
