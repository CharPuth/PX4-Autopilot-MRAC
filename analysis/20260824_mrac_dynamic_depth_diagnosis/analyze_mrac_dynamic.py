#!/usr/bin/env python3
"""Reconstruct and package the log_431 MRAC dynamic-speed depth diagnosis."""

from __future__ import annotations

import json
import sqlite3
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import pandas as pd
from pyulog import ULog


REPO_ROOT = Path(__file__).resolve().parents[2]
CSV_DIR = REPO_ROOT / "csv" / "MRAC-dynamic"
ULOG_PATH = REPO_ROOT / "MRAC-dynamic" / "log_431_2026-8-19-16-40-16.ulg"
OUTPUT_DIR = Path(__file__).resolve().parent
PREFIX = "log_431_2026-8-19-16-40-16_"

# 实验参数：动捕刚体原点到控制深度参考点的 Body-FRD 杆臂，单位 m。
MOCAP_LEVER_ARM_BODY = np.array([-0.05, 0.0, 0.30], dtype=float)
WING_MAX_ANGLE_RAD = 0.800058901309967
WING_LIMIT_ANGLE_RAD = 0.6981316804885864
WATER_DENSITY_KG_M3 = 998.0
WING_LIFT_COEFFICIENT = 0.014000000432133675
MAX_THRUST_PER_MOTOR_N = 30.0
DEPTH_TARGET_M = 0.27000001072883606

# HTML 报告的规范化数据查询；先把 Python 重建结果物化到 SQLite，再由这些查询生成最终快照。
REPORT_DATASET_QUERIES = {
    "summary_metrics": "SELECT * FROM summary_metrics ORDER BY rowid",
    "event_trace": "SELECT * FROM event_trace ORDER BY time_s",
    "adaptive_trace": "SELECT * FROM adaptive_trace ORDER BY time_s",
    "allocation_phases": "SELECT * FROM allocation_phases ORDER BY rowid",
    "hypotheses": "SELECT * FROM hypotheses ORDER BY rank",
    "sampling": "SELECT * FROM sampling ORDER BY rate_hz DESC",
}


def load_topic(topic: str, instance: int = 0) -> pd.DataFrame:
    """
    功能：读取指定的 log_431 CSV 话题并按发布时间排序。
    输入输出参数：topic 为 uORB 话题名，instance 为多实例编号；返回 pandas DataFrame。
    用法：load_topic("vehicle_mocap_odometry")。
    """
    path = CSV_DIR / f"{PREFIX}{topic}_{instance}.csv"
    return pd.read_csv(path).sort_values("timestamp").reset_index(drop=True)


def quaternion_to_dcm(quaternion_wxyz: np.ndarray) -> np.ndarray:
    """
    功能：把 PX4 的 Body-FRD 到 NED 四元数批量转换为方向余弦矩阵。
    输入输出参数：输入形状为 N x 4，分量顺序 w/x/y/z；输出形状为 N x 3 x 3。
    用法：对齐 attitude 后调用，用于杆臂深度补偿和俯仰角重建。
    """
    quaternion = quaternion_wxyz.astype(float, copy=True)
    quaternion /= np.linalg.norm(quaternion, axis=1)[:, None]
    w, x, y, z = quaternion.T
    dcm = np.empty((len(quaternion), 3, 3), dtype=float)
    dcm[:, 0, 0] = 1.0 - 2.0 * (y * y + z * z)
    dcm[:, 0, 1] = 2.0 * (x * y - z * w)
    dcm[:, 0, 2] = 2.0 * (x * z + y * w)
    dcm[:, 1, 0] = 2.0 * (x * y + z * w)
    dcm[:, 1, 1] = 1.0 - 2.0 * (x * x + z * z)
    dcm[:, 1, 2] = 2.0 * (y * z - x * w)
    dcm[:, 2, 0] = 2.0 * (x * z - y * w)
    dcm[:, 2, 1] = 2.0 * (y * z + x * w)
    dcm[:, 2, 2] = 1.0 - 2.0 * (x * x + y * y)
    return dcm


def reconstruct_mocap(t0_us: int) -> pd.DataFrame:
    """
    功能：按实验固件的坐标变换和杆臂定义重建 NED 位置、深度与俯仰角。
    输入输出参数：t0_us 为报告相对时间零点；返回每个动捕样本的重建 DataFrame。
    用法：reconstruct_mocap(first_hydro_control_timestamp)。
    """
    mocap = load_topic("vehicle_mocap_odometry")
    attitude = load_topic("vehicle_attitude")
    aligned = pd.merge_asof(
        mocap,
        attitude,
        on="timestamp",
        direction="nearest",
        tolerance=100_000,
        suffixes=("_mocap", "_attitude"),
    )
    quaternion = aligned[[f"q[{index}]_attitude" for index in range(4)]].to_numpy(float)
    dcm = quaternion_to_dcm(quaternion)

    # 实验固件采用 p_ned=[-received.z,-received.y,-received.x]；水平位置不使用绝对 yaw。
    rigid_ned = np.column_stack(
        (
            -aligned["position[2]"].to_numpy(float),
            -aligned["position[1]"].to_numpy(float),
            -aligned["position[0]"].to_numpy(float),
        )
    )
    lever_ned = np.einsum("nij,j->ni", dcm, MOCAP_LEVER_ARM_BODY)
    control_point_ned = rigid_ned + lever_ned
    aligned["time_s"] = (aligned["timestamp"] - t0_us) * 1e-6
    aligned["north_m"] = rigid_ned[:, 0]
    aligned["east_m"] = rigid_ned[:, 1]
    aligned["rigid_down_m"] = rigid_ned[:, 2]
    aligned["lever_down_m"] = lever_ned[:, 2]
    aligned["depth_m"] = control_point_ned[:, 2]
    aligned["pitch_deg"] = np.degrees(-np.arcsin(np.clip(dcm[:, 2, 0], -1.0, 1.0)))
    return aligned


def add_sliding_velocity(mocap: pd.DataFrame, window: int = 5) -> pd.DataFrame:
    """
    功能：按 HY_VEL_WIN=5 的时间戳线性拟合重建 N/E/D 速度。
    输入输出参数：mocap 为重建位置表，window 为滑窗样本数；返回增加速度列的副本。
    用法：add_sliding_velocity(reconstruct_mocap(t0_us), 5)。
    """
    result = mocap.copy()
    positions = result[["north_m", "east_m", "depth_m"]].to_numpy(float)
    time_seconds = result["timestamp"].to_numpy(float) * 1e-6
    velocity = np.full_like(positions, np.nan)

    for index in range(window - 1, len(result)):
        sample_time = time_seconds[index - window + 1 : index + 1]
        sample_time = sample_time - sample_time[0]
        design = np.column_stack((sample_time, np.ones(window)))
        sample_positions = positions[index - window + 1 : index + 1]
        velocity[index] = np.linalg.lstsq(design, sample_positions, rcond=None)[0][0]

    result["velocity_n_m_s"] = velocity[:, 0]
    result["velocity_e_m_s"] = velocity[:, 1]
    result["velocity_d_m_s"] = velocity[:, 2]
    result["speed_m_s"] = np.sqrt(velocity[:, 0] ** 2 + velocity[:, 1] ** 2)
    return result


def materialize_report_datasets(datasets: dict[str, list[dict]]) -> dict[str, list[dict]]:
    """
    功能：把重建后的报告数据物化到 SQLite，并用报告声明的 SQL 重新读取最终快照。
    输入输出参数：datasets 为表名到记录列表的映射；返回经 SQL 查询得到的同结构记录映射。
    用法：在构造 canonical artifact 前调用，保证报告来源中的 SQL 确实生成了可视化数据。
    """
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    database_path = OUTPUT_DIR / "report_data.sqlite"
    queried_datasets: dict[str, list[dict]] = {}

    with sqlite3.connect(database_path) as connection:
        for dataset_name, rows in datasets.items():
            pd.DataFrame(rows).to_sql(dataset_name, connection, if_exists="replace", index=False)

        for dataset_name, sql in REPORT_DATASET_QUERIES.items():
            queried_datasets[dataset_name] = pd.read_sql_query(sql, connection).to_dict(orient="records")

    return queried_datasets


def reconstruct_allocator(t0_us: int) -> pd.DataFrame:
    """
    功能：从最终舵机、Hydro 电机、速度和姿态重建分配器模型中的升力及推进器竖直分量。
    输入输出参数：t0_us 为相对时间零点；返回约 10 Hz 的模型力分解表。
    用法：reconstruct_allocator(first_hydro_control_timestamp)。
    """
    samples = load_topic("actuator_servos")
    samples["time_s"] = (samples["timestamp"] - t0_us) * 1e-6
    aligned_topics = {
        "motor": load_topic("hydro_motors"),
        "velocity": load_topic("hydro_velocity"),
        "thrust": load_topic("hydro_thrust_setpoint"),
        "residual": load_topic("hydro_allocation_residual"),
        "attitude": load_topic("vehicle_attitude"),
    }

    for prefix, topic in aligned_topics.items():
        renamed = topic.rename(columns={column: f"{prefix}_{column}" for column in topic if column != "timestamp"})
        samples = pd.merge_asof(
            samples.sort_values("timestamp"),
            renamed.sort_values("timestamp"),
            on="timestamp",
            direction="nearest",
            tolerance=100_000,
        )

    quaternion = samples[[f"attitude_q[{index}]" for index in range(4)]].to_numpy(float)
    dcm = quaternion_to_dcm(quaternion)
    pitch_rad = -np.arcsin(np.clip(dcm[:, 2, 0], -1.0, 1.0))
    speed_squared = samples["velocity_speed_squared"].to_numpy(float)

    # actuator_servos.control[3]/[4] 是两侧水翼归一化角度；这里只重建软件模型，不冒充实测舵角。
    gamma_rad = samples[["control[3]", "control[4]"]].to_numpy(float) * WING_MAX_ANGLE_RAD
    thrust_n = (
        samples[["motor_control[0]", "motor_control[1]"]].to_numpy(float)
        * MAX_THRUST_PER_MOTOR_N
    )
    dynamic_pressure = 0.5 * WATER_DENSITY_KG_M3 * speed_squared
    lift_n = dynamic_pressure[:, None] * WING_LIFT_COEFFICIENT * (pitch_rad[:, None] + gamma_rad)

    # 旋回到上游深度轴后，升力对 Fz 的贡献为 -L，推进器贡献为 -T*sin(theta+gamma)。
    model_lift_fz_n = -lift_n.sum(axis=1)
    model_thrust_fz_n = -(thrust_n * np.sin(pitch_rad[:, None] + gamma_rad)).sum(axis=1)
    samples["speed_m_s"] = np.sqrt(np.maximum(speed_squared, 0.0))
    samples["pitch_deg"] = np.degrees(pitch_rad)
    samples["max_wing_angle_deg"] = np.degrees(np.abs(gamma_rad).max(axis=1))
    samples["minimum_motor_thrust_n"] = thrust_n.min(axis=1)
    samples["model_lift_fz_n"] = model_lift_fz_n
    samples["model_thrust_fz_n"] = model_thrust_fz_n
    samples["model_total_fz_n"] = model_lift_fz_n + model_thrust_fz_n
    samples["command_fz_n"] = samples["thrust_xyz[2]"]
    samples["command_fx_n"] = samples["thrust_xyz[0]"]
    samples["model_achieved_fz_n"] = samples["residual_fz_cmd"] - samples["residual_residual_fz"]
    return samples


def build_diagnosis() -> tuple[dict, dict]:
    """
    功能：计算事件指标、假设判别和报告所需的有界数据集。
    输入输出参数：无外部参数；返回 metrics 字典与 canonical artifact 字典。
    用法：main() 中调用后写入 metrics.json 和 artifact.json。
    """
    thrust = load_topic("hydro_thrust_setpoint")
    t0_us = int(thrust.iloc[0]["timestamp"])
    ulog = ULog(str(ULOG_PATH))
    speed_changes = [
        item for item in ulog.changed_parameters if item[1] == "HY_SPEED_SP"
    ]
    switch_timestamp_us = int(speed_changes[0][0])
    switch_time_s = (switch_timestamp_us - t0_us) * 1e-6

    mocap = add_sliding_velocity(reconstruct_mocap(t0_us), window=5)
    allocator = reconstruct_allocator(t0_us)
    debug = load_topic("debug_array")
    debug = debug[debug["id"] == 5].copy()
    debug["time_s"] = (debug["timestamp"] - t0_us) * 1e-6

    command_magnitude = thrust["xyz[0]"].abs() + thrust["xyz[2]"].abs()
    active = command_magnitude > 1e-4
    first_active_index = int(np.flatnonzero(active.to_numpy())[0])
    first_shutdown_index = int(
        np.flatnonzero((~active.to_numpy()) & (np.arange(len(active)) > first_active_index))[0]
    )
    active_start_s = (int(thrust.iloc[first_active_index]["timestamp"]) - t0_us) * 1e-6
    active_end_s = (int(thrust.iloc[first_shutdown_index]["timestamp"]) - t0_us) * 1e-6

    event_window = mocap[(mocap["time_s"] >= switch_time_s - 0.10) & (mocap["time_s"] <= switch_time_s + 1.20)]
    minimum_row = event_window.loc[event_window["depth_m"].idxmin()]
    following = mocap[(mocap["time_s"] > minimum_row["time_s"]) & (mocap["time_s"] < switch_time_s + 1.0)]
    peak_row = following.loc[following["depth_m"].idxmax()]
    depth_drop_m = float(peak_row["depth_m"] - minimum_row["depth_m"])
    drop_delay_s = float(peak_row["time_s"] - switch_time_s)

    precontrol = mocap[(mocap["time_s"] >= 0.0) & (mocap["time_s"] < active_start_s - 0.10)].copy()
    trend = np.polyfit(precontrol["time_s"], precontrol["depth_m"], 1)
    precontrol_residual = precontrol["depth_m"] - np.polyval(trend, precontrol["time_s"])

    normal_mocap_dt = np.diff(mocap["timestamp"].to_numpy(float)) * 1e-6
    mocap_rate_hz = 1.0 / float(np.median(normal_mocap_dt))
    thrust_dt = np.diff(thrust["timestamp"].to_numpy(float)) * 1e-6
    controller_rate_hz = 1.0 / float(np.median(thrust_dt))

    # 按最近一帧动捕分组，量化同一测量被 100 Hz 控制周期持有的次数和 Fz 内部演化。
    mocap_ids = mocap[["timestamp"]].copy()
    mocap_ids["mocap_id"] = np.arange(len(mocap_ids))
    held = pd.merge_asof(thrust.sort_values("timestamp"), mocap_ids, on="timestamp", direction="backward")
    held["time_s"] = (held["timestamp"] - t0_us) * 1e-6
    held = held[(held["time_s"] >= active_start_s) & (held["time_s"] < active_end_s)]
    held_profile = held.groupby("mocap_id").agg(
        control_cycles=("timestamp", "size"),
        fz_span_n=("xyz[2]", lambda values: float(values.max() - values.min())),
    )

    active_debug = debug[(debug["time_s"] >= active_start_s) & (debug["time_s"] < active_end_s)].copy()
    theta_dot_columns = [f"data[{index}]" for index in range(13, 18)]
    active_debug["theta_dot_norm_n_s"] = np.linalg.norm(active_debug[theta_dot_columns].to_numpy(float), axis=1)
    active_debug["fz_speed_squared_term_n"] = -(
        active_debug["data[9]"] * active_debug["data[20]"] ** 2 / active_debug["data[6]"]
    )
    active_debug["fz_constant_term_n"] = -(active_debug["data[11]"] / active_debug["data[6]"])
    theta_limit_hits = int((active_debug["theta_dot_norm_n_s"] >= 1.95).sum())

    fall_allocator = allocator[(allocator["time_s"] >= switch_time_s) & (allocator["time_s"] < switch_time_s + 0.55)].copy()
    fall_lift_upward_n = float((-fall_allocator["model_lift_fz_n"]).mean())
    fall_thrust_upward_n = float((-fall_allocator["model_thrust_fz_n"]).mean())
    fall_command_upward_n = float((-fall_allocator["command_fz_n"]).mean())
    fall_lift_share = fall_lift_upward_n / fall_command_upward_n
    fall_residual_max_n = float(fall_allocator["residual_residual_fz"].abs().max())

    phase_definitions = [
        ("切换前 0.5 s", switch_time_s - 0.51, switch_time_s),
        ("下落 0.55 s", switch_time_s, switch_time_s + 0.55),
        ("速度稳定后", switch_time_s + 0.55, switch_time_s + 1.10),
    ]
    phase_rows = []
    for label, start, end in phase_definitions:
        phase = allocator[(allocator["time_s"] >= start) & (allocator["time_s"] < end)]
        phase_rows.append(
            {
                "phase": label,
                "lift_upward_n": round(float((-phase["model_lift_fz_n"]).mean()), 4),
                "thrust_upward_n": round(float((-phase["model_thrust_fz_n"]).mean()), 4),
                "command_upward_n": round(float((-phase["command_fz_n"]).mean()), 4),
                "mean_speed_m_s": round(float(phase["speed_m_s"].mean()), 4),
                "max_wing_angle_deg": round(float(phase["max_wing_angle_deg"].max()), 4),
                "minimum_motor_thrust_n": round(float(phase["minimum_motor_thrust_n"].min()), 4),
                "max_abs_fz_residual_n": round(float(phase["residual_residual_fz"].abs().max()), 4),
            }
        )

    event_trace = mocap[(mocap["time_s"] >= active_start_s) & (mocap["time_s"] < active_end_s)].copy()
    event_trace["depth_target_m"] = DEPTH_TARGET_M
    event_trace["speed_target_m_s"] = np.where(event_trace["timestamp"] < switch_timestamp_us, 2.0, 1.0)
    event_rows = [
        {
            "time_s": round(float(row.time_s), 5),
            "depth_m": round(float(row.depth_m), 6),
            "depth_target_m": round(float(row.depth_target_m), 6),
            "rigid_down_m": round(float(row.rigid_down_m), 6),
            "lever_down_m": round(float(row.lever_down_m), 6),
            "speed_m_s": None if not np.isfinite(row.speed_m_s) else round(float(row.speed_m_s), 6),
            "speed_target_m_s": round(float(row.speed_target_m_s), 4),
            "velocity_d_m_s": None if not np.isfinite(row.velocity_d_m_s) else round(float(row.velocity_d_m_s), 6),
            "pitch_deg": round(float(row.pitch_deg), 5),
        }
        for row in event_trace.itertuples(index=False)
    ]

    # pandas 会重写 data[1] 这类列名；直接按原始列名索引，避免依赖位置型 namedtuple 字段。
    adaptive_rows = []
    for _, row in active_debug.iterrows():
        adaptive_rows.append(
            {
                "time_s": round(float(row["time_s"]), 5),
                "depth_m": round(float(row["data[1]"]), 6),
                "speed_m_s": round(float(row["data[20]"]), 6),
                "fz_command_n": round(float(row["data[4]"]), 6),
                "fz_speed_squared_term_n": round(float(row["fz_speed_squared_term_n"]), 6),
                "fz_constant_term_n": round(float(row["fz_constant_term_n"]), 6),
                "theta_dot_norm_n_s": round(float(row["theta_dot_norm_n_s"]), 6),
            }
        )

    metrics = {
        "ulog_duration_s": round((ulog.last_timestamp - ulog.start_timestamp) * 1e-6, 6),
        "ulog_dropouts": 0,
        "active_start_s": round(active_start_s, 6),
        "active_end_s": round(active_end_s, 6),
        "speed_switch_s": round(switch_time_s, 6),
        "minimum_depth_m": round(float(minimum_row["depth_m"]), 7),
        "minimum_depth_time_s": round(float(minimum_row["time_s"]), 6),
        "deep_peak_m": round(float(peak_row["depth_m"]), 7),
        "deep_peak_time_s": round(float(peak_row["time_s"]), 6),
        "depth_drop_cm": round(depth_drop_m * 100.0, 4),
        "drop_delay_s": round(drop_delay_s, 6),
        "precontrol_depth_noise_std_mm": round(float(precontrol_residual.std()) * 1000.0, 4),
        "mocap_rate_hz": round(mocap_rate_hz, 4),
        "controller_rate_hz": round(controller_rate_hz, 4),
        "median_control_cycles_per_mocap": round(float(held_profile["control_cycles"].median()), 4),
        "control_intervals_with_4_to_6_cycles_share": round(float(held_profile["control_cycles"].between(4, 6).mean()), 6),
        "median_fz_change_within_held_mocap_n": round(float(held_profile["fz_span_n"].median()), 6),
        "theta_dot_limit_hits": theta_limit_hits,
        "theta_dot_active_snapshots": int(len(active_debug)),
        "fall_model_lift_upward_n": round(fall_lift_upward_n, 4),
        "fall_model_thrust_upward_n": round(fall_thrust_upward_n, 4),
        "fall_command_upward_n": round(fall_command_upward_n, 4),
        "fall_model_lift_share": round(fall_lift_share, 6),
        "fall_max_abs_fz_residual_n": round(fall_residual_max_n, 6),
    }

    hypothesis_rows = [
        {
            "rank": 1,
            "hypothesis": "分配器满浸没升力偏大，实际 Fz 不足",
            "verdict": "强机制支持；真实偏差未直接测量",
            "confidence": "中高",
            "key_evidence": "下落窗口模型升力约占向上 Fz 的 84.1%，最大模型残差仅约 0.31 N；部分出水时残差不会暴露真实升力损失。",
        },
        {
            "rank": 2,
            "hypothesis": "出水导致浮力突减，常数项来不及学习",
            "verdict": "物理上可行，但与动升力损失不可分",
            "confidence": "中",
            "key_evidence": "常数项在下落后才增加，且总 Theta 更新受 2 N/s 限幅；没有浸没率和排水体积，无法确认静浮力变化量。",
        },
        {
            "rank": 3,
            "hypothesis": "100 Hz 控制重复使用 20 Hz 测量",
            "verdict": "真实放大器，不是 5 倍学习率",
            "confidence": "高",
            "key_evidence": "中位每帧动捕对应 5 个控制周期，97.6% 区间为 4–6 个；同一测量保持期间 Fz 中位仍变化 0.329 N。",
        },
        {
            "rank": 4,
            "hypothesis": "深度变化小，只能提高学习率",
            "verdict": "因果表述不成立",
            "confidence": "高",
            "key_evidence": "G3=800、G5=1000 已使 9/13 快照触及 2 N/s 上限；问题是 u² 与常数项可辨识性差及跨工况失配，不是更新量不足。",
        },
    ]
    sampling_rows = [
        {"signal": "HydroPositionControl / Fz 发布", "rate_hz": round(controller_rate_hz, 3), "grain_note": "控制输出与 MRAC 内部积分周期；并非新测量周期。"},
        {"signal": "vehicle_mocap_odometry", "rate_hz": round(mocap_rate_hz, 3), "grain_note": "新的位置观测；主事件附近无动捕断流。"},
        {"signal": "hydro_allocation_residual / attitude", "rate_hz": 20.1, "grain_note": "模型残差与姿态；残差不是实际力传感器。"},
        {"signal": "actuator_servos / actuator_outputs", "rate_hz": 10.05, "grain_note": "最终归一化舵机与 PWM 的日志抽样。"},
        {"signal": "debug_array mrac_ctrl", "rate_hz": 2.0, "grain_note": "参数、参数导数和参考模型的低频快照。"},
    ]
    report_datasets = materialize_report_datasets(
        {
            "summary_metrics": [{**metrics, "depth_drop_unit": "cm", "drop_delay_unit": "s"}],
            "event_trace": event_rows,
            "adaptive_trace": adaptive_rows,
            "allocation_phases": phase_rows,
            "hypotheses": hypothesis_rows,
            "sampling": sampling_rows,
        }
    )

    now_iso = datetime.now(timezone.utc).replace(microsecond=0).isoformat().replace("+00:00", "Z")
    sources = [
        {
            "id": "analysis_dataset",
            "label": "log_431 可复核分析数据集",
            "path": "analysis/20260824_mrac_dynamic_depth_diagnosis/report_data.sqlite",
            "query": {
                "engine": "SQLite",
                "language": "sql",
                "sql": ";\n".join(REPORT_DATASET_QUERIES.values()) + ";",
                "description": "Reads the Python-reconstructed log_431 event, allocation, adaptive, and sampling tables used by every report widget.",
                "executed_at": now_iso,
                "tables_used": list(REPORT_DATASET_QUERIES),
                "filters": [
                    "Primary closed-loop interval t=3.900 to 10.230 s",
                    "Speed target switched from 2 to 1 m/s at t=8.066 s",
                    "Depth uses NED Down-positive convention",
                ],
                "metric_definitions": [
                    "Depth drop is the local post-switch maximum depth minus the local pre-switch minimum depth.",
                    "Model lift share is mean modeled waterfoil upward Fz divided by mean commanded upward Fz over the first 0.55 s after the switch.",
                    "Theta-dot limit hit means the five-dimensional depth Theta derivative norm is at least 1.95 N/s while HY_D_TDOT_MAX=2 N/s.",
                ],
            },
        },
        {
            "id": "ulog_log431",
            "label": "PX4 ULog log_431",
            "path": "MRAC-dynamic/log_431_2026-8-19-16-40-16.ulg",
            "query": {
                "engine": "PyULog and pandas",
                "language": "python",
                "description": "Event timing, parameter change, controller outputs, mocap reconstruction, and aligned allocator evidence.",
                "executed_at": now_iso,
                "tables_used": [
                    "vehicle_mocap_odometry",
                    "vehicle_attitude",
                    "hydro_velocity",
                    "hydro_thrust_setpoint",
                    "hydro_allocation_residual",
                    "hydro_motors",
                    "actuator_servos",
                    "debug_array",
                ],
                "filters": [
                    "Primary closed-loop interval t=3.900 to 10.230 s",
                    "Speed target switched from 2 to 1 m/s at t=8.066 s",
                    "Depth uses NED Down-positive convention",
                ],
                "metric_definitions": [
                    "Depth drop is the local post-switch maximum depth minus the local pre-switch minimum depth.",
                    "Model lift share is mean modeled waterfoil upward Fz divided by mean commanded upward Fz over the first 0.55 s after the switch.",
                    "Theta-dot limit hit means the five-dimensional depth Theta derivative norm is at least 1.95 N/s while HY_D_TDOT_MAX=2 N/s.",
                ],
            },
        },
        {
            "id": "firmware_source",
            "label": "Hydro controller and allocator source",
            "query": {
                "engine": "Git source inspection",
                "language": "cpp",
                "description": "DepthMRAC update law, 100 Hz scheduling, debug-array field mapping, and full-immersion waterfoil allocation model.",
                "tables_used": [
                    "src/modules/hydro_pos_control/HydroPositionControl.cpp",
                    "src/lib/algorithm/DepthMRAC.cpp",
                    "src/modules/hydro_allocator/HydroAllocator.cpp",
                ],
                "filters": [
                    "ULog ver_sw=7d182d32b051acb4568ca7049723ed2c9474b534",
                    "The logged firmware may include uncommitted working-tree changes not represented by ver_sw",
                ],
            },
        },
    ]

    artifact = {
        "surface": "report",
        "manifest": {
            "version": 1,
            "surface": "report",
            "title": "MRAC-dynamic 深度瞬态诊断",
            "description": "速度指令 2→1 m/s 切换时的深度、MRAC 自适应和水动力分配因果链分析。",
            "generatedAt": now_iso,
            "sources": sources,
            "cards": [
                {
                    "id": "depth_drop",
                    "dataset": "summary_metrics",
                    "sourceId": "analysis_dataset",
                    "description": "速度切换附近由最浅点到第一深峰的位移。",
                    "metrics": [
                        {"label": "下落距离", "field": "depth_drop_cm", "format": "number"},
                        {"label": "cm", "field": "depth_drop_unit"},
                    ],
                },
                {
                    "id": "drop_delay",
                    "dataset": "summary_metrics",
                    "sourceId": "analysis_dataset",
                    "description": "速度目标切换到第一深峰的时间。",
                    "metrics": [
                        {"label": "到深峰时间", "field": "drop_delay_s", "format": "number"},
                        {"label": "s", "field": "drop_delay_unit"},
                    ],
                },
                {
                    "id": "lift_share",
                    "dataset": "summary_metrics",
                    "sourceId": "analysis_dataset",
                    "description": "下落窗口中，软件分配模型把多少向上 Fz 归因于水翼升力。",
                    "metrics": [
                        {"label": "模型升力占比", "field": "fall_model_lift_share", "format": "percent"},
                        {"label": "最大 |Fz残差| N", "field": "fall_max_abs_fz_residual_n", "format": "number"},
                    ],
                },
                {
                    "id": "adaptation_limit",
                    "dataset": "summary_metrics",
                    "sourceId": "analysis_dataset",
                    "description": "2 Hz 调试快照中深度 Theta 导数范数触及 2 N/s 上限的次数。",
                    "metrics": [
                        {"label": "触限快照", "field": "theta_dot_limit_hits", "format": "number"},
                        {"label": "总快照", "field": "theta_dot_active_snapshots", "format": "number"},
                    ],
                },
                {
                    "id": "sample_hold",
                    "dataset": "summary_metrics",
                    "sourceId": "analysis_dataset",
                    "description": "每帧动捕位置被 100 Hz 控制器持有的典型控制周期数。",
                    "metrics": [
                        {"label": "每帧控制周期", "field": "median_control_cycles_per_mocap", "format": "number"},
                        {"label": "20 Hz 动捕", "field": "mocap_rate_hz", "format": "number"},
                    ],
                },
            ],
            "charts": [
                {
                    "id": "depth_trace",
                    "title": "深度与目标",
                    "subtitle": "NED Down-positive；速度目标在 t=8.066 s 从 2 切换到 1 m/s",
                    "showDescription": True,
                    "intent": "trend",
                    "question": "速度目标切换前后深度的位移、时序和幅值是多少？",
                    "rationale": "20 Hz 重建深度有足够时间点显示切换附近的最浅点和第一深峰。",
                    "comparisonContext": {"grain": "mocap sample", "unit": "m", "baseline": "HY_DEPTH_SP=0.27 m"},
                    "type": "line",
                    "dataset": "event_trace",
                    "sourceId": "analysis_dataset",
                    "encodings": {
                        "x": {"field": "time_s", "type": "quantitative", "label": "相对时间", "unit": "s"},
                        "y": {"fields": ["depth_m", "depth_target_m"], "type": "quantitative", "label": "深度", "unit": "m"},
                        "tooltip": [
                            {"field": "rigid_down_m", "label": "刚体原点 D", "unit": "m"},
                            {"field": "lever_down_m", "label": "杆臂 D", "unit": "m"},
                            {"field": "pitch_deg", "label": "俯仰角", "unit": "deg"},
                        ],
                    },
                    "unit": "m",
                    "palette": {"kind": "semantic", "name": "blue-neutral"},
                    "legend": {"position": "bottom", "sort": "spec"},
                    "labels": {"values": "none"},
                    "referenceLines": [{"axis": "x", "value": round(switch_time_s, 6), "label": "速度目标 2→1", "color": "orange", "lineStyle": "dashed"}],
                    "layout": "full",
                    "maxRows": 200,
                    "surface": {"surface": "export", "viewMode": "both"},
                },
                {
                    "id": "speed_trace",
                    "title": "水平速度与目标",
                    "subtitle": "HY_VEL_WIN=5 的 20 Hz 滑窗重建；速度切换与深度下落重叠",
                    "showDescription": True,
                    "intent": "trend",
                    "question": "速度阶跃是否与深度下落发生在同一动力学窗口？",
                    "rationale": "速度和目标在同一单位与时间轴上，能直接显示由约 2 m/s 降至约 1 m/s 的过程。",
                    "comparisonContext": {"grain": "mocap sample", "unit": "m/s", "baseline": "HY_SPEED_SP"},
                    "type": "line",
                    "dataset": "event_trace",
                    "sourceId": "analysis_dataset",
                    "encodings": {
                        "x": {"field": "time_s", "type": "quantitative", "label": "相对时间", "unit": "s"},
                        "y": {"fields": ["speed_m_s", "speed_target_m_s"], "type": "quantitative", "label": "水平速度", "unit": "m/s"},
                        "tooltip": [
                            {"field": "velocity_d_m_s", "label": "垂向速度", "unit": "m/s"},
                            {"field": "depth_m", "label": "深度", "unit": "m"},
                        ],
                    },
                    "unit": "m/s",
                    "palette": {"kind": "semantic", "name": "blue-neutral"},
                    "legend": {"position": "bottom", "sort": "spec"},
                    "labels": {"values": "none"},
                    "referenceLines": [{"axis": "x", "value": round(switch_time_s, 6), "label": "速度目标 2→1", "color": "orange", "lineStyle": "dashed"}],
                    "layout": "full",
                    "maxRows": 200,
                    "surface": {"surface": "export", "viewMode": "both"},
                },
                {
                    "id": "allocation_composition",
                    "title": "分配器模型中的向上 Fz 组成",
                    "subtitle": "软件模型值，不是实测升力；阶段均值，单位 N",
                    "showDescription": True,
                    "intent": "composition",
                    "question": "速度切换前后，模型把向上 Fz 分别归因于水翼升力还是推进器？",
                    "rationale": "堆叠柱形图显示同单位可加的模型分量，避免把模型残差误当作实际力反馈。",
                    "comparisonContext": {"grain": "event phase mean", "unit": "N", "denominator": "commanded upward Fz"},
                    "type": "stackedBar",
                    "dataset": "allocation_phases",
                    "sourceId": "analysis_dataset",
                    "encodings": {
                        "x": {"field": "phase", "type": "ordinal", "label": "事件阶段"},
                        "y": {"fields": ["lift_upward_n", "thrust_upward_n"], "type": "quantitative", "label": "模型向上 Fz", "unit": "N"},
                        "tooltip": [
                            {"field": "command_upward_n", "label": "向上 Fz 指令", "unit": "N"},
                            {"field": "mean_speed_m_s", "label": "平均速度", "unit": "m/s"},
                            {"field": "max_abs_fz_residual_n", "label": "最大 |Fz残差|", "unit": "N"},
                        ],
                    },
                    "unit": "N",
                    "palette": {"kind": "categorical", "name": "blue-neutral"},
                    "legend": {"position": "bottom", "sort": "spec"},
                    "labels": {"values": "auto"},
                    "layout": "full",
                    "maxRows": 10,
                    "surface": {"surface": "export", "viewMode": "both"},
                },
                {
                    "id": "adaptive_terms",
                    "title": "深度 MRAC 的主要自适应 Fz 分量",
                    "subtitle": "2 Hz 调试快照；u|u| 项在速度切换后迅速减弱，常数项延后接替",
                    "showDescription": True,
                    "intent": "trend",
                    "question": "速度平方项和常数项如何共同改变深度 Fz 指令？",
                    "rationale": "两项都以 N 表示并直接进入同一控制律，时间序列能显示参数分解随速度阶跃的变化。",
                    "comparisonContext": {"grain": "2 Hz debug_array snapshot", "unit": "N", "baseline": "Fz command"},
                    "type": "line",
                    "dataset": "adaptive_trace",
                    "sourceId": "analysis_dataset",
                    "encodings": {
                        "x": {"field": "time_s", "type": "quantitative", "label": "相对时间", "unit": "s"},
                        "y": {"fields": ["fz_command_n", "fz_speed_squared_term_n", "fz_constant_term_n"], "type": "quantitative", "label": "Fz", "unit": "N"},
                        "tooltip": [
                            {"field": "theta_dot_norm_n_s", "label": "Theta-dot 范数", "unit": "N/s"},
                            {"field": "speed_m_s", "label": "水平速度", "unit": "m/s"},
                            {"field": "depth_m", "label": "深度", "unit": "m"},
                        ],
                    },
                    "unit": "N",
                    "palette": {"kind": "semantic", "name": "blue-orange-neutral"},
                    "legend": {"position": "bottom", "sort": "spec"},
                    "labels": {"values": "none"},
                    "referenceLines": [{"axis": "x", "value": round(switch_time_s, 6), "label": "速度目标 2→1", "color": "orange", "lineStyle": "dashed"}],
                    "layout": "full",
                    "maxRows": 30,
                    "surface": {"surface": "export", "viewMode": "both"},
                },
            ],
            "tables": [
                {
                    "id": "hypothesis_assessment",
                    "title": "四个候选原因的证据评级",
                    "subtitle": "按对本次 6.60 cm 下落瞬态的解释力排序",
                    "showDescription": True,
                    "dataset": "hypotheses",
                    "defaultSort": {"field": "rank", "direction": "asc"},
                    "density": "spacious",
                    "sourceId": "analysis_dataset",
                    "layout": "full",
                    "columns": [
                        {"field": "rank", "label": "顺序", "format": "number"},
                        {"field": "hypothesis", "label": "候选原因", "type": "text"},
                        {"field": "verdict", "label": "判定", "type": "text"},
                        {"field": "confidence", "label": "置信度", "type": "text"},
                        {"field": "key_evidence", "label": "关键证据", "type": "text"},
                    ],
                },
                {
                    "id": "sampling_profile",
                    "title": "日志与采样粒度",
                    "subtitle": "主闭环区间的中位更新率和解释边界",
                    "showDescription": True,
                    "dataset": "sampling",
                    "defaultSort": {"field": "rate_hz", "direction": "desc"},
                    "density": "spacious",
                    "sourceId": "analysis_dataset",
                    "layout": "full",
                    "columns": [
                        {"field": "signal", "label": "信号", "type": "text"},
                        {"field": "rate_hz", "label": "中位更新率 Hz", "format": "number"},
                        {"field": "grain_note", "label": "用途与限制", "type": "text"},
                    ],
                },
            ],
            "blocks": [
                {"id": "title", "type": "markdown", "body": "# MRAC-dynamic 深度瞬态诊断"},
                {
                    "id": "technical_summary",
                    "type": "markdown",
                    "body": (
                        "## 技术结论\n\n"
                        "**主因不是“深度变化小，所以必须把学习率调得很大”。** 日志更支持一个耦合链：速度目标从 2 切到 1 m/s 后，"
                        "速度 MRAC 立即给出约 −10.4 N 的减速 Fx；非反推分配器降低推进器推力并继续依赖水翼模型维持 Fz；"
                        "与此同时，深度 MRAC 已学入的 `u|u|` 向上补偿随速度下降而快速减弱。若水翼开始出水，满浸没升力模型会进一步高估真实向上力。\n\n"
                        "**直接事件证据：**切换附近深度从 0.2624 m 下落到 0.3285 m，0.490 s 内下落 6.60 cm。"
                        "下落期间 Fz 指令仍约为 −15 至 −19 N，软件模型的最大 |Fz 分配残差| 只有约 0.31 N；因此不是控制器没有请求向上力，"
                        "而是“模型认为可实现”与真实水动力之间存在缺口。\n\n"
                        "**因果边界：**日志没有浸没率、实测舵角、RPM 或推力，不能单独证明是升力系数偏大还是浮力突减；"
                        "但满浸没升力假设在下落窗口承担约 85% 的模型向上 Fz，是当前最需要优先验证的机制。"
                    ),
                },
                {"id": "headline_metrics", "type": "metric-strip", "cardIds": ["depth_drop", "drop_delay", "lift_share", "adaptation_limit", "sample_hold"]},
                {
                    "id": "event_result",
                    "type": "markdown",
                    "sourceId": "analysis_dataset",
                    "body": (
                        "## 大幅下落与速度切换处在同一个 0.5 s 窗口\n\n"
                        "最浅点出现在速度参数变化前约 12 ms，说明**最初的反向不是由新速度指令单独触发**；当时深度已经比 0.27 m 目标浅 0.76 cm，"
                        "控制器本来就应开始向目标返回。真正异常的是随后 0.49 s 内继续越过目标并下落 6.60 cm。杆臂项只解释约 −0.28 cm，"
                        "绝大部分是刚体原点真实下移，不是俯仰杆臂造成的假深度。"
                    ),
                },
                {"id": "depth_chart_block", "type": "chart", "chartId": "depth_trace"},
                {
                    "id": "speed_result",
                    "type": "markdown",
                    "sourceId": "analysis_dataset",
                    "body": (
                        "## 速度阶跃同时改变了水动力和可用执行器组合\n\n"
                        "目标切换后，水平速度在约 0.55 s 内由约 2.06 m/s 降到约 1.12 m/s。Fx 指令迅速到达约 −10.4 N，"
                        "但分配器中的两侧推进器推力被约束为非负，因此减速阶段至少一侧推进器在一半的 10 Hz 样本中接近 0 N。"
                        "水翼指令则由约 10–15° 增至 30–38°。这会把深度保持高度集中到速度平方升力模型上。"
                    ),
                },
                {"id": "speed_chart_block", "type": "chart", "chartId": "speed_trace"},
                {
                    "id": "allocation_result",
                    "type": "markdown",
                    "sourceId": "analysis_dataset",
                    "body": (
                        "## 分配器把下落窗口约 85% 的向上 Fz 记在水翼升力账上\n\n"
                        "按分配器公式重算，下落窗口平均约 14.4 N 的向上 Fz 来自水翼升力模型，推进器竖直分量约 2.2 N。"
                        "这里的‘升力’是软件按 `0.5·rho·V²·KL·alpha` 算出的值，不是传感器测量。若水翼部分出水，实际升力可能显著小于模型，"
                        "而 `hydro_allocation_residual` 仍会接近零，因为它比较的是同一模型内的目标与模型输出。"
                    ),
                },
                {"id": "allocation_chart_block", "type": "chart", "chartId": "allocation_composition"},
                {
                    "id": "adaptation_result",
                    "type": "markdown",
                    "sourceId": "analysis_dataset",
                    "body": (
                        "## 学习率已经过快并触限，问题是参数分解而不是学习量不足\n\n"
                        "`HY_D_G3=800` 对应 `u|u|` 回归量，`HY_D_G5=1000` 对应常数项，`HY_D_TDOT_MAX=2 N/s`。"
                        "13 个闭环调试快照中有 9 个 Theta 导数范数触及上限；其中 `u|u|` 参数导数是主要分量。"
                        "在 t≈7.68 s，速度平方项贡献约 −9.53 N、常数项约 −10.24 N；到 t≈8.68 s，速度平方项只剩约 −2.03 N，"
                        "常数项虽增至约 −12.32 N，仍没有完全接替。大 Gamma 不能解决单一速度平台下 `u²` 与常数项近共线的可辨识性，反而让切换时参数和控制量更容易撞限。"
                    ),
                },
                {"id": "adaptive_chart_block", "type": "chart", "chartId": "adaptive_terms"},
                {
                    "id": "hypothesis_result",
                    "type": "markdown",
                    "body": (
                        "## 四个假设中，两个是主机制、一个是放大器、一个需重写\n\n"
                        "下表把‘日志直接证明’和‘机制与现象一致但缺少物理传感器’分开。最重要的修正是："
                        "浮力突减和水翼动升力丢失都发生在出水附近，但本日志无法把二者分开；按当前模型量级，动升力误差比纯静浮力变化更值得优先验证。"
                    ),
                },
                {"id": "hypothesis_table_block", "type": "table", "tableId": "hypothesis_assessment"},
                {
                    "id": "scope_definitions",
                    "type": "markdown",
                    "body": (
                        "## 数据范围与量定义\n\n"
                        "分析对象是 log_431，ULog 时长约 12.98 s，记录器报告 No Dropouts。主闭环区间定义为 Fz/Fx 首次非零到第一次归零，即 t=3.900–10.230 s；"
                        "之后的下落发生在电机/控制输出关闭后，不用于评价闭环稳态。深度使用 NED Down-positive，并按实验固件的动捕轴变换和杆臂补偿重建；"
                        "速度使用 5 帧带真实采样时间戳的线性滑窗。"
                    ),
                },
                {"id": "sampling_table_block", "type": "table", "tableId": "sampling_profile"},
                {
                    "id": "methodology",
                    "type": "markdown",
                    "body": (
                        "## 对齐与重算方法\n\n"
                        "先从 ULog 参数变更记录取得 `HY_SPEED_SP` 的切换时间，再把动捕、姿态、Hydro 速度、Fz/Fx、分配残差、Hydro 电机和最终舵机按时间对齐。"
                        "深度由 `p_ned=[-z_received,-y_received,-x_received]` 与 Body-FRD 杆臂旋转重建；滑窗速度用最近 5 个动捕样本做时间戳线性拟合。"
                        "分配模型按日志参数独立重算：两侧水翼升力对上游 Fz 的贡献为 `-sum(L)`，推进器分量为 `-sum(T·sin(theta+gamma))`。"
                        "重算模型 Fz 与日志中的‘指令减残差’高度一致，但这只验证软件模型链路，不验证真实水动力。"
                    ),
                },
                {
                    "id": "limitations",
                    "type": "markdown",
                    "body": (
                        "## 限制、反例与稳健性\n\n"
                        "- 没有浸没率/水线、真实舵角、单电机 RPM、电流或推力，因此不能给升力偏差和浮力突变量各自定量。\n"
                        "- ULog 的 `ver_sw` 是 Git 提交哈希，但实验固件显然包含该提交之外的工作区改动；字段映射同时用日志数值和当前同系列源码交叉确认。\n"
                        "- 2 Hz `debug_array` 只能统计参数导数快照，不能恢复所有 100 Hz 自适应轨迹；9/13 触限是下界式证据，不是精确占空比。\n"
                        "- 最浅点比速度参数切换早约 12 ms，且当时已比目标浅，因此不能把‘开始回落’完全归因于速度阶跃；结论针对的是随后异常大的 6.60 cm 下落。\n"
                        "- 100 Hz 对 20 Hz 零阶保持不会自动把连续时间学习率放大 5 倍，因为每次积分 dt 仍约 10 ms；风险来自测量陈旧、相位延迟和在同一旧创新上继续演化，而不是简单重复计数。"
                    ),
                },
                {
                    "id": "next_steps",
                    "type": "markdown",
                    "body": (
                        "## 建议的最小判别实验\n\n"
                        "1. **先固定速度、保证水翼完全浸没，只开深度常数项学习。** 暂时令深度 `G3(u|u|)=0`，其余耦合项也保持 0，仅验证 G5 能否在两个固定速度平台分别维持深度；不要继续提高 G5 或 `HY_D_TDOT_MAX`。\n"
                        "2. **再冻结深度自适应做一次 2→1 m/s 速度切换。** 若 6 cm 级下落仍存在，主因在分配/水动力/浮力，而不是在线参数追赶。\n"
                        "3. **做分配器升力 A/B。** 在确认推进器矢量有足够垂向余量后，低风险约束试验中把分配器的升力信用显著减小；若下落明显减轻且执行器余量足够，说明原模型过度依赖水翼升力。长期方案应加入由水线和几何决定的浸没系数，而不是只改 `KL`。\n"
                        "4. **分开 100 Hz 控制传播与测量驱动的参数更新。** 参考模型和输出仍可 100 Hz 运行；参数创新应记录 `mocap_new` 与测量年龄，只在新测量或有效观测器更新时积分，并用真实累计 dt 保持学习率的时间单位。\n"
                        "5. **补充实测量。** 至少记录两侧舵角反馈、RPM/电流、已知水面相对深度或浸没率；没有这些量，升力误差与浮力突减永远不可辨。"
                    ),
                },
                {
                    "id": "further_questions",
                    "type": "markdown",
                    "body": (
                        "## 仍需回答的问题\n\n"
                        "- 动捕 NED 原点是否精确对应水面？水翼相对控制深度参考点的 z 几何位置和排水体积曲线是什么？\n"
                        "- 速度切换实验中是否有视频能给出左右水翼出水的准确时刻与浸没比例？\n"
                        "- 物理推进器是否允许反推；如果不允许，速度 MRAC 的负 Fx 下限是否应由可实现分配域约束？\n"
                        "- `HY_D_G3` 的目标是补偿真实的速度平方垂向扰动，还是在吸收分配器升力模型误差？两者不应由同一个在线参数长期混合承担。"
                    ),
                },
            ],
        },
        "snapshot": {
            "version": 1,
            "generatedAt": now_iso,
            "status": "ready",
            "datasets": report_datasets,
        },
        "sources": sources,
    }
    return metrics, artifact


def main() -> None:
    """
    功能：运行完整分析并写出可复核指标与 canonical report artifact。
    输入输出参数：无命令行参数；输出 metrics.json 与 artifact.json 到脚本目录。
    用法：在仓库根目录执行 python3 analysis/.../analyze_mrac_dynamic.py。
    """
    metrics, artifact = build_diagnosis()
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    (OUTPUT_DIR / "metrics.json").write_text(json.dumps(metrics, ensure_ascii=False, indent=2) + "\n")
    (OUTPUT_DIR / "artifact.json").write_text(json.dumps(artifact, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(metrics, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
