#!/usr/bin/env python3
"""从 2026-07-27 Hydro 飞行日志生成可复核的诊断指标与报告数据。"""

from __future__ import annotations

import json
import math
import sqlite3
from pathlib import Path
from typing import Any

import numpy as np
import pandas as pd
from pyulog import ULog


REPO_ROOT = Path(__file__).resolve().parents[2]
CSV_DIR = REPO_ROOT / "csv" / "20260727"
ULG_PATH = REPO_ROOT / "20260727" / "log_141_2026-7-28-19-46-48.ulg"
OUTPUT_DIR = Path(__file__).resolve().parent
SQLITE_PATH = OUTPUT_DIR / "analysis.sqlite"

DATASET_QUERIES = {
    "pulse_window": (
        'SELECT "相对时间_ms", "Fx指令_N", "Fz指令_N" '
        'FROM pulse_window ORDER BY "相对时间_ms"'
    ),
    "tail_risk": (
        'SELECT "风险指标", "样本占比_percent" '
        "FROM tail_risk ORDER BY rowid"
    ),
    "yaw_response": (
        'SELECT "摇杆区间", "累计暴露_s", "偏航角速度目标_rad_s", '
        '"实际偏航角速度_rad_s", "实际目标比_percent", "偏航力矩指令_Nm", '
        '"两电机PWM差中位数_us" FROM yaw_response ORDER BY rowid'
    ),
    "summary_metrics": (
        'SELECT "指标", "数值", "单位" FROM summary_metrics ORDER BY rowid'
    ),
}


def topic_path(topic: str) -> Path:
    """功能：按 uORB 话题名查找本次日志对应的唯一 CSV 文件。

    输入输出参数：
    - topic：uORB 话题名，例如 ``hydro_thrust_setpoint``。
    - 返回值：该话题 CSV 的绝对路径；文件不唯一时抛出异常。

    用法：``path = topic_path("actuator_servos")``。
    """
    matches = sorted(CSV_DIR.glob(f"*_{topic}_*.csv"))

    if len(matches) != 1:
        raise RuntimeError(f"话题 {topic!r} 应有且仅有一个 CSV，实际找到 {len(matches)} 个")

    return matches[0]


def read_topic(topic: str) -> pd.DataFrame:
    """功能：读取话题 CSV，并生成统一的秒时间列 ``time_s``。

    输入输出参数：
    - topic：uORB 话题名。
    - 返回值：按时间排序的 DataFrame，``time_s`` 单位为秒。

    用法：``thrust = read_topic("hydro_thrust_setpoint")``。
    """
    frame = pd.read_csv(topic_path(topic))
    frame["time_s"] = frame["timestamp"].astype(float) * 1e-6
    return frame.sort_values("time_s").reset_index(drop=True)


def merge_nearest(
    left: pd.DataFrame,
    right: pd.DataFrame,
    right_columns: list[str],
    tolerance_s: float,
    suffix: str,
) -> pd.DataFrame:
    """功能：按时间把低频/高频话题做最近邻对齐，避免按行号错误配对。

    输入输出参数：
    - left：作为采样时间基准的 DataFrame。
    - right：被对齐的 DataFrame。
    - right_columns：需要从 right 带入的字段。
    - tolerance_s：允许的最大时间差，单位秒。
    - suffix：字段重名时使用的后缀。
    - 返回值：包含对齐字段的新 DataFrame。

    用法：``merge_nearest(thrust, manual, ["throttle"], 0.3, "_manual")``。
    """
    return pd.merge_asof(
        left.sort_values("time_s"),
        right[["time_s", *right_columns]].sort_values("time_s"),
        on="time_s",
        direction="nearest",
        tolerance=tolerance_s,
        suffixes=("", suffix),
    )


def percentage(mask: pd.Series | np.ndarray) -> float:
    """功能：把布尔条件转换为百分比，并忽略空集合。

    输入输出参数：
    - mask：布尔 Series 或 ndarray。
    - 返回值：条件为真的百分比；空集合返回 NaN。

    用法：``percentage(servos["control[2]"].abs() >= 0.99)``。
    """
    values = np.asarray(mask, dtype=bool)
    return float(values.mean() * 100.0) if values.size else math.nan


def load_parameters() -> dict[str, float]:
    """功能：从原始 ULog 读取本次飞行的参数快照。

    输入输出参数：
    - 无输入参数。
    - 返回值：参数名到数值的映射。

    用法：``params = load_parameters(); max_thrust = params["HY_MAX_THRUST"]``。
    """
    return dict(ULog(str(ULG_PATH)).initial_parameters)


def build_metrics() -> tuple[dict[str, Any], dict[str, list[dict[str, Any]]]]:
    """功能：计算电机脉冲、偏航饱和和尾翼顶舵的诊断指标与图表数据。

    输入输出参数：
    - 无输入参数，数据源固定为本目录对应的 log_141。
    - 返回值：``(metrics, datasets)``；前者是汇总指标，后者供报告图表使用。

    用法：``metrics, datasets = build_metrics()``。
    """
    params = load_parameters()
    thrust = read_topic("hydro_thrust_setpoint")
    torque = read_topic("hydro_torque_setpoint")
    manual = read_topic("manual_control_setpoint")
    debug = read_topic("debug_array")
    servos = read_topic("actuator_servos")
    outputs = read_topic("actuator_outputs")
    rates_sp = read_topic("vehicle_rates_setpoint")
    angular_velocity = read_topic("vehicle_angular_velocity")
    battery = read_topic("battery_status")

    max_thrust = float(params["HY_MAX_THRUST"])
    battery_scale_enabled = int(params["HY_BAT_SCALE_EN"])
    yaw_arm_left = float(params["HY_VXRT0_YAW_R"])
    yaw_arm_right = float(params["HY_VXRT1_YAW_R"])
    tail_angle_limit = float(params["HY_TAIL_MAX_A"])
    tail_gain = float(params["HY_PIT_TQ2ACT"])
    tail_trim = float(params["CA_SV_CS2_TRIM"])

    thrust_manual = merge_nearest(thrust, manual, ["throttle", "yaw"], 0.30, "_manual")
    thrust_manual = merge_nearest(thrust_manual, battery, ["scale"], 0.30, "_battery")
    thrust_manual = merge_nearest(thrust_manual, torque, ["xyz[2]"], 0.03, "_torque")
    full_throttle = thrust_manual[thrust_manual["throttle"] >= 0.95].copy()
    high_branch = full_throttle[full_throttle["xyz[0]"] > 50.0].copy()
    low_branch = full_throttle[full_throttle["xyz[0]"] <= 0.0].copy()

    # 推进器分配的闭式解：F1=0.5*Fx-5*N，F2=0.5*Fx+5*N（当前力臂为 ±0.1 m）。
    denominator = yaw_arm_left - yaw_arm_right
    high_branch["motor_1_force_n"] = -(
        high_branch["xyz[2]_torque"] + yaw_arm_right * high_branch["xyz[0]"]
    ) / denominator
    high_branch["motor_2_force_n"] = (
        high_branch["xyz[2]_torque"] + yaw_arm_left * high_branch["xyz[0]"]
    ) / denominator
    both_motors_over_limit = (
        (high_branch["motor_1_force_n"] > max_thrust)
        & (high_branch["motor_2_force_n"] > max_thrust)
    )

    # 连续的低推力样本段长度用于区分随机异常与固定周期分支切换。
    low_mask = (full_throttle["xyz[0]"] <= 0.0).to_numpy()
    low_run_lengths: list[int] = []
    current_run = 0

    for is_low in low_mask:
        if is_low:
            current_run += 1
        elif current_run:
            low_run_lengths.append(current_run)
            current_run = 0

    if current_run:
        low_run_lengths.append(current_run)

    # debug_array 的 data[9]/data[11] 是旧日志中滑窗 body 速度 u/w。
    debug["speed_squared"] = debug["data[9]"] ** 2 + debug["data[11]"] ** 2
    finite_speed = debug[np.isfinite(debug["speed_squared"])].copy()
    finite_speed = merge_nearest(finite_speed, torque, ["xyz[1]"], 0.03, "_torque")
    finite_speed["required_tail_angle_rad"] = (
        -finite_speed["xyz[1]"] / (tail_gain * finite_speed["speed_squared"])
    )
    finite_speed["tail_authority_ratio"] = (
        finite_speed["required_tail_angle_rad"].abs() / tail_angle_limit
    )

    servos_torque = merge_nearest(servos, torque, ["xyz[1]"], 0.03, "_torque")
    servos_torque["fallback_tail"] = np.clip(
        np.clip(-servos_torque["xyz[1]"] / tail_gain, -tail_angle_limit, tail_angle_limit)
        / tail_angle_limit
        + tail_trim,
        -1.0,
        1.0,
    )
    fallback_match = (
        (servos_torque["control[2]"] - servos_torque["fallback_tail"]).abs() <= 0.03
    )

    # 驱动启动最初 0.5 s 的 actuator_outputs 报告值异常大，不纳入物理 PWM 占比。
    stable_outputs = outputs[outputs["time_s"] >= outputs["time_s"].min() + 0.5].copy()
    tail_pwm = stable_outputs["output[8]"]
    output_sample_period_s = float(stable_outputs["time_s"].diff().median())

    yaw_rows: list[dict[str, Any]] = []

    for label, yaw_test in [
        ("yaw=-1", lambda row: row["yaw"] <= -0.90),
        ("yaw=+1", lambda row: row["yaw"] >= 0.90),
    ]:
        selected = merge_nearest(
            stable_outputs, manual, ["throttle", "yaw"], 0.30, "_manual"
        )
        selected = selected[(selected["throttle"] >= 0.95) & yaw_test(selected)].copy()
        selected = merge_nearest(selected, rates_sp, ["yaw"], 0.05, "_rate_sp")
        selected = merge_nearest(selected, angular_velocity, ["xyz[2]"], 0.05, "_gyro")
        selected = merge_nearest(selected, torque, ["xyz[2]"], 0.03, "_torque")
        setpoint = selected["yaw_rate_sp"]
        actual = selected["xyz[2]"]
        yaw_rows.append(
            {
                "摇杆区间": label,
                "累计暴露_s": round(float(len(selected) * output_sample_period_s), 2),
                "偏航角速度目标_rad_s": round(float(setpoint.median()), 4),
                "实际偏航角速度_rad_s": round(float(actual.median()), 4),
                "实际目标比_percent": round(
                    float((actual.abs() / setpoint.abs().replace(0.0, np.nan)).median() * 100.0),
                    2,
                ),
                "偏航力矩指令_Nm": round(float(selected["xyz[2]_torque"].median()), 4),
                "两电机PWM差中位数_us": round(
                    float((selected["output[3]"] - selected["output[4]"]).median()), 1
                ),
            }
        )

    # 选择一个完整的 20 Hz 脉冲片段，图中时间相对窗口首样本，便于直接观察 40 ms 高、10 ms 低。
    pulse_window = full_throttle[
        (full_throttle["time_s"] >= 1282.70) & (full_throttle["time_s"] <= 1283.30)
    ].copy()
    pulse_window["相对时间_ms"] = (
        (pulse_window["time_s"] - pulse_window["time_s"].min()) * 1000.0
    ).round(1)
    pulse_rows = [
        {
            "相对时间_ms": float(row["相对时间_ms"]),
            "Fx指令_N": round(float(row["xyz[0]"]), 3),
            "Fz指令_N": round(float(row["xyz[2]"]), 3),
        }
        for _, row in pulse_window.iterrows()
    ]

    tail_risk_rows = [
        {
            "风险指标": "按实测V²计算需超过±0.7 rad",
            "样本占比_percent": round(
                percentage(finite_speed["tail_authority_ratio"] > 1.0), 2
            ),
        },
        {
            "风险指标": "最终尾舵|control|≥0.8",
            "样本占比_percent": round(
                percentage(servos["control[2]"].abs() >= 0.8), 2
            ),
        },
        {
            "风险指标": "最终尾舵到达归一化端点",
            "样本占比_percent": round(
                percentage(servos["control[2]"].abs() >= 0.99), 2
            ),
        },
        {
            "风险指标": "物理输出达到1800 µs",
            "样本占比_percent": round(percentage(tail_pwm >= 1799.0), 2),
        },
    ]

    finite_v2 = finite_speed["speed_squared"]
    battery_scale = high_branch["scale"]
    expected_single_scale = high_branch["throttle"] * (2.0 * max_thrust) * battery_scale
    expected_double_scale = expected_single_scale * battery_scale
    sample_period_s = float(full_throttle["time_s"].diff().median())

    metrics: dict[str, Any] = {
        "log_duration_s": round(float(thrust["time_s"].max() - thrust["time_s"].min()), 2),
        "full_throttle_samples": int(len(full_throttle)),
        "full_throttle_exposure_s": round(float(len(full_throttle) * sample_period_s), 2),
        "high_branch_percent": round(percentage(full_throttle["xyz[0]"] > 50.0), 2),
        "low_branch_percent": round(percentage(full_throttle["xyz[0]"] <= 0.0), 2),
        "high_fx_mean_n": round(float(high_branch["xyz[0]"].mean()), 2),
        "high_fx_median_n": round(float(high_branch["xyz[0]"].median()), 2),
        "low_fx_mean_n": round(float(low_branch["xyz[0]"].mean()), 2),
        "low_run_median_samples": float(np.median(low_run_lengths)),
        "low_pulse_frequency_hz": round(float(len(low_run_lengths) / (len(full_throttle) * sample_period_s)), 2),
        "both_motors_over_limit_percent": round(percentage(both_motors_over_limit), 2),
        "double_scale_ratio_median": round(
            float((high_branch["xyz[0]"] / expected_double_scale).median()), 4
        ),
        "single_scale_ratio_median": round(
            float((high_branch["xyz[0]"] / expected_single_scale).median()), 4
        ),
        "battery_scale_enabled": battery_scale_enabled,
        "battery_scale_median": round(float(battery_scale.median()), 4),
        "finite_sliding_speed_percent": round(
            percentage(np.isfinite(debug["speed_squared"])), 2
        ),
        "finite_speed_median_m_s": round(float(np.sqrt(finite_v2).median()), 4),
        "finite_v2_median": round(float(finite_v2.median()), 5),
        "finite_v2_below_0_1_percent": round(percentage(finite_v2 < 0.1), 2),
        "tail_formula_saturation_percent": round(
            percentage(finite_speed["tail_authority_ratio"] > 1.0), 2
        ),
        "tail_authority_ratio_median": round(
            float(finite_speed["tail_authority_ratio"].median()), 2
        ),
        "tail_authority_ratio_over_10_percent": round(
            percentage(finite_speed["tail_authority_ratio"] > 10.0), 2
        ),
        "tail_control_median": round(float(servos["control[2]"].median()), 4),
        "tail_control_abs_0_8_percent": round(
            percentage(servos["control[2]"].abs() >= 0.8), 2
        ),
        "tail_control_endpoint_percent": round(
            percentage(servos["control[2]"].abs() >= 0.99), 2
        ),
        "fallback_tail_match_percent": round(percentage(fallback_match), 2),
        "tail_pwm_median_us": round(float(tail_pwm.median()), 1),
        "tail_pwm_max_percent": round(percentage(tail_pwm >= 1799.0), 2),
        "tail_output_rate_hz": int(params["PWM_MAIN_TIM0"]),
        "tail_trim": tail_trim,
        "tail_angle_limit_rad": tail_angle_limit,
        "tail_gain": tail_gain,
    }

    summary_rows = [
        {"指标": "满油门高推力段 Fx 中位数", "数值": metrics["high_fx_median_n"], "单位": "N"},
        {"指标": "高段两推进器同时超过30 N", "数值": metrics["both_motors_over_limit_percent"], "单位": "%"},
        {"指标": "滑窗速度有效日志样本", "数值": metrics["finite_sliding_speed_percent"], "单位": "%"},
        {"指标": "实测V²下尾翼理论饱和", "数值": metrics["tail_formula_saturation_percent"], "单位": "%"},
        {"指标": "最终尾舵|control|≥0.8", "数值": metrics["tail_control_abs_0_8_percent"], "单位": "%"},
        {"指标": "尾舵物理输出达到1800 µs", "数值": metrics["tail_pwm_max_percent"], "单位": "%"},
    ]
    datasets = {
        "pulse_window": pulse_rows,
        "tail_risk": tail_risk_rows,
        "yaw_response": yaw_rows,
        "summary_metrics": summary_rows,
    }
    return metrics, datasets


def materialize_datasets(
    datasets: dict[str, list[dict[str, Any]]],
) -> dict[str, list[dict[str, Any]]]:
    """功能：把派生数据写入 SQLite，并用报告声明的实际 SQL 重新读取快照。

    输入输出参数：
    - datasets：``build_metrics`` 生成的有界数据集。
    - 返回值：由 ``DATASET_QUERIES`` 实际查询得到的报告快照。

    用法：``snapshot = materialize_datasets(datasets)``。
    """
    queried: dict[str, list[dict[str, Any]]] = {}

    with sqlite3.connect(SQLITE_PATH) as connection:
        for dataset_name, rows in datasets.items():
            pd.DataFrame(rows).to_sql(
                dataset_name, connection, if_exists="replace", index=False
            )

        for dataset_name, sql in DATASET_QUERIES.items():
            queried[dataset_name] = pd.read_sql_query(sql, connection).to_dict(
                orient="records"
            )

    return queried


def build_artifact(metrics: dict[str, Any], datasets: dict[str, list[dict[str, Any]]]) -> dict[str, Any]:
    """功能：把诊断结果组装成 Data Analytics 可移植报告协议。

    输入输出参数：
    - metrics：``build_metrics`` 生成的汇总指标。
    - datasets：图表和表格使用的有界快照。
    - 返回值：可序列化为 ``artifact.json`` 的字典。

    用法：``artifact = build_artifact(metrics, datasets)``。
    """
    source_csv = {
        "id": "csv_log141",
        "label": "log_141 CSV 导出",
        "path": "csv/20260727",
        "query": {
            "language": "python",
            "description": "按 timestamp 最近邻对齐 thrust、torque、manual、debug_array、actuator_servos 与 actuator_outputs。",
            "executed_at": "2026-07-28T00:00:00+08:00",
            "metric_definitions": [
                "满油门：manual_control_setpoint.throttle >= 0.95",
                "高推力分支：hydro_thrust_setpoint.xyz[0] > 50 N",
                "尾舵端点：abs(actuator_servos.control[2]) >= 0.99",
            ],
        },
    }
    source_code = {
        "id": "control_code",
        "label": "当前 Hydro 控制与分配代码",
        "path": "src/modules/hydro_pos_control/HydroPositionControl.cpp",
        "query": {
            "language": "cpp",
            "description": "速度有效性、手动回退、电池补偿、推进器闭式分配及尾翼 V² 换算公式。",
            "executed_at": "2026-07-28T00:00:00+08:00",
        },
    }
    sql_sources = {
        dataset_name: {
            "id": f"sql_{dataset_name}",
            "label": f"{dataset_name} 报告查询",
            "path": "analysis/20260727_hydro_diagnosis/analysis.sqlite",
            "query": {
                "engine": "sqlite",
                "sql": sql,
                "description": "从 Python 时间对齐结果物化的 SQLite 表中读取报告有界快照。",
                "executed_at": "2026-07-28T00:00:00+08:00",
            },
        }
        for dataset_name, sql in DATASET_QUERIES.items()
    }
    report_sources = [source_csv, source_code, *sql_sources.values()]
    title = "# 2026-07-27 Hydro 动捕进入后推进器与尾翼故障诊断"
    executive = f"""## 技术结论

进入动捕范围后，旧速度生命周期使 100 Hz 控制循环约每 50 ms 在两条分支间切换：约 40 ms 发布 **{metrics['high_fx_mean_n']:.2f} N** 的高 Fx，随后 10 ms 发布约 **{metrics['low_fx_mean_n']:.2f} N**。该 {metrics['low_pulse_frequency_hz']:.2f} Hz 推力脉冲与低沉、吃力的声音一致。

高段 Fx 中位数为 **{metrics['high_fx_median_n']:.2f} N**，已经超过两个 30 N 推进器合计 60 N 的物理上限；按本次 ±0.1 m 力臂计算，**{metrics['both_motors_over_limit_percent']:.2f}%** 的高段样本要求两个推进器同时超过 30 N。因此公共推力把两个电机都顶到上限，偏航没有差动余量。增加油门或偏航增益不会解决，反而加重饱和。

尾翼烧毁不能仅靠日志证明电气失效原因，因为没有舵机电源电流、温度和堵转电流。但日志证明了危险的软件工况：实测低速下尾翼公式在 **{metrics['tail_formula_saturation_percent']:.2f}%** 的速度样本中要求超过 ±{metrics['tail_angle_limit_rad']:.1f} rad；最终尾舵 **{metrics['tail_control_abs_0_8_percent']:.2f}%** 的样本位于 80% 以上舵量，且输出频率为 **{metrics['tail_output_rate_hz']} Hz**。这会使无有效水动力的尾翼长期顶住机械端点，最可能通过持续堵转/高保持电流烧毁。"""
    findings = f"""## 关键证据与机制

1. **速度并非持续有效。** 旧 `debug_array` 中滑窗 body 速度仅 {metrics['finite_sliding_speed_percent']:.2f}% 的记录为有限值；中位速度只有 {metrics['finite_speed_median_m_s']:.4f} m/s。动捕约 20 Hz、控制循环约 100 Hz，旧实现只在新动捕帧到达的那一轮保留速度，其余轮次把 `_u/_w/_hdot` 写回 NaN。
2. **推力出现固定周期脉冲。** 满油门共 {metrics['full_throttle_exposure_s']:.2f} s：高段占 {metrics['high_branch_percent']:.2f}%，非正 Fx 段占 {metrics['low_branch_percent']:.2f}%；每个低段恰好 1 个 10 ms 样本，频率约 {metrics['low_pulse_frequency_hz']:.2f} Hz。这不是随机噪声。
3. **无差动余量。** 推进器闭式解为 `F1=0.5·Fx-5·N`、`F2=0.5·Fx+5·N`。当 Fx 已高于 60 N 时，两侧共同饱和，偏航指令只能被裁掉。
4. **电池补偿重复施加。** `HY_BAT_SCALE_EN=1` 时，高段 `Fx/(摇杆×60×scale²)` 中位数为 {metrics['double_scale_ratio_median']:.4f}，而只除一次 scale 得 {metrics['single_scale_ratio_median']:.4f}。当前 STAB 无效状态回退代码仍先乘 `_battery_scale`，消息出口又乘一次。
5. **尾翼低速模型发散。** `tail_angle=-M/(0.64·V²)` 没有可用最低速度门槛；实测 V² 中位数仅 {metrics['finite_v2_median']:.5f} (m/s)²，所需舵角/限幅中位比达到 {metrics['tail_authority_ratio_median']:.1f} 倍。再叠加 `CA_SV_CS2_TRIM={metrics['tail_trim']:.1f}`，最终输出进一步偏向同一端点。"""
    scope = """## 范围、数据与定义

- 主数据：`csv/20260727/log_141_2026-7-28-19-46-48_*.csv`，对应原始 `20260727/log_141_2026-7-28-19-46-48.ulg`。
- ULog 时长约 233 s，`ulog_info` 报告无 dropout；动捕话题约 19.9 Hz，控制期望力约 100 Hz，执行器日志约 10 Hz。
- 本 ULog 没有 `hydro_velocity`，因此 V² 使用旧 `debug_array.data[9]` 与 `data[11]` 推导。后续日志应直接记录新加入的 `hydro_velocity`。
- “端点”定义为 `abs(actuator_servos.control[2]) >= 0.99`；物理尾舵通道为 `PWM_MAIN_FUNC9=203`，范围 1200–1800 µs，且通道 9 被反向。"""
    methodology = """## 方法

所有时间序列先按 `timestamp` 转为秒，再使用有容差的最近邻时间对齐；没有按 CSV 行号拼接。满油门定义为 `throttle>=0.95`。推进器饱和用日志参数的力臂和单电机 30 N 上限重算；尾翼风险用日志中的 pitch 力矩、滑窗 body 速度以及 `HY_PIT_TQ2ACT=0.64`、`HY_TAIL_MAX_A=0.7 rad` 重算。启动最初 0.5 s 的 `actuator_outputs` 异常报告值不计入 PWM 占比。"""
    limitations = """## 局限与不确定性

- 日志 141 的动捕话题从头到尾持续发布，因此“完全离开动捕视野时仍有明显差动”的对照不在同一份日志中；该部分由控制代码路径支持，不是本日志直接实证。
- `debug_array` 只有约 2 Hz，不能覆盖每一个 100 Hz 速度周期；但高频 `hydro_thrust_setpoint` 直接记录了 20 Hz 分支脉冲。
- `actuator_servos` 和 `actuator_outputs` 约 10 Hz，端点占比可能受混叠影响。
- 没有舵机母线电压、电流、温度和机械行程传感器，所以只能把“持续堵转/高保持电流”判为最可能机制，不能排除 BEC 过压、舵机频率不兼容、进水或机械卡死。"""
    actions = """## 建议的处理顺序

1. **先停用尾舵带载试验。** 断开舵臂或使用限流电源，无桨验证通道方向、1200/1800 µs 对应的真实机械角和堵转电流。
2. **修速度生命周期和重复电池补偿。** 速度估计就绪后在两次动捕帧之间保持最后有效值；STAB 无效状态回退只在消息出口乘一次 `_battery_scale`。修复后检查 Fx 不再出现 40 ms 高、10 ms 低。
3. **为偏航保留推进器余量。** 在进入单电机 30 N 限幅前，对公共 Fx 做差动感知的去饱和；不能仅继续提高油门或 yaw 增益。
4. **给尾翼增加低速保护。** 在低于可产生水动力的 V² 门槛时回中或限制力矩请求，禁止直接除以极小 V²；去掉 Hydro 已独立控制通道上的 `CA_SV_CS2_TRIM=-0.3`，或把配平合并到唯一一处。
5. **核对舵机规格。** 若舵机只支持 50 Hz，将对应定时器组改为额定频率；确认 BEC 电压、持续/堵转电流、进水防护和机械端点。
6. **复测日志。** 记录 `hydro_velocity`、高频执行器输出、舵机供电电流；验收条件包括 Fx 无 20 Hz 脉冲、满油门仍保留可测的左右差动、尾舵不长期停在端点。"""
    questions = """## 尚待回答的问题

- 烧毁舵机的型号、额定电压、允许刷新率、堵转电流是多少？
- 尾舵在 1200/1800 µs 时是否已经触碰机械限位？
- BEC 额定电流和实测舵机母线电压是多少？
- 下一次复测能否同时记录舵机电流和新 `hydro_velocity` 话题？"""

    return {
        "ok": True,
        "widget_type": "artifact",
        "surface": "report",
        "manifest": {
            "version": 1,
            "surface": "report",
            "title": "2026-07-27 Hydro 动捕进入后推进器与尾翼故障诊断",
            "description": "基于 log_141 的控制分支、推进器饱和与尾翼低速顶舵诊断。",
            "generatedAt": "2026-07-28T00:00:00+08:00",
            "sources": report_sources,
            "cards": [
                {
                    "id": "card_motor_overlimit",
                    "dataset": "summary_metrics",
                    "sourceId": "sql_summary_metrics",
                    "filter": {"指标": "高段两推进器同时超过30 N"},
                    "metrics": [{"label": "两电机同时超限 (%)", "field": "数值", "format": "number"}],
                },
                {
                    "id": "card_tail_formula",
                    "dataset": "summary_metrics",
                    "sourceId": "sql_summary_metrics",
                    "filter": {"指标": "实测V²下尾翼理论饱和"},
                    "metrics": [{"label": "尾翼理论饱和 (%)", "field": "数值", "format": "number"}],
                },
                {
                    "id": "card_tail_endpoint",
                    "dataset": "summary_metrics",
                    "sourceId": "sql_summary_metrics",
                    "filter": {"指标": "尾舵物理输出达到1800 µs"},
                    "metrics": [{"label": "PWM 到达上端 (%)", "field": "数值", "format": "number"}],
                },
            ],
            "charts": [
                {
                    "id": "chart_pulse",
                    "title": "满油门时 Fx 出现固定 20 Hz 分支脉冲",
                    "subtitle": "代表性 0.6 s 窗口；约 40 ms 高推力后出现一个 10 ms 非正推力样本",
                    "intent": "trend",
                    "question": "进入动捕后，期望力是否存在与动捕频率一致的周期跳变？",
                    "rationale": "高频原始期望力比低频执行器日志更能直接识别控制分支跳变。",
                    "type": "line",
                    "dataset": "pulse_window",
                    "sourceId": "sql_pulse_window",
                    "encodings": {
                        "x": {"field": "相对时间_ms", "type": "quantitative", "label": "相对时间", "unit": "ms"},
                        "y": {"fields": ["Fx指令_N", "Fz指令_N"], "type": "quantitative", "label": "期望力", "unit": "N"},
                    },
                    "xAxisTitle": "相对时间 (ms)",
                    "yAxisTitle": "期望力 (N)",
                    "referenceLines": [{"axis": "y", "value": 60, "label": "两电机合计物理上限 60 N", "color": "red"}],
                    "layout": "full",
                    "maxRows": 100,
                },
                {
                    "id": "chart_tail_risk",
                    "title": "尾翼低速饱和与端点暴露",
                    "subtitle": "各指标分母不同，属于风险证据对比而非互斥构成",
                    "intent": "comparison",
                    "question": "尾翼是否长期处于可能导致堵转发热的高舵量工况？",
                    "rationale": "同时呈现模型需求、归一化指令和物理 PWM，避免只看单一层级。",
                    "type": "horizontalBar",
                    "dataset": "tail_risk",
                    "sourceId": "sql_tail_risk",
                    "encodings": {
                        "x": {"field": "风险指标", "type": "nominal", "label": "风险指标"},
                        "y": {"field": "样本占比_percent", "type": "quantitative", "label": "样本占比", "unit": "%"},
                    },
                    "xAxisTitle": "风险指标",
                    "yAxisTitle": "样本占比 (%)",
                    "layout": "full",
                    "maxRows": 20,
                },
            ],
            "tables": [
                {
                    "id": "table_yaw",
                    "title": "满油门大偏航摇杆下的角速度响应",
                    "subtitle": "目标明显、实际响应接近零；推进器差动被公共推力饱和压缩",
                    "dataset": "yaw_response",
                    "sourceId": "sql_yaw_response",
                    "layout": "full",
                    "density": "dense",
                    "columns": [
                        {"field": "摇杆区间", "label": "摇杆区间", "type": "text"},
                        {"field": "累计暴露_s", "label": "累计暴露 (s)", "format": "number"},
                        {"field": "偏航角速度目标_rad_s", "label": "目标 (rad/s)", "format": "number"},
                        {"field": "实际偏航角速度_rad_s", "label": "实际 (rad/s)", "format": "number"},
                        {"field": "实际目标比_percent", "label": "实际/目标 (%)", "format": "number"},
                        {"field": "偏航力矩指令_Nm", "label": "N 指令 (N·m)", "format": "number"},
                        {"field": "两电机PWM差中位数_us", "label": "电机PWM差中位数 (µs)", "format": "number"},
                    ],
                }
            ],
            "blocks": [
                {"id": "title", "type": "markdown", "body": title, "layout": "full"},
                {"id": "executive", "type": "markdown", "body": executive, "layout": "full", "sourceId": "csv_log141"},
                {"id": "metric_strip", "type": "metric-strip", "cardIds": ["card_motor_overlimit", "card_tail_formula", "card_tail_endpoint"], "layout": "full"},
                {"id": "findings", "type": "markdown", "body": findings, "layout": "full", "sourceId": "csv_log141"},
                {"id": "pulse", "type": "chart", "chartId": "chart_pulse", "layout": "full"},
                {"id": "yaw", "type": "table", "tableId": "table_yaw", "layout": "full"},
                {"id": "tail_risk", "type": "chart", "chartId": "chart_tail_risk", "layout": "full"},
                {"id": "scope", "type": "markdown", "body": scope, "layout": "full", "sourceId": "csv_log141"},
                {"id": "methodology", "type": "markdown", "body": methodology, "layout": "full", "sourceId": "csv_log141"},
                {"id": "limitations", "type": "markdown", "body": limitations, "layout": "full"},
                {"id": "actions", "type": "markdown", "body": actions, "layout": "full"},
                {"id": "questions", "type": "markdown", "body": questions, "layout": "full"},
            ],
        },
        "snapshot": {
            "version": 1,
            "generatedAt": "2026-07-28T00:00:00+08:00",
            "status": "ready",
            "datasets": datasets,
        },
        "sources": report_sources,
    }


def main() -> None:
    """功能：生成 ``metrics.json`` 与报告构建入口 ``artifact.json``。

    输入输出参数：
    - 无输入参数。
    - 无返回值；输出文件写入脚本所在目录。

    用法：在仓库根目录运行
    ``python analysis/20260727_hydro_diagnosis/build_report_data.py``。
    """
    metrics, datasets = build_metrics()
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    queried_datasets = materialize_datasets(datasets)
    artifact = build_artifact(metrics, queried_datasets)
    (OUTPUT_DIR / "metrics.json").write_text(
        json.dumps(metrics, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    (OUTPUT_DIR / "artifact.json").write_text(
        json.dumps(artifact, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )


if __name__ == "__main__":
    main()
