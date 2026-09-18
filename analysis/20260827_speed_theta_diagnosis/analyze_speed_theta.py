#!/usr/bin/env python3
"""重建 log_626 中速度 MRAC 常数项的真实更新，并生成可复核报告数据。"""

import csv
import json
import math
import sqlite3
import statistics
from datetime import datetime, timezone
from pathlib import Path

from pyulog import ULog


ROOT = Path(__file__).resolve().parents[2]
CSV_DIR = ROOT / "csv" / "20260827"
ULOG_PATH = ROOT / "20260827" / "log_626_2026-8-27-23-13-32.ulg"
OUTPUT_DIR = Path(__file__).resolve().parent
LOG_PREFIX = "log_626_2026-8-27-23-13-32"
EPS = 1e-9


def find_topic_csv(topic):
    """
    功能：定位本次实验中指定 uORB 话题导出的唯一 CSV 文件。
    输入输出参数：输入 topic 为话题名字符串；输出为匹配到的 Path。
    用法：find_topic_csv("hydro_experiment_data")。
    """
    matches = sorted(CSV_DIR.glob(f"{LOG_PREFIX}_{topic}_*.csv"))

    if len(matches) != 1:
        raise RuntimeError(f"话题 {topic} 预期恰好一个 CSV，实际找到 {len(matches)} 个")

    return matches[0]


def read_numeric_csv(path):
    """
    功能：读取 PX4 CSV，并把空值以外的字段转换为浮点数。
    输入输出参数：输入 path 为 CSV 路径；输出为按日志顺序排列的字典列表。
    用法：rows = read_numeric_csv(find_topic_csv("debug_array"))。
    """
    rows = []

    with path.open(newline="", encoding="utf-8") as stream:
        for raw_row in csv.DictReader(stream):
            row = {}

            for key, value in raw_row.items():
                row[key] = float(value) if value != "" else math.nan

            rows.append(row)

    return rows


def median_rate_hz(rows):
    """
    功能：用相邻时间戳间隔的中位数估计日志记录频率。
    输入输出参数：输入 rows 为含 timestamp(us) 的日志行；输出为频率 Hz。
    用法：rate = median_rate_hz(experiment_rows)。
    """
    intervals = [
        (rows[index]["timestamp"] - rows[index - 1]["timestamp"]) * 1e-6
        for index in range(1, len(rows))
        if rows[index]["timestamp"] > rows[index - 1]["timestamp"]
    ]
    return 1.0 / statistics.median(intervals)


def load_parameters():
    """
    功能：从原始 ULog 读取本次实验启动时的 PX4 参数。
    输入输出参数：无输入；输出为参数名字到数值的字典。
    用法：params = load_parameters()。
    """
    return dict(ULog(str(ULOG_PATH)).initial_parameters)


def limit_vector_norm(values, maximum):
    """
    功能：复现 SpeedMRAC 对五维 Theta 导数或参数向量的欧氏范数限制。
    输入输出参数：values 为五维列表，maximum 为上限；输出为限幅后的新列表。
    用法：limited = limit_vector_norm(raw_dot, params["HY_V_TDOT_MAX"])。
    """
    norm = math.sqrt(sum(value * value for value in values))

    if maximum > 0.0 and math.isfinite(norm) and norm > maximum:
        scale = maximum / norm
        return [value * scale for value in values]

    return list(values)


def predict_theta_tail_dot(previous_row, current_row, depth_debug_row, params):
    """
    功能：按 SpeedMRAC.cpp 的误差、投影和范数限幅公式重算五个 Theta 导数。
    输入输出参数：输入前后两帧实验数据、当前深度调试行和参数；输出预测导数及更新前速度误差。
    用法：predicted, error = predict_theta_tail_dot(prev, cur, debug, params)。
    """
    speed = current_row["speed"]
    speed_reference_before_update = previous_row["speed_reference_model"]
    speed_error = speed - speed_reference_before_update
    adaptive_enabled = params.get("HY_ADAPT_EN", 1.0) > 0.5
    deadzone = params.get("HY_V_ERR_DZ", 0.01)

    if not adaptive_enabled or abs(speed_error) <= deadzone:
        return [0.0] * 5, speed_error

    mass = params["HY_MASS"]
    reference_lambda = params["HY_V_LAMBDA"]
    error_term = speed_error / (2.0 * mass * reference_lambda)
    vertical_speed = depth_debug_row["depth_velocity"]
    pitch_rate = current_row["q"]
    regressors = [
        speed,
        speed * abs(speed),
        vertical_speed * abs(vertical_speed),
        vertical_speed * pitch_rate,
        1.0,
    ]
    gammas = [params[f"HY_V_G{index}"] for index in range(1, 6)]
    raw_dot = [gamma * regressor * error_term for gamma, regressor in zip(gammas, regressors)]
    theta_before = [previous_row[f"speed_adaptive[{index}]"] for index in range(1, 6)]
    theta_norm = math.sqrt(sum(value * value for value in theta_before))
    inner_product = sum(theta * derivative for theta, derivative in zip(theta_before, raw_dot))

    # 只有参数已经在球面边界上且原始导数继续向外时，才执行切空间投影。
    if theta_norm >= params["HY_V_TMAX"] and inner_product > 0.0 and theta_norm > 1e-6:
        denominator = theta_norm * theta_norm
        raw_dot = [
            derivative - theta * inner_product / denominator
            for theta, derivative in zip(theta_before, raw_dot)
        ]

    return limit_vector_norm(raw_dot, params["HY_V_TDOT_MAX"]), speed_error


def reconstruct_updates(experiment_rows, depth_debug_rows, params):
    """
    功能：由相邻 theta_hat 和 adaptation_dt 恢复每次真正积分的 theta_dot，并独立重算学习律。
    输入输出参数：输入两个同频日志和参数；输出事件列表、复位事件列表及公式误差统计。
    用法：events, resets, validation = reconstruct_updates(exp, depth_debug, params)。
    """
    if len(experiment_rows) != len(depth_debug_rows):
        raise RuntimeError("hydro_experiment_data 与 hydro_depth_mrac_debug 行数不一致")

    for exp_row, debug_row in zip(experiment_rows, depth_debug_rows):
        if exp_row["timestamp"] != debug_row["timestamp"]:
            raise RuntimeError("两个 100 Hz 话题的时间戳未逐行对齐")

    time_origin = experiment_rows[0]["timestamp"]
    events = []
    resets = []

    for index in range(1, len(experiment_rows)):
        previous_row = experiment_rows[index - 1]
        current_row = experiment_rows[index]
        debug_row = depth_debug_rows[index]
        adaptation_dt = debug_row["adaptation_dt"]
        theta_before = previous_row["speed_adaptive[5]"]
        theta_after = current_row["speed_adaptive[5]"]

        if adaptation_dt > 0.0 and adaptation_dt <= 0.1:
            inferred_dot = (theta_after - theta_before) / adaptation_dt
            predicted_tail, speed_error = predict_theta_tail_dot(previous_row, current_row, debug_row, params)
            predicted_dot = predicted_tail[4]
            events.append({
                "timestamp_us": int(current_row["timestamp"]),
                "time_s": (current_row["timestamp"] - time_origin) * 1e-6,
                "adaptation_dt_s": adaptation_dt,
                "speed_m_s": current_row["speed"],
                "speed_reference_before_m_s": previous_row["speed_reference_model"],
                "speed_error_m_s": speed_error,
                "theta_before": theta_before,
                "theta_after": theta_after,
                "theta_increment": theta_after - theta_before,
                "inferred_theta_dot": inferred_dot,
                "predicted_theta_dot": predicted_dot,
                "prediction_error": inferred_dot - predicted_dot,
            })

        elif abs(theta_before) > 0.05 and abs(theta_after) < 1e-7:
            resets.append({
                "timestamp_us": int(current_row["timestamp"]),
                "time_s": (current_row["timestamp"] - time_origin) * 1e-6,
                "theta_before": theta_before,
                "theta_after": theta_after,
            })

    prediction_errors = [event["prediction_error"] for event in events]
    inferred_values = [event["inferred_theta_dot"] for event in events]
    predicted_values = [event["predicted_theta_dot"] for event in events]
    inferred_mean = statistics.mean(inferred_values)
    predicted_mean = statistics.mean(predicted_values)
    covariance = sum(
        (actual - inferred_mean) * (predicted - predicted_mean)
        for actual, predicted in zip(inferred_values, predicted_values)
    )
    inferred_variance = sum((value - inferred_mean) ** 2 for value in inferred_values)
    predicted_variance = sum((value - predicted_mean) ** 2 for value in predicted_values)
    correlation = covariance / math.sqrt(inferred_variance * predicted_variance)
    validation = {
        "mae": statistics.mean(abs(error) for error in prediction_errors),
        "rmse": math.sqrt(statistics.mean(error * error for error in prediction_errors)),
        "max_abs_error": max(abs(error) for error in prediction_errors),
        "correlation": correlation,
    }
    return events, resets, validation


def value_at_or_before(rows, timestamp, field):
    """
    功能：取得不晚于给定时刻的最近一条日志字段值，复现零阶保持观察方式。
    输入输出参数：输入日志行、微秒时间戳和字段名；输出最近值。
    用法：theta = value_at_or_before(exp_rows, timestamp, "speed_adaptive[5]")。
    """
    selected = rows[0][field]

    for row in rows:
        if row["timestamp"] > timestamp:
            break

        selected = row[field]

    return selected


def latest_event_at_or_before(events, timestamp):
    """
    功能：查找 debug_array 发布前最近一次真实自适应事件。
    输入输出参数：输入事件列表和微秒时间戳；输出事件字典，无历史事件时输出 None。
    用法：event = latest_event_at_or_before(events, debug_timestamp)。
    """
    selected = None

    for event in events:
        if event["timestamp_us"] > timestamp:
            break

        selected = event

    return selected


def summarize_intervals(debug_rows, experiment_rows, events, active_start_us, active_end_us):
    """
    功能：按相邻 2 Hz debug_array 快照分段，统计区间内所有真实正负更新及净参数变化。
    输入输出参数：输入三类日志和有效区间边界；输出区间统计列表。
    用法：intervals = summarize_intervals(debug, exp, events, start, end)。
    """
    time_origin = experiment_rows[0]["timestamp"]
    intervals = []

    for start_row, end_row in zip(debug_rows[:-1], debug_rows[1:]):
        start_us = start_row["timestamp"]
        end_us = end_row["timestamp"]

        if start_us < active_start_us or start_us > active_end_us:
            continue

        selected_events = [
            event for event in events
            if start_us < event["timestamp_us"] <= end_us
        ]

        if not selected_events:
            continue

        positive = sum(event["inferred_theta_dot"] > EPS for event in selected_events)
        negative = sum(event["inferred_theta_dot"] < -EPS for event in selected_events)
        zero = len(selected_events) - positive - negative
        net_change = sum(event["theta_increment"] for event in selected_events)
        intervals.append({
            "interval": f"{(start_us - time_origin) * 1e-6:.2f}–{(end_us - time_origin) * 1e-6:.2f}",
            "start_s": (start_us - time_origin) * 1e-6,
            "end_s": (end_us - time_origin) * 1e-6,
            "debug_dot_start": start_row["data[36]"],
            "debug_dot_end": end_row["data[36]"],
            "actual_updates": len(selected_events),
            "positive_updates": positive,
            "negative_updates": negative,
            "zero_updates": zero,
            "mean_actual_dot": statistics.mean(event["inferred_theta_dot"] for event in selected_events),
            "net_theta_change": net_change,
        })

    return intervals


def summarize_window(events, start_s, end_s):
    """
    功能：统计指定相对时间窗口内真实导数的符号、积分贡献和均值。
    输入输出参数：输入事件及起止秒；输出窗口统计字典。
    用法：window = summarize_window(events, 3.5, 4.5)。
    """
    selected = [event for event in events if start_s <= event["time_s"] <= end_s]
    positive_events = [event for event in selected if event["inferred_theta_dot"] > EPS]
    negative_events = [event for event in selected if event["inferred_theta_dot"] < -EPS]
    return {
        "start_s": start_s,
        "end_s": end_s,
        "updates": len(selected),
        "positive_updates": len(positive_events),
        "negative_updates": len(negative_events),
        "zero_updates": len(selected) - len(positive_events) - len(negative_events),
        "positive_increment": sum(event["theta_increment"] for event in positive_events),
        "negative_increment": sum(event["theta_increment"] for event in negative_events),
        "net_increment": sum(event["theta_increment"] for event in selected),
        "mean_actual_dot": statistics.mean(event["inferred_theta_dot"] for event in selected),
    }


def write_csv(path, rows):
    """
    功能：把分析结果字典列表写成可复核 CSV。
    输入输出参数：输入目标路径和字典列表；无返回值。
    用法：write_csv(OUTPUT_DIR / "events.csv", events)。
    """
    if not rows:
        raise RuntimeError(f"不能写入空数据集：{path}")

    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def write_sqlite_database(path, datasets):
    """
    功能：把报告快照数据集写入SQLite，使每个图表和表格都有可执行的源查询。
    输入输出参数：输入目标数据库路径和数据集字典；无返回值。
    用法：write_sqlite_database(OUTPUT_DIR / "report_data.sqlite", artifact["snapshot"]["datasets"])。
    """
    temporary_path = path.with_suffix(path.suffix + ".tmp")

    if temporary_path.exists():
        temporary_path.unlink()

    connection = sqlite3.connect(str(temporary_path))

    try:
        for table_name, rows in datasets.items():
            if not rows:
                continue

            columns = list(rows[0].keys())
            declarations = []

            for column in columns:
                sample = next((row[column] for row in rows if row.get(column) is not None), None)

                if isinstance(sample, bool) or isinstance(sample, int):
                    sqlite_type = "INTEGER"

                elif isinstance(sample, float):
                    sqlite_type = "REAL"

                else:
                    sqlite_type = "TEXT"

                declarations.append(f'"{column}" {sqlite_type}')

            connection.execute(f'CREATE TABLE "{table_name}" ({", ".join(declarations)})')
            placeholders = ", ".join("?" for _ in columns)
            quoted_columns = ", ".join(f'"{column}"' for column in columns)
            connection.executemany(
                f'INSERT INTO "{table_name}" ({quoted_columns}) VALUES ({placeholders})',
                [[row.get(column) for column in columns] for row in rows],
            )

        connection.commit()

    finally:
        connection.close()

    temporary_path.replace(path)


def build_artifact(experiment_rows, debug_rows, depth_debug_rows, events, resets, intervals, metrics, params):
    """
    功能：构造 Data Analytics portable report 所需的 canonical artifact.json。
    输入输出参数：输入日志、重建事件、统计量和参数；输出完整 artifact 字典。
    用法：artifact = build_artifact(exp, debug, depth_debug, events, resets, intervals, metrics, params)。
    """
    generated_at = datetime.now(timezone.utc).replace(microsecond=0).isoformat().replace("+00:00", "Z")
    time_origin = experiment_rows[0]["timestamp"]
    reset_time = resets[0]["time_s"] if resets else None
    state_trace = [
        {
            "time_s": (row["timestamp"] - time_origin) * 1e-6,
            "theta_hat_5": row["speed_adaptive[5]"],
            "speed_m_s": row["speed"],
            "speed_reference_m_s": row["speed_reference_model"],
            "speed_setpoint_m_s": row["speed_setpoint"],
            "depth_m": row["depth"],
            "depth_reference_m": row["depth_reference_model"],
            "depth_setpoint_m": row["depth_setpoint"],
        }
        for row in experiment_rows
    ]

    # 两种采样粒度合并到同一时间轴；空字段保留为 null，防止把 2 Hz 快照伪装成真实高频导数。
    derivative_by_time = {}

    for event in events:
        key = event["timestamp_us"]
        derivative_by_time[key] = {
            "time_s": event["time_s"],
            "actual_theta_dot": event["inferred_theta_dot"],
            "debug_theta_dot": None,
        }

    for row in debug_rows:
        key = int(row["timestamp"])
        derivative_by_time.setdefault(key, {
            "time_s": (row["timestamp"] - time_origin) * 1e-6,
            "actual_theta_dot": None,
            "debug_theta_dot": None,
        })
        derivative_by_time[key]["debug_theta_dot"] = row["data[36]"]

    derivative_trace = [derivative_by_time[key] for key in sorted(derivative_by_time)]
    sampling_rows = [
        {
            "signal": "hydro_experiment_data.theta_hat(5)",
            "rate_hz": metrics["experiment_rate_hz"],
            "meaning": "100 Hz 后积分参数状态；包含所有参数变化。",
        },
        {
            "signal": "真实参数更新事件",
            "rate_hz": metrics["adaptation_event_rate_hz"],
            "meaning": "仅新有效速度样本到达时积分；由 Δtheta_hat/adaptation_dt 恢复。",
        },
        {
            "signal": "debug_array.data[36]",
            "rate_hz": metrics["debug_rate_hz"],
            "meaning": "发布时最近一次事件导数的瞬时缓存；不是0.5 s区间均值。",
        },
    ]
    verdict_rows = [
        {
            "candidate": "SpeedMRAC 积分符号写反",
            "verdict": "排除",
            "evidence": f"公式重算与 Δtheta_hat/dt 的 RMSE={metrics['formula_rmse']:.2e}，相关系数={metrics['formula_correlation']:.9f}。",
        },
        {
            "candidate": "PlotJuggler把2 Hz快照当成连续导数",
            "verdict": "确认",
            "evidence": f"{metrics['event_count']}次真实更新中负值{metrics['negative_events']}次、正值{metrics['positive_events']}次；2 Hz只抽到其中约每29次中的1次。",
        },
        {
            "candidate": "深度误差直接决定速度 Theta(5)",
            "verdict": "排除",
            "evidence": "速度常数项的回归量为1，导数符号由速度误差 V−Vm 决定；深度曲线不进入该学习律。",
        },
        {
            "candidate": "末尾突然归零是负导数积分",
            "verdict": "排除",
            "evidence": f"t={reset_time:.3f} s 附近解除武装，SpeedMRAC::reset()把 Theta 和参考模型一起重置。",
        },
    ]
    source_csvs = [
        "csv/20260827/log_626_2026-8-27-23-13-32_hydro_experiment_data_0.csv",
        "csv/20260827/log_626_2026-8-27-23-13-32_hydro_depth_mrac_debug_0.csv",
        "csv/20260827/log_626_2026-8-27-23-13-32_debug_array_0.csv",
    ]
    summary_row = dict(metrics)
    summary_row.update({
        "event_count_unit": "次",
        "negative_share": metrics["negative_events"] / metrics["event_count"],
        "debug_sampling_share": metrics["debug_rate_hz"] / metrics["adaptation_event_rate_hz"],
    })
    reset_reference_line = [] if reset_time is None else [{
        "axis": "x",
        "value": reset_time,
        "label": "解除武装/控制器复位",
        "color": "orange",
        "lineStyle": "dashed",
    }]

    manifest = {
        "version": 1,
        "surface": "report",
        "title": "速度MRAC theta_dot 与 theta_hat 表观矛盾诊断",
        "description": "用 log_626 的100 Hz参数状态和真实 adaptation_dt 重建每次速度MRAC更新。",
        "generatedAt": generated_at,
        "sources": [
            {
                "id": "reconstructed_events",
                "label": "log_626 速度MRAC事件重建数据",
                "path": "analysis/20260827_speed_theta_diagnosis/report_data.sqlite",
                "query": {
                    "engine": "SQLite",
                    "language": "sql",
                    "sql": "SELECT * FROM summary_metrics;\nSELECT * FROM state_trace ORDER BY time_s;\nSELECT * FROM derivative_trace ORDER BY time_s;\nSELECT * FROM interval_summary ORDER BY start_s;\nSELECT * FROM verdicts;\nSELECT * FROM sampling ORDER BY rate_hz DESC;",
                    "description": "逐行对齐100 Hz参数状态和 adaptation_dt，以 Δtheta_hat/adaptation_dt 恢复实际导数，并按 SpeedMRAC.cpp 独立重算。",
                    "executed_at": generated_at,
                    "tables_used": source_csvs,
                    "filters": ["0 < adaptation_dt <= 0.1 s", "theta index 5 is the constant regressor"],
                    "metric_definitions": [
                        "Actual theta_dot equals the post-update theta_hat increment divided by the logged physical-sample adaptation_dt.",
                        "Positive and negative counts use an absolute zero tolerance of 1e-9.",
                    ],
                },
            },
            {
                "id": "source_logs",
                "label": "log_626 原始CSV和ULog参数",
                "path": "csv/20260827",
                "query": {
                    "engine": "PX4 CSV export and PyULog",
                    "language": "python",
                    "description": "读取100 Hz实验数据、100 Hz MRAC调试数据、2 Hz debug_array及ULog初始参数。",
                    "executed_at": generated_at,
                    "tables_used": source_csvs + ["20260827/log_626_2026-8-27-23-13-32.ulg"],
                    "filters": ["debug_array name=mrac_ctrl", "log prefix=log_626"],
                },
            },
            {
                "id": "firmware_source",
                "label": "当前实验固件的 SpeedMRAC 与调试发布路径",
                "query": {
                    "engine": "Git source inspection",
                    "language": "cpp",
                    "description": "核对学习律、参数积分、theta_dot缓存、字段映射和2 Hz发布门控。",
                    "tables_used": [
                        "src/lib/algorithm/SpeedMRAC.cpp",
                        "src/modules/hydro_pos_control/HydroPositionControl.cpp",
                        "src/modules/hydro_pos_control/hydro_pos_control_params.c",
                    ],
                    "filters": ["speed Theta index 5 maps to debug_array.data[30]", "speed theta_dot index 5 maps to debug_array.data[36]"],
                },
            },
        ],
        "cards": [
            {
                "id": "event_count",
                "dataset": "summary_metrics",
                "sourceId": "reconstructed_events",
                "description": "有效控制段中真正执行参数积分的物理样本事件。",
                "metrics": [
                    {"label": "真实更新", "field": "event_count", "format": "number"},
                    {"label": "次", "field": "event_count_unit"},
                ],
            },
            {
                "id": "negative_share",
                "dataset": "summary_metrics",
                "sourceId": "reconstructed_events",
                "description": "真实更新中 theta_v_dot(5) 为负的比例。",
                "metrics": [
                    {"label": "负更新占比", "field": "negative_share", "format": "percent"},
                    {"label": "正更新数", "field": "positive_events", "format": "number"},
                ],
            },
            {
                "id": "sampling_gap",
                "dataset": "summary_metrics",
                "sourceId": "reconstructed_events",
                "description": "debug_array与真实自适应事件的记录粒度差距。",
                "metrics": [
                    {"label": "debug Hz", "field": "debug_rate_hz", "format": "number"},
                    {"label": "事件 Hz", "field": "adaptation_event_rate_hz", "format": "number"},
                ],
            },
            {
                "id": "formula_error",
                "dataset": "summary_metrics",
                "sourceId": "reconstructed_events",
                "description": "独立公式重算与参数差分导数之间的均方根误差。",
                "metrics": [
                    {"label": "公式RMSE", "field": "formula_rmse", "format": "number"},
                    {"label": "相关系数", "field": "formula_correlation", "format": "number"},
                ],
            },
        ],
        "charts": [
            {
                "id": "speed_error_trace",
                "title": "速度、速度参考模型与目标",
                "subtitle": "theta_v_dot(5)的即时符号由 V−Vm 决定，不由深度误差决定",
                "showDescription": True,
                "intent": "trend",
                "question": "速度误差为何在一次实验内频繁换符号？",
                "rationale": "把实际速度、参考模型和目标放在同一速度单位和时间轴上，可直接观察 V 与 Vm 的交叉。",
                "comparisonContext": {"grain": "100 Hz controller cycle", "unit": "m/s", "baseline": "speed reference model"},
                "type": "line",
                "dataset": "state_trace",
                "sourceId": "reconstructed_events",
                "encodings": {
                    "x": {"field": "time_s", "type": "quantitative", "label": "相对时间", "unit": "s"},
                    "y": {"fields": ["speed_m_s", "speed_reference_m_s", "speed_setpoint_m_s"], "type": "quantitative", "label": "速度", "unit": "m/s"},
                },
                "unit": "m/s",
                "palette": {"kind": "semantic", "name": "blue-orange-neutral"},
                "legend": {"position": "bottom", "sort": "spec"},
                "labels": {"values": "none"},
                "referenceLines": reset_reference_line,
                "layout": "full",
                "maxRows": 1100,
                "surface": {"surface": "export", "viewMode": "both"},
            },
            {
                "id": "derivative_trace",
                "title": "真实 theta_v_dot(5) 与2 Hz调试快照",
                "subtitle": "真实导数约57 Hz更新；debug_array仅记录发布时最近一次事件的缓存值",
                "showDescription": True,
                "intent": "trend",
                "question": "2 Hz曲线遗漏了多少符号翻转？",
                "rationale": "同一时间轴上保留真实事件点和低频快照，直接显示抽样偏差。",
                "comparisonContext": {"grain": "event versus 2 Hz snapshot", "unit": "1/s-equivalent", "baseline": "zero"},
                "type": "line",
                "dataset": "derivative_trace",
                "sourceId": "reconstructed_events",
                "encodings": {
                    "x": {"field": "time_s", "type": "quantitative", "label": "相对时间", "unit": "s"},
                    "y": {"fields": ["actual_theta_dot", "debug_theta_dot"], "type": "quantitative", "label": "theta_v_dot(5)"},
                },
                "palette": {"kind": "semantic", "name": "blue-orange-neutral"},
                "legend": {"position": "bottom", "sort": "spec"},
                "labels": {"values": "none"},
                "layout": "full",
                "maxRows": 500,
                "surface": {"surface": "export", "viewMode": "both"},
            },
            {
                "id": "theta_hat_trace",
                "title": "theta_v_hat(5) 的累计结果",
                "subtitle": "100 Hz参数状态；t≈9.09 s的归零来自解除武装后的控制器复位",
                "showDescription": True,
                "intent": "trend",
                "question": "为什么参数总体变负，以及为何末尾突然归零？",
                "rationale": "参数状态反映每次 dot×adaptation_dt 的累计和，并清楚显示复位跳变。",
                "comparisonContext": {"grain": "100 Hz controller cycle", "baseline": "zero"},
                "type": "line",
                "dataset": "state_trace",
                "sourceId": "reconstructed_events",
                "encodings": {
                    "x": {"field": "time_s", "type": "quantitative", "label": "相对时间", "unit": "s"},
                    "y": {"fields": ["theta_hat_5"], "type": "quantitative", "label": "theta_v_hat(5)"},
                },
                "palette": {"kind": "semantic", "name": "blue-neutral"},
                "legend": {"position": "bottom", "sort": "spec"},
                "labels": {"values": "none"},
                "referenceLines": reset_reference_line,
                "layout": "full",
                "maxRows": 1100,
                "surface": {"surface": "export", "viewMode": "both"},
            },
            {
                "id": "depth_trace",
                "title": "深度、深度参考模型与目标",
                "subtitle": "深度不进入速度Theta(5)学习律；末尾同步跳变只用于识别全局复位",
                "showDescription": True,
                "intent": "trend",
                "question": "用户截图中的深度参考突变是否对应控制器复位？",
                "rationale": "三条深度曲线在同一时间轴上可验证复位时刻，而不会把深度误差误当速度学习误差。",
                "comparisonContext": {"grain": "100 Hz controller cycle", "unit": "m", "baseline": "depth setpoint"},
                "type": "line",
                "dataset": "state_trace",
                "sourceId": "reconstructed_events",
                "encodings": {
                    "x": {"field": "time_s", "type": "quantitative", "label": "相对时间", "unit": "s"},
                    "y": {"fields": ["depth_m", "depth_reference_m", "depth_setpoint_m"], "type": "quantitative", "label": "NED深度", "unit": "m"},
                },
                "unit": "m",
                "palette": {"kind": "semantic", "name": "blue-orange-neutral"},
                "legend": {"position": "bottom", "sort": "spec"},
                "labels": {"values": "none"},
                "referenceLines": reset_reference_line,
                "layout": "full",
                "maxRows": 1100,
                "surface": {"surface": "export", "viewMode": "both"},
            },
        ],
        "tables": [
            {
                "id": "interval_summary",
                "title": "每个2 Hz快照间隔内的真实更新",
                "subtitle": "净参数变化由区间内全部事件决定，不由首尾两个快照的符号决定",
                "showDescription": True,
                "dataset": "interval_summary",
                "defaultSort": {"field": "interval", "direction": "asc"},
                "density": "spacious",
                "sourceId": "reconstructed_events",
                "layout": "full",
                "columns": [
                    {"field": "interval", "label": "相对时间 s", "type": "text"},
                    {"field": "debug_dot_start", "label": "起点2 Hz dot", "format": "number"},
                    {"field": "debug_dot_end", "label": "终点2 Hz dot", "format": "number"},
                    {"field": "actual_updates", "label": "真实更新", "format": "number"},
                    {"field": "positive_updates", "label": "正", "format": "number"},
                    {"field": "negative_updates", "label": "负", "format": "number"},
                    {"field": "mean_actual_dot", "label": "真实均值", "format": "number"},
                    {"field": "net_theta_change", "label": "theta净变化", "format": "number"},
                ],
            },
            {
                "id": "verdict_table",
                "title": "候选解释的证据判定",
                "subtitle": "区分代码积分错误、日志抽样误读和控制器复位",
                "showDescription": True,
                "dataset": "verdicts",
                "density": "spacious",
                "sourceId": "reconstructed_events",
                "layout": "full",
                "columns": [
                    {"field": "candidate", "label": "候选解释", "type": "text"},
                    {"field": "verdict", "label": "判定", "type": "text"},
                    {"field": "evidence", "label": "证据", "type": "text"},
                ],
            },
            {
                "id": "sampling_table",
                "title": "三个信号的采样语义",
                "subtitle": "相同变量名不代表相同记录粒度",
                "showDescription": True,
                "dataset": "sampling",
                "defaultSort": {"field": "rate_hz", "direction": "desc"},
                "density": "spacious",
                "sourceId": "reconstructed_events",
                "layout": "full",
                "columns": [
                    {"field": "signal", "label": "信号", "type": "text"},
                    {"field": "rate_hz", "label": "频率 Hz", "format": "number"},
                    {"field": "meaning", "label": "语义", "type": "text"},
                ],
            },
        ],
        "blocks": [
            {"id": "title", "type": "markdown", "body": "# 速度MRAC theta_dot 与 theta_hat 表观矛盾诊断"},
            {
                "id": "technical_summary",
                "type": "markdown",
                "body": (
                    "## 技术结论\n\n"
                    "**本次现象不是 `theta_v_hat(5)` 的积分符号写反，而是把2 Hz的瞬时缓存快照误读成了连续导数。** "
                    f"有效控制段共有 {metrics['event_count']} 次真实参数更新：{metrics['negative_events']} 次为负、"
                    f"{metrics['positive_events']} 次为正、{metrics['zero_events']} 次为零。参数自然由全部 `dot × adaptation_dt` 的代数和决定；"
                    "PlotJuggler连接起来的紫色曲线只包含发布时刻最近一次更新的值。\n\n"
                    f"独立按 `SpeedMRAC.cpp` 重算后，预测导数与 `Δtheta_hat/adaptation_dt` 的 RMSE 只有 "
                    f"{metrics['formula_rmse']:.2e}，最大误差 {metrics['formula_max_abs_error']:.2e}。"
                    "这同时排除了隐藏的重复积分和符号翻转。末尾参数从约−0.174突然变成0，是解除武装触发 `reset()`，不是正导数把它积分回零。"
                ),
            },
            {"id": "headline_metrics", "type": "metric-strip", "cardIds": ["event_count", "negative_share", "sampling_gap", "formula_error"]},
            {
                "id": "speed_law_result",
                "type": "markdown",
                "sourceId": "firmware_source",
                "body": (
                    "## 速度常数项看的是 V−Vm，不看深度误差\n\n"
                    "`theta_v(5)`对应回归量常数1。在本次参数和未触发投影的区间内，"
                    "`theta_v_dot(5)=G5·(V−Vm)/(2·m·lambda)`，再与五维Theta导数一起做范数限幅。"
                    "因此 V 高于更新前的 Vm 时为正，V 低于 Vm 时为负；实际速度在参考模型两侧振荡，使导数频繁换符号。"
                    "速度目标和深度误差都不直接决定这个符号。"
                ),
            },
            {"id": "speed_chart_block", "type": "chart", "chartId": "speed_error_trace"},
            {
                "id": "sampling_result",
                "type": "markdown",
                "sourceId": "reconstructed_events",
                "body": (
                    "## 2 Hz恰好抽到了若干正值，但两个快照之间多数更新仍可为负\n\n"
                    f"真实自适应事件率约 {metrics['adaptation_event_rate_hz']:.2f} Hz，而 `debug_array` 只有 "
                    f"{metrics['debug_rate_hz']:.2f} Hz，相当于大约每 {metrics['adaptation_event_rate_hz'] / metrics['debug_rate_hz']:.1f} 次真实更新只看1次。"
                    f"最清楚的反例是 t=3.50–4.50 s：{metrics['window_3p5_4p5_updates']} 次更新中，"
                    f"负值 {metrics['window_3p5_4p5_negative']} 次、正值 {metrics['window_3p5_4p5_positive']} 次；"
                    f"负增量合计 {metrics['window_3p5_4p5_negative_increment']:.5f}，正增量只有 "
                    f"{metrics['window_3p5_4p5_positive_increment']:.5f}，所以参数净变 "
                    f"{metrics['window_3p5_4p5_net_increment']:.5f}。但这段附近的三个2 Hz快照全是正值。"
                ),
            },
            {"id": "derivative_chart_block", "type": "chart", "chartId": "derivative_trace"},
            {"id": "interval_table_block", "type": "table", "tableId": "interval_summary"},
            {
                "id": "integration_result",
                "type": "markdown",
                "sourceId": "reconstructed_events",
                "body": (
                    "## theta_hat记录的是全部积分结果，低频dot曲线没有守恒关系\n\n"
                    "源码每个有效物理样本周期先把本地 `theta_dot` 缓存到 `_theta_dot`，随后执行 "
                    "`theta_hat += theta_dot × valid_adaptation_dt`。无新样本的100 Hz控制周期不会重复积分。"
                    "但2 Hz发布只读取当时缓存的最后一个导数，不会发布过去0.5 s的平均导数或累计增量。"
                    "所以仅凭紫色曲线在某段为正，不能推导黄色参数曲线必须上升。"
                ),
            },
            {"id": "theta_chart_block", "type": "chart", "chartId": "theta_hat_trace"},
            {
                "id": "depth_reset_result",
                "type": "markdown",
                "sourceId": "reconstructed_events",
                "body": (
                    "## 深度曲线只帮助识别复位，不解释速度参数符号\n\n"
                    f"t≈{reset_time:.3f} s解除武装后，速度Theta由约−0.174跳到0，同时速度和深度参考模型都重置到当前测量。"
                    "因此截图里深度参考的突变与参数归零来自同一次全局控制器复位。"
                    "在复位之前，深度是否达到目标都不进入速度通道 `theta_v_dot(5)` 的计算。"
                ),
            },
            {"id": "depth_chart_block", "type": "chart", "chartId": "depth_trace"},
            {"id": "verdict_intro", "type": "markdown", "body": "## 对四种解释的判定\n\n下表只把能由日志、源码和独立数值重算支持的结论标为确认或排除。"},
            {"id": "verdict_table_block", "type": "table", "tableId": "verdict_table"},
            {
                "id": "scope_definitions",
                "type": "markdown",
                "body": (
                    "## 数据范围与量定义\n\n"
                    "分析对象为2026-08-27的 log_626。`speed_adaptive[5]`是100 Hz发布的速度常数项参数状态；"
                    "`debug_array.data[36]`是2 Hz发布时读到的最近一次速度常数项导数缓存；"
                    "`hydro_depth_mrac_debug.adaptation_dt`虽然在深度调试话题中，但它是本周期同时传给深度和速度MRAC的真实物理样本间隔。"
                ),
            },
            {"id": "sampling_table_block", "type": "table", "tableId": "sampling_table"},
            {
                "id": "methodology",
                "type": "markdown",
                "body": (
                    "## 方法\n\n"
                    "先验证两个100 Hz话题逐行时间戳完全一致；对每个 `0<adaptation_dt<=0.1 s` 的事件，用相邻后积分参数状态计算 "
                    "`actual_dot=(theta_hat[k]−theta_hat[k−1])/adaptation_dt[k]`。随后读取ULog中的质量、参考模型lambda、Gamma、"
                    "Theta范数上限和导数范数上限，按当前 `SpeedMRAC.cpp` 使用更新前的 `Vm` 和Theta独立重算。"
                    "最后把每个2 Hz发布点与其之前最近的真实事件对齐，验证它确实是事件缓存而不是区间均值。"
                ),
            },
            {
                "id": "limitations",
                "type": "markdown",
                "body": (
                    "## 限制与边界\n\n"
                    "- 本结论证明本次`dot为正而hat下降`是记录语义造成的表观矛盾，不等于证明速度MRAC的参考模型设计没有问题。\n"
                    "- `Δtheta_hat/adaptation_dt`在Theta投影边界可能混入积分后参数范数限制；本次Theta范数最大约0.176，远低于 `HY_V_TMAX=2`，不影响结论。\n"
                    "- 速度测量与参考模型的相位差仍可能让学习方向在物理意义上不理想，但要评价这一点，应使用逐事件的V、更新前Vm、时间戳和控制输出，不能使用2 Hz插值曲线。"
                ),
            },
            {
                "id": "next_steps",
                "type": "markdown",
                "body": (
                    "## 建议的下一步\n\n"
                    "1. 新建专用 `hydro_speed_mrac_debug` 话题，按100 Hz控制周期记录V、更新前Vm、V−Vm、adaptation_dt、adaptation_updated、六维theta_hat和theta_dot；保持事件标志，绘图时只取 `adaptation_updated=1`。\n"
                    "2. 若继续保留2 Hz `debug_array`，把导数定义改成发布窗口内 `sum(dot×dt)/sum(dt)`，或另存窗口累计 `Δtheta_hat`；不要再把最近一次瞬时缓存当窗口平均值。\n"
                    "3. 评价速度参考延迟是否造成错误学习时，比较每次事件的控制效果与对齐误差；这属于下一项控制律诊断，不能由本次两条不同频率曲线直接推出。"
                ),
            },
            {
                "id": "further_questions",
                "type": "markdown",
                "body": (
                    "## 仍需回答的问题\n\n"
                    "- 速度通道最终要采用当前误差、延迟对齐误差，还是测量更新时刻的预测误差，需要结合控制目标和稳定性证明决定。\n"
                    "- 论文图要展示瞬时学习率、区间平均学习率，还是参数实际增量？三者物理含义不同，日志字段应明确区分。"
                ),
            },
        ],
    }
    snapshot = {
        "version": 1,
        "generatedAt": generated_at,
        "status": "ready",
        "datasets": {
            "summary_metrics": [summary_row],
            "state_trace": state_trace,
            "derivative_trace": derivative_trace,
            "interval_summary": intervals,
            "verdicts": verdict_rows,
            "sampling": sampling_rows,
        },
    }
    return {"surface": "report", "manifest": manifest, "snapshot": snapshot}


def main():
    """
    功能：执行完整日志重建、质量校验、结果导出和报告artifact生成流程。
    输入输出参数：无命令行输入；输出CSV、JSON和终端摘要到脚本所在目录。
    用法：python3 analysis/20260827_speed_theta_diagnosis/analyze_speed_theta.py。
    """
    experiment_path = find_topic_csv("hydro_experiment_data")
    depth_debug_path = find_topic_csv("hydro_depth_mrac_debug")
    debug_path = find_topic_csv("debug_array")
    armed_path = find_topic_csv("actuator_armed")
    experiment_rows = read_numeric_csv(experiment_path)
    depth_debug_rows = read_numeric_csv(depth_debug_path)
    debug_rows = read_numeric_csv(debug_path)
    armed_rows = read_numeric_csv(armed_path)
    params = load_parameters()
    events, resets, validation = reconstruct_updates(experiment_rows, depth_debug_rows, params)
    active_rows = [row for row in depth_debug_rows if row["mrac_active"] > 0.5]
    active_start_us = active_rows[0]["timestamp"]
    active_end_us = active_rows[-1]["timestamp"]
    intervals = summarize_intervals(debug_rows, experiment_rows, events, active_start_us, active_end_us)
    window = summarize_window(events, 3.5, 4.5)
    debug_cache_errors = []

    for row in debug_rows:
        if active_start_us <= row["timestamp"] <= active_end_us:
            latest_event = latest_event_at_or_before(events, row["timestamp"])

            if latest_event is not None:
                debug_cache_errors.append(row["data[36]"] - latest_event["inferred_theta_dot"])

    positive_events = sum(event["inferred_theta_dot"] > EPS for event in events)
    negative_events = sum(event["inferred_theta_dot"] < -EPS for event in events)
    zero_events = len(events) - positive_events - negative_events
    active_duration_s = (active_end_us - active_start_us) * 1e-6
    disarm_times = []

    for previous_row, current_row in zip(armed_rows[:-1], armed_rows[1:]):
        if previous_row["armed"] > 0.5 and current_row["armed"] < 0.5:
            disarm_times.append(current_row["timestamp"])

    reset_time_s = resets[0]["time_s"] if resets else math.nan
    time_origin = experiment_rows[0]["timestamp"]
    disarm_time_s = ((disarm_times[0] - time_origin) * 1e-6) if disarm_times else math.nan
    metrics = {
        "experiment_rows": len(experiment_rows),
        "debug_rows": len(debug_rows),
        "experiment_rate_hz": median_rate_hz(experiment_rows),
        "depth_debug_rate_hz": median_rate_hz(depth_debug_rows),
        "debug_rate_hz": median_rate_hz(debug_rows),
        "active_start_s": (active_start_us - time_origin) * 1e-6,
        "active_end_s": (active_end_us - time_origin) * 1e-6,
        "active_duration_s": active_duration_s,
        "event_count": len(events),
        "adaptation_event_rate_hz": len(events) / active_duration_s,
        "positive_events": positive_events,
        "negative_events": negative_events,
        "zero_events": zero_events,
        "formula_mae": validation["mae"],
        "formula_rmse": validation["rmse"],
        "formula_max_abs_error": validation["max_abs_error"],
        "formula_correlation": validation["correlation"],
        "debug_cache_max_abs_error": max(abs(error) for error in debug_cache_errors),
        "debug_cache_compared_samples": len(debug_cache_errors),
        "reset_time_s": reset_time_s,
        "disarm_time_s": disarm_time_s,
        "reset_minus_disarm_s": reset_time_s - disarm_time_s,
        "theta_norm_max": max(row["data[37]"] for row in debug_rows),
        "hy_dbg_rate": params["HY_DBG_RATE"],
        "hy_mass": params["HY_MASS"],
        "hy_v_lambda": params["HY_V_LAMBDA"],
        "hy_v_g5": params["HY_V_G5"],
        "hy_v_tdot_max": params["HY_V_TDOT_MAX"],
        "hy_v_tmax": params["HY_V_TMAX"],
        "window_3p5_4p5_updates": window["updates"],
        "window_3p5_4p5_positive": window["positive_updates"],
        "window_3p5_4p5_negative": window["negative_updates"],
        "window_3p5_4p5_zero": window["zero_updates"],
        "window_3p5_4p5_positive_increment": window["positive_increment"],
        "window_3p5_4p5_negative_increment": window["negative_increment"],
        "window_3p5_4p5_net_increment": window["net_increment"],
        "window_3p5_4p5_mean_actual_dot": window["mean_actual_dot"],
    }

    write_csv(OUTPUT_DIR / "event_reconstruction.csv", events)
    write_csv(OUTPUT_DIR / "interval_summary.csv", intervals)

    with (OUTPUT_DIR / "metrics.json").open("w", encoding="utf-8") as stream:
        json.dump(metrics, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")

    artifact = build_artifact(
        experiment_rows,
        debug_rows,
        depth_debug_rows,
        events,
        resets,
        intervals,
        metrics,
        params,
    )
    write_sqlite_database(OUTPUT_DIR / "report_data.sqlite", artifact["snapshot"]["datasets"])

    with (OUTPUT_DIR / "artifact.json").open("w", encoding="utf-8") as stream:
        json.dump(artifact, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")

    print(json.dumps(metrics, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
