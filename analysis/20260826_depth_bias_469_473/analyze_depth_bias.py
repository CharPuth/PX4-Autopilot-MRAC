#!/usr/bin/env python3
"""对 2026-08-26 的 Hydro 日志 469--473 做深度跟踪与控制分配联合诊断。"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple

import numpy as np
import pandas as pd
from pyulog import ULog


REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
CSV_ROOT = REPOSITORY_ROOT / "csv" / "20260826"
ULOG_ROOT = REPOSITORY_ROOT / "20260826"
OUTPUT_ROOT = Path(__file__).resolve().parent
LOG_IDS = (469, 470, 471, 472, 473)


def find_csv(log_id: int, topic: str) -> Path:
	"""功能：定位指定日志和主题的唯一 CSV 文件。

	输入输出参数：输入日志编号 ``log_id`` 和主题名 ``topic``，输出唯一文件路径。
	用法：``find_csv(469, "hydro_experiment_data")``。
	"""
	matches = sorted(CSV_ROOT.glob(f"log_{log_id}_*_{topic}_0.csv"))

	if len(matches) != 1:
		raise RuntimeError(f"log {log_id} topic {topic}: expected one CSV, found {len(matches)}")

	return matches[0]


def find_ulog(log_id: int) -> Path:
	"""功能：定位指定日志编号的唯一 ULog 文件。

	输入输出参数：输入日志编号 ``log_id``，输出唯一 ULog 路径。
	用法：``find_ulog(471)``。
	"""
	matches = sorted(ULOG_ROOT.glob(f"log_{log_id}_*.ulg"))

	if len(matches) != 1:
		raise RuntimeError(f"log {log_id}: expected one ULog, found {len(matches)}")

	return matches[0]


def split_contiguous_indices(timestamps: np.ndarray, indices: np.ndarray,
				     maximum_gap_us: int = 50_000) -> List[np.ndarray]:
	"""功能：按时间间隔把有效行索引拆成连续试验段。

	输入输出参数：输入微秒时间戳、有效行索引和最大连续间隔，输出索引数组列表。
	用法：``split_contiguous_indices(ts, active_indices)`` 后选择最长试验段。
	"""
	if indices.size == 0:
		return []

	breaks = np.flatnonzero(np.diff(timestamps[indices]) > maximum_gap_us) + 1
	return [group for group in np.split(indices, breaks) if group.size > 0]


def longest_depth_control_segment(experiment_data: pd.DataFrame) -> Optional[pd.DataFrame]:
	"""功能：提取 ``Fz`` 非零的最长连续深度闭环试验段。

	输入输出参数：输入完整 ``hydro_experiment_data`` 表，输出带相对时间的试验段；无闭环时输出 ``None``。
	用法：``segment = longest_depth_control_segment(experiment_data)``。
	"""
	timestamps = experiment_data["timestamp"].to_numpy(np.int64)
	fz_command = experiment_data["fz_command"].to_numpy(float)
	active_indices = np.flatnonzero(np.isfinite(fz_command) & (np.abs(fz_command) > 1e-3))
	groups = split_contiguous_indices(timestamps, active_indices)

	if not groups:
		return None

	segment = experiment_data.iloc[max(groups, key=len)].copy().reset_index(drop=True)
	segment["t_rel_s"] = (segment["timestamp"] - segment["timestamp"].iloc[0]) * 1e-6
	return segment


def reconstruct_vertical_velocity(frame: pd.DataFrame, window_size: int = 5) -> np.ndarray:
	"""功能：按控制器五个新深度样本的线性拟合重建 NED 垂向速度。

	输入输出参数：输入含时间戳和深度的控制周期表及窗口长度，输出逐控制周期速度数组，单位 m/s。
	用法：``frame["w_reconstructed"] = reconstruct_vertical_velocity(frame, 5)``。
	"""
	timestamps = frame["timestamp"].to_numpy(np.int64)
	depth = frame["depth"].to_numpy(float)
	new_sample_mask = np.isfinite(depth) & np.r_[True, depth[1:] != depth[:-1]]
	new_sample_indices = np.flatnonzero(new_sample_mask)
	vertical_velocity = np.full(len(frame), np.nan)

	for sample_position, row_index in enumerate(new_sample_indices):
		if sample_position + 1 < window_size:
			continue

		window_indices = new_sample_indices[sample_position + 1 - window_size:sample_position + 1]
		window_time = (timestamps[window_indices] - timestamps[window_indices[0]]) * 1e-6
		vertical_velocity[row_index] = np.polyfit(window_time, depth[window_indices], 1)[0]

	# 控制器在两个新动捕样本之间继续使用最近一次有效滑窗速度。
	return pd.Series(vertical_velocity).ffill().to_numpy(float)


def linear_slope(time_s: Iterable[float], values: Iterable[float]) -> float:
	"""功能：计算有限样本相对时间的一阶线性趋势。

	输入输出参数：输入秒制时间和值序列，输出每秒变化率；有效样本不足时输出 NaN。
	用法：``linear_slope(segment.t_rel_s, segment.depth)``。
	"""
	time_array = np.asarray(time_s, dtype=float)
	value_array = np.asarray(values, dtype=float)
	valid = np.isfinite(time_array) & np.isfinite(value_array)

	if valid.sum() < 2 or np.ptp(time_array[valid]) <= 0:
		return float("nan")

	return float(np.polyfit(time_array[valid], value_array[valid], 1)[0])


def merge_nearest(base: pd.DataFrame, source: pd.DataFrame, columns: Iterable[str], suffix: str,
			  tolerance_us: int) -> pd.DataFrame:
	"""功能：按最近时间戳把低频主题字段合并到基准表。

	输入输出参数：输入基表、源表、字段名、后缀和容差，输出保持基表粒度的合并表。
	用法：``merge_nearest(servos, motors, ["control[0]"], "_motor", 50000)``。
	"""
	column_list = list(columns)
	rename = {column: f"{column}{suffix}" for column in column_list}
	source_subset = source[["timestamp", *column_list]].rename(columns=rename).sort_values("timestamp")
	return pd.merge_asof(base.sort_values("timestamp"), source_subset, on="timestamp",
			     direction="nearest", tolerance=tolerance_us)


def nearest_value(frame: pd.DataFrame, timestamp: int, column: str, fallback: float) -> float:
	"""功能：读取最接近指定时间戳的有限字段值。

	输入输出参数：输入数据表、时间戳、字段名和回退值，输出最近的有限数值。
	用法：``nearest_value(battery, end_timestamp, "scale", 1.0)``。
	"""
	if frame.empty or column not in frame:
		return fallback

	row_index = (frame["timestamp"] - timestamp).abs().idxmin()
	value = float(frame.loc[row_index, column])
	return value if np.isfinite(value) else fallback


def reconstruct_allocator_model(log_id: int, segment: pd.DataFrame,
				params: Dict[str, float]) -> Tuple[pd.DataFrame, Dict[str, float]]:
	"""功能：按当前 HydroAllocator 方程独立重算有效段的 ``Fx/Fz/L/N``。

	输入输出参数：输入日志号、有效控制段和 ULog 参数，输出对齐执行器样本及汇总指标。
	用法：``aligned, metrics = reconstruct_allocator_model(log_id, segment, params)``。
	"""
	servos = pd.read_csv(find_csv(log_id, "actuator_servos"))
	motors = pd.read_csv(find_csv(log_id, "hydro_motors"))
	torque = pd.read_csv(find_csv(log_id, "hydro_torque_setpoint"))
	segment_start = int(segment["timestamp"].iloc[0])
	segment_end = int(segment["timestamp"].iloc[-1])
	# 只保留控制段边界内的执行器样本，禁止停桨后的舵角被最近邻匹配到最后一个非零 Fz 命令。
	servos = servos[(servos["timestamp"] >= segment_start) & (servos["timestamp"] <= segment_end)].copy()
	aligned = merge_nearest(servos, segment,
				["depth", "depth_setpoint", "speed", "pitch", "fx_command", "fz_command"],
				"_experiment", 50_000)
	aligned = merge_nearest(aligned, motors, ["control[0]", "control[1]"], "_motor", 50_000)
	aligned = merge_nearest(aligned, torque, ["xyz[0]", "xyz[2]"], "_torque", 50_000)
	aligned = aligned[np.abs(aligned["fz_command_experiment"]) > 1e-3].copy()

	wing_max = float(params["HY_WING_MAX_A"])
	wing_limit = float(params["HY_WING_LIM_A"])
	maximum_thrust = float(params["HY_MAX_THRUST"])
	water_density = float(params["HY_WATER_RHO"])
	lift_coefficient = float(params["HY_WING_KL"])
	drag_quadratic_coefficient = float(params["HY_WING_KD"])
	base_drag_coefficient = float(params["HY_WING_CD"])
	roll_arms = np.array([float(params["HY_VZRT0_ROL_R"]), float(params["HY_VZRT1_ROL_R"])])
	yaw_arms = np.array([float(params["HY_VXRT0_YAW_R"]), float(params["HY_VXRT1_YAW_R"])])

	theta = aligned["pitch_experiment"].to_numpy(float)
	speed = aligned["speed_experiment"].to_numpy(float)
	# HY_SV0_IDX=5 和 HY_SV1_IDX=4 对应 actuator_servos 的零基 control[4]/control[3]。
	gamma = np.column_stack((aligned["control[4]"], aligned["control[3]"])).astype(float) * wing_max
	thrust = np.column_stack((aligned["control[0]_motor"], aligned["control[1]_motor"])).astype(float) * maximum_thrust
	qbar = 0.5 * water_density * speed * speed
	alpha_effective = theta[:, None] + gamma
	lift = qbar[:, None] * lift_coefficient * alpha_effective
	drag = qbar[:, None] * (base_drag_coefficient + drag_quadratic_coefficient * alpha_effective * alpha_effective)
	side_fx = thrust * np.cos(gamma) + lift * np.sin(theta[:, None]) - drag * np.cos(theta[:, None])
	side_fz = -thrust * np.sin(gamma) - lift * np.cos(theta[:, None]) - drag * np.sin(theta[:, None])
	model_fx = side_fx.sum(axis=1)
	model_fz = side_fz.sum(axis=1)

	aligned["gamma_0_deg"] = np.degrees(gamma[:, 0])
	aligned["gamma_1_deg"] = np.degrees(gamma[:, 1])
	aligned["thrust_0_n"] = thrust[:, 0]
	aligned["thrust_1_n"] = thrust[:, 1]
	aligned["actual_fx_n"] = model_fx * np.cos(theta) + model_fz * np.sin(theta)
	aligned["actual_fz_n"] = -model_fx * np.sin(theta) + model_fz * np.cos(theta)
	aligned["actual_l_nm"] = (side_fz * roll_arms).sum(axis=1)
	aligned["actual_n_nm"] = (side_fx * yaw_arms).sum(axis=1)
	# 旋转回控制器坐标后，升力垂向分量恰为 -sum(lift)，阻力垂向分量理论上抵消。
	aligned["fz_lift_n"] = -lift.sum(axis=1)
	aligned["fz_thrust_n"] = -(thrust * np.sin(theta[:, None] + gamma)).sum(axis=1)
	aligned["fz_drag_n"] = aligned["actual_fz_n"] - aligned["fz_lift_n"] - aligned["fz_thrust_n"]
	aligned["t_rel_s"] = (aligned["timestamp"] - segment_start) * 1e-6
	last_two_seconds = aligned[aligned["t_rel_s"] >= aligned["t_rel_s"].max() - 2.0]

	metrics = {
		"allocator_samples": int(len(aligned)),
		"model_fz_mae_active_n": float(np.mean(np.abs(aligned["fz_command_experiment"] - aligned["actual_fz_n"]))),
		"model_fz_mae_last2_n": float(np.mean(np.abs(last_two_seconds["fz_command_experiment"] - last_two_seconds["actual_fz_n"]))),
		"model_fz_last2_n": float(last_two_seconds["actual_fz_n"].mean()),
		"model_lift_fz_last2_n": float(last_two_seconds["fz_lift_n"].mean()),
		"model_thrust_fz_last2_n": float(last_two_seconds["fz_thrust_n"].mean()),
		"model_drag_fz_last2_n": float(last_two_seconds["fz_drag_n"].mean()),
		"gamma_0_last2_deg": float(last_two_seconds["gamma_0_deg"].mean()),
		"gamma_1_last2_deg": float(last_two_seconds["gamma_1_deg"].mean()),
		"wing_saturated_samples": int(((np.abs(aligned["gamma_0_deg"]) >= np.degrees(wing_limit) - 0.1)
							 | (np.abs(aligned["gamma_1_deg"]) >= np.degrees(wing_limit) - 0.1)).sum()),
		"model_l_mae_active_nm": float(np.mean(np.abs(aligned["xyz[0]_torque"] - aligned["actual_l_nm"]))),
		"model_n_mae_active_nm": float(np.mean(np.abs(aligned["xyz[2]_torque"] - aligned["actual_n_nm"]))),
	}
	return aligned, metrics


def summarize_active_log(log_id: int, segment: pd.DataFrame, params: Dict[str, float],
				 battery: pd.DataFrame) -> Dict[str, float]:
	"""功能：计算单个有效闭环日志的深度、MRAC和末段趋势指标。

	输入输出参数：输入日志号、有效段、参数和电池表，输出一行汇总字典。
	用法：``summary = summarize_active_log(log_id, segment, params, battery)``。
	"""
	segment = segment.copy()
	segment["w_reconstructed"] = reconstruct_vertical_velocity(segment, int(params["HY_VEL_WIN"]))
	last_two_seconds = segment[segment["t_rel_s"] >= segment["t_rel_s"].max() - 2.0]
	target_depth = float(segment["depth_setpoint"].median())
	start_error_sign = np.sign(float(segment["depth"].iloc[0]) - target_depth)
	crossing_rows = segment[np.sign(segment["depth"] - target_depth) != start_error_sign]
	minimum_index = int(segment["depth"].idxmin())
	rebound_slice = segment.loc[minimum_index:]
	rebound_index = int(rebound_slice["depth"].idxmax())
	reference_close_rows = segment[np.abs(segment["depth_reference_model"] - target_depth) < 0.001]
	end_row = segment.iloc[-1]
	end_scale = nearest_value(battery, int(end_row["timestamp"]), "scale", 1.0)
	end_lambda = float(end_row["depth_adaptive[0]"])
	end_theta_u2 = float(end_row["depth_adaptive[3]"])
	end_theta_constant = float(end_row["depth_adaptive[5]"])
	target_speed = float(segment["speed_setpoint"].median())
	estimated_trim_at_target_speed = -(end_theta_constant + end_theta_u2 * target_speed * target_speed) \
						 / end_lambda * end_scale
	mass = float(params["HY_MASS"])
	omega = float(params["HY_D_OMEGA"])
	zeta = float(params["HY_D_ZETA"])
	position_feedback = mass * omega * omega * (last_two_seconds["depth_setpoint"] - last_two_seconds["depth"])
	velocity_feedback = -mass * 2.0 * zeta * omega * last_two_seconds["w_reconstructed"]

	return {
		"log_id": log_id,
		"allocation_mode": int(params["HY_ALLOCATE_MODE"]),
		"usable_depth_control": True,
		"active_duration_s": float(segment["t_rel_s"].iloc[-1]),
		"start_depth_m": float(segment["depth"].iloc[0]),
		"target_depth_m": target_depth,
		"minimum_depth_m": float(segment.loc[minimum_index, "depth"]),
		"minimum_time_s": float(segment.loc[minimum_index, "t_rel_s"]),
		"rebound_depth_m": float(segment.loc[rebound_index, "depth"]),
		"rebound_time_s": float(segment.loc[rebound_index, "t_rel_s"]),
		"first_target_crossing_s": float(crossing_rows["t_rel_s"].iloc[0]) if not crossing_rows.empty else float("nan"),
		"reference_within_1mm_s": float(reference_close_rows["t_rel_s"].iloc[0]) if not reference_close_rows.empty else float("nan"),
		"end_depth_m": float(end_row["depth"]),
		"last2_depth_error_m": float((last_two_seconds["depth"] - last_two_seconds["depth_setpoint"]).mean()),
		"last2_depth_slope_mps": linear_slope(last_two_seconds["t_rel_s"], last_two_seconds["depth"]),
		"last2_vertical_velocity_mps": float(last_two_seconds["w_reconstructed"].mean()),
		"last2_speed_mps": float(last_two_seconds["speed"].mean()),
		"last2_pitch_deg": float(np.degrees(last_two_seconds["pitch"].mean())),
		"last2_fz_command_n": float(last_two_seconds["fz_command"].mean()),
		"last2_fz_slope_nps": linear_slope(last_two_seconds["t_rel_s"], last_two_seconds["fz_command"]),
		"last2_tracking_gap_m": float((last_two_seconds["depth"] - last_two_seconds["depth_reference_model"]).mean()),
		"lambda_start": float(segment["depth_adaptive[0]"].iloc[0]),
		"lambda_end": end_lambda,
		"theta_u2_start": float(segment["depth_adaptive[3]"].iloc[0]),
		"theta_u2_end": end_theta_u2,
		"theta_constant_start_n": float(segment["depth_adaptive[5]"].iloc[0]),
		"theta_constant_end_n": end_theta_constant,
		"theta_constant_last2_slope_nps": linear_slope(last_two_seconds["t_rel_s"],
									 last_two_seconds["depth_adaptive[5]"]),
		"estimated_trim_at_1p5_mps_n": float(estimated_trim_at_target_speed),
		"position_stiffness_npm": mass * omega * omega,
		"last2_position_feedback_n": float(position_feedback.mean()),
		"last2_velocity_feedback_n": float(velocity_feedback.mean()),
		"battery_scale_end": end_scale,
	}


def check_data_quality(log_id: int, experiment_data: pd.DataFrame,
			       segment: Optional[pd.DataFrame]) -> Dict[str, float]:
	"""功能：检查时间戳、空值、采样间隔和有效闭环覆盖。

	输入输出参数：输入日志号、完整实验表和可选有效段，输出数据质量指标字典。
	用法：``quality = check_data_quality(log_id, experiment_data, segment)``。
	"""
	mocap = pd.read_csv(find_csv(log_id, "vehicle_mocap_odometry"))
	quality = {
		"log_id": log_id,
		"experiment_rows": int(len(experiment_data)),
		"experiment_duration_s": float((experiment_data["timestamp"].iloc[-1] - experiment_data["timestamp"].iloc[0]) * 1e-6),
		"mocap_rows": int(len(mocap)),
		"usable_depth_control": segment is not None,
	}

	if segment is None:
		quality.update({
			"active_rows": 0,
			"active_median_dt_s": float("nan"),
			"active_max_dt_s": float("nan"),
			"active_required_null_rate": float("nan"),
			"active_mocap_max_dt_s": float("nan"),
		})
		return quality

	active_dt = np.diff(segment["timestamp"].to_numpy(np.int64)) * 1e-6
	required_columns = ["speed", "depth", "depth_reference_model", "fz_command",
			    "depth_adaptive[0]", "depth_adaptive[5]", "pitch", "q"]
	required_null_rate = float(segment[required_columns].isna().to_numpy().mean())
	start_timestamp = int(segment["timestamp"].iloc[0]) - 100_000
	end_timestamp = int(segment["timestamp"].iloc[-1]) + 100_000
	active_mocap = mocap[(mocap["timestamp"] >= start_timestamp) & (mocap["timestamp"] <= end_timestamp)]
	active_mocap_dt = np.diff(active_mocap["timestamp_sample"].to_numpy(np.int64)) * 1e-6
	quality.update({
		"active_rows": int(len(segment)),
		"active_median_dt_s": float(np.median(active_dt)),
		"active_max_dt_s": float(np.max(active_dt)),
		"active_required_null_rate": required_null_rate,
		"active_duplicate_timestamps": int((active_dt == 0).sum()),
		"active_nonmonotonic_timestamps": int((active_dt < 0).sum()),
		"active_mocap_rows": int(len(active_mocap)),
		"active_mocap_median_dt_s": float(np.median(active_mocap_dt)),
		"active_mocap_max_dt_s": float(np.max(active_mocap_dt)),
	})
	return quality


def downsample_trace(segment: pd.DataFrame, log_id: int, allocation_mode: int) -> pd.DataFrame:
	"""功能：把 100 Hz 试验段降采样为报告图表使用的 10 Hz 长表。

	输入输出参数：输入有效段、日志号和分配模式，输出带日志标签的图表数据。
	用法：``trace = downsample_trace(segment, 469, 1)``。
	"""
	trace = segment.iloc[::10].copy()
	trace["log_id"] = log_id
	trace["allocation_mode"] = allocation_mode
	trace["series"] = f"log{log_id} ({'joint' if allocation_mode == 1 else 'legacy'})"
	return trace[["log_id", "allocation_mode", "series", "t_rel_s", "depth", "depth_setpoint",
		      "depth_reference_model", "fz_command", "speed", "w_reconstructed",
		      "depth_adaptive[0]", "depth_adaptive[3]", "depth_adaptive[5]"]]


def sanitize_json_value(value):
	"""功能：把 NumPy/Pandas 数值转换为严格 JSON 可序列化对象。

	输入输出参数：输入任意分析结果值，输出 Python 标量、列表、字典或 ``None``。
	用法：``json.dump(sanitize_json_value(payload), file)``。
	"""
	if isinstance(value, dict):
		return {str(key): sanitize_json_value(child) for key, child in value.items()}

	if isinstance(value, (list, tuple)):
		return [sanitize_json_value(child) for child in value]

	if isinstance(value, (np.integer,)):
		return int(value)

	if isinstance(value, (np.floating, float)):
		return float(value) if np.isfinite(value) else None

	if isinstance(value, (np.bool_, bool)):
		return bool(value)

	return value


def run_analysis(write_outputs: bool = True) -> Dict[str, object]:
	"""功能：执行 469--473 全链路诊断并可选写出可复查结果文件。

	输入输出参数：输入是否写出文件的布尔值，输出汇总表、模型表、质量表和图表长表。
	用法：命令行直接执行，或在 notebook 中调用 ``run_analysis(False)``。
	"""
	summary_rows: List[Dict[str, float]] = []
	model_rows: List[Dict[str, float]] = []
	quality_rows: List[Dict[str, float]] = []
	trace_frames: List[pd.DataFrame] = []
	source_files: List[str] = []

	for log_id in LOG_IDS:
		experiment_path = find_csv(log_id, "hydro_experiment_data")
		experiment_data = pd.read_csv(experiment_path)
		ulog_path = find_ulog(log_id)
		params = ULog(str(ulog_path), message_name_filter_list=[]).initial_parameters
		segment = longest_depth_control_segment(experiment_data)
		quality_rows.append(check_data_quality(log_id, experiment_data, segment))
		source_files.extend([str(experiment_path.relative_to(REPOSITORY_ROOT)), str(ulog_path.relative_to(REPOSITORY_ROOT))])

		if segment is None:
			summary_rows.append({
				"log_id": log_id,
				"allocation_mode": int(params["HY_ALLOCATE_MODE"]),
				"usable_depth_control": False,
			})
			continue

		battery = pd.read_csv(find_csv(log_id, "battery_status"))
		segment["w_reconstructed"] = reconstruct_vertical_velocity(segment, int(params["HY_VEL_WIN"]))
		summary = summarize_active_log(log_id, segment, params, battery)
		_, model_metrics = reconstruct_allocator_model(log_id, segment, params)
		model_metrics.update({"log_id": log_id, "allocation_mode": int(params["HY_ALLOCATE_MODE"])})
		summary_rows.append(summary)
		model_rows.append(model_metrics)
		trace_frames.append(downsample_trace(segment, log_id, int(params["HY_ALLOCATE_MODE"])))

	summary_frame = pd.DataFrame(summary_rows)
	model_frame = pd.DataFrame(model_rows)
	quality_frame = pd.DataFrame(quality_rows)
	trace_frame = pd.concat(trace_frames, ignore_index=True)
	usable_summary = summary_frame[summary_frame["usable_depth_control"] == True]  # noqa: E712
	conclusions = {
		"usable_logs": usable_summary["log_id"].astype(int).tolist(),
		"excluded_logs": summary_frame[summary_frame["usable_depth_control"] == False]["log_id"].astype(int).tolist(),  # noqa: E712
		"active_duration_range_s": [float(usable_summary["active_duration_s"].min()),
					    float(usable_summary["active_duration_s"].max())],
		"last2_depth_error_range_m": [float(usable_summary["last2_depth_error_m"].min()),
					      float(usable_summary["last2_depth_error_m"].max())],
		"all_last2_depth_slopes_negative": bool((usable_summary["last2_depth_slope_mps"] < 0).all()),
		"reference_within_1mm_range_s": [float(usable_summary["reference_within_1mm_s"].min()),
						 float(usable_summary["reference_within_1mm_s"].max())],
		"theta_constant_start_values_n": usable_summary["theta_constant_start_n"].tolist(),
		"theta_constant_end_range_n": [float(usable_summary["theta_constant_end_n"].min()),
					       float(usable_summary["theta_constant_end_n"].max())],
		"allocator_model_fz_mae_last2_max_n": float(model_frame["model_fz_mae_last2_n"].max()),
		"legacy_last2_error_mean_m": float(usable_summary[usable_summary["allocation_mode"] == 0]["last2_depth_error_m"].mean()),
		"joint_last2_error_m": float(usable_summary[usable_summary["allocation_mode"] == 1]["last2_depth_error_m"].iloc[0]),
	}
	payload = {
		"summary": summary_frame,
		"model_metrics": model_frame,
		"data_quality": quality_frame,
		"traces": trace_frame,
		"conclusions": conclusions,
		"source_files": sorted(set(source_files)),
	}

	if write_outputs:
		OUTPUT_ROOT.mkdir(parents=True, exist_ok=True)
		summary_frame.to_csv(OUTPUT_ROOT / "summary.csv", index=False)
		model_frame.to_csv(OUTPUT_ROOT / "allocator_model_metrics.csv", index=False)
		quality_frame.to_csv(OUTPUT_ROOT / "data_quality.csv", index=False)
		trace_frame.to_csv(OUTPUT_ROOT / "traces_10hz.csv", index=False)
		json_payload = {
			"conclusions": conclusions,
			"source_files": sorted(set(source_files)),
			"summary": summary_frame.to_dict(orient="records"),
			"model_metrics": model_frame.to_dict(orient="records"),
			"data_quality": quality_frame.to_dict(orient="records"),
		}
		with (OUTPUT_ROOT / "analysis_results.json").open("w", encoding="utf-8") as result_file:
			json.dump(sanitize_json_value(json_payload), result_file, ensure_ascii=False, indent=2, allow_nan=False)

	return payload


if __name__ == "__main__":
	results = run_analysis(write_outputs=True)
	print(results["summary"].to_string(index=False))
	print("\nAllocator model metrics")
	print(results["model_metrics"].to_string(index=False))
	print("\nConclusions")
	print(json.dumps(sanitize_json_value(results["conclusions"]), ensure_ascii=False, indent=2))
