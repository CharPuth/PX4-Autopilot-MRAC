#!/usr/bin/env python3
"""生成日志 469--473 深度偏差诊断的可移植 HTML 报告清单。"""

from __future__ import annotations

import json
import sqlite3
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, List

import pandas as pd


OUTPUT_DIR = Path(__file__).resolve().parent
ARTIFACT_PATH = OUTPUT_DIR / "artifact.json"
DATASET_SQL = {
	"metrics": (
		"SELECT usable_run_count, active_duration_min_s, active_duration_max_s, "
		"last2_error_min_cm, last2_error_max_cm, allocator_late_mae_max_n FROM metrics"
	),
	"depth_traces": "SELECT series, time_s, depth_m FROM depth_traces ORDER BY series, time_s",
	"trim_traces": "SELECT series, time_s, constant_term_n FROM trim_traces ORDER BY series, time_s",
	"summary": (
		"SELECT log, allocator, active_s, last2_error_cm, last2_slope_mps, "
		"reference_close_s, theta_constant_end_n, lambda_end FROM summary ORDER BY log"
	),
	"allocator_model": (
		"SELECT log, allocator, fz_mae_active_n, fz_mae_last2_n, lift_fz_last2_n, "
		"thrust_fz_last2_n, gamma_left_deg, gamma_right_deg, saturated_samples "
		"FROM allocator_model ORDER BY log"
	),
	"data_quality": (
		"SELECT log, usable_depth_control, active_rows, active_median_dt_s, active_max_dt_s, "
		"active_required_null_rate, active_mocap_median_dt_s, active_mocap_max_dt_s "
		"FROM data_quality ORDER BY log"
	),
}


def rounded_records(frame: pd.DataFrame, digits: int = 6) -> List[Dict[str, object]]:
	"""功能：把数据表转换为不含 NaN 的有限精度 JSON 行。

	输入输出参数：输入数据表和小数位数，输出由普通 Python 标量组成的行列表。
	用法：``rows = rounded_records(summary_frame)``。
	"""
	clean_frame = frame.copy()
	for column in clean_frame.select_dtypes(include="number").columns:
		clean_frame[column] = clean_frame[column].round(digits)
	clean_frame = clean_frame.astype(object).where(pd.notna(clean_frame), None)
	return clean_frame.to_dict(orient="records")


def prepare_report_datasets() -> Dict[str, List[Dict[str, object]]]:
	"""功能：从已复算 CSV 构造报告需要的有界数据集。

	输入输出参数：无输入，输出按数据集名称索引的 JSON 行字典。
	用法：``datasets = prepare_report_datasets()``。
	"""
	summary = pd.read_csv(OUTPUT_DIR / "summary.csv")
	model = pd.read_csv(OUTPUT_DIR / "allocator_model_metrics.csv")
	quality = pd.read_csv(OUTPUT_DIR / "data_quality.csv")
	traces = pd.read_csv(OUTPUT_DIR / "traces_10hz.csv")
	usable = summary[summary["usable_depth_control"] == True].copy()  # noqa: E712

	metric_rows = pd.DataFrame([{
		"usable_run_count": int(len(usable)),
		"active_duration_min_s": float(usable["active_duration_s"].min()),
		"active_duration_max_s": float(usable["active_duration_s"].max()),
		"last2_error_min_cm": float(usable["last2_depth_error_m"].min() * 100.0),
		"last2_error_max_cm": float(usable["last2_depth_error_m"].max() * 100.0),
		"allocator_late_mae_max_n": float(model["model_fz_mae_last2_n"].max()),
	}])

	summary_rows = pd.DataFrame({
		"log": usable["log_id"].astype(int).map(lambda value: f"log{value}"),
		"allocator": usable["allocation_mode"].astype(int).map({0: "legacy", 1: "joint"}),
		"active_s": usable["active_duration_s"],
		"last2_error_cm": usable["last2_depth_error_m"] * 100.0,
		"last2_slope_mps": usable["last2_depth_slope_mps"],
		"reference_close_s": usable["reference_within_1mm_s"],
		"theta_constant_end_n": usable["theta_constant_end_n"],
		"lambda_end": usable["lambda_end"],
	})

	model_rows = pd.DataFrame({
		"log": model["log_id"].astype(int).map(lambda value: f"log{value}"),
		"allocator": model["allocation_mode"].astype(int).map({0: "legacy", 1: "joint"}),
		"fz_mae_active_n": model["model_fz_mae_active_n"],
		"fz_mae_last2_n": model["model_fz_mae_last2_n"],
		"lift_fz_last2_n": model["model_lift_fz_last2_n"],
		"thrust_fz_last2_n": model["model_thrust_fz_last2_n"],
		"gamma_left_deg": model["gamma_0_last2_deg"],
		"gamma_right_deg": model["gamma_1_last2_deg"],
		"saturated_samples": model["wing_saturated_samples"].astype(int),
	})

	depth_rows = traces[["series", "t_rel_s", "depth"]].rename(
		columns={"t_rel_s": "time_s", "depth": "depth_m"})
	target_rows = pd.DataFrame([
		{"series": "target 0.24 m", "time_s": 0.0, "depth_m": 0.24},
		{"series": "target 0.24 m", "time_s": float(usable["active_duration_s"].max()), "depth_m": 0.24},
	])
	depth_rows = pd.concat([depth_rows, target_rows], ignore_index=True)

	trim_rows = traces[["series", "t_rel_s", "depth_adaptive[5]"]].rename(
		columns={"t_rel_s": "time_s", "depth_adaptive[5]": "constant_term_n"})
	reset_rows = pd.DataFrame([
		{"series": "reset value 15 N", "time_s": 0.0, "constant_term_n": 15.0},
		{"series": "reset value 15 N", "time_s": float(usable["active_duration_s"].max()), "constant_term_n": 15.0},
	])
	trim_rows = pd.concat([trim_rows, reset_rows], ignore_index=True)

	quality_rows = quality[[
		"log_id", "usable_depth_control", "active_rows", "active_median_dt_s",
		"active_max_dt_s", "active_required_null_rate", "active_mocap_median_dt_s",
		"active_mocap_max_dt_s",
	]].copy()
	quality_rows["log"] = quality_rows["log_id"].astype(int).map(lambda value: f"log{value}")
	quality_rows = quality_rows.drop(columns="log_id")

	# 通过实际执行的 SQLite 查询生成最终 widget 数据，使 artifact 的 source.query.sql 可复核且不冒充 SQL 来源。
	frames = {
		"metrics": metric_rows,
		"depth_traces": depth_rows,
		"trim_traces": trim_rows,
		"summary": summary_rows,
		"allocator_model": model_rows,
		"data_quality": quality_rows,
	}
	with sqlite3.connect(":memory:") as connection:
		for dataset_name, frame in frames.items():
			frame.to_sql(dataset_name, connection, index=False, if_exists="replace")
		queried_frames = {
			dataset_name: pd.read_sql_query(DATASET_SQL[dataset_name], connection)
			for dataset_name in frames
		}

	return {dataset_name: rounded_records(frame) for dataset_name, frame in queried_frames.items()}


def build_artifact() -> Dict[str, object]:
	"""功能：构造符合 Data Analytics 可移植报告契约的清单。

	输入输出参数：无输入，输出完整 artifact 字典。
	用法：``artifact = build_artifact()`` 后写入 JSON 并交给 portable builder。
	"""
	generated_at = datetime.now(timezone.utc).replace(microsecond=0).isoformat().replace("+00:00", "Z")
	datasets = prepare_report_datasets()
	sources = [
		{
			"id": "logs_469_473",
			"label": "2026-08-26 Hydro ULog and exported CSV",
			"path": "csv/20260826 and 20260826/log_469--473",
		},
		{
			"id": "depth_controller_source",
			"label": "Hydro depth controller and MRAC source",
			"path": "src/modules/hydro_pos_control/HydroPositionControl.cpp; src/lib/algorithm/DepthMRAC.cpp",
		},
		{
			"id": "allocator_source",
			"label": "Hydro allocator force model source",
			"path": "src/modules/hydro_allocator/HydroAllocator.cpp",
		},
	]
	for dataset_name, query_text in DATASET_SQL.items():
		sources.append({
			"id": f"{dataset_name}_sql",
			"label": f"Reviewed {dataset_name} report dataset",
			"path": "analysis/20260826_depth_bias_469_473/build_report_artifact.py",
			"query": {
				"engine": "sqlite",
				"sql": query_text,
				"description": "Selects the reviewed, bounded report rows after the Python control-chain reconstruction.",
				"executed_at": generated_at,
			},
		})
	manifest_sources = [{"id": source["id"], "label": source["label"], "path": source["path"]} for source in sources]

	return {
		"surface": "report",
		"manifest": {
			"version": 1,
			"surface": "report",
			"title": "日志 469--473 深度偏差与控制分配诊断",
			"description": "区分未到稳态、MRAC 配平重置和控制分配误差，并给出可证伪的调参及代码方案。",
			"generatedAt": generated_at,
			"cards": [
				{
					"id": "usable_runs",
					"description": "470 没有非零 Fz，因此不计入深度闭环比较。",
					"dataset": "metrics",
					"sourceId": "metrics_sql",
					"metrics": [{"label": "有效深度闭环日志数", "field": "usable_run_count", "format": "number"}],
				},
				{
					"id": "active_duration",
					"description": "每次有效非零 Fz 段都不足 7 s。",
					"dataset": "metrics",
					"sourceId": "metrics_sql",
					"metrics": [
						{"label": "最短有效段 (s)", "field": "active_duration_min_s", "format": "number"},
						{"label": "最长", "field": "active_duration_max_s", "format": "number"},
					],
				},
				{
					"id": "late_error",
					"description": "该区间同时伴随非零深度趋势，不能单独解释为稳态静差。",
					"dataset": "metrics",
					"sourceId": "metrics_sql",
					"metrics": [
						{"label": "末 2 s 偏差下限 (cm)", "field": "last2_error_min_cm", "format": "number"},
						{"label": "上限", "field": "last2_error_max_cm", "format": "number"},
					],
				},
				{
					"id": "allocator_mae",
					"description": "这是分配器自身模型内误差，不是真实水动力测量误差。",
					"dataset": "metrics",
					"sourceId": "metrics_sql",
					"metrics": [{"label": "末 2 s 模型 Fz MAE 上限 (N)", "field": "allocator_late_mae_max_n", "format": "number"}],
				},
			],
			"charts": [
				{
					"id": "depth_trace_chart",
					"title": "有效控制段深度轨迹",
					"subtitle": "NED 深度向下为正；目标深度为 0.24 m。",
					"showDescription": True,
					"type": "line",
					"dataset": "depth_traces",
					"sourceId": "depth_traces_sql",
					"encodings": {
						"x": {"field": "time_s", "type": "quantitative", "label": "非零 Fz 后时间", "unit": "s"},
						"y": {"field": "depth_m", "type": "quantitative", "label": "深度", "format": "number", "unit": "m"},
						"color": {"field": "series", "type": "nominal", "label": "日志"},
					},
					"xAxisTitle": "Time since nonzero Fz (s)",
					"yAxisTitle": "Depth (m, NED down)",
					"valueFormat": "number",
					"unit": "m",
				},
				{
					"id": "trim_trace_chart",
					"title": "MRAC 常值自适应项",
					"subtitle": "四次有效试验均从 15 N 开始，结束时仍在变化。",
					"showDescription": True,
					"type": "line",
					"dataset": "trim_traces",
					"sourceId": "trim_traces_sql",
					"encodings": {
						"x": {"field": "time_s", "type": "quantitative", "label": "非零 Fz 后时间", "unit": "s"},
						"y": {"field": "constant_term_n", "type": "quantitative", "label": "常值项", "format": "number", "unit": "N"},
						"color": {"field": "series", "type": "nominal", "label": "日志"},
					},
					"xAxisTitle": "Time since nonzero Fz (s)",
					"yAxisTitle": "Adaptive constant term (N)",
					"valueFormat": "number",
					"unit": "N",
				},
			],
			"tables": [
				{
					"id": "run_summary_table",
					"title": "有效闭环末段指标",
					"subtitle": "斜率全部小于零，说明关闭前仍在向浅处运动。",
					"showDescription": True,
					"dataset": "summary",
					"sourceId": "summary_sql",
					"columns": [
						{"field": "log", "label": "日志", "type": "text"},
						{"field": "allocator", "label": "分配器", "type": "text"},
						{"field": "active_s", "label": "有效段", "format": "number", "unit": "s"},
						{"field": "last2_error_cm", "label": "末2s偏差", "format": "number", "unit": "cm"},
						{"field": "last2_slope_mps", "label": "深度斜率", "format": "number", "unit": "m/s"},
						{"field": "reference_close_s", "label": "参考到目标", "format": "number", "unit": "s"},
						{"field": "theta_constant_end_n", "label": "常值项末值", "format": "number", "unit": "N"},
						{"field": "lambda_end", "label": "Lambda末值", "format": "number"},
					],
				},
				{
					"id": "allocator_table",
					"title": "控制分配器模型复算",
					"subtitle": "末段模型内 Fz 跟踪良好，但约 79% 垂向力来自未测量的翼面升力模型。",
					"showDescription": True,
					"dataset": "allocator_model",
					"sourceId": "allocator_model_sql",
					"columns": [
						{"field": "log", "label": "日志", "type": "text"},
						{"field": "allocator", "label": "分配器", "type": "text"},
						{"field": "fz_mae_active_n", "label": "全段Fz MAE", "format": "number", "unit": "N"},
						{"field": "fz_mae_last2_n", "label": "末2s Fz MAE", "format": "number", "unit": "N"},
						{"field": "lift_fz_last2_n", "label": "模型升力Fz", "format": "number", "unit": "N"},
						{"field": "thrust_fz_last2_n", "label": "推力Fz", "format": "number", "unit": "N"},
						{"field": "gamma_left_deg", "label": "左翼角", "format": "number", "unit": "deg"},
						{"field": "gamma_right_deg", "label": "右翼角", "format": "number", "unit": "deg"},
					],
				},
			],
			"sources": manifest_sources,
			"blocks": [
				{"id": "title", "type": "markdown", "body": "# 日志 469--473 深度偏差与控制分配诊断"},
				{
					"id": "technical_summary",
					"type": "markdown",
					"sourceId": "logs_469_473",
					"body": "## 技术结论\n\n现有日志不能证明已经形成稳态静差：四次有效试验在关闭前仍持续上浮，`Fz` 和 MRAC 常值项也仍在变化。主要矛盾不是四联或单侧分配器末段无法实现命令，而是每次启动都把已学习配平重置为 15 N，加上位置反馈刚度只有 11.908 N/m，使剩余约 0.5 N 的配平误差可以表现为 3--4 cm 的长时间偏差。",
				},
				{"id": "metrics", "type": "metric-strip", "cardIds": ["usable_runs", "active_duration", "late_error", "allocator_mae"]},
				{
					"id": "not_steady",
					"type": "markdown",
					"sourceId": "logs_469_473",
					"body": "## 四次有效试验都没有进入稳态\n\n参考模型在 2.48--2.56 s 内已到达目标附近，但真实深度仍有 3.14--4.03 cm 的末段偏差；更关键的是四次末段深度斜率均为负，即航行器仍在向浅处收敛。把这段直接称为稳态静差会误导调参。",
				},
				{"id": "depth_chart", "type": "chart", "chartId": "depth_trace_chart"},
				{"id": "run_table", "type": "table", "tableId": "run_summary_table"},
				{
					"id": "reset_mechanism",
					"type": "markdown",
					"sourceId": "depth_controller_source",
					"body": "## MRAC 每次从同一个错误附近重新学习\n\n四次有效日志均精确从 `Lambda=1`、常值项 `15 N` 开始，6 s 后常值项只学到 17.18--18.12 N，且末 2 s 仍以 0.22--0.57 N/s 变化。当前代码在停桨阶段标记需要重置，下一次启动调用完整 `DepthMRAC::reset()`，因此同一上电周期也不会复用已经学到的配平。",
				},
				{"id": "trim_chart", "type": "chart", "chartId": "trim_trace_chart"},
				{
					"id": "feedback_stiffness",
					"type": "markdown",
					"sourceId": "depth_controller_source",
					"body": "## 当前位置反馈无法快速吃掉配平误差\n\n基线反馈刚度为 `HY_MASS * HY_D_OMEGA^2 = 2.977 * 2^2 = 11.908 N/m`。4 cm 深度偏差只产生约 0.48 N 修正；末段仍在上浮时，速度反馈会给出相反的制动量，进一步减慢靠近目标。系统没有独立深度积分器，MRAC 常值项实际承担慢速配平补偿，但它每次又被清零重学。",
				},
				{
					"id": "allocator_finding",
					"type": "markdown",
					"sourceId": "allocator_source",
					"body": "## 控制分配器不是这批日志的首要静差源\n\n独立复算表明，四个有效日志末 2 s 的模型内 `Fz` MAE 为 0.0008--0.0724 N，且末段没有持续舵角饱和。469 的四联优化末段同样能实现模型命令。这里不能反推真实水动力正确，因为约 79% 的模型垂向力来自没有测力验证的水翼升力。",
				},
				{"id": "allocator_model_table", "type": "table", "tableId": "allocator_table"},
				{
					"id": "recommended_tests",
					"type": "markdown",
					"sourceId": "depth_controller_source",
					"body": "## 建议的调参顺序\n\n1. 先固定 `HY_ALLOCATE_MODE=0`，保持目标速度 1.5 m/s，每次有效段至少 15 s。保持 `HY_ADAPT_EN=1`，把 `HY_D_G0..G5` 全设为 0，分别测试 `HY_G_BAR=17.5/18.0/18.5 N`，先做 18.0 N。不能把 `HY_ADAPT_EN` 设为 0，因为当前实现会同时绕过 `G_BAR` 常值项。\n2. 用稳定后最后 5 s 选择配平：`|平均深度误差| < 1 cm`、`|深度斜率| < 0.005 m/s`，并确认没有持续舵角饱和。\n3. 配平确定后只开放常值自适应：`G0..G4=0`，`G5=100--200` 作为首轮试验值，跑 15--20 s。\n4. 若配平正确后仍然过慢，再单独把 `HY_D_OMEGA` 从 2.0 测到 2.5；不要同时改分配器、G_BAR 和 omega。",
				},
				{
					"id": "code_change",
					"type": "markdown",
					"sourceId": "depth_controller_source",
					"body": "## 建议的代码修改\n\n需要改代码，但不是把停桨舵角归零，也不是低速锁零。应把“参考模型/时间戳重置”和“自适应参数清零”拆开：同一次 armed + STAB 会话内停桨再启动时保留 `Lambda` 与 `theta_hat`，只重置参考模型状态和采样时间；仅在 disarm、模式退出、状态失效、参数更新或显式命令时执行完整自适应重置。建议增加 `HY_D_KEEP_ADP` 便于 A/B 和安全回退。",
				},
				{
					"id": "limitations",
					"type": "markdown",
					"sourceId": "logs_469_473",
					"body": "## 局限与稳健性\n\n469 只有一个四联优化样本，不能与三次单侧优化形成因果比较；470 没有启动推进器，已排除。分配器的 `actual_fz` 是模型量，不是实际测力。没有 RPM、实际翼角或测力数据，因此不能从这些日志单独辨识 `KL`、零升力角、入流速度或垂向附加质量。",
				},
				{
					"id": "further_questions",
					"type": "markdown",
					"body": "## 下一步需要回答的问题\n\n完成配平冻结试验后，再判断 15--20 s 是否仍有非零偏差；随后在完全相同参数、初始深度和有效时长下分别跑 legacy 与 joint。若模型命令一致而真实加速度不同，才进入水翼 `KL`、安装零角和推进器入流的物理标定。",
				},
			],
		},
		"snapshot": {
			"version": 1,
			"generatedAt": generated_at,
			"status": "ready",
			"datasets": datasets,
			"accessIssues": [],
		},
		"sources": sources,
		"package_info": {
			"root": "analysis/20260826_depth_bias_469_473",
			"manifestPath": "artifact.json",
			"snapshotPath": "artifact.json",
		},
	}


def main() -> None:
	"""功能：写出报告的规范 artifact.json。

	输入输出参数：无输入、无返回值，输出 ``artifact.json``。
	用法：直接运行本脚本，再调用 portable artifact delivery 脚本。
	"""
	artifact = build_artifact()
	with ARTIFACT_PATH.open("w", encoding="utf-8") as artifact_file:
		json.dump(artifact, artifact_file, ensure_ascii=False, indent=2, allow_nan=False)
	print(f"wrote {ARTIFACT_PATH}")


if __name__ == "__main__":
	main()
