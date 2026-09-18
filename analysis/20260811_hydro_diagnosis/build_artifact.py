#!/usr/bin/env python3
"""把可复现分析结果打包为 Data Analytics portable report 的 artifact.json。"""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


ANALYSIS_DIR = Path(__file__).resolve().parent


def load_json(path: Path) -> Any:
    """
    功能：读取 UTF-8 JSON 文件并返回 Python 对象。
    输入输出参数：path 为 JSON 路径；返回反序列化后的对象。
    用法：load_json(ANALYSIS_DIR / "metrics.json")。
    """
    return json.loads(path.read_text(encoding="utf-8"))


def make_line_chart(
    chart_id: str,
    title: str,
    subtitle: str,
    dataset: str,
    source_id: str,
    y_field: str,
    y_label: str,
    y_unit: str,
) -> dict[str, Any]:
    """
    功能：生成具有统一时间轴、图例和单位标注的折线图清单项。
    输入输出参数：输入图表标识、标题、数据集、来源及纵轴定义；返回图表字典。
    用法：用于 yaw-rate、深度和力指令等同量纲时间序列。
    """
    return {
        "id": chart_id,
        "title": title,
        "subtitle": subtitle,
        "showDescription": True,
        "type": "line",
        "dataset": dataset,
        "sourceId": source_id,
        "encodings": {
            "x": {
                "field": "time_s",
                "type": "quantitative",
                "label": "日志时间",
                "unit": "s",
            },
            "y": {
                "field": y_field,
                "type": "quantitative",
                "label": y_label,
                "unit": y_unit,
            },
            "color": {"field": "series", "type": "nominal", "label": "序列"},
        },
        "xAxisTitle": "日志时间 (s)",
        "yAxisTitle": f"{y_label} ({y_unit})",
        "valueFormat": "number",
        "layout": "full",
    }


def make_artifact(metrics: dict[str, Any], datasets: dict[str, Any]) -> dict[str, Any]:
    """
    功能：把指标、图表数据、方法说明和结论组装为规范 artifact。
    输入输出参数：metrics 为两次日志的统计结果，datasets 为长表数据；返回完整 artifact 字典。
    用法：main() 调用后写入 artifact.json，再交给 portable builder 生成 HTML。
    """
    log_220 = metrics["logs"]["log_220"]
    log_221 = metrics["logs"]["log_221"]
    near_max = log_221["depth_and_actuation"]["near_max"]
    generated_at = datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")

    # 折线图使用长表结构，避免把不同日志或实际值/目标值误画成一个字段。
    yaw_rate_chart: list[dict[str, Any]] = []
    for row in datasets["yaw_response"]:
        log_label = row["log"]
        yaw_rate_chart.extend(
            [
                {
                    "time_s": row["time_s"],
                    "yaw_rate_rad_s": row["yaw_rate_rad_s"],
                    "series": f"{log_label} 实际",
                },
                {
                    "time_s": row["time_s"],
                    "yaw_rate_rad_s": row["yaw_rate_sp_rad_s"],
                    "series": f"{log_label} 目标",
                },
            ]
        )

    summary = [
        {
            "log220_initial_yaw_i_nm": log_220["initial_yaw_integral_est_median_nm"],
            "log221_initial_yaw_i_nm": log_221["initial_yaw_integral_est_median_nm"],
            "equal_pwm_yaw_change_deg": log_220["equal_pwm_interval"]["yaw_change_deg"],
            "near_max_depth_pkpk_cm": near_max["oscillation_peak_to_peak_m"] * 100.0,
            "near_max_fz_limit_pct": near_max["fz_lower_limit_fraction"] * 100.0,
        }
    ]

    sources = [
        {
            "id": "logs_20260811",
            "label": "2026-08-11 log_220 与 log_221 CSV/ULog",
            "path": "analysis/20260811_hydro_diagnosis/artifact_source.sql",
            "query": {
                "engine": "python/pyulog/pandas",
                "description": "按时间戳对齐输入、Hydro控制目标、角速度、执行器、PWM和动捕深度，并使用ULog参数快照复算控制器状态。",
                "language": "python",
                "executed_at": generated_at,
                "tables_used": [
                    "manual_control_setpoint",
                    "vehicle_mocap_odometry",
                    "hydro_velocity",
                    "hydro_rates_setpoint",
                    "vehicle_angular_velocity",
                    "hydro_torque_setpoint",
                    "hydro_thrust_setpoint",
                    "hydro_allocation_residual",
                    "actuator_motors",
                    "actuator_servos",
                    "actuator_outputs",
                    "debug_array",
                ],
                "filters": [
                    "只分析 log_220 和 log_221；两次ULog均无dropout",
                    "powered定义为MAIN4和MAIN5均大于1050 us",
                    "near_max定义为manual_control_setpoint.throttle大于0.9，仅log_221满足",
                    "等PWM区间要求两路均大于1050 us且绝对差不超过5 us",
                ],
                "metric_definitions": [
                    "N轴正方向按当前Hydro模型解释；右偏方向依据日志实际角速度与用户现象对应，不把符号名称当作物理方向证据",
                    "yaw积分反解 I_est=N_cmd-P(r_sp-r)-FF*r_sp；本次r_sp=0、D=0、trim=0",
                    "深度来自当前动捕到NED变换后的IMU参考点z，正向向下",
                    "深度振荡频率由约20Hz动捕深度峰间距估计，不使用约2Hz debug_array",
                    "未分配Fz比例=abs(residual_fz)/max(abs(fz_cmd),1e-6)",
                ],
            },
        },
        {
            "id": "current_code_model",
            "label": "当前Hydro控制与PX4 RateControl实现",
            "path": "analysis/20260811_hydro_diagnosis/artifact_source.sql",
            "query": {
                "engine": "source inspection",
                "description": "追踪STAB模式下的深度/速度串级PID、姿态到角速度、角速度积分、联合分配、PWM路由与饱和反馈。",
                "language": "C++",
                "executed_at": generated_at,
                "tables_used": [
                    "HydroPositionControl.cpp",
                    "HydroAttitudeControl.cpp",
                    "HydroRateControl.cpp",
                    "HydroAllocator.cpp",
                    "rate_control.cpp",
                ],
                "filters": [
                    "按ULog固件版本7d182d32b051acb4568ca7049723ed2c9474b534核对当前HEAD",
                    "只解释本次参数HY_CTRL_METHOD=0、HY_ALLOCATE_MODE=1、STAB链路",
                ],
                "metric_definitions": [
                    "偏航控制是yaw-rate归零，不是航向角保持",
                    "联合分配单电机推力上限=(throttle+1)/2*HY_MAX_THRUST",
                    "速度环反馈=sqrt(u^2+w^2)，会把垂向颠簸计入速度",
                ],
            },
        },
    ]

    cards = [
        {
            "id": "yaw_i_220",
            "description": "log_220 开始0.5 s内，由yaw力矩和角速度反解的积分项中位数。",
            "dataset": "summary",
            "sourceId": "logs_20260811",
            "metrics": [{"label": "log_220 起始yaw积分 (N·m)", "field": "log220_initial_yaw_i_nm", "format": "number"}],
        },
        {
            "id": "yaw_i_221",
            "description": "log_221 开始0.5 s内，由yaw力矩和角速度反解的积分项中位数。",
            "dataset": "summary",
            "sourceId": "logs_20260811",
            "metrics": [{"label": "log_221 起始yaw积分 (N·m)", "field": "log221_initial_yaw_i_nm", "format": "number"}],
        },
        {
            "id": "equal_pwm_heading",
            "description": "log_220 最长等PWM且有动力区间内的相对yaw变化。",
            "dataset": "summary",
            "sourceId": "logs_20260811",
            "metrics": [{"label": "等PWM仍偏航 (°)", "field": "equal_pwm_yaw_change_deg", "format": "number"}],
        },
        {
            "id": "depth_pkpk",
            "description": "log_221 throttle>0.9阶段的动捕深度峰峰值。",
            "dataset": "summary",
            "sourceId": "logs_20260811",
            "metrics": [{"label": "高油门深度峰峰值 (cm)", "field": "near_max_depth_pkpk_cm", "format": "number"}],
        },
        {
            "id": "fz_limit",
            "description": "log_221 throttle>0.9阶段Fz命令等于-50 N下限的样本比例。",
            "dataset": "summary",
            "sourceId": "logs_20260811",
            "metrics": [{"label": "高油门Fz下限占比 (%)", "field": "near_max_fz_limit_pct", "format": "number"}],
        },
    ]

    charts = [
        make_line_chart(
            "yaw_rate_chart",
            "两次实验都在零yaw-rate目标下持续右偏",
            "目标恒为0；正实际角速度表示与本次用户观察相同方向的持续转动。",
            "yaw_rate_chart",
            "logs_20260811",
            "yaw_rate_rad_s",
            "yaw-rate",
            "rad/s",
        ),
        make_line_chart(
            "depth_chart",
            "log_221 深度到达目标附近但未收敛",
            "实际深度来自约20Hz动捕；目标0.27m。高油门阶段出现约1.48Hz往复。",
            "depth_response",
            "logs_20260811",
            "depth_m",
            "深度",
            "m",
        ),
        make_line_chart(
            "force_chart",
            "位置控制输出反复翻转并触及Fz下限",
            "log_221；Fx与Fz同为力指令，Fz多次卡在-50N后反向。",
            "force_response",
            "logs_20260811",
            "force_n",
            "控制力",
            "N",
        ),
        {
            "id": "saturation_chart",
            "title": "高油门阶段的分配与舵面饱和",
            "subtitle": "log_221 throttle>0.9；Fz未分配为相对指令中位数，其余为样本占比。",
            "showDescription": True,
            "type": "bar",
            "dataset": "saturation",
            "sourceId": "logs_20260811",
            "encodings": {
                "x": {"field": "metric", "type": "nominal", "label": "约束指标"},
                "y": {"field": "value_pct", "type": "quantitative", "label": "比例", "unit": "%"},
            },
            "xAxisTitle": "约束指标",
            "yAxisTitle": "比例 (%)",
            "valueFormat": "number",
            "layout": "full",
        },
    ]

    tables = [
        {
            "id": "evidence_table",
            "title": "从输入到实体系统的分层证据",
            "subtitle": "直接证据、机制推断和未测量硬件边界分开陈述。",
            "showDescription": True,
            "dataset": "evidence",
            "sourceId": "logs_20260811",
            "density": "spacious",
            "layout": "full",
            "columns": [
                {"field": "层级", "label": "层级", "type": "text"},
                {"field": "直接证据", "label": "直接证据", "type": "text"},
                {"field": "判定", "label": "判定", "type": "text"},
            ],
        }
    ]

    blocks = [
        {"id": "title", "type": "markdown", "body": "# 2026-08-11 Hydro 单向偏航、深度失稳与姿态控制诊断"},
        {
            "id": "technical_summary",
            "type": "markdown",
            "body": (
                "## 技术结论\n\n"
                "**一句话因果链：左右PWM相等时实体系统已产生固定右偏力矩；yaw角速度环又带着约 +0.72/+0.81 N·m 的预载积分进入实验，使小幅右偏时仍输出同方向力矩、较大右偏时的反向纠偏被抵消约0.75 N·m；同时该控制器只把yaw-rate拉回0，并不保持航向角，所以航向会持续单向累积。**\n\n"
                "- **右偏的初始扰动在PWM之后。** log_220中左右PWM在1184到1517 us之间完全相等的最长1.50 s里，yaw仍增加8.80°、yaw-rate从0.0035升到0.1987 rad/s；log_221也在0.50 s等PWM区间增加3.44°。参数层的两路PWM最小/最大值相同，且MAIN4/5没有相反的软件反转。日志只能证明左右实效推力或阻力不对称，不能再细分为桨、旋向、ESC标定、电机、安装或艇体水阻中的哪一项。\n"
                "- **姿态控制器不是没工作，而是目标类型、积分状态和执行器权限制约了效果。** 两次manual yaw和hydro yaw-rate目标均为0；高油门时yaw控制力矩有96.5%的样本与实际旋转方向相反，说明控制器确实在纠偏。问题在于偏航积分约+0.75 N·m持续抵消纠偏，而且当前链路是角速度控制，不是航向角闭环。\n"
                "- **深度不是方向错误，而是到达附近后进入饱和极限环。** log_221有动力阶段最接近0.270421 m，距0.270 m目标仅0.42 mm；因此‘始终没达到’不准确。真正问题是高油门阶段深度在0.2738到0.3358 m之间往复，峰峰值6.21 cm、频率约1.48 Hz。Fz约49.6%的时间卡在-50 N下限，8次翻转方向，Fz未分配比例中位数27.1%。\n"
                "- **上下颠簸由滞后、高增益、饱和和轴间耦合共同形成。** 10点滑窗在约20Hz动捕下覆盖约0.45 s历史；深度外环P=5、垂向速度内环P=200。低油门时动压和推力上限不足，高油门时权威突然增大，左右水翼约68%的样本在端点。速度环又把 `sqrt(u²+w²)` 当作前进速度，垂向颠簸会反向扰动Fx，联合分配进一步耦合纵向、垂向和姿态。"
            ),
        },
        {"id": "summary_metrics", "type": "metric-strip", "cardIds": ["yaw_i_220", "yaw_i_221", "equal_pwm_heading", "depth_pkpk", "fz_limit"]},
        {
            "id": "yaw_mechanism",
            "type": "markdown",
            "body": (
                "## 为什么始终向同一侧偏航\n\n"
                "本次 `r_sp=0`、`HY_YR_D=0`、yaw trim=0，因此日志中的积分可直接反解：`I_est=N_cmd+5r`。两个日志开始0.5 s内的中位数已经分别为+0.718和+0.807 N·m；以 `HY_YR_I=0.1` 的积分速度，不可能在这0.5 s里从0长到该幅值。这与当前实现吻合：HydroRateControl在STAB下调用 `RateControl::update(..., landed=false)`，没有把已解锁/落地或低推力权威传进去，也没有接入分配饱和反馈，所以无有效yaw执行权时仍可积累积分。\n\n"
                "当前力矩近似为 `N=-5r+0.75`。所以当右偏角速度处于0到0.15 rad/s时，控制器仍会给正向力矩；超过0.15 rad/s后虽然开始反向纠偏，但约0.75 N·m仍在抵消纠偏。下图中目标一直为0，实际角速度却长期在正侧。"
            ),
        },
        {"id": "yaw_rate_chart_block", "type": "chart", "chartId": "yaw_rate_chart", "layout": "full"},
        {
            "id": "yaw_control_effect",
            "type": "markdown",
            "body": (
                "## ‘姿态控制没有发挥作用’与日志不符\n\n"
                "log_221高油门阶段，yaw力矩与实际yaw-rate方向相反的样本占96.5%；平均绝对roll/pitch角速度目标分别为0.167/0.324 rad/s，平均绝对roll/pitch力矩分别为0.260/0.192 N·m。说明姿态与角速度控制器都在运行，分配器也产生了电机差动和舵面动作。\n\n"
                "但控制效果受三件事压制：第一，yaw是角速度归零而非航向角保持；第二，偏航积分带着错误历史状态；第三，水翼/尾翼的作用随速度平方变化，低速几乎没有权威，高速又频繁触端点。把这三件事概括成‘姿态控制没工作’会把调参方向带错。"
            ),
        },
        {"id": "evidence_table_block", "type": "table", "tableId": "evidence_table", "layout": "full"},
        {
            "id": "depth_mechanism",
            "type": "markdown",
            "body": (
                "## 高度未稳住的核心是饱和振荡，不是符号反了\n\n"
                "当前深度正方向向下。实际深度大于0.27 m时，控制器给负Fz，方向是上浮修正，说明符号正确。log_221中系统确实到达过目标附近，但随后持续越过和回弹；Fz反复在-50 N下限与正值之间翻转。"
            ),
        },
        {"id": "depth_chart_block", "type": "chart", "chartId": "depth_chart", "layout": "full"},
        {"id": "force_chart_block", "type": "chart", "chartId": "force_chart", "layout": "full"},
        {
            "id": "allocation_limits",
            "type": "markdown",
            "body": (
                "## 高油门没有消除误差，反而把闭环推入约束边界\n\n"
                "联合分配模式同时求解Fx、Fz、roll、pitch和yaw。油门还直接限制单电机最大推力：`(throttle+1)/2×30 N`。低油门时即使PID要求较大Fz也无法实现；油门上升后，水翼动压和电机上限同时快速增加，带延迟的高增益控制量突然获得执行权，产生过冲。高油门阶段左右水翼均约68%的样本位于端点，Fz未分配比例中位数27.1%，所以继续加油门并不等于更线性的深度控制。"
            ),
        },
        {"id": "saturation_chart_block", "type": "chart", "chartId": "saturation_chart", "layout": "full"},
        {
            "id": "scope",
            "type": "markdown",
            "body": (
                "## 数据范围、定义与方法\n\n"
                "- 数据为log_220和log_221，各约7.9 s；ULog均无dropout，所需主题齐全，固件版本与当前HEAD均为 `7d182d32b051acb4568ca7049723ed2c9474b534`。\n"
                "- 主要模式参数：`HY_CTRL_METHOD=0`（PID）、`HY_ALLOCATE_MODE=1`（联合分配）、目标深度0.27 m、目标速度1 m/s。\n"
                "- `debug_array` 控制字段为Fx、目标速度、实际速度、Fz、目标深度、实际深度；但发布率约1.99 Hz。因此它只用于核对字段含义和PID幅值，不用于估计1.48 Hz振荡。\n"
                "- 深度曲线由约19.85 Hz动捕数据按当前坐标/参考点变换重建；控制、分配、PWM证据按时间戳最近邻/线性插值对齐。\n"
                "- powered要求MAIN4/5均大于1050 us；near-max要求油门摇杆大于0.9，本次只有log_221满足，共2.75 s。"
            ),
        },
        {
            "id": "limitations",
            "type": "markdown",
            "body": (
                "## 限制与稳健性\n\n"
                "- 两次实验都很短，高油门窗口仅2.75 s；足以确认饱和和周期性翻转，不足以评价长时间稳态或积分最终收敛。\n"
                "- `hydro_allocation_residual` 只记录Fx/Fz，没有yaw残差；因此无法从日志直接给出yaw力矩未分配比例。\n"
                "- PWM是命令，不是推力测量。日志没有左右RPM、电流、实测推力和水池静推数据，所以硬件侧只定位到‘PWM之后不对称’，不指定单一故障件。\n"
                "- 约1.48 Hz由有限个峰估计，应用作近似频率；但深度峰峰值、Fz限幅和方向翻转不依赖该频率精度。\n"
                "- `HY_G_BAR=0` 表示没有定常浮力/重力前馈；这会增加垂向PID的稳态负担，但现有日志不能把静态浮力偏差与水动力耦合完全分离。"
            ),
        },
        {
            "id": "recommendations",
            "type": "markdown",
            "body": (
                "## 建议的排查与修复顺序\n\n"
                "1. **先做系留台架的左右推进器对称性测试。** 断开水翼影响或固定舵面中位，在相同PWM点（1300、1500、1700 us）分别记录左右RPM、电流和静推；确认桨型/旋向、ESC行程、物理左右映射和安装角。等PWM右偏已经证明不能只靠软件调参解决初始扰动。\n"
                "2. **修正yaw积分生命周期和抗饱和。** 解锁前、油门/有效动压不足或分配无权时禁止积分并复位；把分配饱和/未分配yaw反馈给RateControl。仅降低P或增加yaw力矩上限不能消除+0.75 N·m历史偏置。\n"
                "3. **明确是否需要航向保持。** 若目标是保持机头方向，需要heading误差生成yaw-rate目标；当前 `r_sp=0` 只阻止继续旋转，无法把已经偏掉的航向拉回。\n"
                "4. **先降深度闭环带宽再复测。** 重点检查约0.45 s滑窗延迟与`P_depth=5`、`P_w=200`组合；同时缩短/替换速度窗口或在真更新时更新控制器，避免用滞后的速度闭合高增益内环。\n"
                "5. **把速度反馈改为前向速度语义或明确耦合。** 当前`sqrt(u²+w²)`会把垂向颠簸当成前进速度，导致Fx反复变化；若速度目标指前向航速，反馈应使用同一坐标轴分量。\n"
                "6. **补齐复测日志。** 增加yaw分配残差、左右RPM/电流、控制器积分状态和实际舵面反馈；复测时分别做固定低/中/高油门阶跃，不要在8 s内连续扫油门。"
            ),
        },
        {
            "id": "questions",
            "type": "markdown",
            "body": (
                "## 仍需实测回答的问题\n\n"
                "- 相同PWM下，左右推进器的RPM、电流和静推哪一个首先出现差异？\n"
                "- 解锁但推进器未建立有效推力时，yaw积分是否已经增长？复测记录积分状态可直接确认。\n"
                "- 固定中油门、舵面回中后，去掉垂向速度滑窗延迟或明显降低内环P，1.5 Hz振荡是否消失？\n"
                "- 任务需求究竟是yaw-rate阻尼，还是绝对航向保持？两者不能用同一个‘yaw目标为0’来混称。"
            ),
        },
    ]

    snapshot_datasets = dict(datasets)
    snapshot_datasets["yaw_rate_chart"] = yaw_rate_chart
    snapshot_datasets["summary"] = summary

    return {
        "surface": "report",
        "manifest": {
            "version": 1,
            "surface": "report",
            "title": "2026-08-11 Hydro 单向偏航、深度失稳与姿态控制诊断",
            "description": "基于log_220/log_221、ULog参数和当前Hydro控制链的分层诊断。",
            "generatedAt": generated_at,
            "cards": cards,
            "charts": charts,
            "tables": tables,
            "sources": sources,
            "blocks": blocks,
        },
        "snapshot": {
            "version": 1,
            "generatedAt": generated_at,
            "status": "ready",
            "datasets": snapshot_datasets,
        },
        "sources": sources,
        "package_info": {
            "analysis": "20260811_hydro_diagnosis",
            "sourceLogs": ["log_220", "log_221"],
        },
    }


def main() -> None:
    """
    功能：读取分析结果并生成可交给portable builder的artifact.json。
    输入输出参数：无命令行输入；输出到本脚本同目录下artifact.json。
    用法：python3 analysis/20260811_hydro_diagnosis/build_artifact.py。
    """
    metrics = load_json(ANALYSIS_DIR / "metrics.json")
    datasets = load_json(ANALYSIS_DIR / "datasets.json")
    artifact = make_artifact(metrics, datasets)
    output_path = ANALYSIS_DIR / "artifact.json"
    output_path.write_text(json.dumps(artifact, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {output_path}")


if __name__ == "__main__":
    main()
