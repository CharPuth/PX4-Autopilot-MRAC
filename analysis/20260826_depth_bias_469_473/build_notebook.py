#!/usr/bin/env python3
"""生成并执行日志 469--473 深度偏差复核 notebook。"""

from pathlib import Path

import nbformat
from nbclient import NotebookClient


OUTPUT_DIR = Path(__file__).resolve().parent
NOTEBOOK_PATH = OUTPUT_DIR / "depth_bias_analysis.ipynb"


def build_notebook() -> nbformat.NotebookNode:
	"""功能：构造包含数据复算、表格和诊断图的 Jupyter notebook。

	输入输出参数：无输入，输出尚未执行的 ``NotebookNode``。
	用法：``notebook = build_notebook()`` 后交给 ``execute_notebook``。
	"""
	markdown_cells = [
		"""# 日志 469--473 深度偏差诊断

## tl;dr

- 可用日志为 469、471、472、473；470 没有非零 `Fz`，不能用于深度闭环比较。
- 四次有效控制段都只有约 6.3--6.8 s，最后 2 s 深度仍在变化，因此现有数据不能证明“稳态静差”。
- 每次启动 MRAC 都从 `Lambda=1`、常值项 `15 N` 重新开始；与此同时，参考模型约 2.5 s 已到目标，而实际深度仍落后 3--4 cm。
- 分配器在最后 2 s 对自身模型的 `Fz` 误差最多约 0.073 N；这只能证明数值分配一致，不能证明真实水动力正确。
""",
		"""## Context & Methods

目标是区分三类机制：深度控制器没有形成足够的配平力、控制分配器没有实现命令、或试验尚未到稳态。

关键口径：

- 深度采用 NED 向下为正，目标为约 `0.24 m`。
- 有效段定义为 `hydro_experiment_data.fz_command` 连续非零的最长时间段。
- 末段指标使用每次有效段最后 2 s；趋势由最小二乘直线斜率计算。
- 垂向速度按当前控制器的 5 个新深度样本滑窗重建。
- 分配器复算使用日志参数和当前 `HydroAllocator` 的推力、升力、阻力方程。

## Key Assumptions

- 左右水翼几何和水动力参数相同；不引入左右差异假设。
- 推进器与翼面固连，推力方向随舵角变化。
- `actual_fz_n` 是分配器模型内的“实现量”，不是测力传感器读数。
- 没有使用绝对 yaw。
""",
		"""## Data

下列代码从原始 CSV/ULog 重新执行分析，而不是读取手工摘录结果。输出包含跨日志汇总、分配器模型复算和数据质量检查。
""",
		"""## Results

图 1 对齐每次非零 `Fz` 段的相对时间；图 2 展示 MRAC 常值项每次都从 15 N 重新学习；图 3 展示控制器发出的 `Fz` 仍在继续变化。
""",
		"""## Takeaways

1. 现有 6 s 日志显示的是慢收敛过程，不是已经确认的稳态静差。
2. 参考模型已经到目标而实际深度仍落后，问题位于参考模型之后的控制/真实对象链路。
3. 当前深度位置反馈刚度为 `m*omega^2 = 11.908 N/m`，4 cm 偏差只增加约 0.48 N 修正；上浮速度反馈又会部分抵消该修正。
4. 每次启动把自适应常值项重置为 15 N，会丢掉上一次试验学到的配平量。这是日志与代码共同支持、最值得先修的机制。
5. 469 是四联优化，只有一个样本；其末段误差不能单独证明四联优化导致深度偏差。应先固定控制器，再用同一参数、同一试验时长做 A/B。
""",
	]

	code_cells = [
		"""from pathlib import Path
import sys

import matplotlib.pyplot as plt
import pandas as pd

analysis_dir = Path.cwd() / "analysis" / "20260826_depth_bias_469_473"
sys.path.insert(0, str(analysis_dir))

from analyze_depth_bias import run_analysis

results = run_analysis(write_outputs=False)
summary = results["summary"].copy()
model_metrics = results["model_metrics"].copy()
data_quality = results["data_quality"].copy()
traces = results["traces"].copy()

summary
""",
		"""usable_summary = summary[summary["usable_depth_control"] == True].copy()
display_columns = [
    "log_id", "allocation_mode", "active_duration_s", "last2_depth_error_m",
    "last2_depth_slope_mps", "reference_within_1mm_s", "theta_constant_start_n",
    "theta_constant_end_n", "position_stiffness_npm",
]
usable_summary[display_columns].round(5)
""",
		"""model_display_columns = [
    "log_id", "allocation_mode", "model_fz_mae_active_n", "model_fz_mae_last2_n",
    "model_lift_fz_last2_n", "model_thrust_fz_last2_n", "wing_saturated_samples",
]
model_metrics[model_display_columns].round(5)
""",
		"""quality_display_columns = [
    "log_id", "usable_depth_control", "active_rows", "active_median_dt_s",
    "active_max_dt_s", "active_required_null_rate", "active_mocap_median_dt_s",
    "active_mocap_max_dt_s",
]
data_quality[quality_display_columns].round(5)
""",
		"""plt.style.use("default")
fig, axes = plt.subplots(3, 1, figsize=(11, 12), sharex=True)

for series_name, group in traces.groupby("series", sort=False):
    time_values = group["t_rel_s"].to_numpy()
    axes[0].plot(time_values, group["depth"].to_numpy(), linewidth=1.6, label=series_name)
    axes[1].plot(time_values, group["depth_adaptive[5]"].to_numpy(), linewidth=1.6, label=series_name)
    axes[2].plot(time_values, group["fz_command"].to_numpy(), linewidth=1.6, label=series_name)

axes[0].axhline(0.24, color="black", linestyle="--", linewidth=1.2, label="target 0.24 m")
axes[0].set_ylabel("Depth (m, NED down)")
axes[0].set_title("Aligned active depth-control segments")
axes[0].legend(ncol=3, fontsize=9)

axes[1].axhline(15.0, color="black", linestyle="--", linewidth=1.2, label="reset value 15 N")
axes[1].set_ylabel("MRAC constant term (N)")
axes[1].set_title("Every run restarts adaptive trim from 15 N")

axes[2].set_ylabel("Fz command (N)")
axes[2].set_xlabel("Time since nonzero Fz (s)")
axes[2].set_title("Vertical-force command is still evolving at shutdown")

for axis in axes:
    axis.grid(True, alpha=0.25)

fig.tight_layout()
plt.show()
""",
	]

	notebook = nbformat.v4.new_notebook()
	notebook["metadata"]["kernelspec"] = {
		"display_name": "Python 3",
		"language": "python",
		"name": "python3",
	}
	notebook["metadata"]["language_info"] = {"name": "python", "version": "3"}
	notebook["cells"] = [
		nbformat.v4.new_markdown_cell(markdown_cells[0]),
		nbformat.v4.new_markdown_cell(markdown_cells[1]),
		nbformat.v4.new_markdown_cell(markdown_cells[2]),
		nbformat.v4.new_code_cell(code_cells[0]),
		nbformat.v4.new_code_cell(code_cells[1]),
		nbformat.v4.new_code_cell(code_cells[2]),
		nbformat.v4.new_code_cell(code_cells[3]),
		nbformat.v4.new_markdown_cell(markdown_cells[3]),
		nbformat.v4.new_code_cell(code_cells[4]),
		nbformat.v4.new_markdown_cell(markdown_cells[4]),
	]
	return notebook


def execute_notebook(notebook: nbformat.NotebookNode) -> nbformat.NotebookNode:
	"""功能：在仓库根目录执行 notebook 并返回带输出的对象。

	输入输出参数：输入未执行的 notebook，输出所有代码单元成功执行后的 notebook。
	用法：``executed = execute_notebook(build_notebook())``。
	"""
	repository_root = Path(__file__).resolve().parents[2]
	client = NotebookClient(notebook, timeout=180, kernel_name="python3", resources={"metadata": {"path": str(repository_root)}})
	return client.execute()


def main() -> None:
	"""功能：生成、执行并保存可复查 notebook。

	输入输出参数：无输入、无返回值，写出 ``depth_bias_analysis.ipynb``。
	用法：直接运行本脚本。
	"""
	executed_notebook = execute_notebook(build_notebook())
	nbformat.write(executed_notebook, NOTEBOOK_PATH)
	print(f"wrote {NOTEBOOK_PATH}")


if __name__ == "__main__":
	main()
