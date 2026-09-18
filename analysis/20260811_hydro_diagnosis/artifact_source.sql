-- 功能：声明portable report中各可视化数据集的只读查询形态。
-- 输入输出参数：输入为analyze_logs.py生成并装载到报告快照的同名关系；输出为图表和指标所需列。
-- 用法：此文件用于portable builder的SQL来源审计；数值复算入口仍为analyze_logs.py。

SELECT * FROM summary;
SELECT time_s, yaw_rate_rad_s, series FROM yaw_rate_chart;
SELECT time_s, depth_m, throttle, series FROM depth_response;
SELECT time_s, force_n, series FROM force_response;
SELECT metric, value_pct FROM saturation;
SELECT * FROM evidence;
