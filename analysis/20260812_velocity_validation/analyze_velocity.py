#!/usr/bin/env python3
"""使用 2026-08-12 四组日志离线重放 Hydro 滑窗与 Kalman 速度估计。"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from pyulog import ULog
from scipy.signal import savgol_filter


AXES = ("N", "E", "D")
VELOCITY_COLUMNS = ("v_n", "v_e", "v_d")
MOCAP_TIMEOUT_US = 500_000
OUT_OF_SEQUENCE_TOLERANCE_US = 100


@dataclass
class ReplayParams:
    """功能：保存一次实验实际使用的速度估计参数。

    输入输出参数：字段由 ULog 初始参数读取，单位与 PX4 参数定义一致。
    用法：通过 ``load_replay_params`` 创建，再传给滑窗和 Kalman 重放器。
    """

    sliding_window: int
    outlier_min_gate: float
    sigma_acc: float
    sigma_bias_rw: float
    sigma_lever_rw: float
    sigma_position: float
    init_velocity_std: float
    init_bias_std: float
    init_lever_std: float
    max_predict_dt: float
    position_gate_chi2: float
    gravity_z: float
    lever_arm: np.ndarray
    imu_accel_cutoff_hz: float
    imu_integ_rate_hz: float
    selected_method: int


@dataclass
class CorrectionEvent:
    """功能：记录一次动捕校正的结果和诊断量。

    输入输出参数：保存运行时刻、观测时刻、接受状态、拒绝原因、卡方值和时序差。
    用法：KalmanReplay.correct 每次调用后追加，供统计和诊断图使用。
    """

    run_timestamp: int
    measurement_timestamp: int
    accepted: bool
    reason: str
    chi2: float
    state_minus_measurement_us: int


class SlidingWindowReplay:
    """功能：逐轴复现 ``VelocityCalc`` 的滑窗线性拟合和跳点拒绝。

    输入输出参数：输入三维 IMU 原点位置与采样时间戳，输出世界系 NED 速度。
    用法：仅在新的动捕样本到达时调用 ``update``，其余控制周期保持最近结果。
    """

    MAX_SAMPLE_INTERVAL_S = 0.5
    OUTLIER_SIGMA_GATE = 6.0
    MIN_OUTLIER_SAMPLES = 4
    MAX_CONSECUTIVE_REJECTS = 3

    def __init__(self, params: ReplayParams) -> None:
        """功能：初始化三轴独立滑窗状态。

        输入输出参数：``params`` 为日志中的窗口长度与跳点门限；无返回值。
        用法：每次实验新建一个实例，不能跨实验复用内部窗口。
        """

        self.params = params
        self.velocity = np.zeros(3, dtype=float)
        self.ready = False
        self._positions: List[List[float]] = [[], [], []]
        self._timestamps: List[List[int]] = [[], [], []]
        self._consecutive_rejects = np.zeros(3, dtype=int)

    def reset_axis(self, axis: int) -> None:
        """功能：清空指定轴的样本和连续拒绝计数。

        输入输出参数：``axis`` 为 0/1/2；函数原地修改状态，无返回值。
        用法：时间倒退、采样间隔过大或连续跳点达到上限时调用。
        """

        self._positions[axis] = []
        self._timestamps[axis] = []
        self._consecutive_rejects[axis] = 0
        self.velocity[axis] = 0.0

    def reset(self) -> None:
        """功能：清空三轴滑窗和有效标志。

        输入输出参数：无输入；原地重置对象，无返回值。
        用法：动捕超时或实验开始时调用。
        """

        for axis in range(3):
            self.reset_axis(axis)

        self.ready = False

    def fit_axis(self, axis: int) -> Optional[Tuple[float, float, float]]:
        """功能：对指定轴当前窗口做时间-位置最小二乘直线拟合。

        输入输出参数：``axis`` 为轴号；成功返回斜率、截距、残差 RMS，否则返回 None。
        用法：窗口输出和新样本跳点判断共用本函数。
        """

        count = len(self._positions[axis])

        if count < 2:
            return None

        timestamps = np.asarray(self._timestamps[axis], dtype=np.int64)
        positions = np.asarray(self._positions[axis], dtype=float)
        relative_time = (timestamps - timestamps[0]).astype(float) * 1e-6
        sum_t = float(np.sum(relative_time))
        sum_p = float(np.sum(positions))
        sum_tt = float(np.dot(relative_time, relative_time))
        sum_tp = float(np.dot(relative_time, positions))
        denominator = count * sum_tt - sum_t * sum_t

        if denominator <= 1e-9:
            return None

        slope = (count * sum_tp - sum_t * sum_p) / denominator
        intercept = (sum_p - slope * sum_t) / count
        residual = positions - (intercept + slope * relative_time)
        rms = float(np.sqrt(np.mean(residual * residual)))
        return float(slope), float(intercept), rms

    def is_outlier(self, axis: int, position: float, timestamp: int) -> bool:
        """功能：按当前趋势和 6 倍残差门限判断新位置是否为跳点。

        输入输出参数：输入轴号、位置和微秒时间戳；输出 true 表示拒绝该样本。
        用法：每个轴写入新样本前调用，与飞控 ``axisIsOutlier`` 保持一致。
        """

        if len(self._positions[axis]) < self.MIN_OUTLIER_SAMPLES:
            return False

        fit = self.fit_axis(axis)

        if fit is None:
            return False

        slope, intercept, rms = fit
        relative_time = (timestamp - self._timestamps[axis][0]) * 1e-6
        expected_position = intercept + slope * relative_time
        residual = abs(position - expected_position)
        gate = max(self.params.outlier_min_gate, self.OUTLIER_SIGMA_GATE * rms)
        return residual > gate

    def update_axis(self, axis: int, position: float, timestamp: int) -> bool:
        """功能：给指定轴加入一个位置样本并在窗口填满后计算速度。

        输入输出参数：输入轴号、位置和微秒时间戳；输出该轴本次是否有效。
        用法：由三维 ``update`` 依次调用，复现飞控逐轴状态机。
        """

        if not np.isfinite(position):
            self.reset_axis(axis)
            return False

        if self._timestamps[axis]:
            dt = (timestamp - self._timestamps[axis][-1]) * 1e-6

            if timestamp <= self._timestamps[axis][-1] or dt > self.MAX_SAMPLE_INTERVAL_S:
                self.reset_axis(axis)

        if self.is_outlier(axis, position, timestamp):
            self._consecutive_rejects[axis] += 1

            if self._consecutive_rejects[axis] >= self.MAX_CONSECUTIVE_REJECTS:
                self.reset_axis(axis)

            return False

        self._positions[axis].append(float(position))
        self._timestamps[axis].append(int(timestamp))
        self._consecutive_rejects[axis] = 0

        if len(self._positions[axis]) > self.params.sliding_window:
            self._positions[axis].pop(0)
            self._timestamps[axis].pop(0)

        if len(self._positions[axis]) < self.params.sliding_window:
            return False

        fit = self.fit_axis(axis)

        if fit is None:
            return False

        self.velocity[axis] = fit[0]
        return True

    def update(self, position: np.ndarray, timestamp: int) -> bool:
        """功能：用同一时间戳更新三轴滑窗并缓存三维速度。

        输入输出参数：输入 NED 位置向量和微秒时间戳；输出三轴是否同时有效。
        用法：新动捕样本到达且已换算到 IMU 原点后调用。
        """

        axis_ready = [self.update_axis(axis, float(position[axis]), timestamp) for axis in range(3)]
        self.ready = bool(all(axis_ready))
        return self.ready


class KalmanReplay:
    """功能：复现当前 C++ 12 状态 IMU/动捕 Kalman 预测与杆臂位置校正。

    输入输出参数：输入机体系加速度、Body 到 NED 姿态及动捕刚体位置，输出 IMU 原点速度。
    用法：第一帧动捕初始化；之后先按新 IMU 样本预测，再按新动捕样本校正。
    """

    def __init__(self, params: ReplayParams) -> None:
        """功能：建立未初始化的 12 状态滤波器。

        输入输出参数：``params`` 为日志实参；无返回值。
        用法：每次实验和每种输入重放模式各新建一个实例。
        """

        self.params = params
        self.x = np.zeros(12, dtype=float)
        self.P = np.zeros((12, 12), dtype=float)
        self.initialized = False
        self.state_time = 0
        self.last_innovation = np.zeros(3, dtype=float)
        self.last_chi2 = math.nan
        self.events: List[CorrectionEvent] = []

    def reset(self) -> None:
        """功能：清空状态、协方差、时间戳和初始化标志。

        输入输出参数：无输入；原地修改对象，无返回值。
        用法：动捕超时或重新开始实验时调用。
        """

        self.x.fill(0.0)
        self.P.fill(0.0)
        self.initialized = False
        self.state_time = 0
        self.last_innovation.fill(0.0)
        self.last_chi2 = math.nan

    def initialize(self, position_wr: np.ndarray, rotation_nb: np.ndarray, timestamp: int) -> None:
        """功能：用第一帧动捕位姿初始化 IMU 原点状态和先验协方差。

        输入输出参数：输入刚体位置、Body 到 NED 旋转矩阵和时间戳；无返回值。
        用法：仅在滤波器尚未初始化时由 ``correct`` 调用。
        """

        self.x.fill(0.0)
        self.x[0:3] = position_wr + rotation_nb @ self.params.lever_arm
        self.x[9:12] = self.params.lever_arm
        variances = (
            max(0.005, 0.0001) ** 2,
            max(self.params.init_velocity_std, 0.001) ** 2,
            max(self.params.init_bias_std, 0.001) ** 2,
            max(self.params.init_lever_std, 0.0001) ** 2,
        )
        self.P.fill(0.0)

        for axis in range(3):
            self.P[axis, axis] = variances[0]
            self.P[axis + 3, axis + 3] = variances[1]
            self.P[axis + 6, axis + 6] = variances[2]
            self.P[axis + 9, axis + 9] = variances[3]

        self.initialized = True
        self.state_time = int(timestamp)

    def predict_step(self, dt: float, accel_body: np.ndarray, rotation_nb: np.ndarray) -> bool:
        """功能：执行一步状态积分和协方差传播。

        输入输出参数：输入秒级步长、Body FRD 加速度和 Body 到 NED 旋转；输出是否成功。
        用法：大时间间隔由 ``predict`` 拆为多个不超过 ``HY_KF_MAX_DT`` 的步长。
        """

        if not self.initialized or not np.isfinite(dt) or dt <= 0.0:
            return False

        bias = self.x[6:9]
        gravity = np.array([0.0, 0.0, self.params.gravity_z], dtype=float)
        accel_world = rotation_nb @ (accel_body - bias) + gravity
        self.x[0:3] += self.x[3:6] * dt + 0.5 * accel_world * dt * dt
        self.x[3:6] += accel_world * dt

        transition = np.eye(12, dtype=float)
        transition[0:3, 3:6] = np.eye(3) * dt
        transition[0:3, 6:9] = -0.5 * dt * dt * rotation_nb
        transition[3:6, 6:9] = -dt * rotation_nb

        accel_input = np.zeros((12, 3), dtype=float)
        accel_input[0:3, :] = 0.5 * dt * dt * rotation_nb
        accel_input[3:6, :] = dt * rotation_nb
        process_noise = self.params.sigma_acc ** 2 * (accel_input @ accel_input.T)
        process_noise[6:9, 6:9] += np.eye(3) * self.params.sigma_bias_rw ** 2 * dt
        process_noise[9:12, 9:12] += np.eye(3) * self.params.sigma_lever_rw ** 2 * dt
        self.P = transition @ self.P @ transition.T + process_noise
        self.P = 0.5 * (self.P + self.P.T)
        return True

    def predict(self, timestamp: int, accel_body: np.ndarray, rotation_nb: np.ndarray) -> bool:
        """功能：把滤波状态从当前时刻推进到指定 IMU 样本时刻。

        输入输出参数：输入微秒时间戳、Body FRD 加速度和姿态；输出是否实际推进。
        用法：控制循环读取到新的高频加速度后调用，未初始化或时间未前进时不处理。
        """

        if not self.initialized or timestamp <= self.state_time:
            return False

        remaining_dt = (timestamp - self.state_time) * 1e-6
        max_dt = max(self.params.max_predict_dt, 1e-4)

        while remaining_dt > max_dt:
            self.predict_step(max_dt, accel_body, rotation_nb)
            self.state_time += int(max_dt * 1e6)
            remaining_dt -= max_dt

        if remaining_dt > 0.0:
            self.predict_step(remaining_dt, accel_body, rotation_nb)
            self.state_time = int(timestamp)

        return True

    def correct(self, run_timestamp: int, measurement_timestamp: int, position_wr: np.ndarray,
                rotation_nb: np.ndarray) -> bool:
        """功能：用动捕刚体位置执行初始化或 12 状态杆臂观测校正。

        输入输出参数：输入运行/观测时间戳、NED 刚体位置和姿态；输出观测是否被融合。
        用法：每次新的有效动捕位置到达时，在同周期 IMU 预测之后调用。
        """

        if not self.initialized:
            self.initialize(position_wr, rotation_nb, measurement_timestamp)
            self.events.append(CorrectionEvent(run_timestamp, measurement_timestamp, False, "initialize",
                                               math.nan, 0))
            return False

        time_delta_us = int(self.state_time - measurement_timestamp)

        if measurement_timestamp + OUT_OF_SEQUENCE_TOLERANCE_US < self.state_time:
            self.events.append(CorrectionEvent(run_timestamp, measurement_timestamp, False, "out_of_sequence",
                                               math.nan, time_delta_us))
            return False

        observation = np.zeros((3, 12), dtype=float)
        observation[:, 0:3] = np.eye(3)
        observation[:, 9:12] = -rotation_nb
        predicted_position = self.x[0:3] - rotation_nb @ self.x[9:12]
        innovation = position_wr - predicted_position
        measurement_noise = np.eye(3) * self.params.sigma_position ** 2
        innovation_covariance = observation @ self.P @ observation.T + measurement_noise

        try:
            innovation_covariance_inv = np.linalg.inv(innovation_covariance)
        except np.linalg.LinAlgError:
            self.events.append(CorrectionEvent(run_timestamp, measurement_timestamp, False, "singular",
                                               math.nan, time_delta_us))
            return False

        chi2 = float(innovation @ innovation_covariance_inv @ innovation)
        self.last_innovation = innovation.copy()
        self.last_chi2 = chi2

        if chi2 > max(self.params.position_gate_chi2, 1.0):
            self.events.append(CorrectionEvent(run_timestamp, measurement_timestamp, False, "chi2_gate",
                                               chi2, time_delta_us))
            return False

        gain = self.P @ observation.T @ innovation_covariance_inv
        self.x += gain @ innovation
        identity_minus_kh = np.eye(12) - gain @ observation
        self.P = identity_minus_kh @ self.P @ identity_minus_kh.T + gain @ measurement_noise @ gain.T
        self.P = 0.5 * (self.P + self.P.T)
        self.events.append(CorrectionEvent(run_timestamp, measurement_timestamp, True, "accepted",
                                           chi2, time_delta_us))
        return True


def parse_args() -> argparse.Namespace:
    """功能：解析日志目录和输出目录命令行参数。

    输入输出参数：读取命令行；返回 argparse.Namespace。
    用法：脚本入口调用，未指定时使用仓库内 20260812 默认路径。
    """

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv-dir", type=Path, default=Path("csv/20260812"))
    parser.add_argument("--ulog-dir", type=Path, default=Path("20260812"))
    parser.add_argument("--output-dir", type=Path, default=Path("analysis/20260812_velocity_validation"))
    return parser.parse_args()


def load_replay_params(ulog_path: Path) -> ReplayParams:
    """功能：从原始 ULog 读取该次实验实际使用的 PX4 参数。

    输入输出参数：输入 ULog 路径；输出 ReplayParams。
    用法：避免用当前源码默认值替代实验时参数。
    """

    initial = ULog(str(ulog_path), message_name_filter_list=[]).initial_parameters
    return ReplayParams(
        sliding_window=int(initial["HY_VEL_WIN"]),
        outlier_min_gate=float(initial["HY_POS_JMP_GATE"]),
        sigma_acc=float(initial["HY_KF_SIG_ACC"]),
        sigma_bias_rw=float(initial["HY_KF_SIG_BIAS"]),
        sigma_lever_rw=float(initial["HY_KF_SIG_LEV"]),
        sigma_position=float(initial["HY_KF_SIG_POS"]),
        init_velocity_std=float(initial["HY_KF_INIT_V"]),
        init_bias_std=float(initial["HY_KF_INIT_B"]),
        init_lever_std=float(initial["HY_KF_INIT_L"]),
        max_predict_dt=float(initial["HY_KF_MAX_DT"]),
        position_gate_chi2=float(initial["HY_KF_GATE"]),
        gravity_z=float(initial["HY_KF_GRAV_Z"]),
        lever_arm=np.array([initial["HY_KF_LEV_X"], initial["HY_KF_LEV_Y"], initial["HY_KF_LEV_Z"]],
                           dtype=float),
        imu_accel_cutoff_hz=float(initial["IMU_ACCEL_CUTOFF"]),
        imu_integ_rate_hz=float(initial["IMU_INTEG_RATE"]),
        selected_method=int(initial["HY_VEL_METHOD"]),
    )


def quaternion_to_rotation(q_wxyz: Sequence[float]) -> np.ndarray:
    """功能：把 PX4 的 w/x/y/z 四元数转换为 Body FRD 到 NED 的旋转矩阵。

    输入输出参数：输入四元数序列；输出 3x3 正交旋转矩阵。
    用法：加速度转世界系、杆臂位置补偿和速度转 Body 时调用。
    """

    q = np.asarray(q_wxyz, dtype=float)
    norm = float(np.linalg.norm(q))

    if not np.isfinite(norm) or norm <= 1e-12:
        return np.full((3, 3), np.nan)

    w, x, y, z = q / norm
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=float)


def interpolate_quaternion(attitude: pd.DataFrame, sample_timestamp: int) -> np.ndarray:
    """功能：在稀疏记录的 vehicle_attitude 样本间做最短弧球面插值。

    输入输出参数：输入姿态表和目标采样时间戳；输出 PX4 w/x/y/z 四元数。
    用法：重建未被 ULog 记录的约 200 Hz 姿态，端点外保持最近样本。
    """

    timestamps = attitude["timestamp_sample"].to_numpy(dtype=np.int64)
    quaternions = attitude[[f"q[{axis}]" for axis in range(4)]].to_numpy(dtype=float)
    upper = int(np.searchsorted(timestamps, sample_timestamp, side="left"))

    if upper <= 0:
        q = quaternions[0]
    elif upper >= len(timestamps):
        q = quaternions[-1]
    else:
        lower = upper - 1
        span = int(timestamps[upper] - timestamps[lower])
        fraction = 0.0 if span <= 0 else (sample_timestamp - timestamps[lower]) / span
        q0 = quaternions[lower] / np.linalg.norm(quaternions[lower])
        q1 = quaternions[upper] / np.linalg.norm(quaternions[upper])
        dot = float(np.dot(q0, q1))

        if dot < 0.0:
            q1 = -q1
            dot = -dot

        dot = float(np.clip(dot, -1.0, 1.0))

        if dot > 0.9995:
            q = q0 + fraction * (q1 - q0)
        else:
            angle = math.acos(dot)
            denominator = math.sin(angle)
            q = (math.sin((1.0 - fraction) * angle) * q0 + math.sin(fraction * angle) * q1) / denominator

    return np.asarray(q, dtype=float) / np.linalg.norm(q)


def transform_received_mocap_to_ned(position_received: Sequence[float]) -> np.ndarray:
    """功能：按坐标系 PDF 与 Hydro 输入边界代码把接收位置转换为 NED。

    输入输出参数：输入 PX4 实际收到的 position[0..2]；输出 N/E/D 刚体原点位置。
    用法：动捕观测进入滑窗、Kalman 或参考导数前必须调用一次。
    """

    position = np.asarray(position_received, dtype=float)
    return np.array([-position[2], -position[1], -position[0]], dtype=float)


def apply_px4_lowpass(samples: np.ndarray, sample_rate_hz: float, cutoff_hz: float) -> np.ndarray:
    """功能：按 PX4 LowPassFilter2p 公式对已降到 201 Hz 的输入做等效二阶低通。

    输入输出参数：输入 N x 3 样本、采样率和截止频率；输出同形状滤波结果。
    用法：用 sensor_combined 近似重建未完整记录的 vehicle_acceleration；不等同于恢复缺失的原始 402 Hz 样本。
    """

    frequency_ratio = sample_rate_hz / cutoff_hz
    ohm = math.tan(math.pi / frequency_ratio)
    denominator = 1.0 + 2.0 * math.cos(math.pi / 4.0) * ohm + ohm * ohm
    b0 = ohm * ohm / denominator
    b1 = 2.0 * b0
    b2 = b0
    a1 = 2.0 * (ohm * ohm - 1.0) / denominator
    a2 = (1.0 - 2.0 * math.cos(math.pi / 4.0) * ohm + ohm * ohm) / denominator
    output = np.empty_like(samples, dtype=float)

    # ULog 开始前滤波器已经稳定运行；以首样本稳态初始化比零状态更接近实际历史。
    delay_1 = samples[0] / (1.0 + a1 + a2)
    delay_2 = delay_1.copy()

    for index, sample in enumerate(samples):
        delay_0 = sample - delay_1 * a1 - delay_2 * a2
        output[index] = delay_0 * b0 + delay_1 * b1 + delay_2 * b2
        delay_2 = delay_1
        delay_1 = delay_0

    return output


def reconstruct_high_rate_acceleration(csv_dir: Path, prefix: str, params: ReplayParams) -> Tuple[pd.DataFrame, Dict[str, float]]:
    """功能：用 201 Hz sensor_combined、EKF 偏置和等效低通近似重建 vehicle_acceleration。

    输入输出参数：输入 CSV 目录、日志前缀和参数；输出重建表及对稀疏实测样本的误差指标。
    用法：主重放使用此表，指标用于界定离线输入重构的不确定性。
    """

    combined = pd.read_csv(csv_dir / f"{prefix}_sensor_combined_0.csv")
    sparse_accel = pd.read_csv(csv_dir / f"{prefix}_vehicle_acceleration_0.csv")
    bias = pd.read_csv(csv_dir / f"{prefix}_estimator_sensor_bias_0.csv")
    combined_timestamp = combined["timestamp"].to_numpy(dtype=np.int64)
    sample_interval_us = int(round(np.median(np.diff(combined_timestamp))))
    # 稀疏实测显示 vehicle_acceleration 相位位于相邻 sensor_combined 样本中间，偏移约半个 4.975 ms 周期。
    sample_phase_offset_us = int(round(0.5 * sample_interval_us))
    sample_timestamp = combined_timestamp + sample_phase_offset_us
    combined_acceleration = combined[[f"accelerometer_m_s2[{axis}]" for axis in range(3)]].to_numpy(dtype=float)
    raw = np.column_stack([
        np.interp(sample_timestamp, combined_timestamp, combined_acceleration[:, axis]) for axis in range(3)
    ])
    bias_values = np.column_stack([
        np.interp(sample_timestamp, bias["timestamp_sample"], bias[f"accel_bias[{axis}]"])
        for axis in range(3)
    ])
    corrected = raw - bias_values
    sample_rate_hz = 1.0 / (np.median(np.diff(sample_timestamp)) * 1e-6)
    filtered = apply_px4_lowpass(corrected, sample_rate_hz, params.imu_accel_cutoff_hz)
    publication_delay_us = int(np.median(sparse_accel["timestamp"] - sparse_accel["timestamp_sample"]))
    reconstructed = pd.DataFrame({
        "timestamp": sample_timestamp + publication_delay_us,
        "timestamp_sample": sample_timestamp,
        "xyz[0]": filtered[:, 0],
        "xyz[1]": filtered[:, 1],
        "xyz[2]": filtered[:, 2],
    })
    validation: Dict[str, float] = {
        "reconstructed_rate_hz": float(sample_rate_hz),
        "publication_delay_us": float(publication_delay_us),
        "sample_phase_offset_us": float(sample_phase_offset_us),
    }

    for axis, axis_name in enumerate(("x", "y", "z")):
        reconstructed_at_log = np.interp(
            sparse_accel["timestamp_sample"], reconstructed["timestamp_sample"], reconstructed[f"xyz[{axis}]"],
        )
        error = sparse_accel[f"xyz[{axis}]"].to_numpy(dtype=float) - reconstructed_at_log
        validation[f"accel_reconstruction_rmse_body_{axis_name}"] = float(np.sqrt(np.mean(error * error)))
        validation[f"accel_reconstruction_corr_body_{axis_name}"] = float(
            np.corrcoef(sparse_accel[f"xyz[{axis}]"], reconstructed_at_log)[0, 1]
        )

    return reconstructed, validation


def load_logged_acceleration(csv_dir: Path, prefix: str) -> pd.DataFrame:
    """功能：读取 ULog 实际保留下来的 20 Hz vehicle_acceleration 样本。

    输入输出参数：输入 CSV 目录和日志前缀；输出按发布时间排序的表。
    用法：作为主重放的敏感性对照，不代表飞控实际只收到 20 Hz 数据。
    """

    return pd.read_csv(csv_dir / f"{prefix}_vehicle_acceleration_0.csv").sort_values("timestamp").reset_index(drop=True)


def latest_rows_before_runs(table: pd.DataFrame, run_times: np.ndarray) -> List[Optional[pd.Series]]:
    """功能：模拟 uORB Subscription.update 在每个控制周期取得最新未读消息。

    输入输出参数：输入按发布时间排序的话题表和运行时间；输出每周期的新消息或 None。
    用法：动捕和加速度事件均用本函数映射到 100 Hz HydroPositionControl 周期。
    """

    timestamps = table["timestamp"].to_numpy(dtype=np.int64)
    cursor = 0
    last_consumed = 0
    rows: List[Optional[pd.Series]] = []

    for run_time in run_times:
        while cursor < len(table) and timestamps[cursor] <= run_time:
            cursor += 1

        if cursor > last_consumed:
            rows.append(table.iloc[cursor - 1])
            last_consumed = cursor
        else:
            rows.append(None)

    return rows


def replay_experiment(csv_dir: Path, prefix: str, params: ReplayParams, acceleration: pd.DataFrame,
                      input_label: str) -> Tuple[pd.DataFrame, KalmanReplay]:
    """功能：按 100 Hz 控制周期顺序重放滑窗和 Kalman 两条并行路径。

    输入输出参数：输入日志位置、参数、加速度事件表及标签；输出逐周期速度表和 Kalman 状态。
    用法：主重放传高频重构加速度，敏感性重放传 20 Hz 稀疏记录。
    """

    mocap = pd.read_csv(csv_dir / f"{prefix}_vehicle_mocap_odometry_0.csv").sort_values("timestamp").reset_index(drop=True)
    attitude = pd.read_csv(csv_dir / f"{prefix}_vehicle_attitude_0.csv").sort_values("timestamp_sample").reset_index(drop=True)
    hydro = pd.read_csv(csv_dir / f"{prefix}_hydro_velocity_0.csv").sort_values("timestamp").reset_index(drop=True)
    run_times = hydro["timestamp"].to_numpy(dtype=np.int64)
    accel_events = latest_rows_before_runs(acceleration, run_times)
    mocap_events = latest_rows_before_runs(mocap, run_times)
    sliding = SlidingWindowReplay(params)
    kalman = KalmanReplay(params)
    last_mocap_timestamp: Optional[int] = None
    rows: List[Dict[str, float]] = []

    for run_index, run_time in enumerate(run_times):
        accel_event = accel_events[run_index]
        mocap_event = mocap_events[run_index]
        newest_sample_timestamp = int(run_time)

        if accel_event is not None:
            newest_sample_timestamp = int(accel_event["timestamp_sample"])

        q_nb = interpolate_quaternion(attitude, newest_sample_timestamp)
        rotation_nb = quaternion_to_rotation(q_nb)

        if last_mocap_timestamp is not None and run_time - last_mocap_timestamp > MOCAP_TIMEOUT_US:
            sliding.reset()
            kalman.reset()
            last_mocap_timestamp = None

        if accel_event is not None:
            accel_body = np.array([accel_event[f"xyz[{axis}]"] for axis in range(3)], dtype=float)
            kalman.predict(int(accel_event["timestamp_sample"]), accel_body, rotation_nb)

        if mocap_event is not None:
            position_received = np.array([mocap_event[f"position[{axis}]"] for axis in range(3)], dtype=float)
            position_wr = transform_received_mocap_to_ned(position_received)
            measurement_timestamp = int(mocap_event["timestamp_sample"])
            kalman.correct(int(run_time), measurement_timestamp, position_wr, rotation_nb)
            position_wi = position_wr + rotation_nb @ params.lever_arm
            sliding.update(position_wi, measurement_timestamp)
            last_mocap_timestamp = int(run_time)

        sliding_world = sliding.velocity.copy() if sliding.ready else np.full(3, np.nan)
        kalman_world = kalman.x[3:6].copy() if kalman.initialized else np.full(3, np.nan)
        sliding_body = rotation_nb.T @ sliding_world if np.all(np.isfinite(sliding_world)) else np.full(3, np.nan)
        kalman_body = rotation_nb.T @ kalman_world if np.all(np.isfinite(kalman_world)) else np.full(3, np.nan)
        row: Dict[str, float] = {
            "log_id": prefix.split("_")[1],
            "input_mode": input_label,
            "timestamp": int(run_time),
            "time_s": (run_time - run_times[0]) * 1e-6,
            "sliding_ready": float(sliding.ready),
            "kalman_ready": float(kalman.initialized),
            "logged_speed_squared": float(hydro.iloc[run_index]["speed_squared"]),
            "sliding_speed_squared": float(sliding_body[0] ** 2 + sliding_body[2] ** 2),
            "kalman_speed_squared": float(kalman_body[0] ** 2 + kalman_body[2] ** 2),
        }

        for axis in range(3):
            row[f"sliding_{VELOCITY_COLUMNS[axis]}"] = float(sliding_world[axis])
            row[f"kalman_{VELOCITY_COLUMNS[axis]}"] = float(kalman_world[axis])
            row[f"sliding_body_{axis}"] = float(sliding_body[axis])
            row[f"kalman_body_{axis}"] = float(kalman_body[axis])

        rows.append(row)

    return pd.DataFrame(rows), kalman


def build_smoothed_reference(csv_dir: Path, prefix: str, params: ReplayParams, output_times: np.ndarray) -> pd.DataFrame:
    """功能：由动捕 IMU 原点位置生成零相位平滑导数参考速度。

    输入输出参数：输入实验路径、参数和输出时刻；输出 NED 参考速度表。
    用法：只用于离线相对比较，不可称为独立地面真值。
    """

    mocap = pd.read_csv(csv_dir / f"{prefix}_vehicle_mocap_odometry_0.csv").sort_values("timestamp_sample")
    attitude = pd.read_csv(csv_dir / f"{prefix}_vehicle_attitude_0.csv").sort_values("timestamp_sample")
    sample_times = mocap["timestamp_sample"].to_numpy(dtype=np.int64)
    positions_wi = []

    for _, row in mocap.iterrows():
        position_received = np.array([row[f"position[{axis}]"] for axis in range(3)], dtype=float)
        position_wr = transform_received_mocap_to_ned(position_received)
        q_nb = interpolate_quaternion(attitude, int(row["timestamp_sample"]))
        positions_wi.append(position_wr + quaternion_to_rotation(q_nb) @ params.lever_arm)

    positions_wi_array = np.asarray(positions_wi, dtype=float)
    median_dt_s = np.median(np.diff(sample_times)) * 1e-6
    uniform_times = np.arange(sample_times[0], sample_times[-1] + 1, int(round(median_dt_s * 1e6)), dtype=np.int64)
    uniform_positions = np.column_stack([
        np.interp(uniform_times, sample_times, positions_wi_array[:, axis]) for axis in range(3)
    ])
    window_length = min(11, len(uniform_times) if len(uniform_times) % 2 == 1 else len(uniform_times) - 1)
    window_length = max(window_length, 5)
    reference_uniform = np.column_stack([
        savgol_filter(uniform_positions[:, axis], window_length=window_length, polyorder=3,
                      deriv=1, delta=median_dt_s, mode="interp")
        for axis in range(3)
    ])
    reference = pd.DataFrame({"timestamp": output_times})

    for axis in range(3):
        reference[f"reference_{VELOCITY_COLUMNS[axis]}"] = np.interp(
            output_times, uniform_times, reference_uniform[:, axis], left=np.nan, right=np.nan,
        )

    half_span_s = 0.5 * (window_length - 1) * median_dt_s
    reference["reference_valid"] = (
        (output_times >= sample_times[0] + half_span_s * 1e6)
        & (output_times <= sample_times[-1] - half_span_s * 1e6)
    ).astype(float)
    return reference


def vector_rmse(error: np.ndarray) -> float:
    """功能：计算三维向量误差模长的均方根。

    输入输出参数：输入 N x 3 误差数组；输出标量 RMSE。
    用法：汇总三个坐标轴的整体速度偏差。
    """

    return float(np.sqrt(np.mean(np.sum(error * error, axis=1))))


def summarize_replay(frame: pd.DataFrame, kalman: KalmanReplay, accel_validation: Dict[str, float],
                     sensitivity_frame: pd.DataFrame, sensitivity_kalman: KalmanReplay) -> Dict[str, object]:
    """功能：计算曲线误差、相关性、校正接受率和滑窗现场复现误差。

    输入输出参数：输入主/敏感性重放、Kalman 事件和加速度重构指标；输出 JSON 可序列化字典。
    用法：每次实验调用一次，结果写入 metrics.json/csv 和报告。
    """

    valid = (
        frame["sliding_ready"].astype(bool)
        & frame["kalman_ready"].astype(bool)
        & frame["reference_valid"].astype(bool)
    )
    metric: Dict[str, object] = dict(accel_validation)
    metric["log_id"] = str(frame["log_id"].iloc[0])
    metric["duration_s"] = float(frame["time_s"].iloc[-1] - frame["time_s"].iloc[0])
    metric["comparison_samples"] = int(valid.sum())
    sliding = frame.loc[valid, [f"sliding_{column}" for column in VELOCITY_COLUMNS]].to_numpy(dtype=float)
    kalman_velocity = frame.loc[valid, [f"kalman_{column}" for column in VELOCITY_COLUMNS]].to_numpy(dtype=float)
    reference = frame.loc[valid, [f"reference_{column}" for column in VELOCITY_COLUMNS]].to_numpy(dtype=float)

    for axis, axis_name in enumerate(AXES):
        axis_lower = axis_name.lower()
        metric[f"sliding_reference_rmse_{axis_lower}"] = float(np.sqrt(np.mean((sliding[:, axis] - reference[:, axis]) ** 2)))
        metric[f"kalman_reference_rmse_{axis_lower}"] = float(np.sqrt(np.mean((kalman_velocity[:, axis] - reference[:, axis]) ** 2)))
        metric[f"kalman_sliding_rmse_{axis_lower}"] = float(np.sqrt(np.mean((kalman_velocity[:, axis] - sliding[:, axis]) ** 2)))
        metric[f"sliding_reference_corr_{axis_lower}"] = float(np.corrcoef(sliding[:, axis], reference[:, axis])[0, 1])
        metric[f"kalman_reference_corr_{axis_lower}"] = float(np.corrcoef(kalman_velocity[:, axis], reference[:, axis])[0, 1])

    metric["sliding_reference_vector_rmse"] = vector_rmse(sliding - reference)
    metric["kalman_reference_vector_rmse"] = vector_rmse(kalman_velocity - reference)
    metric["kalman_sliding_vector_rmse"] = vector_rmse(kalman_velocity - sliding)
    live_valid = frame["sliding_ready"].astype(bool) & np.isfinite(frame["sliding_speed_squared"])
    live_error = frame.loc[live_valid, "sliding_speed_squared"] - frame.loc[live_valid, "logged_speed_squared"]
    metric["live_sliding_speed_squared_rmse"] = float(np.sqrt(np.mean(live_error * live_error)))
    metric["live_sliding_speed_squared_p95_abs"] = float(np.percentile(np.abs(live_error), 95))
    live_signal_rms = float(np.sqrt(np.mean(frame.loc[live_valid, "logged_speed_squared"] ** 2)))
    metric["live_sliding_speed_squared_normalized_rmse"] = float(
        metric["live_sliding_speed_squared_rmse"] / max(live_signal_rms, 1e-12)
    )

    for label, state in (("reconstructed", kalman), ("logged_20hz", sensitivity_kalman)):
        reasons = pd.Series([event.reason for event in state.events], dtype=str).value_counts()
        attempted = int(sum(int(count) for reason, count in reasons.items() if reason != "initialize"))
        accepted = int(reasons.get("accepted", 0))
        metric[f"{label}_correction_attempts"] = attempted
        metric[f"{label}_correction_accepted"] = accepted
        metric[f"{label}_correction_acceptance"] = float(accepted / attempted) if attempted else math.nan
        metric[f"{label}_correction_out_of_sequence"] = int(reasons.get("out_of_sequence", 0))
        metric[f"{label}_correction_chi2_gate"] = int(reasons.get("chi2_gate", 0))
        metric[f"{label}_final_bias"] = state.x[6:9].tolist()
        metric[f"{label}_final_lever_arm"] = state.x[9:12].tolist()

    sensitivity_valid = valid & sensitivity_frame["kalman_ready"].astype(bool)
    high_rate = frame.loc[sensitivity_valid, [f"kalman_{column}" for column in VELOCITY_COLUMNS]].to_numpy(dtype=float)
    low_rate = sensitivity_frame.loc[sensitivity_valid, [f"kalman_{column}" for column in VELOCITY_COLUMNS]].to_numpy(dtype=float)
    metric["high_vs_20hz_kalman_vector_rmse"] = vector_rmse(high_rate - low_rate)
    return metric


def plot_all_experiments(frames: Sequence[pd.DataFrame], output_path: Path) -> None:
    """功能：绘制四次实验的 N/E/D 和三维速度模长总览图。

    输入输出参数：输入四个逐周期结果表和目标 PNG 路径；输出图像文件。
    用法：报告主图使用，所有面板同时显示滑窗、Kalman 和非因果参考。
    """

    fig, axes = plt.subplots(len(frames), 4, figsize=(18, 12), sharex=False)
    colors = {"sliding": "#1f77b4", "kalman": "#d62728", "reference": "#555555"}

    for row_index, frame in enumerate(frames):
        time_s = frame["time_s"].to_numpy(dtype=float)

        for axis in range(3):
            ax = axes[row_index, axis]
            ax.plot(time_s, frame[f"sliding_{VELOCITY_COLUMNS[axis]}"].to_numpy(dtype=float),
                    color=colors["sliding"], lw=1.4,
                    label="Sliding window")
            ax.plot(time_s, frame[f"kalman_{VELOCITY_COLUMNS[axis]}"].to_numpy(dtype=float),
                    color=colors["kalman"], lw=1.2,
                    label="Kalman fusion")
            ax.plot(time_s, frame[f"reference_{VELOCITY_COLUMNS[axis]}"].to_numpy(dtype=float),
                    color=colors["reference"], lw=1.0,
                    ls="--", alpha=0.8, label="Offline smooth derivative")
            ax.axhline(0.0, color="#aaaaaa", lw=0.6)
            ax.grid(alpha=0.25)
            ax.set_title(f"log_{frame['log_id'].iloc[0]}  v{AXES[axis]} (m/s)")

        ax_speed = axes[row_index, 3]
        sliding = frame[[f"sliding_{column}" for column in VELOCITY_COLUMNS]].to_numpy(dtype=float)
        kalman = frame[[f"kalman_{column}" for column in VELOCITY_COLUMNS]].to_numpy(dtype=float)
        reference = frame[[f"reference_{column}" for column in VELOCITY_COLUMNS]].to_numpy(dtype=float)
        ax_speed.plot(time_s, np.linalg.norm(sliding, axis=1), color=colors["sliding"], lw=1.4, label="Sliding window")
        ax_speed.plot(time_s, np.linalg.norm(kalman, axis=1), color=colors["kalman"], lw=1.2, label="Kalman fusion")
        ax_speed.plot(time_s, np.linalg.norm(reference, axis=1), color=colors["reference"], lw=1.0, ls="--",
                      alpha=0.8, label="Offline smooth derivative")
        ax_speed.grid(alpha=0.25)
        ax_speed.set_title(f"log_{frame['log_id'].iloc[0]}  |v| (m/s)")

        for column in range(4):
            axes[row_index, column].set_xlabel("Time since log start (s)")

    axes[0, 0].legend(loc="upper right", fontsize=8)
    fig.suptitle("2026-08-12 Hydro velocity replay: sliding window vs Kalman fusion", fontsize=15)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(output_path, dpi=180)
    plt.close(fig)


def plot_single_experiment(frame: pd.DataFrame, output_path: Path) -> None:
    """功能：为单次实验绘制更易放大的四面板速度曲线。

    输入输出参数：输入逐周期结果表和目标 PNG；输出图像文件。
    用法：逐实验检查局部瞬态、方向和速度模长。
    """

    fig, axes = plt.subplots(4, 1, figsize=(13, 10), sharex=True)
    time_s = frame["time_s"].to_numpy(dtype=float)

    for axis in range(3):
        axes[axis].plot(time_s, frame[f"sliding_{VELOCITY_COLUMNS[axis]}"].to_numpy(dtype=float),
                        color="#1f77b4", lw=1.5,
                        label="Sliding window")
        axes[axis].plot(time_s, frame[f"kalman_{VELOCITY_COLUMNS[axis]}"].to_numpy(dtype=float),
                        color="#d62728", lw=1.3,
                        label="Kalman fusion")
        axes[axis].plot(time_s, frame[f"reference_{VELOCITY_COLUMNS[axis]}"].to_numpy(dtype=float),
                        color="#555555", lw=1.0,
                        ls="--", label="Offline smooth derivative")
        axes[axis].set_ylabel(f"v{AXES[axis]} (m/s)")
        axes[axis].grid(alpha=0.25)

    sliding = frame[[f"sliding_{column}" for column in VELOCITY_COLUMNS]].to_numpy(dtype=float)
    kalman = frame[[f"kalman_{column}" for column in VELOCITY_COLUMNS]].to_numpy(dtype=float)
    reference = frame[[f"reference_{column}" for column in VELOCITY_COLUMNS]].to_numpy(dtype=float)
    axes[3].plot(time_s, np.linalg.norm(sliding, axis=1), color="#1f77b4", lw=1.5, label="Sliding window")
    axes[3].plot(time_s, np.linalg.norm(kalman, axis=1), color="#d62728", lw=1.3, label="Kalman fusion")
    axes[3].plot(time_s, np.linalg.norm(reference, axis=1), color="#555555", lw=1.0, ls="--",
                 label="Offline smooth derivative")
    axes[3].set_ylabel("|v| (m/s)")
    axes[3].set_xlabel("Time since log start (s)")
    axes[3].grid(alpha=0.25)
    axes[0].legend(loc="upper right")
    fig.suptitle(f"log_{frame['log_id'].iloc[0]} velocity replay")
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(output_path, dpi=180)
    plt.close(fig)


def plot_kalman_diagnostics(states: Sequence[Tuple[str, KalmanReplay]], output_path: Path) -> None:
    """功能：绘制四次实验位置校正的卡方值和拒绝原因。

    输入输出参数：输入日志编号与 Kalman 状态列表、目标 PNG；输出诊断图。
    用法：区分曲线偏离来自创新门限还是观测时间落后于滤波状态。
    """

    fig, axes = plt.subplots(len(states), 1, figsize=(14, 10), sharex=False)

    for ax, (log_id, state) in zip(axes, states):
        events = pd.DataFrame([asdict(event) for event in state.events])

        if events.empty:
            continue

        start = events["run_timestamp"].iloc[0]
        events["time_s"] = (events["run_timestamp"] - start) * 1e-6
        accepted = events["reason"] == "accepted"
        gated = events["reason"] == "chi2_gate"
        out_of_sequence = events["reason"] == "out_of_sequence"
        ax.scatter(events.loc[accepted, "time_s"].to_numpy(dtype=float),
                   events.loc[accepted, "chi2"].to_numpy(dtype=float), s=14, color="#2ca02c",
                   label="accepted")
        ax.scatter(events.loc[gated, "time_s"].to_numpy(dtype=float),
                   events.loc[gated, "chi2"].to_numpy(dtype=float), s=18, color="#d62728", marker="x",
                   label="chi2 gate")
        # 乱序拒绝没有计算 chi2，固定画在门限上方以显示发生时刻。
        ax.scatter(events.loc[out_of_sequence, "time_s"].to_numpy(dtype=float),
                   np.full(out_of_sequence.sum(), state.params.position_gate_chi2 * 1.6),
                   s=12, color="#9467bd", marker="|", label="out of sequence")
        ax.axhline(state.params.position_gate_chi2, color="#d62728", lw=1.0, ls="--", label="gate=16.27")
        ax.set_yscale("log")
        finite_chi2 = events["chi2"].to_numpy(dtype=float)
        finite_chi2 = finite_chi2[np.isfinite(finite_chi2) & (finite_chi2 > 0.0)]
        upper_limit = max(state.params.position_gate_chi2 * 2.0,
                          float(np.max(finite_chi2)) * 1.2 if finite_chi2.size else 1.0)
        ax.set_ylim(1e-4, upper_limit)
        ax.set_ylabel(f"log_{log_id}\nchi-square")
        ax.grid(alpha=0.25)

    axes[-1].set_xlabel("Time since first mocap correction (s)")
    axes[0].legend(loc="upper right", ncol=4, fontsize=8)
    fig.suptitle("Kalman mocap correction diagnostics (reconstructed high-rate input)")
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(output_path, dpi=180)
    plt.close(fig)


def flatten_metrics(metrics: Sequence[Dict[str, object]]) -> pd.DataFrame:
    """功能：把含三维列表的指标字典转为适合 CSV 的扁平表。

    输入输出参数：输入每次实验指标；输出 pandas DataFrame。
    用法：metrics.json 保留结构，metrics.csv 供表格软件直接查看。
    """

    flattened_rows = []

    for metric in metrics:
        row: Dict[str, object] = {}

        for key, value in metric.items():
            if isinstance(value, list):
                for index, item in enumerate(value):
                    row[f"{key}_{index}"] = item
            else:
                row[key] = value

        flattened_rows.append(row)

    return pd.DataFrame(flattened_rows)


def build_summary_table(metrics: Sequence[Dict[str, object]]) -> pd.DataFrame:
    """功能：提取判断可行性所需的核心指标并统一为易读单位。

    输入输出参数：输入完整实验指标列表；输出一行对应一次实验的简表。
    用法：生成 ``summary_metrics.csv``，避免人工从宽表中挑选关键列。
    """

    rows = []

    for metric in metrics:
        sliding_rmse = float(metric["sliding_reference_vector_rmse"])
        kalman_rmse = float(metric["kalman_reference_vector_rmse"])
        attempts = int(metric["reconstructed_correction_attempts"])
        accepted = int(metric["reconstructed_correction_accepted"])
        rows.append({
            "log_id": metric["log_id"],
            "duration_s": metric["duration_s"],
            "sliding_reference_vector_rmse_mps": sliding_rmse,
            "kalman_reference_vector_rmse_mps": kalman_rmse,
            "kalman_to_sliding_rmse_ratio": kalman_rmse / max(sliding_rmse, 1e-12),
            "kalman_sliding_vector_rmse_mps": metric["kalman_sliding_vector_rmse"],
            "mocap_correction_accepted": accepted,
            "mocap_correction_attempts": attempts,
            "mocap_correction_acceptance_percent": 100.0 * accepted / attempts if attempts else math.nan,
            "out_of_sequence_rejections": metric["reconstructed_correction_out_of_sequence"],
            "chi2_gate_rejections": metric["reconstructed_correction_chi2_gate"],
            "live_sliding_speed_squared_nrmse_percent":
                100.0 * float(metric["live_sliding_speed_squared_normalized_rmse"]),
            "high_vs_logged_20hz_kalman_rmse_mps": metric["high_vs_20hz_kalman_vector_rmse"],
        })

    return pd.DataFrame(rows)


def main() -> None:
    """功能：批量完成四组数据重放、统计、绘图和结果文件写出。

    输入输出参数：读取命令行和日志文件；输出 PNG、CSV、JSON 文件。
    用法：在仓库根目录运行 ``python3 analysis/.../analyze_velocity.py``。
    """

    args = parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    mocap_suffix = "_vehicle_mocap_odometry_0.csv"
    prefixes = sorted(path.name[:-len(mocap_suffix)]
                      for path in args.csv_dir.glob(f"*{mocap_suffix}"))

    if len(prefixes) != 4:
        raise RuntimeError(f"期望四组动捕 CSV，实际找到 {len(prefixes)} 组")

    main_frames: List[pd.DataFrame] = []
    all_samples: List[pd.DataFrame] = []
    all_metrics: List[Dict[str, object]] = []
    diagnostic_states: List[Tuple[str, KalmanReplay]] = []

    for prefix in prefixes:
        ulog_path = args.ulog_dir / f"{prefix}.ulg"
        params = load_replay_params(ulog_path)
        reconstructed_accel, accel_validation = reconstruct_high_rate_acceleration(args.csv_dir, prefix, params)
        main_frame, main_kalman = replay_experiment(args.csv_dir, prefix, params, reconstructed_accel,
                                                     "reconstructed_200hz")
        logged_accel = load_logged_acceleration(args.csv_dir, prefix)
        sensitivity_frame, sensitivity_kalman = replay_experiment(args.csv_dir, prefix, params, logged_accel,
                                                                   "logged_20hz")
        reference = build_smoothed_reference(args.csv_dir, prefix, params,
                                             main_frame["timestamp"].to_numpy(dtype=np.int64))
        main_frame = main_frame.merge(reference, on="timestamp", how="left")
        sensitivity_frame = sensitivity_frame.merge(reference, on="timestamp", how="left")
        metric = summarize_replay(main_frame, main_kalman, accel_validation, sensitivity_frame, sensitivity_kalman)
        main_frames.append(main_frame)
        all_samples.append(main_frame)
        all_metrics.append(metric)
        diagnostic_states.append((str(main_frame["log_id"].iloc[0]), main_kalman))
        plot_single_experiment(main_frame, args.output_dir / f"log_{main_frame['log_id'].iloc[0]}_velocity.png")

    plot_all_experiments(main_frames, args.output_dir / "velocity_comparison_all.png")
    plot_kalman_diagnostics(diagnostic_states, args.output_dir / "kalman_correction_diagnostics.png")
    pd.concat(all_samples, ignore_index=True).to_csv(args.output_dir / "replayed_velocity_samples.csv", index=False)
    flatten_metrics(all_metrics).to_csv(args.output_dir / "metrics.csv", index=False)
    build_summary_table(all_metrics).to_csv(args.output_dir / "summary_metrics.csv", index=False)

    with (args.output_dir / "metrics.json").open("w", encoding="utf-8") as stream:
        json.dump(all_metrics, stream, indent=2, ensure_ascii=False, allow_nan=True)

    print(flatten_metrics(all_metrics).to_string(index=False))


if __name__ == "__main__":
    main()
