# 八通道压力阵列驱动使用手册

## 1. 驱动用途

本驱动移植自 CQYF/PX4-Autopilot 的固定提交
`936b76eb3cf73da3fb6dac68817fda579bfc6712`，PX4 Shell 命令名为
`diffpressure`。

驱动通过一个地址为 `0x70` 的 TCA9548A 兼容八通道 I2C 复用器，依次访问
八个地址均为 `0x5C` 的压力传感器。每轮采集发布以下数据：

- 8 路绝对压力，单位为 hPa；
- 8 路传感器温度，单位为摄氏度；
- 固定通道数 `num = 8`；
- PX4 系统时间戳。

注意：虽然模块名为 `diffpressure`，但驱动本身不计算压差。需要在下游模块中
按实际气路或液路连接关系计算：

```text
差压 = pressure[高压侧通道] - pressure[低压侧通道]
```

驱动发布自定义 uORB 话题 `diff_pressure`，不要与 PX4 标准空速话题
`differential_pressure` 混淆。

## 2. 硬件拓扑

```text
Matek H743 外部 I2C 总线 1
        |
        +-- TCA9548A（地址 0x70）
              |-- CH0 -- 压力传感器 0（地址 0x5C）
              |-- CH1 -- 压力传感器 1（地址 0x5C）
              |-- CH2 -- 压力传感器 2（地址 0x5C）
              |-- CH3 -- 压力传感器 3（地址 0x5C）
              |-- CH4 -- 压力传感器 4（地址 0x5C）
              |-- CH5 -- 压力传感器 5（地址 0x5C）
              |-- CH6 -- 压力传感器 6（地址 0x5C）
              `-- CH7 -- 压力传感器 7（地址 0x5C）
```

TCA9548A 的地址选择脚必须配置为 `A2=A1=A0=0`，对应地址 `0x70`。
飞控、复用器和传感器必须共地。供电电压及 SDA/SCL 上拉电压必须按实际模块
规格确定，不能仅依据 I2C 地址判断。

## 3. 编译和烧录

驱动已在 `matek_h743_dummy` 配置中启用：

```text
CONFIG_DRIVERS_DIFF_PRESSURE=y
```

编译固件：

```sh
make matek_h743_dummy
```

生成文件：

```text
build/matek_h743_dummy/matek_h743_dummy.px4
```

通过连接的飞控烧录：

```sh
make matek_h743_dummy upload
```

## 4. 首次硬件检查

进入 PX4 Shell，扫描 Matek H743 的外部 I2C 总线：

```sh
i2cdetect -b 1
```

驱动启动前至少应看到复用器地址 `0x70`。由于尚未选择复用器下游通道，
此时看不到 `0x5C` 不一定代表传感器故障。

如果看不到 `0x70`，依次检查：

1. 总线号是否为 1；
2. SDA、SCL 是否接反；
3. 飞控、复用器和传感器是否共地；
4. I2C 上拉和电平是否正确；
5. TCA9548A 的 A0、A1、A2 是否均为低电平。

## 5. 启动和停止

在所有八个通道均连接完成后，通过外部 I2C 启动：

```sh
diffpressure start -X
```

也可以显式指定 Matek H743 的外部总线 1：

```sh
diffpressure start -b 1
```

查询驱动状态：

```sh
diffpressure status
```

停止驱动：

```sh
diffpressure stop
```

该驱动目前不自动启动。需要永久自动启动时，可在确认硬件始终存在后，将
下面一行加入对应板卡的 `rc.board_sensors`：

```sh
diffpressure start -X
```

不建议在硬件可能缺席的通用固件中无条件自动启动，因为目标实验版本的
`probe()` 按设计始终返回成功。

## 6. 查看数据

查看一次 uORB 数据：

```sh
listener diff_pressure -n 1
```

连续查看十次：

```sh
listener diff_pressure -n 10
```

典型字段含义：

| 字段 | 类型 | 含义 |
|---|---|---|
| `timestamp` | `uint64` | 发布时的 PX4 系统时间，单位 us |
| `num` | `uint8` | 固定为 8 |
| `pressure[8]` | `float32[8]` | CH0 到 CH7 的绝对压力，单位 hPa |
| `temperature[8]` | `float32[8]` | CH0 到 CH7 的温度，单位 degC |

检查发布频率：

```sh
uorb top
```

驱动工作队列间隔为 5 ms，但传感器被配置为 25 Hz 连续输出，因此高频发布中
可能出现多帧相同测量值。这不等于传感器实际产生了 200 Hz 的新数据。

## 7. 故障判断

执行：

```sh
diffpressure status
```

重点查看 `communication errors` 是否持续增长。如果增长，表示复用器选通或
传感器寄存器读取失败。

目标提交具有以下实验性行为：

- 固定轮询 8 个通道；
- 启动时不验证八个传感器是否真实存在；
- 某通道读取失败时，该数组位置保留上一次成功值，首次失败则保持为 0；
- 即使某些通道失败，消息中的 `num` 仍为 8。

因此不能只依据 `num == 8` 判断八个传感器全部健康，必须同时检查通信错误，
并检查每个通道数据是否随实际压力变化。

## 8. 在代码中订阅

模块头文件中声明订阅：

```cpp
#include <uORB/Subscription.hpp>
#include <uORB/topics/diff_pressure.h>

uORB::Subscription _diff_pressure_sub{ORB_ID(diff_pressure)};
```

周期函数中读取：

```cpp
diff_pressure_s sample{};

if (_diff_pressure_sub.update(&sample)) {
	const float pressure_delta_hpa = sample.pressure[0] - sample.pressure[1];
	// 根据传感器量程、安装方式和流体密度，将压差进一步换算为目标物理量。
}
```

上述示例只说明接口用法。通道配对、零偏补偿、滤波、异常值剔除和物理量换算
必须根据实际管路和实验标定确定，不能直接照搬固定系数。

## 9. 相关文件

| 文件 | 作用 |
|---|---|
| `src/drivers/diff_pressure/` | 驱动实现、命令入口和 Kconfig |
| `msg/DiffPressure.msg` | 自定义八通道 uORB 消息 |
| `msg/CMakeLists.txt` | uORB 消息生成注册 |
| `boards/matek/h743/dummy.px4board` | 将驱动编入水下定制固件 |
