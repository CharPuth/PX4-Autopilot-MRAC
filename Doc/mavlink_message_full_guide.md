# MAVLINK 消息知识全解：面向你当前 PX4 + MAVROS + QGC + 动捕实验的操作文档

> 目标：让你能看懂 QGC / PX4 里的 MAVLink 消息，判断链路是否健康，并知道在链路不健康时怎样一步步减载、恢复、回滚。本文针对你当前实验：用 MAVROS 的 `/mavros/debug_value/send` 向 PX4 发送 `DEBUG_FLOAT_ARRAY`，QGC 中能看到 `DEBUG_FLOAT_ARRAY`，同时你想继续做 IMU + 动捕融合。

---

## 0. 先给结论

你当前问题的本质不是“QGC 为什么看到这些名字”，而是下面这条链路里每一层的概念混在了一起：

```text
ROS topic
  ↓ MAVROS 插件编码
MAVLink message
  ↓ PX4 mavlink 模块接收 / 转发 / 发布 uORB
uORB topic
  ↓ PX4 mavlink stream 编码
MAVLink message
  ↓ QGC MAVLink Inspector 显示
QGC 页面
```

需要记住四句话：

```text
1. /mavros/debug_value/send 是 ROS → MAVLink 的发送入口。
2. /mavros/debug_value/debug_float_array 是 MAVLink → ROS 的接收出口。
3. QGC MAVLink Inspector 显示的是 MAVLink 消息名，不显示 ROS topic 名。
4. PX4 内部 uORB topic 和 MAVLink message 不是一回事，不要为了关闭 MAVLink 输出就盲目停止 uORB 发布。
```

你当前 `mavlink status` 里最关键的现象是：

```text
Received Messages:
  sysid: 1, compid:191
    msgid: 350, Rate: 43.6 Hz
transport protocol: serial (/dev/ttyS4 @57600)
Forwarding: On
ping mean: 524.45 ms
ping max: 1241.75 ms
```

这说明：

```text
1. MAVROS / 伴随计算机正在以约 43.6 Hz 向 PX4 发送 DEBUG_FLOAT_ARRAY。
2. 你的链路是 57600 波特率串口，带宽不高。
3. PX4 forwarding 开启，所以 PX4 可能会把 MAVROS 发来的消息转发给 QGC。
4. ping 平均 500 ms 以上、最大 1.2 s 以上，链路已经不健康。
```

---

## 1. 四层概念：ROS topic、MAVLink message、uORB topic、QGC Inspector

### 1.1 ROS topic 是 MAVROS 这一侧的概念

你在 ROS2 里看到的：

```bash
/mavros/debug_value/send
/mavros/debug_value/debug_float_array
```

这是 ROS topic，不是 MAVLink 消息名。

其中：

```text
/mavros/debug_value/send
    方向：ROS 节点 → MAVROS → MAVLink
    作用：你把数据发给 MAVROS，MAVROS 再编码成 MAVLink 消息发给 PX4。

/mavros/debug_value/debug_float_array
    方向：MAVLink → MAVROS → ROS
    作用：MAVROS 收到某个 MAVLink DEBUG_FLOAT_ARRAY 后，解码成 ROS topic 发布出来。
```

MAVROS 的 debug_value 插件源码里，`~/send` 是 subscriber，而 `~/debug_float_array` 是 publisher；当 `DebugValue.type == TYPE_DEBUG_FLOAT_ARRAY` 时，MAVROS 会构造并发送 MAVLink `DEBUG_FLOAT_ARRAY` 消息。[^mavros_debug]

---

### 1.2 MAVLink message 是飞控、MAVROS、QGC 之间传输的数据包

QGC 里看到的：

```text
DEBUG_FLOAT_ARRAY
ATTITUDE
LOCAL_POSITION_NED
ODOMETRY
SYS_STATUS
HEARTBEAT
```

这些是 MAVLink 消息名。

例如：

```text
DEBUG_FLOAT_ARRAY 的 MAVLink msgid = 350
```

`DEBUG_FLOAT_ARRAY` 的标准字段包括：

```text
time_usec
name[10]
array_id
data[58]
```

也就是说，即使你只使用 `data[0] ~ data[9]`，MAVLink 标准层面这个消息仍然叫 `DEBUG_FLOAT_ARRAY`，QGC 也只会显示这个名字。[^mavlink_common]

---

### 1.3 uORB 是 PX4 内部模块之间的通信机制

PX4 内部模块不是直接互相调用，而是经常通过 uORB topic 通信。例如：

```text
vehicle_attitude
vehicle_odometry
vehicle_local_position
debug_array
sensor_combined
```

这些是 PX4 内部数据，不等价于 MAVLink 消息。

PX4 官方文档说明：`mavlink` 模块一方面实现 MAVLink 协议，另一方面通过 uORB 与系统交互；周期性对外发送的 MAVLink 消息由 stream 机制完成。[^px4_modules]

所以不要把下面两句话混淆：

```text
关闭某个 MAVLink 消息输出
```

和：

```text
停止发布某个 uORB topic
```

前者通常是通信减载；后者可能破坏 PX4 内部功能。

---

### 1.4 QGC MAVLink Inspector 显示的是 MAVLink 网络中收到的消息

QGC 不是只显示 PX4 自己发出的消息。只要 QGC 处在同一个 MAVLink 网络里，它就可能看到：

```text
PX4 autopilot 发出的消息
MAVROS / companion computer 发出的消息
PX4 转发过来的消息
其他 MAVLink 组件发出的消息
```

QGC 左侧如果显示：

```text
1   DEBUG_FLOAT_ARRAY
191 DEBUG_FLOAT_ARRAY
```

通常可以这样理解：

```text
component id = 1
    PX4 autopilot 组件

component id = 191
    onboard computer / MAVROS / 伴随计算机组件
```

因此，`191 DEBUG_FLOAT_ARRAY` 大概率是你从 MAVROS 发出去的；`1 DEBUG_FLOAT_ARRAY` 才更像 PX4 自己作为 autopilot 发出去的。

---

## 2. 你的 `mavlink status` 应该怎么读

你给出的状态如下：

```text
instance #0:
    GCS heartbeat valid
    mavlink chan: #0
    type:        GENERIC LINK OR RADIO
    flow control: ON
    rates:
      tx: 1756.0 B/s
      txerr: 0.0 B/s
      tx rate mult: 0.912
      tx rate max: 2880 B/s
      rx: 3297.0 B/s
      rx loss: 0.1%
    Received Messages:
      sysid:  1, compid:191, Total: 43223 (lost: 5085)
        msgid:  350, Rate: 43.6 Hz, last 0.04s ago
        msgid:    2, Rate:  0.9 Hz, last 1.08s ago
        msgid:    0, Rate:  0.9 Hz, last 1.08s ago
        msgid:  111, Rate:  9.0 Hz, last 0.07s ago
      sysid:255, compid:190, Total: 2349 (lost: 218)
        msgid:  126, Rate:  0.2 Hz, last 0.03s ago
        msgid:    4, Rate:  0.1 Hz, last 8.17s ago
        msgid:    0, Rate:  0.8 Hz, last 1.01s ago
    FTP enabled: YES, TX enabled: YES
    mode: Normal
    Forwarding: On
    MAVLink version: 2
    transport protocol: serial (/dev/ttyS4 @57600)
    ping statistics:
      last: 533.41 ms
      mean: 524.45 ms
      max: 1241.75 ms
      min: 39.24 ms
      dropped packets: 9
```

下面逐项解释。

---

### 2.1 `instance #0`

PX4 可以同时运行多个 MAVLink instance。

例如：

```text
instance #0：TELEM1 / QGC / radio
instance #1：TELEM2 / companion computer
instance #2：Ethernet / UDP
```

你当前显示的是：

```text
instance #0
serial (/dev/ttyS4 @57600)
```

所以后面如果用参数控制，大概率对应：

```text
MAV_0_*
```

如果以后看到 instance #1，就对应：

```text
MAV_1_*
```

不要盲目改 `MAV_0_*`，一定先看 `mavlink status` 里当前端口属于哪个 instance。

---

### 2.2 `GCS heartbeat valid`

说明 PX4 正在收到地面站心跳。

常见来源：

```text
QGC
MAVROS
其他 MAVLink 程序
```

这个是基本连接存在的标志。

---

### 2.3 `flow control: ON`

说明串口硬件流控处于开启状态。

有硬件流控不代表链路一定健康，只代表串口层面支持流量控制。如果你的线没有接 RTS/CTS，或者设备端不支持，实际效果可能有限。

---

### 2.4 `tx`、`rx`、`tx rate max`

```text
tx: 1756.0 B/s
rx: 3297.0 B/s
tx rate max: 2880 B/s
```

含义：

```text
tx：PX4 发出去的 MAVLink 数据速率。
rx：PX4 收到的 MAVLink 数据速率。
tx rate max：PX4 给这个 instance 设置的最大 MAVLink 发送速率。
```

你现在的串口是：

```text
57600 bit/s
```

8N1 串口近似 1 字节 = 10 bit，所以理论最大字节率约为：

```text
57600 / 10 = 5760 B/s
```

PX4 文档里说明，`mavlink start -r 0` 时最大发送速率会使用 `baudrate / 20`，对于 57600 波特就是：

```text
57600 / 20 = 2880 B/s
```

这和你的 `tx rate max: 2880 B/s` 对上了。[^px4_modules]

注意：

```text
tx rate max 只限制 PX4 发出去的流量。
它不能限制 MAVROS 发给 PX4 的 rx 流量。
```

你现在真正重的部分是：

```text
rx: 3297 B/s
msgid 350 Rate: 43.6 Hz
```

也就是 MAVROS 正在高频给 PX4 发 `DEBUG_FLOAT_ARRAY`。

---

### 2.5 `tx rate mult`

```text
tx rate mult: 0.912
```

PX4 文档说，如果 stream 的总带宽超过配置值或物理链路饱和，PX4 会动态降低 stream 频率；可以通过 `mavlink status` 中的 `rate mult` 是否小于 1 判断。[^px4_modules]

经验判断：

```text
rate mult = 1.0
    很好，PX4 没有主动降频。

0.8 ~ 1.0
    轻微压力。

0.5 ~ 0.8
    明显压力。

< 0.5
    链路很可能已经过载。
```

你的：

```text
0.912
```

说明 PX4 发送方向有压力，但还不是最糟。更严重的是 ping 延迟和 DEBUG_FLOAT_ARRAY 的高频输入。

---

### 2.6 `rx loss`

```text
rx loss: 0.1%
```

这个数值看起来不高，但不能只看它。

你还要看：

```text
Total: 43223 (lost: 5085)
ping mean: 524.45 ms
ping max: 1241.75 ms
```

`rx loss` 的瞬时统计可能不高，但累计丢失数和 ping 延迟说明链路已经不理想。

---

### 2.7 `Received Messages`

这一段告诉你 PX4 正在从谁那里收到什么 MAVLink 消息。

```text
sysid: 1, compid:191
  msgid: 350, Rate: 43.6 Hz
```

解释：

```text
sysid = 1
    MAVLink 系统 ID，通常是同一台无人系统。

compid = 191
    onboard computer / MAVROS。

msgid = 350
    DEBUG_FLOAT_ARRAY。

Rate = 43.6 Hz
    这条消息正以 43.6 Hz 进入 PX4。
```

这就是你现在链路负载的关键来源之一。

---

### 2.8 `Forwarding: On`

说明 PX4 当前 instance 开启了 MAVLink 转发。

PX4 参数说明里，`MAV_X_FORWARD` 用于将当前 instance 收到的 MAVLink packets 转发到其他接口。[^px4_peripherals]

这会导致：

```text
MAVROS 发给 PX4 的 DEBUG_FLOAT_ARRAY
    ↓
PX4 收到
    ↓
PX4 转发给 QGC
    ↓
QGC 也看到 191 DEBUG_FLOAT_ARRAY
```

所以 QGC 看到 `DEBUG_FLOAT_ARRAY` 不一定代表 PX4 自己主动生成了这个消息。

---

### 2.9 `ping statistics`

```text
last: 533.41 ms
mean: 524.45 ms
max: 1241.75 ms
min: 39.24 ms
```

这很差。

对于你这种本地串口连接，正常状态下不应长期出现几百毫秒平均 ping。你现在的链路已经有明显排队、拥塞或调度延迟。

---

## 3. 如何判断当前链路是否健康

下面给一套实用判断标准。它不是官方硬阈值，而是工程上适合你当前 57600 串口 + MAVROS + PX4 的判断规则。

---

### 3.1 必查命令

在 QGC MAVLink Console 或 PX4 shell 中执行：

```sh
mavlink status
```

查看所有 enabled streams：

```sh
mavlink status streams
```

查看 PX4 内部 uORB 频率：

```sh
uorb top
```

查看 PX4 是否收到 MAVROS 发来的 debug array：

```sh
listener debug_array
```

在 ROS2 侧查看发送频率：

```sh
ros2 topic hz /mavros/debug_value/send
```

查看 MAVROS 接收到的 DEBUG_FLOAT_ARRAY 频率：

```sh
ros2 topic hz /mavros/debug_value/debug_float_array
```

注意：

```text
/mavros/debug_value/send 的频率决定 MAVROS → PX4 的负载。
/mavros/debug_value/debug_float_array 的频率不决定 MAVROS → PX4 的负载。
```

---

### 3.2 健康状态表

| 指标 | 健康 | 警告 | 不健康 |
|---|---:|---:|---:|
| `rx loss` | `< 0.5%` | `0.5% ~ 2%` | `> 2%` |
| `txerr` | `0` | 偶发 | 持续非零 |
| `tx rate mult` | `0.95 ~ 1.0` | `0.7 ~ 0.95` | `< 0.7` |
| ping mean，本地串口 | `< 100 ms` | `100 ~ 300 ms` | `> 300 ms` |
| ping max，本地串口 | `< 300 ms` | `300 ~ 800 ms` | `> 800 ms` |
| `msgid 350` 输入频率 | `≤ 10~20 Hz` | `20~30 Hz` | `> 30 Hz` 且 57600 波特 |
| QGC/MAVROS 参数下载 | 流畅 | 偶尔卡 | 经常卡住/失败 |

你的当前状态：

```text
ping mean ≈ 524 ms
ping max ≈ 1242 ms
DEBUG_FLOAT_ARRAY ≈ 43.6 Hz
串口 57600
```

判断：

```text
不健康。
```

---

### 3.3 粗略带宽计算

MAVLink 2 packet 结构包括：

```text
10 字节 header
payload
2 字节 checksum
可选 13 字节 signature
```

MAVLink 2 会截断 payload 末尾连续为 0 的字节，但不会压缩中间的 0。[^mavlink_serialization]

`DEBUG_FLOAT_ARRAY` 的 payload 最大约为：

```text
20 + 58 * 4 = 252 bytes
```

其中前 20 字节大致对应：

```text
time_usec + array_id + name[10]
```

如果你只连续使用 `data[0] ~ data[9]`，并且 `data[10] ~ data[57]` 都是 0，那么 payload 约为：

```text
20 + 10 * 4 = 60 bytes
```

MAVLink 2 非签名包总长度约为：

```text
60 + 12 = 72 bytes
```

串口 8N1 传输约为：

```text
1 byte ≈ 10 bit
```

如果 50 Hz 发送：

```text
72 bytes * 10 bit/byte * 50 Hz = 36000 bit/s
```

你的串口总带宽是：

```text
57600 bit/s
```

所以光这一条 `DEBUG_FLOAT_ARRAY` 就可能占掉约：

```text
36000 / 57600 ≈ 62.5%
```

这还没算 PX4 发给 QGC 的消息、心跳、TIMESYNC、COMMAND_ACK、参数协议、FTP 等。

因此，在 57600 波特率下，50 Hz 的 `DEBUG_FLOAT_ARRAY` 不合适。

---

## 4. 不健康时的处理方法总览

优先级从高到低：

```text
1. 先降低 MAVROS → PX4 的 DEBUG_FLOAT_ARRAY 发送频率。
2. 再关闭 PX4 forwarding，避免把 MAVROS 消息转发给 QGC。
3. 再关闭或降低 PX4 自己发出的非必要 MAVLink streams。
4. 如果还不健康，提高串口波特率或换链路。
5. 长期方案：不要用 DEBUG_FLOAT_ARRAY 做主数据链路，改用标准 ODOMETRY / VISION_POSITION_ESTIMATE / 自定义 MAVLink 消息。
```

不要一开始就改 PX4 uORB publisher。那是改错层。

---

## 5. 方法一：降低 `/mavros/debug_value/send` 发送频率

### 5.1 原理

`/mavros/debug_value/send` 的频率由你的 ROS 转发节点决定。

如果你的转发节点每收到一帧动捕就立即发一次，而动捕是 50 Hz，那 MAVROS 就会以接近 50 Hz 发 `DEBUG_FLOAT_ARRAY`。

你应该在自己的转发节点中限频，例如：

```text
10 Hz 或 20 Hz
```

第一轮实验建议：

```text
10 Hz
```

链路稳定后再提高。

---

### 5.2 ROS2 Python 限频模板

```python
from rclpy.duration import Duration
from mavros_msgs.msg import DebugValue

class MocapToDebugArray(Node):
    def __init__(self):
        super().__init__('mocap_to_debug_array')

        self.debug_pub = self.create_publisher(
            DebugValue,
            '/mavros/debug_value/send',
            10
        )

        self.last_pub_time = None

        # 10 Hz：0.1 s
        self.min_period = Duration(seconds=0.1)

    def mocap_callback(self, msg):
        now = self.get_clock().now()

        if self.last_pub_time is not None:
            if now - self.last_pub_time < self.min_period:
                return

        self.last_pub_time = now

        debug_msg = DebugValue()
        debug_msg.type = DebugValue.TYPE_DEBUG_FLOAT_ARRAY
        debug_msg.name = 'mocap'
        debug_msg.data = [0.0] * 12

        # data[0:9] 填你的动捕数据
        # data[10] magic
        # data[11] version

        self.debug_pub.publish(debug_msg)
```

---

### 5.3 验证

ROS 侧：

```sh
ros2 topic hz /mavros/debug_value/send
```

PX4 侧：

```sh
mavlink status
```

你希望看到：

```text
msgid: 350, Rate: 10 Hz 左右
ping mean 明显下降
rx 明显下降
```

---

### 5.4 还原方法

如果你原来必须 50 Hz，则把：

```python
self.min_period = Duration(seconds=0.1)
```

改回：

```python
self.min_period = Duration(seconds=0.02)
```

但不建议在 57600 波特率链路上长期这样做。

---

## 6. 方法二：优化 DEBUG_FLOAT_ARRAY 的 data 布局

### 6.1 原则

```text
1. 有效数据从 data[0] 开始连续放。
2. 不要跳到 data[57]。
3. 后面不用的 data 保持 0。
4. PX4 端固定解析前 N 个字段，不要靠“最后一个非零下标”判断长度。
```

推荐协议：

```text
data[0]  = p_WR.x
data[1]  = p_WR.y
data[2]  = p_WR.z

data[3]  = q_WR.w
data[4]  = q_WR.x
data[5]  = q_WR.y
data[6]  = q_WR.z

data[7]  = t_rel_sec
data[8]  = valid
data[9]  = quality

data[10] = magic，例如 1234.5
data[11] = protocol_version，例如 1.0
```

后面的：

```text
data[12] ~ data[57]
```

保持 0。

---

### 6.2 为什么不要用高下标

如果你只用到 `data[9]`，后面都是 0，MAVLink 2 可以裁掉 payload 末尾连续的 0 字节。

如果你给 `data[57]` 放了一个非零值，中间的 `data[10] ~ data[56]` 即使全是 0，也不能裁掉，因为它们不在 payload 末尾。

结果就是：

```text
消息接近完整 252 字节 payload
```

在 57600 波特率下很容易把链路打满。

---

## 7. 方法三：关闭 PX4 forwarding

### 7.1 适用场景

如果你看到：

```text
Forwarding: On
```

并且 QGC 中能看到 MAVROS 发来的 `191 DEBUG_FLOAT_ARRAY`，那很可能是 PX4 把 MAVROS 发来的消息转发给了 QGC。

PX4 文档中 `MAV_X_FORWARD` 的含义就是：启用当前 MAVLink instance 收到的 MAVLink packets 转发到其他接口。[^px4_peripherals]

---

### 7.2 长久关闭方法

先确认 instance：

```sh
mavlink status
```

你当前是：

```text
instance #0
serial (/dev/ttyS4 @57600)
Forwarding: On
```

所以执行：

```sh
param show MAV_0_FORWARD
param set MAV_0_FORWARD 0
param save
reboot
```

重启后验证：

```sh
mavlink status
```

![alt text](image-23.png)

用处不大！

---

### 7.3 还原方法

如果原来是开启状态，则恢复：

```sh
param set MAV_0_FORWARD 1
param save
reboot
```

如果是 instance #1：

```sh
param set MAV_1_FORWARD 1
param save
reboot
```

核心规则：

```text
instance #N 对应 MAV_N_FORWARD。
```

---

### 7.4 临时关闭 forwarding，不推荐

理论上可以重启 MAVLink instance，并且启动时不加 `-f` 参数。PX4 `mavlink start` 命令里 `-f` 表示启用 message forwarding。[^px4_modules]

例如台架上可以考虑：

```sh
mavlink stop -d /dev/ttyS4
mavlink start -d /dev/ttyS4 -b 57600 -m normal -r 2880
```

如果要恢复 forwarding，则重新 start 时加 `-f`：

```sh
mavlink stop -d /dev/ttyS4
mavlink start -d /dev/ttyS4 -b 57600 -m normal -r 2880 -f
```

但是这个方法有风险：

```text
1. 如果你正在通过这条 MAVLink 连接操作 PX4，stop 后控制台可能断开。
2. 你还要准确恢复原来的 mode、baud、rate、FTP、flow control 等选项。
3. 台架实验可以试，飞行中禁止。
```

因此长期建议用参数：

```sh
param set MAV_0_FORWARD 0
param save
reboot
```

---

## 8. 方法四：关闭或降低 PX4 自己发出的 MAVLink streams

### 8.1 原理

PX4 周期性发出的 MAVLink 消息由 `mavlink stream` 控制。

PX4 文档说明：streams 用于以特定频率发送周期性消息，例如 vehicle attitude；运行中的 instance 可以通过 `mavlink stream` 命令配置。[^px4_modules]

查看当前 streams：

```sh
mavlink status streams
```

---

### 8.2 临时关闭某条 stream

格式：

```sh
mavlink stream -d <设备> -s <STREAM_NAME> -r 0
```

你当前设备是：

```text
/dev/ttyS4
```

例子：

```sh
mavlink stream -d /dev/ttyS4 -s GPS_RAW_INT -r 0
```

含义：

```text
-d /dev/ttyS4      指定 MAVLink instance
-s GPS_RAW_INT     指定 stream 名称
-r 0               关闭
```

PX4 文档中 `mavlink stream` 的 `-r` 参数含义是：单位 Hz，`0 = turn off`，`-1 = set to default`。[^px4_modules]

---

### 8.3 临时降低某条 stream 频率

例如把 `ATTITUDE` 降到 2 Hz：

```sh
mavlink stream -d /dev/ttyS4 -s ATTITUDE -r 2
```

还原默认频率：

```sh
mavlink stream -d /dev/ttyS4 -s ATTITUDE -r -1
```

---

### 8.4 可以优先关掉或降频的消息

下面这些一般不是你当前 IMU + 动捕融合链路的核心，可以优先关或降频，前提是你确认 QGC / MAVROS 不依赖它们：

```sh
mavlink stream -d /dev/ttyS4 -s GPS_RAW_INT -r 0
mavlink stream -d /dev/ttyS4 -s NAV_CONTROLLER_OUTPUT -r 0
mavlink stream -d /dev/ttyS4 -s POSITION_TARGET_LOCAL_NED -r 0
mavlink stream -d /dev/ttyS4 -s ATTITUDE_TARGET -r 0
mavlink stream -d /dev/ttyS4 -s VFR_HUD -r 0
```

如果 QGC 仍需要基本姿态显示，不要完全关 `ATTITUDE`，可以降频：

```sh
mavlink stream -d /dev/ttyS4 -s ATTITUDE -r 2
mavlink stream -d /dev/ttyS4 -s ATTITUDE_QUATERNION -r 2
```

---

### 8.5 不建议随便关的消息

不要乱关：

```text
HEARTBEAT
SYS_STATUS
COMMAND_ACK
PARAM_VALUE
MISSION 相关消息
SYSTEM_TIME / TIMESYNC
```

如果你的 ROS/MAVROS 需要飞控 IMU，也不要关：

```text
HIGHRES_IMU
RAW_IMU
SCALED_IMU
```

否则后续 IMU + 动捕融合可能直接没数据。

---

### 8.6 还原 PX4 stream

如果你之前关闭了某条 stream，例如：

```sh
mavlink stream -d /dev/ttyS4 -s GPS_RAW_INT -r 0
```

还原默认：

```sh
mavlink stream -d /dev/ttyS4 -s GPS_RAW_INT -r -1
```

如果你之前降到了 2 Hz：

```sh
mavlink stream -d /dev/ttyS4 -s ATTITUDE -r 2
```

还原默认：

```sh
mavlink stream -d /dev/ttyS4 -s ATTITUDE -r -1
```

---

## 9. 方法五：长期调整 MAVLink instance 模式和总速率

### 9.1 `MAV_N_MODE`

`MAV_N_MODE` 决定某个 MAVLink instance 默认启用哪些 streams 和频率。

PX4 参数定义里说明，`MAV_${i}_MODE` 定义 streamed messages 和发送频率的集合，常见值包括：[^px4_module_yaml]

```text
0  Normal
2  Onboard
7  Minimal
8  External Vision
11 Onboard Low Bandwidth
13 Low Bandwidth
```

你当前：

```text
instance #0
mode: Normal
```

如果这是和伴随计算机通信的低带宽链路，可以考虑：(更差了)

```sh
param show MAV_0_MODE
param set MAV_0_MODE 11
param save
reboot
```

`11` 是：

```text
Onboard Low Bandwidth
```

如果你的固件版本不支持该值，先不要硬改，改 stream 更稳妥。

---

### 9.2 `MAV_N_RATE`

`MAV_N_RATE` 是该 MAVLink instance 的最大 MAVLink 发送速率，单位 B/s。PX4 参数定义中说明，如果各 stream 总速率超过该限制，PX4 会自动降低各 stream 发送率；如果设为 0，则使用半理论带宽，即 `baudrate / 20`。[^px4_module_yaml]

查看当前值：

```sh
param show MAV_0_RATE
```

设置为 1200 B/s：

```sh
param set MAV_0_RATE 1200
param save
reboot
```

还原为之前的值，例如之前是 0：

```sh
param set MAV_0_RATE 0
param save
reboot
```

注意：

```text
MAV_0_RATE 只限制 PX4 发出去的 tx 流量。
它不限制 MAVROS 发给 PX4 的 rx 流量。
```

如果你的主要问题是 `msgid 350 Rate 43.6 Hz`，必须改 ROS 发送端频率。

---

## 10. 方法六：使用 MAV_CMD_SET_MESSAGE_INTERVAL

### 10.1 适用场景

MAVLink 标准允许用 `MAV_CMD_SET_MESSAGE_INTERVAL` 请求某个消息按指定频率发送；参数 2 是发送间隔，单位微秒。[^mavlink_request]

这个方法适合：

```text
MAVROS / pymavlink / MAVSDK 从外部请求 PX4 改变某个 MAVLink 消息发送频率。
```

对于你现在能直接进 PX4 shell 的情况，优先用：

```sh
mavlink stream -d /dev/ttyS4 -s <STREAM_NAME> -r <Hz>
```

更直接。

---

### 10.2 pymavlink 示例：请求某个消息 1 Hz

```python
from pymavlink import mavutil

conn = mavutil.mavlink_connection('/dev/ttyUSB0', baud=57600)
conn.wait_heartbeat()

# 例如请求 BATTERY_STATUS，msgid = 147，频率 1 Hz
message_id = 147
interval_us = 1000000  # 1 Hz

conn.mav.command_long_send(
    conn.target_system,
    conn.target_component,
    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
    0,
    message_id,
    interval_us,
    0, 0, 0, 0, 0
)
```

---

### 10.3 关闭 / 还原

常见语义：

```text
interval_us > 0
    设置发送间隔。

interval_us = 0
    恢复默认频率。

interval_us = -1
    禁用该消息。
```

但具体飞控版本对某些消息的支持可能不一致。如果 PX4 shell 能直接使用 `mavlink stream`，优先用 PX4 命令。

---

## 11. 是否应该改 PX4 代码？改哪一层？

### 11.1 不建议为了关 MAVLink 消息去停 uORB publisher

这是你之前的疑问：

```text
为什么不能直接改 PX4 代码，不发布对应的 uORB 消息？
```

答案是：可以改，但通常不是正确层级。

因为：

```text
uORB 是 PX4 内部模块通信。
MAVLink 是 PX4 对外通信。
```

一个 uORB topic 可能被 estimator、controller、logger、commander、navigator、mavlink 等多个模块同时使用。你为了不让 QGC 看到某条 MAVLink 消息而停止 uORB 发布，可能破坏 PX4 内部状态链。

---

### 11.2 想关闭 PX4 对外发送某个消息：改 MAVLink stream 层

位置通常在：

```text
src/modules/mavlink/streams/
src/modules/mavlink/mavlink_messages.cpp
```

逻辑是：

```text
uORB topic
  ↓
MavlinkStream 订阅
  ↓
send() 中编码为 MAVLink message
  ↓
发送到外部
```

所以要关对外输出，应该改 stream，而不是停 uORB publisher。

---

### 11.3 想阻止外部 DEBUG_FLOAT_ARRAY 进入 PX4 uORB：改 receiver 层

如果你只想让 PX4 不再把外部 `DEBUG_FLOAT_ARRAY` 写成 `debug_array`，应改：

```text
src/modules/mavlink/mavlink_receiver.cpp
```

但这不能减少：

```text
MAVROS → PX4 串口接收负载
```

因为消息已经通过串口进来了。

---

### 11.4 想阻止 MAVROS 消息出现在 QGC：关 forwarding

这是参数层，不需要改源码：

```sh
param set MAV_0_FORWARD 0
param save
reboot
```

---

### 11.5 想减少 MAVROS → PX4 负载：只能从发送端或消息格式解决

例如：

```text
1. 降低 /mavros/debug_value/send 频率。
2. 减少 data 字段数量。
3. 不要用高下标。
4. 换更轻量的 MAVLink 消息。
5. 提高串口波特率。
6. 改用自定义 MAVLink 消息。
```

PX4 端不发布 uORB，对这个方向的串口负载没有本质帮助。

---

## 12. 针对你当前实验的推荐操作流程

下面是建议你实际执行的顺序。

---

### 第 1 步：记录基线状态

执行：

```sh
mavlink status
mavlink status streams
```

ROS 侧执行：

```sh
ros2 topic hz /mavros/debug_value/send
ros2 topic hz /mavros/debug_value/debug_float_array
```

把输出保存下来。

重点记录：

```text
transport protocol
baudrate
Forwarding
mode
tx
rx
rx loss
tx rate mult
msgid 350 Rate
ping mean
ping max
```

---

### 第 2 步：降低 ROS 发送频率到 10 Hz

在你的转发节点里改成：

```text
10 Hz
```

验证：

```sh
ros2 topic hz /mavros/debug_value/send
mavlink status
```

目标：

```text
msgid 350 Rate ≈ 10 Hz
rx 明显下降
ping mean 下降
```

如果这一步后链路就明显健康，后面可以少做。

---

### 第 3 步：关闭 PX4 forwarding

执行：

```sh
param show MAV_0_FORWARD
param set MAV_0_FORWARD 0
param save
reboot
```

重启后：

```sh
mavlink status
```

确认：

```text
Forwarding: Off
```

还原：

```sh
param set MAV_0_FORWARD 1
param save
reboot
```

---

### 第 4 步：临时关闭不需要的 PX4 streams

先看：

```sh
mavlink status streams
```

然后逐条关闭不必要的。建议一次只改几条，改完就观察，不要一次全关。

示例：

```sh
mavlink stream -d /dev/ttyS4 -s GPS_RAW_INT -r 0
mavlink stream -d /dev/ttyS4 -s NAV_CONTROLLER_OUTPUT -r 0
mavlink stream -d /dev/ttyS4 -s POSITION_TARGET_LOCAL_NED -r 0
mavlink stream -d /dev/ttyS4 -s ATTITUDE_TARGET -r 0
mavlink stream -d /dev/ttyS4 -s VFR_HUD -r 0
```

观察：

```sh
mavlink status
```

还原默认：

```sh
mavlink stream -d /dev/ttyS4 -s GPS_RAW_INT -r -1
mavlink stream -d /dev/ttyS4 -s NAV_CONTROLLER_OUTPUT -r -1
mavlink stream -d /dev/ttyS4 -s POSITION_TARGET_LOCAL_NED -r -1
mavlink stream -d /dev/ttyS4 -s ATTITUDE_TARGET -r -1
mavlink stream -d /dev/ttyS4 -s VFR_HUD -r -1
```

---

### 第 5 步：如果仍不健康，提高链路能力

如果你必须高频发送动捕数据，57600 波特率不够。

可选方案：

```text
1. 使用更高波特率，例如 921600。
2. 使用 USB 或 Ethernet/UDP。
3. 不走 DEBUG_FLOAT_ARRAY，改用更轻量的自定义 MAVLink 消息。
4. 直接在 ROS 端完成卡尔曼融合，不把完整动捕数据塞进 PX4。
```

如果你改串口波特率，涉及：

```text
PX4 参数里的 SER_*_BAUD
MAVROS fcu_url 波特率
物理链路是否支持
```

不要只改一边。

---

## 13. 命令速查表：操作与还原

| 目标 | 操作命令 | 还原命令 |
|---|---|---|
| 查看链路状态 | `mavlink status` | 无需还原 |
| 查看 streams | `mavlink status streams` | 无需还原 |
| 关闭某 stream | `mavlink stream -d /dev/ttyS4 -s <STREAM> -r 0` | `mavlink stream -d /dev/ttyS4 -s <STREAM> -r -1` |
| 降低某 stream 到 2 Hz | `mavlink stream -d /dev/ttyS4 -s <STREAM> -r 2` | `mavlink stream -d /dev/ttyS4 -s <STREAM> -r -1` |
| 长久关闭 forwarding | `param set MAV_0_FORWARD 0 && param save && reboot` | `param set MAV_0_FORWARD 1 && param save && reboot` |
| 查看当前 mode | `param show MAV_0_MODE` | 无需还原 |
| 改成低带宽模式 | `param set MAV_0_MODE 11 && param save && reboot` | `param set MAV_0_MODE <原值> && param save && reboot` |
| 查看当前 rate | `param show MAV_0_RATE` | 无需还原 |
| 降低 TX 总速率 | `param set MAV_0_RATE 1200 && param save && reboot` | `param set MAV_0_RATE <原值> && param save && reboot` |
| 观察 debug_array | `listener debug_array` | 无需还原 |
| 观察 uORB 频率 | `uorb top` | 无需还原 |
| ROS 侧看发送频率 | `ros2 topic hz /mavros/debug_value/send` | 无需还原 |

---

## 14. 常见误区

### 误区 1：`/mavros/debug_value/debug_float_array` 的频率会影响 MAVROS 发给 PX4 的频率

错。

```text
/send 是 ROS → MAVLink 的入口。
/debug_float_array 是 MAVLink → ROS 的出口。
```

要降低 MAVROS → PX4 的负载，改 `/mavros/debug_value/send` 的发布频率。

---

### 误区 2：QGC 里看到 DEBUG_FLOAT_ARRAY，就说明 PX4 自己发布了它

不一定。

如果前面是：

```text
191 DEBUG_FLOAT_ARRAY
```

更可能是 MAVROS / onboard computer 发出来的。

如果是：

```text
1 DEBUG_FLOAT_ARRAY
```

才更像 PX4 autopilot 自己发出来的。

还要考虑 forwarding。

---

### 误区 3：关闭 uORB publisher 就能减少链路负载

大部分情况下错。

如果消息已经从 MAVROS 通过串口进了 PX4，PX4 不发布 uORB 也无法减少串口 RX 负载。

要减 MAVROS → PX4 负载，只能改发送端频率、消息大小或物理链路。

---

### 误区 4：DEBUG_FLOAT_ARRAY 的大小由最后一个 data 下标决定

不准确。

MAVLink 标准定义的是 `data[58]`。MAVLink 2 只是会裁掉 payload 末尾连续为 0 的字节。[^mavlink_serialization]

因此：

```text
不要在高下标放非零值。
有效数据从 data[0] 开始连续放。
```

---

### 误区 5：关闭 PX4 自己发出的消息就能解决所有负载问题

不一定。

关闭 PX4 streams 主要降低：

```text
PX4 → 外部
```

如果主要负载来自：

```text
MAVROS → PX4
```

比如你当前的 `msgid 350 Rate 43.6 Hz`，那必须改 MAVROS 发送端。

---

## 15. 针对当前实验的最终推荐配置

第一版建议：

```text
1. /mavros/debug_value/send 发送频率：10 Hz。
2. DEBUG_FLOAT_ARRAY 只使用 data[0] ~ data[11]。
3. data[12] ~ data[57] 保持 0。
4. MAV_0_FORWARD = 0。
5. 非必要 PX4 streams 降频或关闭。
6. 保留 HEARTBEAT、SYS_STATUS、COMMAND_ACK、TIMESYNC、IMU 相关消息。
7. 用 mavlink status 观察 ping mean、rx loss、rate mult。
```

达到下面状态后再继续卡尔曼融合实验：

```text
msgid 350 Rate ≈ 10 Hz 或 20 Hz
rx loss < 0.5%
txerr = 0
tx rate mult > 0.95
ping mean < 100~200 ms
ping max 不再频繁超过 500 ms
QGC 不再明显卡顿
```

如果做不到，先不要继续调滤波器。通信链路不稳定会让时间同步、数据延迟、丢包全部变成滤波误差。

---

## 16. 参考资料

[^px4_modules]: PX4 Modules Reference: Communication，`mavlink` 模块说明、`mavlink status`、`mavlink stream`、`rate mult`、`-r 0/-1` 等命令说明。https://docs.px4.io/main/en/modules/modules_communication

[^px4_peripherals]: PX4 MAVLink Peripherals，`MAV_X_FORWARD`、`MAV_X_RATE` 等参数说明。https://docs.px4.io/main/en/peripherals/mavlink_peripherals

[^px4_module_yaml]: PX4 `src/modules/mavlink/module.yaml`，`MAV_${i}_MODE`、`MAV_${i}_RATE`、`MAV_${i}_FORWARD` 参数定义。https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/mavlink/module.yaml

[^mavlink_serialization]: MAVLink Packet Serialization，MAVLink 2 payload 末尾零字节截断说明。https://mavlink.io/en/guide/serialization.html

[^mavlink_common]: MAVLink Common Message Set，`DEBUG_FLOAT_ARRAY` 消息定义。https://mavlink.io/en/messages/common.html#DEBUG_FLOAT_ARRAY

[^mavlink_request]: MAVLink How to Request & Stream Messages，`MAV_CMD_SET_MESSAGE_INTERVAL` 用法。https://mavlink.io/en/mavgen_python/howto_requestmessages.html

[^mavros_debug]: MAVROS ROS2 `debug_value` 插件源码，`~/send` subscriber、`~/debug_float_array` publisher、`TYPE_DEBUG_FLOAT_ARRAY` 发送逻辑。https://raw.githubusercontent.com/mavlink/mavros/ros2/mavros_extras/src/plugins/debug_value.cpp
