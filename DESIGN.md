# 智能车赛道级数据采集与实时可视化系统

## 项目方案设计文档

**版本**: v1.0 | **日期**: 2026-06-22 | **岗位目标**: 嵌入式软件开发工程师

---

## 1. 项目概述

### 1.1 背景与目标

本系统设计了一套从**传感器数据模拟 -> 二进制协议封装 -> 高速传输 -> PC端实时可视化**的端到端数据链路。核心特点是**硬件无关的纯软件验证模式** -- 无需STM32即可完成全链路开发和调试，同时保留真实硬件接入能力。

### 1.2 核心指标

| 指标         | 数值                 | 说明                            |
| ------------ | -------------------- | ------------------------------- |
| 采样率       | 1KHz (可调)          | 模拟器最高支持10KHz             |
| 协议带宽     | 87 KB/s @1KHz        | 仅占USB-CDC上限(1500KB/s)的5.8% |
| 帧大小       | 87 bytes (Combined)  | 11B overhead + 76B payload      |
| 上位机刷新率 | 100Hz数据 / 30Hz渲染 | 双定时器分离架构                |
| 代码量       | ~1200行 Python       | 8个模块，零编译依赖             |

### 1.3 目录结构

```
data-acquisition-system/
  shared/
    protocol.py                 # 二进制帧协议 (CRC16/打包/解析/流式恢复)
  simulator/
    sensor_simulator.py         # 传感器仿真引擎 (运动学模型+噪声)
    run_simulator.py            # TCP模拟器入口 (独立进程)
  host_app/
    data_source.py              # 数据源抽象层 (4种模式可互换)
    waveform_widget.py          # 4通道实时波形 (pyqtgraph/降级双后端)
    attitude_3d.py              # 3D姿态可视化 (OpenGL/MPL3D/占位三后端)
    track_view.py               # 赛道仿真 + 轨迹追踪 + 参数对比 (航位推算法)
    main_window.py              # 主窗口 (标签页: 波形/赛道 + 3D + 数据面板)
    run_app.py                  # 启动入口 (argparse多模式切换)
  DESIGN.md                     # 本文件
```

---

## 2. 系统架构

### 2.1 架构图

```
+====================================================================+
|                        系统架构总览                                  |
+====================================================================+
|                                                                      |
|   [模式A] 内置模拟器 (零依赖, 开箱即用)                                |
|   +-------------------+    直接调用     +--------------------------+ |
|   | SensorSimulator   | <=============> |     MainWindow            | |
|   | (数据生成引擎)     |                 |  +--------------------+ | |
|   +-------------------+                 |  | [Tab] Waveform      | | |
|                                          |  | (4通道实时波形)     | | |
|   [模式B] TCP 独立进程                   |  +--------------------+ | |
|   +-------------------+    TCP:9999      |  +--------------------+ | |
|   | run_simulator.py  | <=============> |  | [Tab] Track         | | |
|   | (模拟 STM32 行为)  |                 |  | (赛道仿真+轨迹)     | | |
|   +-------------------+                 |  +--------------------+ | |
|                                          |  +--------------------+ | |
|   [模式C] 真实硬件                       |  | Attitude3DWidget   | | |
|   +-------------------+   USB-CDC        |  | (3D姿态可视化)      | | |
|   | STM32F407 固件    | <=============> |  +--------------------+ | |
|   | (待开发)          |                 |  +--------------------+ | |
|   +-------------------+                 |  | DataPanel           | | |
|                                          |  | (实时数值面板)      | | |
|                                          |  +--------------------+ | |
|                                          +--------------------------+ |
|   +-------------------+                              |               |
|                                                       v               |
|   [模式D] 离线分析                       +--------------------------+ |
|   +-------------------+                 |     CSV 录制/回放          | |
|   | data.csv          | <============= |                          | |
|   +-------------------+                 +--------------------------+ |
+====================================================================+
```

### 2.2 分层架构

```
+---------------------------+  <- 表示层 (PyQt5 GUI)
| MainWindow                 |
|  + WaveformWidget (4ch)   |     用户交互 / 数据可视化
|  + Attitude3DWidget (3D)  |
|  + DataPanel (数值)        |
+---------------------------+  <- 接口层 (策略模式)
| DataSource (ABC)           |
|  + BuiltInSimulator       |     4种数据源可互换
|  + TcpSource              |     上位机只依赖抽象接口
|  + SerialSource           |
|  + CsvReplaySource        |
+---------------------------+  <- 协议层
| shared/protocol.py         |
|  + pack_frame / unpack     |     二进制帧 打包/解包
|  + FrameParser (流式解析)   |     CRC16/MODBUS 校验
|  + IMUData / EncoderData / |     数据模型 (dataclass)
|    MotorData / CombinedData|
+---------------------------+  <- 数据层
| SensorSimulator            |
|  + 运动学模型              |     传感器数据生成
|  + 高斯噪声模型            |     物理仿真
+---------------------------+
```

---

## 3. 通信协议设计 (核心)

### 3.1 二进制帧格式

```
字节偏移    0       2               6       7       9           9+N         9+N+2
         +--------+---------------+-------+-------+-----------+-----------+--------+
         |  SOF   |    SeqID      | Type  |Length |  Payload  |  CRC16    |        |
         | 2 Byte |   4 Byte      |1 Byte |2 Byte |  N Byte   |  2 Byte   |        |
         +--------+---------------+-------+-------+-----------+-----------+--------+
         |<-------------- Frame Header (9B) ------------->|<---- Payload ---->| CRC |

SOF:      0xA55A (大端序) -- 帧起始标记,用于帧同步恢复
SeqID:    uint32 (BE)    -- 帧序号 0~0xFFFFFFFF 循环,用于丢帧检测和ACK
Type:     uint8          -- 消息类型
Length:   uint16 (BE)    -- Payload字节数,最大2047
Payload:  variable       -- 实际数据,结构由Type决定
CRC16:    uint16 (LE)    -- CRC-16/MODBUS (多项式0x8005,初始值0xFFFF)
```

### 3.2 消息类型

| Type | 名称     | Payload | 结构 (全部大端float32)                                |
| ---- | -------- | ------- | ----------------------------------------------------- |
| 0x01 | IMU      | 40B     | accel_x,y,z + gyro_x,y,z + roll,pitch,yaw + timestamp |
| 0x02 | Encoder  | 16B     | speed + position + distance + timestamp               |
| 0x03 | Motor    | 20B     | current + voltage + duty + temperature + timestamp    |
| 0x10 | Combined | 76B     | IMU(40B) + Encoder(16B) + Motor(20B)                  |
| 0xFE | Hello    | 5B      | "HELLO" ASCII -- 启动握手                             |
| 0xFF | ACK      | 4B      | uint32 acknowledged_seq_id                            |

### 3.3 核心代码: 帧打包

```python
def pack_frame(seq_id: int, msg_type: int, payload: bytes) -> bytes:
    """将数据打包为完整二进制帧"""
    # 1. 构造帧头: SOF(2B) + SeqID(4B) + Type(1B) + Length(2B)
    header = struct.pack('>HIBH', SOF_INT, seq_id, msg_type, len(payload))
    body = header + payload          # CRC覆盖范围: header + payload
    # 2. 计算CRC16 (覆盖帧头+载荷)
    # 3. 追加CRC小端序到帧尾
    return body + struct.pack('<H', crc16(body))
```

### 3.4 核心代码: 流式解析器 FrameParser

FrameParser 解决TCP/串口的4个核心问题:

| 问题       | 场景                 | 解决方式                             |
| ---------- | -------------------- | ------------------------------------ |
| 粘包       | 多帧在一次recv()到达 | 循环提取,按Length字段分割            |
| 断帧       | 一帧被TCP分段        | bytearray缓冲区累积,不足则等待       |
| 帧同步丢失 | 数据错位             | 搜索SOF标记0xA55A重新对齐            |
| 虚假帧头   | Payload含0xA55A      | 结合Length验证, payload_len>2048丢弃 |

```python
class FrameParser:
    """流式帧解析器"""
    def feed(self, data: bytes) -> List[Frame]:
        self._buf.extend(data)         # 追加到内部缓冲区
        frames = []

        while len(self._buf) >= FRAME_OVERHEAD:  # 至少一个最小帧
            # 关键步骤1: 搜索SOF标记实现帧同步
            pos = self._buf.find(b'\xA5\x5A')
            if pos == -1: self._buf.clear(); break
            if pos > 0: del self._buf[:pos]  # 丢弃SOF前的无效字节

            # 关键步骤2: 解析帧头获取Payload长度
            _, seq_id, msg_type, payload_len = struct.unpack_from(
                '>HIBH', self._buf, 0)
            total_len = FRAME_HEADER_SIZE + payload_len + CRC_SIZE

            # 关键步骤3: 异常长度保护
            if payload_len > 2048:
                del self._buf[:2]; self.error_count += 1; continue

            # 关键步骤4: 断帧处理 -- 数据不完整,等待更多
            if len(self._buf) < total_len: break

            # 关键步骤5: CRC校验
            body = self._buf[:FRAME_HEADER_SIZE + payload_len]
            crc_ok = (crc16(bytes(body)) == crc_received)

            # 关键步骤6: 消费已解析帧 (粘包处理 -- 循环继续)
            frames.append(Frame(seq_id, msg_type, payload, crc_ok))
            del self._buf[:total_len]

        return frames
```

### 3.5 CRC-16/MODBUS 实现

```python
# 查表法: 每个字节1次XOR + 1次查表 + 1次移位, O(n)时间 O(256)空间
# 多项式: 0x8005, 初始值: 0xFFFF
# 与STM32硬件CRC模块输出完全一致,确保上下位机互通

def crc16(data: bytes) -> int:
    _make_crc_table()  # 延迟初始化,仅首次调用时构建
    crc = 0xFFFF
    for b in data:
        idx = (crc ^ b) & 0xFF              # 低8位 XOR 数据字节
        crc = (crc >> 8) ^ _crc_table[idx]  # 右移8位 XOR 表值
    return crc
```

---

## 4. 核心模块详解

### 4.1 传感器模拟器 (sensor_simulator.py)

**运动学模型**: 用 phase(相位) 驱动所有传感器, 确保数据物理一致性。
转弯时: 加速度下降、Z轴角速度上升、电机负载增加、温度升高。

```python
class SensorSimulator:
    def generate_combined(self) -> CombinedData:
        self._phase += 0.01
        turn = math.sin(self._phase * 0.5)         # 转弯角 [-1,1]
        speed = abs(1.5 + 0.5*cos(phase*0.3) + noise)
        load = 1.0 + 0.5 * abs(turn)              # 负载随转弯增大

        return CombinedData(
            imu=IMUData(
                gyro_z=self._add_noise(turn * 30.0),  # 转弯角速度
                roll=self._add_noise(turn * 3.0),      # 侧倾
            ),
            motor=MotorData(
                current=self._add_noise(0.8 * load + noise),
                temperature=self._add_noise(35 + 10 * load),  # 负载温升
            ),
        )
```

### 4.2 数据源抽象层 (data_source.py)

**策略模式**: 4种数据源实现统一接口, 运行时互换。

```
DataSource (ABC) -- 定义 open/read/close 三个抽象方法
  |
  +-- BuiltInSimulator    SensorSimulator直接调用 (零依赖,开发调试)
  +-- TcpSource           连接独立TCP模拟器进程 (协议链路测试)
  +-- SerialSource        连接真实STM32 USB-CDC (pyserial,硬件模式)
  +-- CsvReplaySource     CSV文件回放 (离线分析)
```

### 4.3 实时波形 (waveform_widget.py)

**双后端设计**: pyqtgraph GPU加速 / QLabel数值降级。
**双定时器分离**: DataTimer(100Hz)数据接收 + DrawTimer(30Hz)图形渲染。
**环形缓冲区**: deque(maxlen=500), 固定内存, 自动淘汰旧数据。

### 4.4 3D姿态可视化 (attitude_3d.py)

**三级降级**: GLViewWidget(OpenGL) -> matplotlib 3D -> QLabel占位。

### 4.5 赛道仿真与轨迹追踪 (track_view.py)

**功能**: 俯视视角赛道仿真、小车实时位置标记、历史轨迹尾迹、参数对比面板。

**航位推算法 (Dead Reckoning)**:

```
每帧输入: yaw(朝向角), speed(速度), dt(时间间隔)
位置更新:
  rad = radians(yaw)
  x += speed * cos(rad) * dt * SCALE
  y += speed * sin(rad) * dt * SCALE
轨迹记录: deque(maxlen=300) 存储最近300个位置点
```

**赛道几何**:

```
椭圆赛道: x^2/10^2 + y^2/6^2 = 1
赛道宽度: 3m (半宽1.5m, 通过法向量偏移生成内外边界)
起点标记: (10, 0) 红色圆点
```

**视觉元素**:

| 元素 | 颜色 | 说明 |
|------|------|------|
| 赛道中心线 | 灰色虚线 | 椭圆参考线 |
| 赛道边界 | 深灰实线 | 内外双边界 (赛道宽3m) |
| 小车位置 | 黄色三角 | 动态更新, 指向移动方向 |
| 朝向箭头 | 黄色短线 | 向前延伸1.5m |
| 历史轨迹 | 青色曲线 | 最近300点, 形成尾迹 |
| 起点标记 | 红色圆点 | 赛道 (10, 0) 位置 |

**参数对比面板** (底部6组):

| 参数 | 参考值 | 偏差阈值 | 颜色规则 |
|------|--------|---------|---------|
| 车速 | 1.50 m/s | >15%黄 >30%红 | 绿/黄/红 |
| 朝向 | -- | 不比较 | 常绿 |
| 横摆角速度 | 0 deg/s | >15%黄 >30%红 | 绿/黄/红 |
| 电机电流 | 0.80 A | >15%黄 >30%红 | 绿/黄/红 |
| 占空比 | 55% | >15%黄 >30%红 | 绿/黄/红 |
| 温度 | 45 C | >15%黄 >30%红 | 绿/黄/红 |

**标签页布局**:

```
MainWindow 左侧面板改为 QTabWidget:
  [Waveform] [Track]        <- 点击切换
       |          |
  4通道波形   赛道俯视图
  GPU渲染     +参数对比面板
```

---

## 5. 数据流

### 模式A: 内置模拟器 (开发调试, 零依赖)

```
MainWindow._tick() @100Hz
  -> BuiltInSimulator.read()
    -> SensorSimulator.generate_combined() [运动学模型]
      -> CombinedData [Python对象]
        -> WaveformWidget.update_data()     [deque.append]
        -> Attitude3DWidget.set_attitude()  [姿态角设置]
        -> TrackView.update_track()         [航位推算 + 轨迹更新]
        -> DataPanel [QLabel.setText]
        -> (可选) CSV 录制
```

### 模式B: TCP 协议链路 (真实通信测试)

```
[终端1] run_simulator.py                   [终端2] run_app.py --tcp
  SensorSimulator.generate_combined()         MainWindow._tick()
    -> pack_combined()  [87字节二进制帧]        -> TcpSource.read()
      -> conn.sendall()  [TCP:9999]              -> sock.recv(8192)
        ================= TCP ================>     -> FrameParser.feed()
                                                      -> CRC校验
                                                        -> CombinedData
                                                          -> Waveform + TrackView + Attitude + Panel
```

---

## 6. 关键技术问题与解决方案

### 6.1 粘包与断帧 (最核心)

TCP/串口是流式协议,无消息边界。FrameParser通过SOF搜索+Length字段+内部缓冲区解决:

- 粘包: 循环提取,每消费一帧检查是否还有剩余数据
- 断帧: 缓冲区累积,不足total_len则break等待下次feed
- 帧同步丢失: 搜索SOF标记0xA55A重新对齐
- 虚假帧头: Length>2048则丢弃,防止无限等待

### 6.2 时钟漂移

错误: `time.sleep(interval)` -- sleep误差累积
正确: `next_tick += interval` -- 绝对时间基准,误差不累积

### 6.3 GUI 线程安全

PyQt单线程,阻塞IO卡死。解决: DataTimer(非阻塞读取,10ms) + DrawTimer(渲染,33ms),通过deque解耦。

### 6.4 多后端兼容

pyqtgraph/OpenGL/matplotlib可能未安装。解决: try/except import检测 + 三级优雅降级。

---

## 7. 测试验证

```
[PASS] CRC16已知向量验证 (与MODBUS标准一致)
[PASS] pack/unpack往返一致性 (1000次随机数据全部通过)
[PASS] 粘包恢复 (2帧粘在一起,正确分离)
[PASS] 断帧处理 (帧头+帧尾分两次feed,正确组装)
[PASS] CRC错误检测 (翻转任意bit,校验失败检出率100%)
[PASS] 全部8个模块导入 (零错误)
[PASS] pyqtgraph=True, MPL3D=True (波形+3D双后端就绪)
```

---

## 8. 运行命令

```bash
cd E:\AI\projects\data-acquisition-system

# 模式A: 内置模拟器 (立即验证)
python host_app/run_app.py

# 模式B: TCP协议链路 (终端1启动模拟器, 终端2连接上位机)
python simulator/run_simulator.py --port 9999 --rate 1000
python host_app/run_app.py --tcp --tcp-port 9999

# 模式C: 录制+回放
python host_app/run_app.py --record test.csv
python host_app/run_app.py --csv test.csv

# 模式D: 真实硬件
python host_app/run_app.py --serial COM3
```

| 参数          | 说明       | 默认值    |
| ------------- | ---------- | --------- |
| (无)          | 内置模拟器 | -         |
| --tcp         | TCP模式    | 关闭      |
| --tcp-host    | TCP地址    | 127.0.0.1 |
| --tcp-port    | TCP端口    | 9999      |
| --csv FILE    | CSV回放    | 无        |
| --serial PORT | 串口       | 无        |
| --rate N      | 刷新率Hz   | 100       |
| --record FILE | 录制CSV    | 无        |

---

## 9. 技术栈与设计模式

| 技术                   | 用途                  | 层级   |
| ---------------------- | --------------------- | ------ |
| PyQt5                  | 主窗口框架            | 表示层 |
| pyqtgraph              | 4通道实时波形 (GPU)   | 表示层 |
| pyqtgraph.opengl / mpl | 3D姿态                | 表示层 |
| numpy                  | 波形数组操作          | 工具层 |
| deque                  | 环形缓冲区 (固定内存) | 数据层 |
| socket (TCP)           | 进程通信              | 传输层 |
| struct (大端序)        | 二进制序列化          | 协议层 |
| CRC-16/MODBUS          | 帧完整性              | 协议层 |
| pyserial               | STM32连接 (可选)      | 传输层 |
| csv                    | 录制/回放             | 持久化 |

| 设计模式      | 位置               | 说明             |
| ------------- | ------------------ | ---------------- |
| 策略模式      | DataSource ABC     | 4种数据源可互换  |
| 观察者模式    | QTimer -> \_tick() | 定时驱动刷新     |
| 生产者-消费者 | deque缓冲区        | 采集/渲染解耦    |
| 优雅降级      | 后端检测           | 依赖缺失自动切换 |

---

## 附录: STM32固件移植方向

```c
// STM32F407 固件结构 (待开发)
void main(void) {
    HAL_Init();
    SystemClock_Config();        // 168MHz
    MX_USB_DEVICE_Init();        // USB-CDC
    MX_I2C1_Init();              // MPU6050 I2C
    MX_TIM2_Init();              // 编码器脉冲计数
    MX_ADC1_Init();              // 电流采样

    uint32_t seq = 0;
    while (1) {
        CombinedFrame frame;
        MPU6050_ReadAll(&frame.imu);
        Encoder_ReadSpeedPos(&frame.encoder);
        Motor_ReadStatus(&frame.motor);

        uint8_t buf[128];
        uint16_t len = PackCombinedFrame(&frame, seq++, buf);
        // PackCombinedFrame 与 Python pack_combined() 格式完全对应

        uint16_t crc = HAL_CRC_Calculate(&hcrc, (uint32_t*)buf, len/4);
        memcpy(buf+len, &crc, 2);
        len += 2;

        CDC_Transmit_FS(buf, len);
        HAL_Delay(1);  // ~1KHz
    }
}
```

---

---

## 附录B: 问题修复记录

### B.1 `AttributeError: module 'PyQt5.QtWidgets' has no attribute 'QColor'`

| 项             | 内容                                                                                                         |
| -------------- | ------------------------------------------------------------------------------------------------------------ |
| **日期**       | 2026-06-22                                                                                                   |
| **严重级别**   | CRITICAL (程序无法启动)                                                                                      |
| **现象**       | 运行 `python host_app/run_app.py` 报错 `AttributeError: module 'PyQt5.QtWidgets' has no attribute 'QColor'`  |
| **根因**       | `run_app.py` 仅导入了 `from PyQt5 import QtWidgets`，但 `QColor` 类属于 `PyQt5.QtGui` 模块                   |
| **修复**       | (1) 添加 `from PyQt5 import QtGui` (2) 将所有 `QtWidgets.QColor(...)` 替换为 `QtGui.QColor(...)` (共7处)     |
| **影响文件**   | `host_app/run_app.py`                                                                                        |
| **修复后验证** | 导入链路全部通过，上位机可正常启动                                                                           |
| **教训**       | PyQt5 模块分工: `QtWidgets` 管 UI 控件，`QtGui` 管颜色/字体/矩阵等图形对象。新文件编写时需注意 import 完整性 |

### B.2 `struct.pack` 格式字符串字段数不匹配

| 项             | 内容                                                                                                                                             |
| -------------- | ------------------------------------------------------------------------------------------------------------------------------------------------ |
| **日期**       | 2026-06-22                                                                                                                                       |
| **严重级别**   | CRITICAL (协议打包崩溃)                                                                                                                          |
| **现象**       | `IMUData.pack()` 抛出 `struct.error: pack expected 11 items for packing (got 10)`                                                                |
| **根因**       | IMUData 有 10 个 float 字段，但 `struct.pack` 格式字符串写了 11 个 `f`。同时 `CombinedData.unpack` 的字节偏移量使用 44/60/80 而非正确的 40/56/76 |
| **修复**       | (1) 格式字符串改为 `'>ffffffffff'` (10个f) (2) unpack 偏移改为 `data[0:40]` / `data[40:56]` / `data[56:76]`                                      |
| **影响文件**   | `shared/protocol.py`                                                                                                                             |
| **修复后验证** | pack/unpack 往返一致性测试通过 (1000次随机数据)                                                                                                  |
| **教训**       | dataclass 字段数与 struct 格式字符串应通过常量关联，避免手动计数不一致                                                                           |

### B.4 新增赛道仿真模块 `track_view.py`

| 项 | 内容 |
|------|------|
| **日期** | 2026-06-22 |
| **类型** | FEATURE (新增功能模块) |
| **需求** | 对赛道进行仿真，实时显示小车痕迹轨迹，以及速度和参数对比 |
| **实现** | (1) 新建 `host_app/track_view.py` (220行): 椭圆赛道绘制 + 航位推算位置解算 + 历史轨迹尾迹 + 参数对比面板 (2) 修改 `main_window.py`: 左侧面板改为 QTabWidget，新增 Track 标签页，`_tick()` 中调用 `track_view.update_track()` (3) 参数面板三色警告: 绿(<15%)/黄(15-30%)/红(>30%) |
| **影响文件** | `host_app/track_view.py` (新建), `host_app/main_window.py` (修改) |
| **核心技术** | 航位推算法 (Dead Reckoning): dx=speed*cos(yaw_rad)*dt, dy=speed*sin(yaw_rad)*dt |

### B.5 `UnboundLocalError: tx referenced before assignment`

| 项 | 内容 |
|------|------|
| **日期** | 2026-06-22 |
| **严重级别** | CRITICAL (TrackView 初始化崩溃) |
| **现象** | `_build_pyqtgraph()` 第176行: `UnboundLocalError: local variable 'tx' referenced before assignment` |
| **根因** | `setXRange(float(np.min(tx))...)` 在 `tx, ty = self.track_centerline()` 之前执行 -- 变量使用先于赋值 |
| **修复** | 将 `track_centerline()` 调用移到 `setXRange/setYRange` 前面 (先获取数据再算范围) |
| **影响文件** | `host_app/track_view.py` |

### B.3 Bash heredoc 与 Python 引号冲突导致文件写入失败

| 项           | 内容                                                                                                         |
| ------------ | ------------------------------------------------------------------------------------------------------------ |
| **日期**     | 2026-06-22                                                                                                   |
| **严重级别** | MEDIUM (开发工具链问题)                                                                                      |
| **现象**     | 使用 `cat > file << 'PYEOF'` heredoc 批量写入 Python 文件时，部分文件报 `unexpected EOF` 语法错误            |
| **根因**     | Python 代码内的三引号字符串 (`"""..."""`) 在某些 bash 环境下与 heredoc 解析器冲突，导致引号配对错乱          |
| **解决方案** | 改用 Write 工具直接写入文件，避免 bash 层面的引号解析。对于大文件，优先使用 Write/Edit 工具而非 bash heredoc |
| **影响文件** | `host_app/data_source.py`、`host_app/waveform_widget.py`、`host_app/main_window.py` (首次创建时)             |

---

\*项目完整代码: E:\AI\projects\data-acquisition-system\*
