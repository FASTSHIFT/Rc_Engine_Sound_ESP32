# RC Engine Sound ESP32 项目分析报告

## 1. 项目概述

**RC Engine Sound ESP32** 是一个基于 ESP32 微控制器的 RC（遥控）车辆引擎声音与灯光控制器。它能够实时模拟各种车辆的引擎声音（卡车、跑车、拖拉机、挖掘机、坦克等），并同步控制灯光效果，为 RC 模型车提供逼真的声音体验。

- **作者**: TheDIYGuy999
- **当前版本**: 9.15.0-b5
- **支持车辆**: 100+ 种预设车辆声音配置
- **开发环境**: PlatformIO (VS Code) / Arduino IDE

---

## 2. 系统架构

### 2.1 整体架构图

```mermaid
graph TB
    subgraph "输入层"
        RC[RC 遥控器] --> |PWM/PPM/SBUS/IBUS/SUMD| INPUT[信号接收模块]
    end

    subgraph "ESP32 双核处理"
        subgraph "Core 1 - 主循环 loop()"
            INPUT --> DECODE[信号解码与校准]
            DECODE --> THROTTLE[油门映射 0-500]
            DECODE --> TRIGGERS[触发器处理<br/>喇叭/转向灯/刹车等]
            THROTTLE --> |中断触发| ISR1[硬件定时器0<br/>可变速率引擎音频]
            TRIGGERS --> |中断触发| ISR2[硬件定时器1<br/>固定速率附加音频]
        end

        subgraph "Core 0 - Task1code()"
            THROTTLE --> RPM[引擎质量模拟<br/>engineMassSimulation]
            RPM --> GEAR[自动变速箱<br/>档位选择]
            RPM --> ESC_OUT[ESC 电调输出]
            RPM --> LED[LED 灯光控制]
            RPM --> SHAKER[振动马达控制]
        end
    end

    subgraph "音频输出"
        ISR1 --> DAC1[DAC1 GPIO25<br/>引擎+涡轮+风扇]
        ISR2 --> DAC2[DAC2 GPIO26<br/>喇叭+刹车+换挡]
        DAC1 --> AMP[PAM8403 功放]
        DAC2 --> AMP
        AMP --> SPK[扬声器]
    end

    subgraph "其他输出"
        LED --> LEDS[12路 LED 灯光]
        ESC_OUT --> MOTOR[驱动电机]
        SHAKER --> VIBR[振动马达]
    end

    subgraph "无线通信"
        ESP_NOW[ESP-NOW] --> TRAILER[无线拖车控制]
        WIFI[WiFi AP] --> WEB[Web 配置界面<br/>192.168.4.1]
    end
```

### 2.2 双核任务分配

```mermaid
graph LR
    subgraph "Core 0 (Task1code)"
        A1[引擎物理模拟 2ms周期]
        A2[自动变速箱逻辑]
        A3[ESC 输出控制]
        A4[LED 灯光状态机]
        A5[振动马达 PWM]
    end

    subgraph "Core 1 (loop + ISR)"
        B1[RC 信号读取]
        B2[油门/方向解析]
        B3[Dashboard LCD 更新]
        B4[ESP-NOW 拖车通信]
        B5[硬件定时器0 ISR<br/>引擎声音采样]
        B6[硬件定时器1 ISR<br/>固定声音采样]
    end
```

---

## 3. 核心工作原理

### 3.1 声音生成算法

项目的核心创新在于 **可变速率 PCM 回放**：通过改变硬件定时器的中断频率来改变音频采样的回放速度，从而模拟引擎转速变化带来的音调变化。

```mermaid
flowchart TD
    A[RC 油门输入<br/>PWM 1000-2000μs] --> B[映射为 0-500<br/>currentThrottle]
    B --> C[引擎质量模拟<br/>加入惯性/加减速]
    C --> D[currentRpm<br/>0-500]
    D --> E[计算采样间隔<br/>engineSampleRate]
    E --> F[硬件定时器中断<br/>每次中断读取下一个采样点]
    F --> G[PCM 采样数据<br/>8bit signed char 数组]
    G --> H[DAC 输出<br/>0-255 模拟电压]
    H --> I[功放 → 扬声器]

    style E fill:#ff9,stroke:#333
    style F fill:#f9f,stroke:#333
```

#### 关键公式

```
采样间隔 = map(currentRpm, 0, 500, maxSampleInterval, minSampleInterval)

其中:
  maxSampleInterval = 4,000,000 / sampleRate          (怠速时，正常播放速度)
  minSampleInterval = 4,000,000 / sampleRate * 100 / MAX_RPM_PERCENTAGE  (最高转速)
```

**原理**: 
- RPM 低 → 定时器间隔大 → 采样播放慢 → 音调低（怠速声）
- RPM 高 → 定时器间隔小 → 采样播放快 → 音调高（高转速声）

### 3.2 多声道混音架构

```mermaid
flowchart LR
    subgraph "可变速率定时器 (Timer 0) → DAC1"
        E1[怠速声 idle] --> MIX1
        E2[加速声 rev] --> MIX1
        E3[涡轮声 turbo] --> MIX1
        E4[风扇声 fan] --> MIX1
        E5[增压器 charger] --> MIX1
        E6[液压泵 hydraulic] --> MIX1
        E7[轨道声 track] --> MIX1
        MIX1[混音器] --> DAC1_OUT["DAC1 输出<br/>a×0.8 + c×0.2 + d×0.2 + e×0.2 + f + g"]
    end

    subgraph "固定速率定时器 (Timer 1) → DAC2"
        F1[喇叭 horn] --> MIX2
        F2[警笛 siren] --> MIX2
        F3[倒车蜂鸣] --> MIX2
        F4[转向灯滴答] --> MIX2
        F5[泄压阀] --> MIX2
        F6[气刹声] --> MIX2
        F7[换挡声] --> MIX2
        F8[柴油爆震 knock] --> MIX2
        F9[轮胎尖叫] --> MIX2
        MIX2[混音器] --> DAC2_OUT["DAC2 输出<br/>a×0.8 + b×0.2 + c + d"]
    end
```

### 3.3 引擎状态机

```mermaid
stateDiagram-v2
    [*] --> OFF
    OFF --> STARTING: engineOn = true
    STARTING --> RUNNING: 启动音频播放完毕
    RUNNING --> STOPPING: engineOn = false
    STOPPING --> PARKING_BRAKE: 声音淡出完成
    PARKING_BRAKE --> OFF: 驻车制动声播放完毕
    
    state RUNNING {
        [*] --> Normal
        Normal --> JakeBraking: jakeBrakeRequest
        JakeBraking --> Normal: !jakeBrakeRequest
    }
```

### 3.4 怠速与加速声混合

```mermaid
graph TD
    RPM[currentRpm 0-500] --> CHECK{RPM > revSwitchPoint?}
    CHECK -->|是| BLEND[按比例混合]
    CHECK -->|否| IDLE_ONLY[90-100% 怠速声]
    
    BLEND --> |RPM 越高| MORE_REV[rev 声比例增大]
    BLEND --> |RPM < idleEndPoint| PARTIAL[部分混合]
    
    MORE_REV --> |RPM > idleEndPoint| FULL_REV[100% rev 声]
    
    IDLE_ONLY --> OUTPUT[最终引擎声 = idle×比例 + rev×(1-比例)]
    PARTIAL --> OUTPUT
    FULL_REV --> OUTPUT
```

### 3.5 柴油爆震模拟

柴油爆震（Diesel Knock）是该项目的一大亮点，通过在固定采样率中断中叠加爆震脉冲来模拟不同发动机的点火顺序：

| 发动机类型 | 爆震模式 | 说明 |
|-----------|---------|------|
| V8 (Ford/Scania) | 第4、8缸更响 | 同一排气管90°间隔 |
| V8_468 (Chevy) | 第1、5、9、13脉冲更响 | 16脉冲序列 |
| V2 (Harley) | 前2个脉冲更响 | 4脉冲中前2个 |
| R6 直列6缸 | 第6个脉冲更响 | 6脉冲序列 |
| R6_2 | 第3、6脉冲更响 | 双重强调 |

---

## 4. 数据流与音频格式

### 4.1 音频文件格式

音频以 C 头文件形式存储，格式如下：

```c
const unsigned int sampleRate = 22050;      // 采样率 (Hz)
const unsigned int sampleCount = 4588;      // 采样点数
const signed char samples[] = {             // 8-bit 有符号 PCM 数据
  0, -1, -1, 0, 1, 3, 4, 2, -4, -14, ...
};
```

- **格式**: 8-bit 有符号 PCM (范围 -128 ~ +127)
- **采样率**: 通常 22050 Hz
- **声道**: 单声道
- **转换工具**: `tools/Audio2Header.html`（浏览器端 Web Audio API）

### 4.2 音频转换流程

```mermaid
flowchart LR
    WAV[WAV 文件<br/>22050Hz 8bit Mono] --> TOOL[Audio2Header.html<br/>浏览器工具]
    TOOL --> HEADER[C 头文件<br/>signed char 数组]
    HEADER --> COMPILE[编译进固件]
    COMPILE --> FLASH[烧录到 ESP32]
```

---

## 5. 可移植性分析

### 5.1 硬件依赖

| 依赖项 | 耦合程度 | 替代方案 |
|--------|---------|---------|
| ESP32 DAC (GPIO 25/26) | **强耦合** | 其他 MCU 需要外部 DAC 或 I2S |
| ESP32 双核 | **中等** | 单核可行但需重构定时逻辑 |
| 硬件定时器中断 | **强耦合** | 需要对应平台的定时器 API |
| RMT 外设 (PWM读取) | **强耦合** | 其他平台用输入捕获 |
| MCPWM (舵机输出) | **中等** | 通用 PWM 可替代 |
| ESP-NOW | **弱耦合** | 可选功能，可移除 |
| WiFi/Web 配置 | **弱耦合** | 可选功能 |
| EEPROM | **弱耦合** | 任何非易失存储 |
| FastLED (Neopixel) | **弱耦合** | 可选功能 |
| TFT_eSPI (LCD) | **弱耦合** | 可选功能 |

### 5.2 软件架构可移植性

```mermaid
graph TB
    subgraph "可移植层 (算法核心)"
        ALG1[引擎质量模拟算法]
        ALG2[变速箱逻辑]
        ALG3[PCM 混音算法]
        ALG4[音量/音调计算]
        ALG5[状态机逻辑]
    end

    subgraph "平台抽象层 (需适配)"
        HAL1[定时器中断]
        HAL2[DAC/音频输出]
        HAL3[RC 信号输入]
        HAL4[GPIO 控制]
    end

    subgraph "可选功能层 (可移除)"
        OPT1[WiFi/ESP-NOW]
        OPT2[LCD Dashboard]
        OPT3[Neopixel LED]
        OPT4[Web 配置界面]
    end

    ALG1 --> HAL1
    ALG3 --> HAL2
    ALG4 --> HAL1
```

### 5.3 移植到其他平台的评估

| 目标平台 | 难度 | 说明 |
|---------|------|------|
| ESP32-S3 | ⭐ 简单 | 几乎兼容，注意 DAC 差异 |
| STM32 | ⭐⭐ 中等 | 有 DAC 和定时器，需重写 HAL |
| Raspberry Pi Pico | ⭐⭐ 中等 | 无内置 DAC，需 PWM 或外部 DAC |
| PC (Python/C++) | ⭐⭐⭐ 较难 | 无实时中断，需用音频库模拟 |
| Arduino Mega | ⭐⭐⭐⭐ 困难 | 性能不足，无双核 |

---

## 6. PC 模拟方案

### 6.1 现有模拟器

**项目本身不提供 PC 模拟器**。开发流程为：修改代码 → 编译 → 烧录 ESP32 → 实车测试。

### 6.2 Python Demo 方案

基于项目核心算法，可以用 Python 实现一个简化版的引擎声音模拟器，核心思路：

```mermaid
flowchart TD
    A[键盘输入<br/>模拟油门] --> B[引擎物理模拟<br/>惯性/加减速]
    B --> C[RPM 计算]
    C --> D[采样率映射]
    D --> E[PCM 重采样<br/>scipy.signal.resample]
    E --> F[多声道混音]
    F --> G[sounddevice 实时播放]
    
    H[WAV 文件<br/>怠速/加速/爆震] --> E
```

**关键技术映射**:

| ESP32 原始实现 | Python 等效方案 |
|---------------|----------------|
| 硬件定时器中断 | `sounddevice` 回调函数 |
| DAC 直接写入 | 音频流缓冲区 |
| 8-bit PCM 数组 | NumPy 数组 / WAV 文件 |
| 可变采样率 | `scipy.signal.resample` 或线性插值 |
| 双核并行 | 多线程或异步 |
| RC 遥控输入 | 键盘/鼠标/游戏手柄 |

---

## 7. Python Demo 实现

完整的 Python Demo 代码见 [`docs/engine_sound_demo.py`](engine_sound_demo.py)。

### 7.1 功能特性

- ✅ **10 种真实车辆音源**（直接解析项目 .h PCM 文件）
- ✅ 实时引擎声音模拟（怠速 + 加速 + 爆震 + 涡轮 多通道混合）
- ✅ **自动变速箱模拟**（6 速/4 速，自适应换挡点，液力变矩器滑差）
- ✅ 引擎惯性物理模拟（加速/减速延迟）
- ✅ 柴油爆震叠加（V8/V2/R6 不同气缸点火模式）
- ✅ Jake Brake 排气制动声
- ✅ 真实喇叭声（每辆车独立喇叭音源）
- ✅ 引擎启动/停止状态机
- ✅ 实时 RPM + 档位显示

### 7.2 运行方法

```bash
# 安装依赖
pip install numpy sounddevice

# 运行 Demo (在项目根目录或 docs/ 目录均可)
python docs/engine_sound_demo.py
```

### 7.3 可用车辆

| # | 车辆 | 变速箱 | 发动机类型 |
|---|------|--------|-----------|
| 1 | Saurer 2DM | 手动 3 速 | R6 柴油 |
| 2 | CAT 3408 V8 (Kenworth W900A) | 自动 6 速 | V8 柴油 |
| 3 | 1000HP Scania V8 | 自动 6 速 | V8 柴油 |
| 4 | Detroit Diesel 8V71 | 自动 6 速 | V8 二冲程 |
| 5 | Harley Davidson FXSB | 手动 | V-Twin |
| 6 | LaFerrari | 自动 4 速 | V12 |
| 7 | Defender V8 (Land Rover) | 自动 4 速 | V8 |
| 8 | Ural 4320 | 手动 3 速 | V8 军用 |
| 9 | Unimog U1000 | 手动 3 速 | R6 涡轮柴油 |
| 0 | Tatra 813 | 自动 4 速 | V12 8x8 |

### 7.4 操作说明

| 按键 | 功能 |
|------|------|
| W / ↑ | 加油门 |
| S / ↓ | 减油门 |
| E | 启动/停止引擎 |
| H | 鸣笛（按住） |
| B | Jake Brake 排气制动 |
| 1-9, 0 | 切换车辆音源 |
| Q / ESC | 退出 |

---

## 8. 项目文件结构说明

```
Rc_Engine_Sound_ESP32/
├── platformio.ini          # PlatformIO 构建配置
├── src/
│   ├── src.ino             # 主程序 (setup/loop/ISR/状态机)
│   ├── 0_generalSettings.h # 全局设置 (WiFi/调试/EEPROM)
│   ├── 1_Vehicle.h         # 车辆选择 (取消注释选择车型)
│   ├── 2_Remote.h          # 遥控器配置
│   ├── 3_ESC.h             # 电调设置
│   ├── 4_Transmission.h    # 变速箱设置
│   ├── 5_Shaker.h          # 振动马达设置
│   ├── 6_Lights.h          # 灯光设置
│   ├── 7_Servos.h          # 舵机设置
│   ├── 8_Sound.h           # 声音全局设置
│   ├── 9_Dashboard.h       # LCD 仪表盘设置
│   ├── 10_Trailer.h        # 拖车设置
│   ├── src/                # 内部库
│   │   ├── curves.h        # 非线性油门曲线
│   │   ├── helper.h        # 辅助函数
│   │   ├── dashboard.*     # LCD 仪表盘驱动
│   │   ├── sbus.*          # SBUS 协议解析
│   │   └── SUMD.*          # SUMD 协议解析
│   └── vehicles/           # 车辆配置文件
│       ├── 00_Master.h     # 主配置模板
│       ├── Saurer2DM.h     # 具体车辆配置
│       └── sounds/         # 562个音频头文件
│           ├── *idle*.h    # 怠速声
│           ├── *rev*.h     # 加速声
│           ├── *knock*.h   # 爆震声
│           ├── *turbo*.h   # 涡轮声
│           └── ...
├── tools/
│   ├── Audio2Header.html   # WAV → C头文件转换器
│   └── Header2Audio.html   # C头文件 → WAV 转换器
├── hardware/               # PCB 设计文件 (Eagle)
├── trailer/                # 无线拖车固件
└── docs/                   # 文档目录
```

---

## 9. 总结

### 核心创新点

1. **可变速率 PCM 回放** — 通过改变定时器频率实现音调变化，无需 DSP
2. **多层混音** — 怠速+加速+爆震+涡轮 多声道实时混合
3. **物理模拟** — 引擎惯性、离合器滑动、变速箱齿比
4. **双 DAC 并行** — 引擎声和附加声分离，互不干扰
5. **丰富的声音库** — 562 个预录音频，覆盖 100+ 车型

### 局限性

1. 8-bit 音质有限（但对 RC 模型足够）
2. 强依赖 ESP32 硬件特性
3. 配置通过注释/取消注释头文件，不够友好
4. 无 PC 端模拟/预览工具

### 适用场景

- RC 模型车/卡车/工程车声音升级
- 教学演示（嵌入式音频处理）
- 声音合成算法研究参考
