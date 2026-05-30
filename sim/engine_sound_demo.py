#!/usr/bin/env python3
"""
RC Engine Sound Simulator - Python Demo (使用项目真实音源)
==========================================================
基于 RC_Engine_Sound_ESP32 项目核心算法的 PC 端模拟器。
直接解析项目中的 .h 音频头文件，使用真实引擎录音。

依赖安装：
    pip install numpy sounddevice

运行：
    python engine_sound_demo.py

操作：
    W / ↑  : 加油门
    S / ↓  : 减油门
    E      : 启动/停止引擎
    H      : 鸣笛 (按住)
    B      : 刹车 (Jake Brake)
    1-5    : 切换车辆音源
    Q / ESC: 退出

作者: 基于 TheDIYGuy999 的 ESP32 项目算法
"""

import numpy as np
import sounddevice as sd
import threading
import sys
import time
import os
import re
import glob

# ============================================================================
# 配置参数
# ============================================================================

SAMPLE_RATE = 44100          # 输出采样率 (Hz)
BLOCK_SIZE = 1024            # 音频缓冲块大小
CHANNELS = 1                 # 单声道

# 引擎参数 (对应 ESP32 项目中的设置)
MIN_RPM = 0                  # 最小 RPM (归一化)
MAX_RPM = 500                # 最大 RPM (归一化)
IDLE_RPM = 80                # 怠速 RPM
ENGINE_ACCEL = 3             # 加速率 (RPM/帧)
ENGINE_DECEL = 2             # 减速率 (RPM/帧)
THROTTLE_STEP = 15           # 每次按键油门变化量
MAX_RPM_PERCENTAGE = 500     # 对应 ESP32 的 MAX_RPM_PERCENTAGE

# 音量参数 (对应 ESP32 的 volume percentage 设置)
MASTER_VOLUME = 0.7
IDLE_VOLUME_PERCENTAGE = 100
ENGINE_IDLE_VOLUME_PERCENTAGE = 60
REV_VOLUME_PERCENTAGE = 100
ENGINE_REV_VOLUME_PERCENTAGE = 60
KNOCK_VOLUME_PERCENTAGE = 300
KNOCK_IDLE_VOLUME_PERCENTAGE = 20
TURBO_VOLUME_PERCENTAGE = 70
TURBO_IDLE_VOLUME_PERCENTAGE = 10
JAKE_BRAKE_VOLUME_PERCENTAGE = 140

# 混音参数 (对应 ESP32 的 revSwitchPoint 等)
REV_SWITCH_POINT = 100
IDLE_END_POINT = 400
IDLE_VOLUME_PROPORTION = 90
DIESEL_KNOCK_INTERVAL = 6

# 自动变速箱参数 (对应 ESP32 的 automaticGearSelector)
# 齿比 x10: reverse, 1st, 2nd, 3rd, 4th, 5th, 6th
AUTO_GEAR_RATIOS_6 = [10, 37, 29, 22, 17, 13, 10]
AUTO_GEAR_RATIOS_4 = [10, 43, 23, 14, 10]
AUTO_UPSHIFT_POINT = 440       # RPM 超过此值升档
AUTO_DOWNSHIFT_POINT = 200     # RPM 低于此值降档
GEAR_SHIFT_LOCKOUT_MS = 500    # 换挡锁定时间 (ms)
TORQUE_CONVERTER_SLIP = 100    # 液力变矩器滑差


# ============================================================================
# .h 音频文件解析器
# ============================================================================

def parse_sound_header(filepath):
    """
    解析 ESP32 项目中的 .h 音频头文件
    提取采样率、采样数和 PCM 数据
    """
    if not os.path.exists(filepath):
        return None, None, None

    with open(filepath, 'r', encoding='utf-8', errors='ignore') as f:
        content = f.read()

    # 提取采样率 (匹配各种变量名: sampleRate, revSampleRate, knockSampleRate 等)
    rate_match = re.search(r'const\s+unsigned\s+int\s+\w*[Ss]ample[Rr]ate\s*=\s*(\d+)', content)
    sample_rate = int(rate_match.group(1)) if rate_match else 22050

    # 提取采样数
    count_match = re.search(r'const\s+unsigned\s+int\s+\w*[Ss]ample[Cc]ount\s*=\s*(\d+)', content)
    sample_count = int(count_match.group(1)) if count_match else 0

    # 提取 PCM 数据 (signed char 数组)
    # 匹配 {...} 中的数字
    array_match = re.search(r'(?:samples|Samples)\[\]\s*=\s*\{([^}]+)\}', content, re.DOTALL)
    if not array_match:
        # 尝试更宽泛的匹配
        array_match = re.search(r'signed\s+char\s+\w+\[\]\s*=\s*\{([^}]+)\}', content, re.DOTALL)

    if array_match:
        data_str = array_match.group(1)
        # 移除注释 (//...)
        data_str = re.sub(r'//[^\n]*', '', data_str)
        # 提取所有数字 (包括负数)
        numbers = re.findall(r'-?\d+', data_str)
        samples = np.array([int(n) for n in numbers], dtype=np.float32)
        # 归一化到 -1.0 ~ 1.0
        samples = samples / 128.0
    else:
        samples = np.zeros(100, dtype=np.float32)

    return sample_rate, sample_count, samples


def find_sound_files(project_root):
    """查找项目中的音频文件"""
    sounds_dir = os.path.join(project_root, 'src', 'vehicles', 'sounds')
    if not os.path.exists(sounds_dir):
        return sounds_dir, []
    return sounds_dir, glob.glob(os.path.join(sounds_dir, '*.h'))


# ============================================================================
# 车辆音源配置
# ============================================================================

class VehicleSounds:
    """一组车辆的完整音源"""

    def __init__(self, name, idle_file, rev_file, knock_file, start_file,
                 turbo_file, jake_brake_file, horn_file=None):
        self.name = name
        self.idle_rate = 22050
        self.idle_samples = np.zeros(100, dtype=np.float32)
        self.rev_rate = 22050
        self.rev_samples = np.zeros(100, dtype=np.float32)
        self.knock_rate = 22050
        self.knock_samples = np.zeros(100, dtype=np.float32)
        self.start_rate = 22050
        self.start_samples = np.zeros(100, dtype=np.float32)
        self.turbo_rate = 22050
        self.turbo_samples = np.zeros(100, dtype=np.float32)
        self.jake_brake_rate = 22050
        self.jake_brake_samples = np.zeros(100, dtype=np.float32)
        self.horn_rate = 22050
        self.horn_samples = np.zeros(100, dtype=np.float32)

        self._load(idle_file, 'idle')
        self._load(rev_file, 'rev')
        self._load(knock_file, 'knock')
        self._load(start_file, 'start')
        self._load(turbo_file, 'turbo')
        self._load(jake_brake_file, 'jake_brake')
        if horn_file:
            self._load(horn_file, 'horn')
        else:
            # 生成合成喇叭声
            t = np.linspace(0, 0.5, 11025, endpoint=False)
            self.horn_samples = (
                0.5 * np.sin(2 * np.pi * 420 * t) +
                0.3 * np.sin(2 * np.pi * 630 * t) +
                0.2 * np.sin(2 * np.pi * 840 * t)
            ).astype(np.float32)
            self.horn_rate = 22050

    def _load(self, filepath, sound_type):
        """加载音频文件"""
        if filepath and os.path.exists(filepath):
            rate, count, samples = parse_sound_header(filepath)
            if samples is not None and len(samples) > 10:
                setattr(self, f'{sound_type}_rate', rate)
                setattr(self, f'{sound_type}_samples', samples)
                return True
        return False


def discover_vehicles(project_root):
    """
    自动发现项目中可用的车辆音源组合
    """
    sounds_dir = os.path.join(project_root, 'src', 'vehicles', 'sounds')
    if not os.path.exists(sounds_dir):
        return []

    vehicles = []

    # 预定义的车辆配置 (基于项目中常见的命名模式)
    vehicle_configs = [
        {
            'name': 'Saurer 2DM (R6 Diesel Truck)',
            'idle': 'Saurer2DMidle.h',
            'rev': 'Saurer2DMrev.h',
            'knock': 'Saurer2DMknock.h',
            'start': 'Saurer2DMstart.h',
            'turbo': 'TurboWhistle.h',
            'jake': 'Saurer2DMjakeBrake.h',
            'horn': 'TruckHorn.h',
            'auto': False,
            'gears': 3,
            'knock_type': 'R6',
        },
        {
            'name': 'CAT 3408 V8 (Kenworth W900A)',
            'idle': '3408CatIdle.h',
            'rev': '3408CatRev.h',
            'knock': '3408CatKnock.h',
            'start': 'Cat3408Start.h',
            'turbo': 'TurboWhistle.h',
            'jake': 'JakeBrake.h',
            'horn': 'CaboverCAThorn.h',
            'auto': True,
            'gears': 6,
            'knock_type': 'V8',
        },
        {
            'name': '1000HP Scania V8 (Open Pipes)',
            'idle': '1000HpScaniaV8idle.h',
            'rev': '1000HpScaniaV8rev.h',
            'knock': '1000HpScaniaV8knock.h',
            'start': 'ScaniaV8start.h',
            'turbo': 'TurboWhistle.h',
            'jake': 'JakeBrake.h',
            'horn': 'ScaniaV8trainHorn.h',
            'auto': True,
            'gears': 6,
            'knock_type': 'V8',
        },
        {
            'name': 'Detroit Diesel 8V71 (2-Stroke)',
            'idle': '8V71DetroitDieselStraightStacksIdle.h',
            'rev': '1981KenworthW900A_DetroitRev.h',
            'knock': '8V71DetroitDieselStraightStacksKnock.h',
            'start': '1981KenworthW900A_DetroitStart.h',
            'turbo': 'TurboWhistle.h',
            'jake': '1981KenworthW900A_DetroitJakeBrake.h',
            'horn': 'PeterbiltHorn.h',
            'auto': True,
            'gears': 6,
            'knock_type': 'V8',
        },
        {
            'name': 'Harley Davidson FXSB (V-Twin)',
            'idle': 'HarleyDavidsonFXSBIdle.h',
            'rev': 'HarleyDavidsonFXSBrev.h',
            'knock': 'HarleyDavidsonFXSBKnock.h',
            'start': 'HarleyDavidsonFXSBStart.h',
            'turbo': 'TurboWhistle.h',
            'jake': 'JakeBrake.h',
            'horn': 'CarHorn.h',
            'auto': False,
            'gears': 3,
            'knock_type': 'V2',
        },
        {
            'name': 'LaFerrari (V12 Supercar)',
            'idle': 'LaFerrariIdle.h',
            'rev': 'LaFerrariRev.h',
            'knock': 'LaFerrariKnock.h',
            'start': 'LaFerrariStart.h',
            'turbo': 'TurboWhistle.h',
            'jake': 'JakeBrake.h',
            'horn': 'CarHorn.h',
            'auto': True,
            'gears': 4,
            'knock_type': 'R6',
        },
        {
            'name': 'Defender V8 (Land Rover)',
            'idle': 'DefenderV8Idle.h',
            'rev': 'DefenderV8Rev.h',
            'knock': 'DefenderV8Knock.h',
            'start': 'DefenderV8Start.h',
            'turbo': 'TurboWhistle.h',
            'jake': 'JakeBrake.h',
            'horn': 'CarHorn.h',
            'auto': True,
            'gears': 4,
            'knock_type': 'V8',
        },
        {
            'name': 'Ural 4320 (V8 Military Truck)',
            'idle': 'Ural4320Idle.h',
            'rev': 'Ural4320rev.h',
            'knock': 'Ural4320knock3.h',
            'start': 'UralV8Start.h',
            'turbo': 'TurboWhistle.h',
            'jake': 'Ural4320jakeBrake.h',
            'horn': 'M35horn.h',
            'auto': False,
            'gears': 3,
            'knock_type': 'V8',
        },
        {
            'name': 'Unimog U1000 (Turbo Diesel)',
            'idle': 'UnimogU1000TurboIdle.h',
            'rev': 'UnimogU1000TurboRev2.h',
            'knock': 'UnimogU1000TurboKnock.h',
            'start': 'UnimogU1000Start.h',
            'turbo': 'TurboWhistle.h',
            'jake': 'UnimogU1000TurboJakeBrake.h',
            'horn': 'ManTgeHorn.h',
            'auto': False,
            'gears': 3,
            'knock_type': 'R6',
        },
        {
            'name': 'Tatra 813 (V12 8x8 Monster)',
            'idle': 'Tatra813Idle.h',
            'rev': 'Tatra813rev.h',
            'knock': 'Tatra813Knock.h',
            'start': 'Tatra813start.h',
            'turbo': 'TurboWhistle.h',
            'jake': 'Tatra813jakeBrake.h',
            'horn': 'ManKatHorn.h',
            'auto': True,
            'gears': 4,
            'knock_type': 'R6',
        },
    ]

    for cfg in vehicle_configs:
        idle_path = os.path.join(sounds_dir, cfg['idle'])
        rev_path = os.path.join(sounds_dir, cfg['rev'])
        knock_path = os.path.join(sounds_dir, cfg['knock'])
        start_path = os.path.join(sounds_dir, cfg['start'])
        turbo_path = os.path.join(sounds_dir, cfg['turbo'])
        jake_path = os.path.join(sounds_dir, cfg['jake'])

        # 至少需要怠速声存在
        if os.path.exists(idle_path):
            horn_path = os.path.join(sounds_dir, cfg.get('horn', '')) if cfg.get('horn') else None
            vehicle = VehicleSounds(
                cfg['name'],
                idle_path, rev_path, knock_path,
                start_path, turbo_path, jake_path,
                horn_file=horn_path
            )
            # 附加变速箱和爆震配置
            vehicle.automatic = cfg.get('auto', False)
            vehicle.num_gears = cfg.get('gears', 6)
            vehicle.knock_type = cfg.get('knock_type', 'V8')
            vehicles.append(vehicle)

    return vehicles


# ============================================================================
# 引擎声音合成器 (核心算法 - 对应 ESP32 的 ISR)
# ============================================================================

class EngineSoundGenerator:
    """
    模拟 ESP32 项目的引擎声音生成算法
    使用真实 PCM 音源 + 可变速率回放
    """

    OFF = 0
    STARTING = 1
    RUNNING = 2
    STOPPING = 3

    def __init__(self, vehicle_sounds, output_sample_rate=SAMPLE_RATE):
        self.output_rate = output_sample_rate
        self.vehicle = vehicle_sounds
        self.engine_state = self.OFF
        self.current_rpm = 0.0
        self.target_rpm = 0.0
        self.throttle = 0.0

        # 采样位置 (对应 ESP32 中的 curEngineSample, curRevSample 等)
        self.idle_pos = 0.0
        self.rev_pos = 0.0
        self.knock_pos = 0.0
        self.turbo_pos = 0.0
        self.jake_pos = 0.0
        self.horn_pos = 0.0
        self.start_pos = 0.0

        # 状态标志
        self.horn_on = False
        self.jake_brake_on = False
        self.engine_jake_braking = False
        self.start_progress = 0.0
        self.stop_attenuator = 1.0

        # 爆震控制 (对应 ESP32 的 dieselKnockTrigger 逻辑)
        self.knock_trigger = False
        self.knock_playing = False
        self.knock_play_pos = 0
        self.idle_samples_since_knock = 0
        self.knock_cylinder = 0

        # 音量
        self.master_volume = MASTER_VOLUME
        self.throttle_dependent_volume = 0.0
        self.throttle_dependent_rev_volume = 0.0
        self.throttle_dependent_knock_volume = 0.0
        self.throttle_dependent_turbo_volume = 0.0

        # 自动变速箱 (对应 ESP32 的 automaticGearSelector)
        self.automatic = getattr(vehicle_sounds, 'automatic', False)
        self.num_gears = getattr(vehicle_sounds, 'num_gears', 6)
        self.knock_type = getattr(vehicle_sounds, 'knock_type', 'V8')
        self.selected_gear = 1
        self.current_speed = 0.0       # 模拟车速 0-500
        self.engine_load = 0           # 引擎负载 (throttle - rpm, 0-180)
        self.last_upshift_time = 0.0   # 上次升档时间
        self.last_downshift_time = 0.0 # 上次降档时间
        self.shifting_in_progress = False
        self.shift_timer = 0.0
        self.shift_direction = 'up'    # 'up' or 'down'
        self.shift_duration = 0.7      # 换挡持续时间
        self.clutch_disengaged = False  # 离合器状态

        # 线程锁
        self.lock = threading.Lock()

        # 计算采样间隔 (对应 ESP32 的 maxSampleInterval / minSampleInterval)
        self.source_rate = self.vehicle.idle_rate  # 原始采样率 (通常 22050)
        # 回放速率比: output_rate / source_rate 为正常速度
        self.base_step = self.source_rate / self.output_rate  # 正常速度下每输出采样前进的源采样数

    def set_vehicle(self, vehicle_sounds):
        """切换车辆音源"""
        with self.lock:
            self.vehicle = vehicle_sounds
            self.source_rate = vehicle_sounds.idle_rate
            self.base_step = self.source_rate / self.output_rate
            self.automatic = getattr(vehicle_sounds, 'automatic', False)
            self.num_gears = getattr(vehicle_sounds, 'num_gears', 6)
            self.knock_type = getattr(vehicle_sounds, 'knock_type', 'V8')
            self.selected_gear = 1
            self.current_speed = 0.0
            self.engine_load = 0
            self.last_upshift_time = 0.0
            self.last_downshift_time = 0.0
            self.shifting_in_progress = False
            self.clutch_disengaged = False
            # 重置位置
            self.idle_pos = 0.0
            self.rev_pos = 0.0
            self.turbo_pos = 0.0
            self.jake_pos = 0.0

    def automatic_gear_selector(self):
        """
        自动变速箱档位选择 (对应 ESP32 的 automaticGearSelector)

        ESP32 原始逻辑:
        - engineLoad = currentThrottle - currentRpm (夹到 0-180)
        - upShiftPoint = map(engineLoad, 0, 180, 390, 490)
        - downShiftPoint = map(engineLoad, 0, 180, 150, 250)
        - 升档条件: rpm >= upShiftPoint && engineLoad < 5 && 距上次降档 > 500ms
        - 降档条件: (rpm <= downShiftPoint || engineLoad > 100) && 距上次升档 > 600ms
        """
        now = time.time()

        # ESP32: engineLoad = currentThrottle - currentRpm, clamped 0-180
        # 这是"引擎还没跟上油门"的程度，不是油门本身
        self.engine_load = max(0, min(180, self.throttle - self.current_rpm))

        # 自适应换挡点 (对应 ESP32 的 map(engineLoad, 0, 180, low, high))
        load_factor = self.engine_load / 180.0
        up_shift_point = 390 + load_factor * 100     # 390-490
        down_shift_point = 150 + load_factor * 100   # 150-250

        # 升档: RPM 到达升档点 且 负载很小 (引擎已经跟上了)
        # ESP32: engineLoad < 5 意味着 throttle ≈ rpm，即引擎已经"空转"到位
        if now - self.last_downshift_time > 0.5:  # 500ms 锁定
            if self.current_rpm >= up_shift_point and self.engine_load < 10:
                if self.selected_gear < self.num_gears:
                    self.selected_gear += 1
                    self.last_upshift_time = now
                    self._begin_shift('up')

        # 降档: RPM 太低 或 kickdown (负载 > 100，即猛踩油门但车还没跟上)
        if now - self.last_upshift_time > 0.6:  # 600ms 锁定
            if self.selected_gear > 1:
                if self.current_rpm <= down_shift_point:
                    self.selected_gear -= 1
                    self.last_downshift_time = now
                    self._begin_shift('down')
                elif self.engine_load > 100:  # Kickdown!
                    self.selected_gear -= 1
                    self.last_downshift_time = now
                    self._begin_shift('down')

    def _begin_shift(self, direction):
        """
        开始换挡过程 (对应 ESP32 的 gearUpShiftingInProgress / gearDownShiftingInProgress)
        换挡期间离合器断开，引擎与车轮脱离:
        - 升档: 离合断开 → 油门切断 → RPM 下降 → 接合新档 (700ms)
        - 降档: 离合断开 → 补油(blip) → RPM 上升 → 接合新档 (300ms)
        """
        self.shifting_in_progress = True
        self.shift_direction = direction
        self.shift_timer = time.time()
        self.clutch_disengaged = True
        # 升档持续 700ms，降档持续 300ms (对应 ESP32 的 upshiftingDuration/downshiftingDuration)
        self.shift_duration = 0.7 if direction == 'up' else 0.3

    def engine_mass_simulation(self):
        """
        引擎质量/惯性模拟 (对应 ESP32 的 engineMassSimulation)

        ESP32 核心逻辑:
        1. 计算 engineLoad = throttle - rpm (0-180)
        2. 自动挡: targetRpm = speed * gearRatio/10 + converterSlip
        3. 换挡时: clutchDisengaged=true → 引擎自由转动(不受车轮约束)
        4. 升档时: auto throttle cut → RPM 快速下降 (这就是换挡感!)
        5. 降档时: auto throttle blip → RPM 快速上升 (补油)
        """
        if self.engine_state != self.RUNNING:
            return

        # === 换挡过程处理 (这是换挡"感觉"的核心!) ===
        if self.shifting_in_progress:
            now = time.time()
            shift_elapsed = now - self.shift_timer

            if shift_elapsed < self.shift_duration:
                # 换挡进行中: 离合器断开，引擎自由转动
                # 计算新档位对应的目标 RPM (换挡完成后应该到达的值)
                gear_ratios = AUTO_GEAR_RATIOS_6 if self.num_gears == 6 else AUTO_GEAR_RATIOS_4
                if not self.automatic:
                    gear_ratios = [10, 23, 14, 10, 8]  # 手动挡齿比
                gear_idx = min(self.selected_gear, len(gear_ratios) - 1)
                new_gear_rpm = max(IDLE_RPM, self.current_speed * gear_ratios[gear_idx] / 10)

                if self.shift_direction == 'up':
                    # 升档: 油门切断，RPM 向新档位目标下降 (对应 ESP32 的 currentThrottle = 0)
                    self.target_rpm = max(new_gear_rpm, IDLE_RPM)
                else:
                    # 降档: 补油(blip)，RPM 向新档位目标上升 (对应 ESP32 的 currentThrottle = 500)
                    self.target_rpm = min(new_gear_rpm + 50, MAX_RPM)  # 略超调模拟补油
            else:
                # 换挡完成: 离合器重新接合
                self.shifting_in_progress = False
                self.clutch_disengaged = False
                self._update_volumes()
                return

            # 换挡期间引擎快速响应 (无负载，转速变化快)
            rpm_rate = 8  # 每 tick 变化量
            if self.target_rpm > self.current_rpm:
                self.current_rpm = min(self.target_rpm, self.current_rpm + rpm_rate)
            else:
                self.current_rpm = max(self.target_rpm, self.current_rpm - rpm_rate)

            self.current_rpm = np.clip(self.current_rpm, MIN_RPM, MAX_RPM)
            self._update_volumes()
            return  # 换挡期间跳过正常的 RPM 计算

        # === 正常运行 ===
        if self.automatic:
            # 模拟车速: 油门驱动加速，摩擦减速
            if self.throttle > 10:
                speed_accel = ENGINE_ACCEL * 0.6 * (self.throttle / MAX_RPM)
                self.current_speed = min(MAX_RPM, self.current_speed + speed_accel)
            else:
                self.current_speed = max(0, self.current_speed - ENGINE_DECEL * 0.4)

            # 自动挡位选择
            self.automatic_gear_selector()

            # 根据挡位和车速计算目标 RPM (对应 ESP32: targetRpm = currentSpeed * gearRatio / 10 + converterSlip)
            gear_ratios = AUTO_GEAR_RATIOS_6 if self.num_gears == 6 else AUTO_GEAR_RATIOS_4
            gear_idx = min(self.selected_gear, len(gear_ratios) - 1)
            gear_ratio = gear_ratios[gear_idx]

            # 液力变矩器滑差 (对应 ESP32 的 converterSlip = engineLoad * torqueconverterSlipPercentage / 100)
            converter_slip = self.engine_load * TORQUE_CONVERTER_SLIP / 180
            self.target_rpm = self.current_speed * gear_ratio / 10 + converter_slip
            self.target_rpm = max(IDLE_RPM, min(MAX_RPM, self.target_rpm))

        else:
            # === 手动模式 (对应 ESP32 的 VIRTUAL_3_SPEED) ===
            # 手动挡: 离合器接合时 RPM 由车速和齿比决定
            gear_ratios = [10, 23, 14, 10, 8]  # virtualManualGearRatio
            gear_idx = min(self.selected_gear, len(gear_ratios) - 1)
            gear_ratio = gear_ratios[gear_idx]

            # 车速由油门驱动
            if self.throttle > 10:
                speed_accel = ENGINE_ACCEL * 0.5 * (self.throttle / MAX_RPM)
                self.current_speed = min(MAX_RPM * 10 / gear_ratio, self.current_speed + speed_accel)
            else:
                self.current_speed = max(0, self.current_speed - ENGINE_DECEL * 0.3)

            # RPM = 车速 × 齿比 (离合器接合)
            self.target_rpm = max(IDLE_RPM, self.current_speed * gear_ratio / 10)
            self.target_rpm = min(MAX_RPM, self.target_rpm)

        # 惯性模拟 (对应 ESP32 的 acc/dec)
        if self.target_rpm > self.current_rpm:
            accel = ENGINE_ACCEL * (1.0 + self.throttle / 500.0)
            self.current_rpm = min(self.target_rpm, self.current_rpm + accel)
        elif self.target_rpm < self.current_rpm:
            self.current_rpm = max(self.target_rpm, self.current_rpm - ENGINE_DECEL)

        self.current_rpm = np.clip(self.current_rpm, MIN_RPM, MAX_RPM)
        self._update_volumes()

    def _update_volumes(self):
        """计算油门/RPM 相关音量"""

        # 计算油门相关音量 (对应 ESP32 的 throttleDependentVolume 等)
        self.throttle_dependent_volume = (
            ENGINE_IDLE_VOLUME_PERCENTAGE / 100.0 +
            (IDLE_VOLUME_PERCENTAGE - ENGINE_IDLE_VOLUME_PERCENTAGE) / 100.0 *
            (self.current_rpm / MAX_RPM)
        )
        self.throttle_dependent_rev_volume = (
            ENGINE_REV_VOLUME_PERCENTAGE / 100.0 +
            (REV_VOLUME_PERCENTAGE - ENGINE_REV_VOLUME_PERCENTAGE) / 100.0 *
            (self.current_rpm / MAX_RPM)
        )
        self.throttle_dependent_knock_volume = (
            KNOCK_IDLE_VOLUME_PERCENTAGE / 100.0 +
            (KNOCK_VOLUME_PERCENTAGE - KNOCK_IDLE_VOLUME_PERCENTAGE) / 100.0 *
            (self.throttle / MAX_RPM)
        )
        self.throttle_dependent_turbo_volume = (
            TURBO_IDLE_VOLUME_PERCENTAGE / 100.0 +
            (TURBO_VOLUME_PERCENTAGE - TURBO_IDLE_VOLUME_PERCENTAGE) / 100.0 *
            (self.current_rpm / MAX_RPM)
        )

    def generate_audio(self, num_frames):
        """
        生成音频帧 (对应 ESP32 的 variablePlaybackTimer + fixedPlaybackTimer)
        """
        with self.lock:
            output = np.zeros(num_frames, dtype=np.float32)

            if self.engine_state == self.OFF:
                if self.horn_on:
                    output += self._play_horn(num_frames)
                return output * self.master_volume

            elif self.engine_state == self.STARTING:
                output = self._play_starting(num_frames)
                if self.horn_on:
                    output += self._play_horn(num_frames) * 0.3
                return output * self.master_volume

            elif self.engine_state == self.STOPPING:
                output = self._play_stopping(num_frames)
                return output * self.master_volume

            elif self.engine_state == self.RUNNING:
                self.engine_mass_simulation()

                # 核心: 计算可变回放步长 (对应 ESP32 的 engineSampleRate)
                # ESP32: engineSampleRate = map(currentRpm, 0, 500, maxInterval, minInterval)
                # 这里: step = base_step * speed_multiplier
                # RPM 0 → 正常速度, RPM 500 → MAX_RPM_PERCENTAGE/100 倍速
                speed_multiplier = 1.0 + (self.current_rpm / MAX_RPM) * (MAX_RPM_PERCENTAGE / 100.0 - 1.0)
                step = self.base_step * speed_multiplier

                if not self.engine_jake_braking:
                    # === 怠速 + 加速声混合 (对应 ESP32 的 a1 + a2 混合) ===
                    engine_sound = self._play_engine_mix(num_frames, step)
                    # === 柴油爆震 (对应 ESP32 的 fixedPlaybackTimer 中的 b7) ===
                    knock_sound = self._play_knock(num_frames, step)
                else:
                    # === Jake Brake 声 (对应 ESP32 的 jakeBrakeSamples) ===
                    engine_sound = self._play_jake_brake(num_frames, step)
                    knock_sound = np.zeros(num_frames, dtype=np.float32)

                # === 涡轮声 (对应 ESP32 的 turboSamples) ===
                turbo_sound = self._play_turbo(num_frames, step)

                # === 混音公式 (对应 ESP32 的 DAC 输出) ===
                # ESP32: value = (a*8/10 + b/2 + c/5 + d/5 + e/5) * masterVolume/100 + dacOffset
                output = (
                    engine_sound * 0.8 +    # a * 8/10
                    knock_sound * 0.2 +     # b (knock 部分)
                    turbo_sound * 0.2       # c / 5
                )

                # 喇叭 (固定采样率通道)
                if self.horn_on:
                    output += self._play_horn(num_frames) * 0.5

                # Jake brake 请求处理
                if self.jake_brake_on and not self.engine_jake_braking:
                    self.engine_jake_braking = True
                    self.jake_pos = 0.0
                elif not self.jake_brake_on and self.engine_jake_braking:
                    # 等当前 jake brake 循环播完
                    pass

                return np.clip(output * self.master_volume, -1.0, 1.0)

        return np.zeros(num_frames, dtype=np.float32)

    def _play_engine_mix(self, num_frames, step):
        """
        怠速/加速声混合回放 (对应 ESP32 variablePlaybackTimer 的 RUNNING 状态)
        核心: 通过改变 step 大小来改变回放速度 → 改变音调
        """
        idle_samples = self.vehicle.idle_samples
        rev_samples = self.vehicle.rev_samples
        idle_len = len(idle_samples)
        rev_len = len(rev_samples)

        # 计算混合比例 (对应 ESP32 的 a1Multi)
        if self.current_rpm <= REV_SWITCH_POINT:
            idle_ratio = IDLE_VOLUME_PROPORTION / 100.0
        elif self.current_rpm >= IDLE_END_POINT:
            idle_ratio = 0.0
        else:
            idle_ratio = (IDLE_VOLUME_PROPORTION / 100.0 *
                         (IDLE_END_POINT - self.current_rpm) /
                         (IDLE_END_POINT - REV_SWITCH_POINT))
        rev_ratio = 1.0 - idle_ratio

        # 生成怠速声 (可变速率回放)
        idle_output = np.zeros(num_frames, dtype=np.float32)
        rev_output = np.zeros(num_frames, dtype=np.float32)

        for i in range(num_frames):
            # 怠速采样 (对应 ESP32 的 samples[curEngineSample])
            idx = int(self.idle_pos) % idle_len
            idx_next = (idx + 1) % idle_len
            frac = self.idle_pos - int(self.idle_pos)
            idle_output[i] = idle_samples[idx] * (1 - frac) + idle_samples[idx_next] * frac

            # 加速采样 (对应 ESP32 的 revSamples[curRevSample])
            idx_r = int(self.rev_pos) % rev_len
            idx_r_next = (idx_r + 1) % rev_len
            frac_r = self.rev_pos - int(self.rev_pos)
            rev_output[i] = rev_samples[idx_r] * (1 - frac_r) + rev_samples[idx_r_next] * frac_r

            # 前进 (对应 ESP32 的 curEngineSample++)
            self.idle_pos += step
            self.rev_pos += step

            # 循环 (对应 ESP32 的 if curEngineSample >= sampleCount)
            if self.idle_pos >= idle_len:
                self.idle_pos -= idle_len
                # 触发爆震 (对应 ESP32 的 dieselKnockTriggerFirst)
                self.knock_trigger = True
                self.knock_cylinder = 0
                self.idle_samples_since_knock = 0
            if self.rev_pos >= rev_len:
                self.rev_pos -= rev_len

            # 周期内爆震触发 (对应 ESP32 的 dieselKnockInterval)
            self.idle_samples_since_knock += step
            knock_threshold = idle_len / DIESEL_KNOCK_INTERVAL
            if self.idle_samples_since_knock >= knock_threshold:
                self.idle_samples_since_knock = 0
                self.knock_trigger = True

        # 混合 (对应 ESP32 的 a = a1 * a1Multi/100 + a2 * (100-a1Multi)/100)
        mixed = (idle_output * idle_ratio * self.throttle_dependent_volume +
                 rev_output * rev_ratio * self.throttle_dependent_rev_volume)

        return mixed

    def _play_knock(self, num_frames, step):
        """
        柴油爆震回放 (对应 ESP32 fixedPlaybackTimer 中的 dieselKnock 部分)
        注意: 爆震以固定采样率播放，不随 RPM 变化音调！
        """
        knock_samples = self.vehicle.knock_samples
        knock_len = len(knock_samples)
        output = np.zeros(num_frames, dtype=np.float32)

        # 固定速率步长 (爆震不变调)
        knock_step = self.vehicle.knock_rate / self.output_rate

        for i in range(num_frames):
            if self.knock_trigger:
                self.knock_trigger = False
                self.knock_playing = True
                self.knock_play_pos = 0
                self.knock_cylinder += 1

            if self.knock_playing:
                idx = int(self.knock_play_pos)
                if idx < knock_len - 1:
                    frac = self.knock_play_pos - idx
                    sample = knock_samples[idx] * (1 - frac) + knock_samples[idx + 1] * frac

                    # 根据发动机类型调整爆震音量 (对应 ESP32 的 knockSilent 逻辑)
                    vol_mult = self._get_knock_volume_mult()

                    output[i] = sample * self.throttle_dependent_knock_volume * vol_mult
                    self.knock_play_pos += knock_step
                else:
                    self.knock_playing = False

        return output

    def _get_knock_volume_mult(self):
        """根据发动机类型计算爆震音量乘数 (对应 ESP32 的 V8/R6/V2 定义)"""
        cyl = self.knock_cylinder
        knock_type = self.knock_type

        if knock_type == 'V8':
            # Ford/Scania V8: 第4和第8缸更响 (90°间隔)
            if cyl % 8 == 4 or cyl % 8 == 0:
                return 1.0
            return 0.25
        elif knock_type == 'V2':
            # Harley V-Twin: 前2个脉冲更响
            if cyl % 4 <= 2:
                return 1.0
            return 0.3
        elif knock_type == 'R6':
            # 直列6缸: 第3和第6更响
            if cyl % 6 == 3 or cyl % 6 == 0:
                return 1.0
            return 0.3
        else:
            return 0.5

    def _play_turbo(self, num_frames, step):
        """
        涡轮声回放 (对应 ESP32 variablePlaybackTimer 中的 turbo 部分)
        涡轮声随引擎 RPM 变速
        """
        turbo_samples = self.vehicle.turbo_samples
        turbo_len = len(turbo_samples)

        if self.throttle_dependent_turbo_volume < 0.05:
            return np.zeros(num_frames, dtype=np.float32)

        output = np.zeros(num_frames, dtype=np.float32)
        turbo_step = step * (self.vehicle.turbo_rate / self.vehicle.idle_rate)

        for i in range(num_frames):
            idx = int(self.turbo_pos) % turbo_len
            idx_next = (idx + 1) % turbo_len
            frac = self.turbo_pos - int(self.turbo_pos)
            output[i] = turbo_samples[idx] * (1 - frac) + turbo_samples[idx_next] * frac
            self.turbo_pos += turbo_step
            if self.turbo_pos >= turbo_len:
                self.turbo_pos -= turbo_len

        return output * self.throttle_dependent_turbo_volume

    def _play_jake_brake(self, num_frames, step):
        """
        Jake Brake 声回放 (对应 ESP32 的 jakeBrakeSamples)
        """
        jake_samples = self.vehicle.jake_brake_samples
        jake_len = len(jake_samples)
        output = np.zeros(num_frames, dtype=np.float32)

        jake_step = step * (self.vehicle.jake_brake_rate / self.vehicle.idle_rate)

        for i in range(num_frames):
            idx = int(self.jake_pos) % jake_len
            idx_next = (idx + 1) % jake_len
            frac = self.jake_pos - int(self.jake_pos)
            output[i] = jake_samples[idx] * (1 - frac) + jake_samples[idx_next] * frac
            self.jake_pos += jake_step
            if self.jake_pos >= jake_len:
                self.jake_pos -= jake_len
                if not self.jake_brake_on:
                    self.engine_jake_braking = False
                    break

        # 音量随 RPM 变化
        rpm_volume = max(0, (self.current_rpm - 100) / (MAX_RPM - 100))
        return output * JAKE_BRAKE_VOLUME_PERCENTAGE / 100.0 * rpm_volume * self.throttle_dependent_volume

    def _play_horn(self, num_frames):
        """喇叭声 (固定采样率，对应 ESP32 fixedPlaybackTimer 的 horn)"""
        horn_samples = self.vehicle.horn_samples
        horn_len = len(horn_samples)
        output = np.zeros(num_frames, dtype=np.float32)

        horn_step = self.vehicle.horn_rate / self.output_rate

        for i in range(num_frames):
            idx = int(self.horn_pos) % horn_len
            idx_next = (idx + 1) % horn_len
            frac = self.horn_pos - idx
            output[i] = horn_samples[idx] * (1 - frac) + horn_samples[idx_next] * frac
            self.horn_pos += horn_step
            if self.horn_pos >= horn_len:
                self.horn_pos -= horn_len

        return output

    def _play_starting(self, num_frames):
        """引擎启动声 (对应 ESP32 的 STARTING 状态)"""
        start_samples = self.vehicle.start_samples
        start_len = len(start_samples)
        start_step = self.vehicle.start_rate / self.output_rate

        output = np.zeros(num_frames, dtype=np.float32)

        for i in range(num_frames):
            idx = int(self.start_pos)
            if idx >= start_len - 1:
                # 启动完成
                self.engine_state = self.RUNNING
                self.current_rpm = IDLE_RPM
                self.idle_pos = 0.0
                self.rev_pos = 0.0
                break
            idx_next = idx + 1
            frac = self.start_pos - idx
            output[i] = start_samples[idx] * (1 - frac) + start_samples[idx_next] * frac
            self.start_pos += start_step

        return output * 1.5  # startVolumePercentage = 140%

    def _play_stopping(self, num_frames):
        """引擎停止声 (对应 ESP32 的 STOPPING 状态 - 逐渐减速+淡出)"""
        idle_samples = self.vehicle.idle_samples
        idle_len = len(idle_samples)

        output = np.zeros(num_frames, dtype=np.float32)

        for i in range(num_frames):
            # 减速 + 淡出 (对应 ESP32 的 attenuator++ 和 speedPercentage += 20)
            step = self.base_step / self.stop_attenuator
            idx = int(self.idle_pos) % idle_len
            idx_next = (idx + 1) % idle_len
            frac = self.idle_pos - int(self.idle_pos)
            output[i] = (idle_samples[idx] * (1 - frac) + idle_samples[idx_next] * frac) / self.stop_attenuator
            self.idle_pos += step
            if self.idle_pos >= idle_len:
                self.idle_pos -= idle_len

        # 逐帧增加衰减
        self.stop_attenuator += num_frames / (self.output_rate * 0.08)  # ~1.5秒淡出

        if self.stop_attenuator >= 15:
            self.engine_state = self.OFF
            self.current_rpm = 0

        return output * self.throttle_dependent_volume

    # === 控制接口 ===

    def start_engine(self):
        if self.engine_state == self.OFF:
            self.engine_state = self.STARTING
            self.start_pos = 0.0
            self.current_rpm = 0
            self.throttle_dependent_volume = 0.6

    def stop_engine(self):
        if self.engine_state == self.RUNNING:
            self.engine_state = self.STOPPING
            self.stop_attenuator = 1.0
            self.throttle = 0

    def set_throttle(self, value):
        self.throttle = np.clip(value, 0, MAX_RPM)

    def throttle_up(self):
        self.set_throttle(self.throttle + THROTTLE_STEP)

    def throttle_down(self):
        self.set_throttle(self.throttle - THROTTLE_STEP)

    def toggle_horn(self, on):
        self.horn_on = on

    def toggle_jake_brake(self, on):
        self.jake_brake_on = on
        if on and self.engine_state == self.RUNNING:
            self.engine_jake_braking = True
            self.jake_pos = 0.0

    def gear_up(self):
        """手动升档"""
        if self.engine_state == self.RUNNING:
            if self.selected_gear < self.num_gears:
                self.selected_gear += 1
                self._begin_shift('up')
                self.last_upshift_time = time.time()

    def gear_down(self):
        """手动降档 (带补油blip)"""
        if self.engine_state == self.RUNNING:
            if self.selected_gear > 1:
                self.selected_gear -= 1
                self._begin_shift('down')
                self.last_downshift_time = time.time()


# ============================================================================
# 主模拟器
# ============================================================================

class EngineSimulator:
    """主模拟器类"""

    def __init__(self, project_root):
        self.project_root = project_root
        self.running = True
        self.stream = None
        self.vehicles = []
        self.current_vehicle_idx = 0
        self.generator = None

    def load_vehicles(self):
        """加载车辆音源"""
        print("  正在加载音源文件...")
        self.vehicles = discover_vehicles(self.project_root)

        if not self.vehicles:
            print("  ⚠ 未找到项目音源文件，使用合成音源")
            # 创建一个合成音源作为后备
            self.vehicles = [self._create_synthetic_vehicle()]

        for i, v in enumerate(self.vehicles):
            idle_len = len(v.idle_samples)
            rev_len = len(v.rev_samples)
            knock_len = len(v.knock_samples)
            print(f"  [{i+1}] {v.name}")
            print(f"      idle:{idle_len} rev:{rev_len} knock:{knock_len} samples")

        self.generator = EngineSoundGenerator(self.vehicles[0])

    def _create_synthetic_vehicle(self):
        """创建合成音源 (后备方案)"""
        v = VehicleSounds.__new__(VehicleSounds)
        v.name = "Synthetic Diesel (合成)"
        v.idle_rate = 22050
        v.rev_rate = 22050
        v.knock_rate = 22050
        v.start_rate = 22050
        v.turbo_rate = 22050
        v.jake_brake_rate = 22050
        v.horn_rate = 22050

        t = np.linspace(0, 1, 22050, endpoint=False)
        v.idle_samples = (
            0.3 * np.sin(2 * np.pi * 55 * t) +
            0.2 * np.sin(2 * np.pi * 110 * t) +
            0.1 * np.sin(2 * np.pi * 165 * t) +
            0.05 * np.random.randn(len(t))
        ).astype(np.float32)
        v.rev_samples = (
            0.4 * np.sin(2 * np.pi * 110 * t) +
            0.3 * np.sin(2 * np.pi * 220 * t) +
            0.15 * np.sin(2 * np.pi * 330 * t) +
            0.05 * np.random.randn(len(t))
        ).astype(np.float32)
        t_k = np.linspace(0, 0.015, 330, endpoint=False)
        v.knock_samples = (np.exp(-t_k * 200) * np.sin(2 * np.pi * 80 * t_k) * 2).astype(np.float32)
        t_s = np.linspace(0, 2, 44100, endpoint=False)
        v.start_samples = (0.3 * np.sin(2 * np.pi * 25 * t_s) * (1 - t_s/2)).astype(np.float32)
        v.turbo_samples = (0.2 * np.sin(2 * np.pi * 2000 * t) + 0.1 * np.random.randn(len(t)) * 0.3).astype(np.float32)
        v.jake_brake_samples = v.rev_samples * 0.8
        t_h = np.linspace(0, 0.5, 11025, endpoint=False)
        v.horn_samples = (0.5 * np.sin(2*np.pi*420*t_h) + 0.3 * np.sin(2*np.pi*630*t_h)).astype(np.float32)

        return v

    def audio_callback(self, outdata, frames, time_info, status):
        """sounddevice 音频回调"""
        if self.generator:
            audio = self.generator.generate_audio(frames)
            outdata[:, 0] = audio
        else:
            outdata[:] = 0

    def start(self):
        """启动模拟器"""
        print()
        print("=" * 65)
        print("  RC Engine Sound Simulator - 使用项目真实音源")
        print("  基于 RC_Engine_Sound_ESP32 项目算法")
        print("=" * 65)
        print()

        self.load_vehicles()

        print()
        print("  操作说明:")
        print("  ─────────────────────────────────────────")
        print("  W / ↑    : 加油门")
        print("  S / ↓    : 减油门")
        print("  E        : 启动/停止引擎")
        print("  H        : 鸣笛 (按住)")
        print("  B        : Jake Brake (松油门时按)")
        print("  D / →    : 升档 (手动挡时使用)")
        print("  A / ←    : 降档 (手动挡时使用)")
        print("  1-9, 0   : 切换车辆音源 (0=第10辆)")
        print("  Q / ESC  : 退出")
        print("  ─────────────────────────────────────────")
        print()
        print(f"  当前车辆: [{self.current_vehicle_idx+1}] {self.vehicles[self.current_vehicle_idx].name}")
        print()

        # 启动音频流
        self.stream = sd.OutputStream(
            samplerate=SAMPLE_RATE,
            blocksize=BLOCK_SIZE,
            channels=CHANNELS,
            dtype='float32',
            callback=self.audio_callback
        )
        self.stream.start()

        # 输入处理
        self._input_loop()

    def _input_loop(self):
        """处理键盘输入"""
        try:
            if sys.platform == 'win32':
                self._input_loop_windows()
            else:
                self._input_loop_unix()
        except KeyboardInterrupt:
            pass
        finally:
            self.stop()

    def _input_loop_unix(self):
        """Unix/Linux/Mac 键盘输入"""
        import termios
        import tty
        import select

        old_settings = termios.tcgetattr(sys.stdin)
        try:
            tty.setcbreak(sys.stdin.fileno())

            while self.running:
                self._print_status()

                if select.select([sys.stdin], [], [], 0.05)[0]:
                    ch = sys.stdin.read(1)

                    if ch == '\x1b':
                        if select.select([sys.stdin], [], [], 0.01)[0]:
                            ch2 = sys.stdin.read(1)
                            if ch2 == '[':
                                ch3 = sys.stdin.read(1)
                                if ch3 == 'A':  # ↑
                                    self.generator.throttle_up()
                                elif ch3 == 'B':  # ↓
                                    self.generator.throttle_down()
                                elif ch3 == 'C':  # →
                                    self.generator.gear_up()
                                elif ch3 == 'D':  # ←
                                    self.generator.gear_down()
                            else:
                                self.running = False
                        else:
                            self.running = False
                    elif ch.lower() == 'w':
                        self.generator.throttle_up()
                    elif ch.lower() == 's':
                        self.generator.throttle_down()
                    elif ch.lower() == 'e':
                        if self.generator.engine_state == EngineSoundGenerator.OFF:
                            self.generator.start_engine()
                        elif self.generator.engine_state == EngineSoundGenerator.RUNNING:
                            self.generator.stop_engine()
                    elif ch.lower() == 'h':
                        self.generator.toggle_horn(True)
                    elif ch.lower() == 'b':
                        self.generator.toggle_jake_brake(True)
                    elif ch.lower() == 'd':
                        self.generator.gear_up()
                    elif ch.lower() == 'a':
                        self.generator.gear_down()
                    elif ch in '1234567890':
                        idx = int(ch) - 1 if ch != '0' else 9
                        if idx < len(self.vehicles):
                            self.current_vehicle_idx = idx
                            self.generator.set_vehicle(self.vehicles[idx])
                            auto_str = "[自动挡]" if self.vehicles[idx].automatic else "[手动挡]"
                            sys.stdout.write(f"\n  >>> 切换到: {self.vehicles[idx].name} {auto_str}\n")
                    elif ch.lower() == 'q':
                        self.running = False
                    else:
                        self.generator.toggle_horn(False)
                        self.generator.toggle_jake_brake(False)
                else:
                    self.generator.toggle_horn(False)
                    self.generator.toggle_jake_brake(False)

        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

    def _input_loop_windows(self):
        """Windows 键盘输入"""
        import msvcrt

        while self.running:
            self._print_status()

            if msvcrt.kbhit():
                ch = msvcrt.getch()

                if ch == b'\xe0' or ch == b'\x00':
                    ch2 = msvcrt.getch()
                    if ch2 == b'H':  # ↑
                        self.generator.throttle_up()
                    elif ch2 == b'P':  # ↓
                        self.generator.throttle_down()
                    elif ch2 == b'M':  # →
                        self.generator.gear_up()
                    elif ch2 == b'K':  # ←
                        self.generator.gear_down()
                elif ch == b'w' or ch == b'W':
                    self.generator.throttle_up()
                elif ch == b's' or ch == b'S':
                    self.generator.throttle_down()
                elif ch == b'd' or ch == b'D':
                    self.generator.gear_up()
                elif ch == b'a' or ch == b'A':
                    self.generator.gear_down()
                elif ch == b'e' or ch == b'E':
                    if self.generator.engine_state == EngineSoundGenerator.OFF:
                        self.generator.start_engine()
                    elif self.generator.engine_state == EngineSoundGenerator.RUNNING:
                        self.generator.stop_engine()
                elif ch == b'h' or ch == b'H':
                    self.generator.toggle_horn(True)
                elif ch == b'b' or ch == b'B':
                    self.generator.toggle_jake_brake(True)
                elif ch in [b'1', b'2', b'3', b'4', b'5', b'6', b'7', b'8', b'9', b'0']:
                    idx = int(ch) - 1 if ch != b'0' else 9
                    if idx < len(self.vehicles):
                        self.current_vehicle_idx = idx
                        self.generator.set_vehicle(self.vehicles[idx])
                elif ch == b'q' or ch == b'Q' or ch == b'\x1b':
                    self.running = False
                else:
                    self.generator.toggle_horn(False)
                    self.generator.toggle_jake_brake(False)
            else:
                self.generator.toggle_horn(False)
                self.generator.toggle_jake_brake(False)
                time.sleep(0.05)

    def _print_status(self):
        """打印实时状态"""
        if not self.generator:
            return

        states = {0: "OFF", 1: "STARTING", 2: "RUNNING", 3: "STOPPING"}
        state_str = states.get(self.generator.engine_state, "?")

        rpm = int(self.generator.current_rpm)
        throttle = int(self.generator.throttle)

        bar_len = 25
        rpm_bar = int(rpm / MAX_RPM * bar_len)
        bar = '█' * rpm_bar + '░' * (bar_len - rpm_bar)

        thr_bar = int(throttle / MAX_RPM * bar_len)
        thr = '█' * thr_bar + '░' * (bar_len - thr_bar)

        jake = " JAKE" if self.generator.engine_jake_braking else ""

        # 档位显示
        gear_str = f"G{self.generator.selected_gear}/{self.generator.num_gears}"
        if self.generator.shifting_in_progress:
            gear_str += "↑" if self.generator.shift_direction == 'up' else "↓"
        if self.generator.automatic:
            gear_str += " A"
        else:
            gear_str += " M"

        sys.stdout.write(
            f"\r  {state_str:8s} | "
            f"RPM [{bar}] {rpm:3d} | "
            f"THR [{thr}] {throttle:3d} | "
            f"{gear_str}{jake}  "
        )
        sys.stdout.flush()

    def stop(self):
        """停止"""
        self.running = False
        if self.stream:
            self.stream.stop()
            self.stream.close()
        print("\n\n  模拟器已停止。")


# ============================================================================
# 入口
# ============================================================================

def find_project_root():
    """查找项目根目录"""
    # 从当前脚本位置向上查找
    script_dir = os.path.dirname(os.path.abspath(__file__))

    # 如果脚本在 docs/ 目录下
    parent = os.path.dirname(script_dir)
    if os.path.exists(os.path.join(parent, 'src', 'vehicles', 'sounds')):
        return parent

    # 如果脚本在项目根目录
    if os.path.exists(os.path.join(script_dir, 'src', 'vehicles', 'sounds')):
        return script_dir

    # 尝试当前工作目录
    cwd = os.getcwd()
    if os.path.exists(os.path.join(cwd, 'src', 'vehicles', 'sounds')):
        return cwd

    return parent  # 默认


def check_dependencies():
    """检查依赖"""
    missing = []
    try:
        import numpy
    except ImportError:
        missing.append('numpy')
    try:
        import sounddevice
    except ImportError:
        missing.append('sounddevice')

    if missing:
        print(f"  错误: 缺少依赖库: {', '.join(missing)}")
        print(f"  请运行: pip install {' '.join(missing)}")
        sys.exit(1)


if __name__ == '__main__':
    check_dependencies()

    project_root = find_project_root()
    print(f"  项目路径: {project_root}")

    simulator = EngineSimulator(project_root)
    try:
        simulator.start()
    except Exception as e:
        print(f"\n  错误: {e}")
        import traceback
        traceback.print_exc()
        print("\n  提示: 确保音频设备可用")
        sys.exit(1)
