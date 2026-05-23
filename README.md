# BLDC FOC Motor Control Platform

> 基于 STM32 的 BLDC/PMSM 电机 FOC 控制平台
> 适用于：航模 / 船模 / 无人机 / 遥控车 ESC

## 产品定位

| 参数 | 范围 |
|------|------|
| 电压范围 | 7.4V - 300V (2S ~ 70S LiPo) |
| 负载电流 | 0.3A - 330A |
| MCU | STM32G4 / STM32F4 / STM32H7 |
| PWM 频率 | 8kHz - 50kHz 可调 |
| FOC 环路频率 | 10kHz - 40kHz |

## 应用场景

### 航模 / 船模 / 无人机 (Forward Only)
- ✅ 正转（油门 0~100%）
- ❌ 刹车（无刹车功能）
- ❌ 反转（不支持）

### 遥控车 (Forward + Reverse)
- ✅ 正转（前进 0~100%）
- ✅ 反转（倒退 0~100%）
- ✅ 中性区（死区 ±5%）
- ❌ 主动刹车（通过反转减速实现）

## 参考开源项目

- **SimpleFOC** - 轻量级 FOC 算法实现
- **VESC** - Benjamin's Vedder ESC，工业级电调方案
- **BHLI** - 开源电源与 FOC 控制算法

## 目录结构

```
x-team-motor-map/
├── Core/                   # FOC 核心算法
│   ├── Inc/
│   │   ├── foc.h           # FOC 主头文件
│   │   ├── clarke_park.h   # Clarke/Park 变换
│   │   ├── svpwm.h         # SVPWM 调制
│   │   ├── pid.h           # PID 控制器
│   │   ├── pll_estimator.h # PLL 速度/角度估算
│   │   └── motor.h         # 电机抽象层
│   └── Src/
│       ├── foc.c
│       ├── clarke_park.c
│       ├── svpwm.c
│       ├── pid.c
│       ├── pll_estimator.c
│       └── motor.c
├── Drivers/                # 硬件驱动层
│   ├── adc_driver.h/c      # 电流/电压采样
│   ├── pwm_driver.h/c      # PWM 生成
│   ├── encoder.h/c         # 编码器/霍尔传感器
│   └── timer_driver.h/c    # 定时器管理
├── Protection/             # 保护系统
│   ├── protection.h/c      # 过压/欠压/过流/过温
├── App/                    # 应用层
│   ├── app_model.h/c       # 航模/船模/无人机
│   └── app_car.h/c         # 遥控车
├── Config/
│   └── platform_config.h   # 平台配置
├── Examples/               # 示例工程
│   ├── RC_Model/main.c     # 航模示例
│   └── RC_Car/main.c       # 车模示例
└── Docs/                   # 文档
```

## 核心特性

### 1. FOC 算法
- Clarke 变换 (3-phase → αβ)
- Park 变换 (αβ → dq)
- 反 Park 变换 (dq → αβ)
- SVPWM 空间矢量调制
- 电流环 PI 控制 (Id/Iq)
- 速度环 PI 控制
- PLL 无感位置估算

### 2. 双模式支持
```c
// 航模/船模/无人机模式
APP_MODE_FORWARD_ONLY

// 遥控车模式 (前进+倒车)
APP_MODE_FORWARD_REVERSE
```

### 3. 保护系统
- 过压保护 (OVP): 300V 阈值可调
- 欠压保护 (UVP): 7.4V 阈值可调
- 过流保护 (OCP): 330A 阈值可调
- 过温保护 (OTP): NTC 温度监测
- 堵转保护 (Stall)
- 硬件死区时间

### 4. 输入信号
- PPM/PWM 输入 (1-2ms)
- SBUS 输入 (可选)
- CAN 总线 (可选)

## 快速开始

```c
#include "motor.h"

Motor_t motor;
MotorConfig_t cfg = {
    .voltage_max = 300.0f,
    .current_max = 100.0f,
    .pole_pairs = 7,
    .kv_rating = 1000,
    .phase_resistance = 0.02f,
    .mode = APP_MODE_FORWARD_ONLY,
};

Motor_Init(&motor, &cfg);

while (1) {
    float throttle = PPM_ReadThrottle();  // 读取油门
    Motor_SetThrottle(&motor, throttle);   // 设置油门
    Motor_RunFOC(&motor);                  // 执行 FOC (10-40kHz)
}
```

## 硬件建议

### MCU 推荐
| 型号 | 适用场景 | 理由 |
|------|----------|------|
| STM32G474 | 主力推荐 | 数学加速器、高分辨率 PWM、多路 ADC |
| STM32F405 | 经济方案 | 够用、便宜、生态好 |
| STM32H743 | 高端方案 | 480MHz、双核、浮点性能强 |

### 驱动芯片推荐
| 电流等级 | 驱动芯片 | 说明 |
|----------|----------|------|
| 0.3A-30A | DRV8313 | 集成式、简单 |
| 30A-80A | DRV8302/DRV8305 | 外置 MOS |
| 80A-200A | DRV8353 + 外置MOS | 大电流 |
| 200A-330A | 分立门驱 + 多并MOS | 超大电流 |

## License

MIT License
