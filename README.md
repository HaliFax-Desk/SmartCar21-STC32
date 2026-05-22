# STC32 智能车视觉导航系统

基于 STC32G144K 的智能车视觉导航项目，由 [SeekFree 逐飞科技](https://seekfree.taobao.com/) 开源库构建。

---

## 项目概览

| 项目属性 | 详情 |
|----------|------|
| MCU 平台 | STC32G144K (251 内核, 96MHz 主频) |
| 编译器 | Keil C251 V5.60.0 (PK251 专业版) |
| 图像传感器 | MT9V03X (188×120 灰度, 最高 100fps) |
| 显示模组 | IPS200 (160×120) / TFT180 兼容 |
| 六轴 IMU | IMU660RA/RB / IMU963RA |
| TOF 测距 | DL1A / DL1B |
| 通信接口 | USB CDC / BLE6A20 / WiFi SPI / 无线串口 |
| 许可证 | GPL 3.0 |

**编译状态**: 0 Error, 7 Warning | Code: 144KB | XDATA: 46.9KB

---

## 目录结构

```
stc32/
├── libraries/                    # 底层驱动库 (SeekFree 标准库)
│   ├── doc/
│   │   └── version.txt          # 版本说明
│   ├── zf_common/               # 通用基础模块
│   │   ├── zf_common_clock      # 时钟配置 (96MHz)
│   │   ├── zf_common_debug      # 调试信息输出
│   │   ├── zf_common_fifo       # FIFO 缓冲区
│   │   ├── zf_common_font       # 字库
│   │   ├── zf_common_function   # 通用工具函数
│   │   ├── zf_common_interrupt  # 中断管理
│   │   ├── zf_common_typedef    # 类型定义 (PID 结构体等)
│   │   └── stc32g144k246.h      # MCU 寄存器定义
│   ├── zf_driver/               # 外设驱动层
│   │   ├── zf_driver_adc        # ADC 驱动
│   │   ├── zf_driver_delay      # 延时函数
│   │   ├── zf_driver_eeprom     # EEPROM 驱动
│   │   ├── zf_driver_encoder    # 编码器驱动
│   │   ├── zf_driver_exti       # 外部中断
│   │   ├── zf_driver_gpio       # GPIO 驱动
│   │   ├── zf_driver_pit        # 周期中断定时器
│   │   ├── zf_driver_pwm        # PWM 驱动
│   │   ├── zf_driver_soft_iic   # 软件 IIC
│   │   ├── zf_driver_spi        # SPI 驱动
│   │   ├── zf_driver_spi_dma    # SPI DMA 驱动
│   │   ├── zf_driver_timer      # 定时器驱动
│   │   ├── zf_driver_uart       # UART 驱动
│   │   └── zf_driver_usb_cdc    # USB CDC 驱动
│   ├── zf_device/               # 设备驱动层
│   │   ├── mt9v03x              # 摄像头驱动 (SCCB + DMA 图像采集)
│   │   ├── mt9v03x_dma.LIB      # 摄像头 DMA 预编译库
│   │   ├── ips114/ips200/ips200pro  # 显示屏驱动
│   │   ├── tft180               # TFT 屏驱动
│   │   ├── imu660ra/imu660rb/imu963ra  # 六轴 IMU 驱动
│   │   ├── dl1a/dl1b            # TOF 激光测距
│   │   ├── ble6a20              # 蓝牙通信
│   │   ├── wifi_spi             # WiFi 通信
│   │   ├── wireless_uart        # 无线串口
│   │   └── config.LIB           # 设备配置预编译库
│   └── zf_components/           # 组件层
│       ├── stc32g_usb_lib/      # USB 协议栈
│       └── seekfree_assistant/  # 上位机通信协议
│
└── project/
    ├── user/
    │   ├── main.c               # 主程序入口
    │   └── isr.c                # 中断服务 (所有 DMA/TIM/INT 中断)
    └── mdk/                     # Keil MDK 工程目录
        ├── camer.c/h            # ★ 核心视觉算法 (~1900行)
        ├── steer.c/h            # 舵机 PID 控制
        ├── tft180.c/h           # 图像显示与调试
        ├── Fuzzy.c/h            # 参数配置
        ├── INIT.c/h             # 硬件初始化 (引脚/舵机/PWM/编码器)
        ├── motor.c/h            # 电机驱动 (预编译)
        ├── KEYJC.c/h            # 按键检测
        ├── seekfree.uvproj      # Keil 工程文件
        └── out_file/            # 编译输出 (HEX/MAP/LST)
```

---

## 核心视觉算法

视觉算法全部集中在 `project/mdk/camer.c`，形成一条完整的**图像处理管线**。

### 视觉处理管线

```
摄像头采集 (DMA, 188×120, MT9V03X)
    │
    ▼
compressimage()         图像压缩: 188×120 → 80×60 (0.6ms)
    │
    ▼
Get01change_dajin()     大津阈值 + 分段动态二值化 (2.7ms)
    │
    ▼
Pixle_Filter()          邻域投票去噪
    │
    ▼
DrawLinesFirst()        底边搜索: 双向检测赛道左右边界 (30μs)
    │
    ▼
DrawLinesProcess()      逐行边界跟踪: 邻域扫描 + 跳变检测 + 丢边补偿 (8μs)
    │
    ▼
Search_Border_OTSU()    边界回溯 (爬虫算法): 智能跟踪左右边界
    │
    ▼
Element_Test()          元素识别: 直线/坡道/十字/左圆环/右圆环/斑马线
    │
    ▼
DrawExtensionLine()     丢失补线: 边界丢失区域线性延伸 + 中线插值
    │
    ▼
RouteFilter()           路径平滑: 中线平滑滤波 (2μs)
    │
    ▼
Element_Handle()        圆环处理: 9 状态机控制 (3μs)
    │
    ▼
GetDet()                加权前瞻偏差: 10点正态加权 + 速度自适应
    │
    ▼
输出: ImageStatus.Det_True (中线偏差 0-79)
```

### 图像预处理

#### 图像压缩 `compressimage()`
- 将 MT9V03X 的 188×120 原始灰度图像压缩到 80×60
- 使用最近邻插值
- 压缩后触发 `mt9v03x_finish_flag = 0` 启动下一帧 DMA

#### 大津阈值 (Otsu) `Threshold_deal()`
- 标准 Otsu 最大类间方差法自动计算最优二值化阈值
- 优化: 单向搜索至 `deltaTmp` 下降即停止
- 配合下限 `Threshold_static` (70) 和上限 `Threshold_detach` (170)

#### 分段动态阈值 `Get01change_dajin()`
- 在图像不同区域使用不同的阈值偏移补偿光照不均匀:
  - 最左 16 列: `Threshold - 10`
  - 第 70-75 列: `Threshold - 10`
  - 第 65+ 列: `Threshold - 10`
  - 中间区域: 原始阈值

#### 噪点滤波 `Pixle_Filter()`
- 对 10-40 行 × 10-70 列区域的孤立噪点进行填充
- 条件: 中心为黑 (0) + 四邻域全白 (≥4)

### 赛道边界搜索

#### 底边搜索 `DrawLinesFirst()`
- 从第 59 行 (最底部) 开始
- 以 `ImageSensorMid = 39` 为图像机械中心
- 双向搜索黑白跳变点寻找左右赛道边界
- 容错处理: 中心点为黑时向两侧扩展搜索
- 连续检查 55-58 行确认底边界稳定性

#### 逐行边界跟踪 `DrawLinesProcess()`
- 从底边向上逐行搜索赛道边界
- 邻域范围: `±ImageScanInterval` (默认 2, 十字路口 2)
- 通过 `GetJumpPointFromDet()` 检测黑白跳变:
  - **`T`**: 正常找到黑→白边界
  - **`W`**: 找不到边界 (全白, 可能丢边)
  - **`H`**: 中间为黑 (可能在障碍物或特殊元素中)

**丢失边补偿策略**:
- 当 `IsLeftFind == 'W'` 时: 沿已有切线延伸
- 使用历史 15 行数据计算边界斜率
- 至少需要 8 个有效点确认斜率有效性
- 宽度 < 7 或边界极端值 → 停止搜索

#### 边界回溯算法 `Search_Left_and_Right_Lines()` (爬虫算法)
- 使用 8 邻域方向编码进行边界追踪
- 从底边边界点出发, 向上逐像素追踪
- 判定 4 方向 (0=上, 1=右, 2=下, 3=左)
- 左右边分别使用独立的邻域规则
- 限制步数 ≤ 400 防止死循环

### 赛道元素识别 (6 种元素)

| 元素 | 检测函数 | 核心特征 | 可靠性 |
|------|----------|----------|--------|
| **直线加速段** | `Straightacc_Test()` | 中线方差 < 阈值 + OFFLine ≤ 7 | ★★★★ |
| **坡道** | `Ramp_Test()` | OFFLine=2 + 底部宽>15 + TOF<400mm | ★★★★ |
| **十字路口** | `Cross_Test2()` | 左/右侧各三段式: 有边→丢边→恢复 | ★★★ |
| **左圆环** | `Element_Judgment_Left_Rings()` | 多条件: 右丢边 + 边界跳变 + 回溯突变 | ★★★★★ |
| **右圆环** | `Element_Judgment_Right_Rings()` | 对称于左圆环的逻辑 | ★★★★★ |
| **斑马线/停车** | `banmaxian()` | 50-57行扫描: 黑段(2-7像素)≥4 | ★★★ |

#### 十字路口检测详解
- 分别在左/右侧各搜索**三段式结构**:
  - 底段 (low): 连续 `T` (有边)
  - 中段 (mid): 连续 `W` (丢边，路口空白区)
  - 顶段 (high): 连续 `T` (恢复，路口远端重新看到赛道)
- 左右两侧必须同时满足: low>5 + mid>5 + high>4

#### 圆环检测 — 9 状态机
```
Flag 0 ──→ 1(检测环入口) ──→ 2(确认) ──→ 5(出环准备) ──→ 6(出环) ──→ 7(入环) ──→ 8(确认) ──→ 9(完成)
```

各状态处理策略:
- **Flag 1-4**: 使用预设 `Half_Road_Wide[]` 补偿半边赛道宽度
- **Flag 5-6**: 搜索赛道远端边界点, 用线性规划补全中线
- **Flag 7**: 检测对面赛道边界寻找环入口
- **Flag 8**: 在固定 X=28 处搜索黑白边界确定赛道恢复点
- **Flag 9**: 已出环, 恢复正常行驶

### 偏差提取 `GetDet()` — 速度自适应前瞻

**10 点加权滑动平均**，权重近似正态分布:
```
[0.96, 0.92, 0.88, 0.83, 0.77, 0.71, 0.65, 0.59, 0.53, 0.47]
```

**速度自适应前瞻**:
```
SpeedGain = (nowSpeed - MinSpeed) × 0.2 + 0.5
TowPoint  = BaseTowPoint - SpeedGain    // 速度越快, 前瞻越远
```

各场景前瞻值:
| 场景 | 前瞻值 |
|------|--------|
| 圆环 | 30 |
| 直线 | 可配置 |
| 十字 | 22 |
| 坡道 | 32 |
| 普通 | 24 - SpeedGain |

---

## 控制系统

### 舵机控制 `steer.c`

| 参数 | 值 | 说明 |
|------|-----|------|
| `steer_middle` | 750 | 舵机中位 |
| `steer_left` | 816 | 左极限 |
| `steer_right` | 695 | 右极限 |
| 控制频率 | 50Hz | 每 20ms 更新 (TIM0_PIT) |
| PID 类型 | 变参数 P-D | 无 I 项 |

**动态 P 参数**:
```c
P = 1.5 + (Det_True - MiddleLine)² × 0.0015    // 大弯自动加强转向
D = 5                                           // 固定微分项
```

### 电机控制
- 4 路 PWM 电机驱动 (PWMD/PWMB/PWMF)
- 2 路编码器测速 (PWMA/PWMC)
- TIM1_PIT 每 5ms 执行测速 (200Hz)

### 控制周期
| 控制回路 | 周期 | 频率 |
|----------|------|------|
| 舵机 | 20ms | 50Hz |
| 测速 | 5ms | 200Hz |
| TOF 测距 | 10ms | 100Hz |

---

## 性能分析

### 编译指标
| 指标 | 数值 | 评估 |
|------|------|------|
| 代码大小 | 144KB | Flash 已用满 (芯片最大 144KB) |
| XDATA | 46.9KB | 需确认外部 XRAM 配置 |
| EDATA | 8.2KB | 合理范围 |
| CONST | 13.9KB | 常量区 |

### 视觉处理耗时 (单帧, 假设 10ms 帧周期)
| 处理步骤 | 耗时 | 占比 |
|----------|------|------|
| compressimage() | 0.6ms | 6% |
| Get01change_dajin() | 2.7ms | **27%** |
| Pixle_Filter() | ~0.3ms | 3% |
| DrawLinesFirst() | 30μs | <1% |
| DrawLinesProcess() | 8μs | <1% |
| Search_Border_OTSU() | ~1-2ms | 10-20% |
| Element_Test() | 5μs | <1% |
| 其余 (补线/滤波/GetDet) | ~0.5ms | 5% |
| **总计** | **~5-6ms** | **50-60%** |

> **瓶颈**: Otsu 二值化耗时 2.7ms，占帧周期的 27%。

---

## 功能完整度

### 已实现功能
| 功能 | 完成度 | 说明 |
|------|--------|------|
| 摄像头驱动 | 100% | MT9V03X 全功能, DMA 采集 |
| 图像压缩 | 100% | 最近邻插值 188×120→80×60 |
| 自适应二值化 | 100% | Otsu + 分段动态阈值 |
| 赛道边界检测 | 100% | 丢边补偿 + 斜率延伸 |
| 直线检测 | 100% | 方差法判定 |
| 十字路口检测 | 100% | 三段式结构分析 |
| 圆环检测 | 100% | 9 状态机, 左右圆环 |
| 坡道检测 | 100% | 图像 + TOF 联合判断 |
| 斑马线/停车 | 95% | 检测已实现 |
| 舵机 PID | 90% | 变 P-D 控制器 |
| 速度自适应前瞻 | 100% | 正态加权 + 自适应 |
| 显示调试 | 100% | IPS200 边界/中线可视化 |
| 上位机通信 | 100% | SeekFree Assistant 协议 |

### 待完善功能
| 功能 | 完成度 | 说明 |
|------|--------|------|
| 电机控制 | 60% | 在预编译 `.LIB` 中, 不可直接修改 |
| 模糊控制 | 20% | 仅参数配置, 未实现模糊推理 |
| IMU 融合 | 30% | 驱动已集成, 未参与控制 |
| 舵机 I 项 | 0% | 无积分项, 可能有稳态误差 |
| 车库检测 | 0% | 枚举已定义但未实现 |
| 路障检测 | 0% | 未实现 |

---

## 构建与运行

### 环境要求
- **IDE**: Keil MDK V5.25+ (C251 编译器)
- **工具链**: PK251 Prof. Developers Kit V5.60.0
- **目标 MCU**: STC32G144K246
- **主频**: 96MHz (内部时钟)

### 编译
1. 打开 `project/mdk/seekfree.uvproj`
2. 选择 Target: `stc32g144k246`
3. Build (F7)

### 关键硬件引脚
| 功能 | 引脚 | 说明 |
|------|------|------|
| 摄像头 D0-D7 | P20-P27 | 8 位并行数据 |
| 摄像头 SCL | PB6 | SCCB 通信 |
| 摄像头 SDA | PB7 | SCCB 通信 |
| 摄像头 VSYNC | P33 (INT1) | 场同步信号 |
| 舵机 | PA0 (PWME_CH1) | 50Hz PWM |
| 电机 PWM1-4 | P51/P53/P74/P76 | 四路独立 PWM |
| 电机 DIR1-4 | P50/P52/P75/P77 | 四路方向信号 |
| 编码器 A | P60/P62 (PWMA) | 正交编码器 1 |
| 编码器 B | P40/P42 (PWMC) | 正交编码器 2 |
| TOF | 参见 dl1a/dl1b 头文件 | IIC 接口 |

---

## 优化建议

1. **Otsu 优化** (高优先级): 改用查表法或固定自适应阈值, 可节省约 2ms 处理时间
2. **IMU 融合** (高优先级): 融合陀螺仪角速度辅助弯道预判和出弯检测
3. **模糊控制实现** (中优先级): 替代现有的简单 P-D 控制器
4. **代码重构** (中优先级): 减少全局变量, 增加参数化配置, 修复 GB2312 编码下的中文注释
5. **Flash 空间** (低优先级): 当前 144KB 已用满, 新增功能需优化现有代码

---

## 许可证

本项目使用 GPL 3.0 开源协议。

底层驱动库版权归 [SeekFree 逐飞科技](https://seekfree.taobao.com/) 所有。

---

## 版本

- 底层库版本: 参见 `libraries/doc/version.txt`
- 首次发布: 2025-11-20
- 最后构建: 2026-04-16
