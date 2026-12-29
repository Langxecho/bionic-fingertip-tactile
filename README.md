# 多模态仿生指尖主动材质识别系统（Tactile-ProjA-01）

基于 **ESP32-S3-DevKitC-1 (N16R8)** + **GX28 双轴步进直线滑台（TMC2209 静音驱动）** + **100 mm 3D 打印仿生悬臂** + **1 kg 称重测力底座（HX711）** + **12 V PI 柔性加热膜（D4184 PWM）** + **0.1 mm MF55 超薄薄膜 NTC** + **GY-291 ADXL345 高速 4 线 SPI 振动传感器** 构建的桌面级多模态主动触觉实验平台。

系统完整复现人类手指分辨材质的「**按一下（法向刚度）—停一下（2 秒瞬态导热温降）—按需滑一下（高速摩擦振动纹理）**」三模态主动感知闭环，配套开源固件、本地 Web 实时调试与自动多轮连测控制台、3D 可打印悬臂 STL、离线交互式 3D 装配预览，以及完整实验参考手册与详尽九步实操教学讲义。

![多模态仿生指尖实验台 3D 成品装配示意图](docs/images/fingertip_3d_model.png)

---

## 仓库目录结构

```text
bionic-fingertip-tactile/
├── platformio.ini                                     # ESP32-S3 独立工程配置 ([env:tactileA])
├── src/
│   └── tactile_projA_main.cpp                         # V2 实机验收固件（64细分校准、梯形加减速、800g过载保护、一键三模态探测）
├── web_console/
│   ├── tactile_panel.py                               # 本地 Web 调试与自动连测后端 (端口 8796)
│   ├── tactile_panel.html                             # 实时传感监控、双轴点动、秤台中心锁定、38°C自动连测前端
│   ├── panel_config.json                              # 秤台中心坐标配置文件
│   ├── probe_records_sample.csv                       # 实机铝块与实木块连测样板数据
│   ├── requirements.txt                               # Python 依赖 (pyserial)
│   └── 启动本地控制台.bat                              # Windows 一键启动脚本
├── hardware_3d/
│   ├── bionic_fingertip_arm_100mm.stl                 # 100 mm 免支撑 3D 打印悬臂支架 (30×30mm 法兰)
│   └── preview_3d/                                    # 离线 Three.js 交互式 3D 装配与悬臂模型预览
└── docs/
    ├── 多模态仿生指尖主动材质识别实验参考手册.md / .pdf  # V2.0 实验参考手册（含淘宝实购 BOM、原理图与 12 周考核表）
    ├── 多模态仿生指尖主动材质识别教学讲义.md / .pdf      # V2.0 教学讲义（含九道细化装配接线工序、万用表调流与 FAQ）
    └── images/                                        # 3D 装配图、IEEE 规范原理图 (PNG/SVG) 与模块实物图
```

---

## 核心硬件引脚锁定表（与 V2 固件 100% 一致）

![整机电路原理与仿生指尖多层贴合剖面图](docs/images/fingertip_projA_schematic.png)

| 功能模块 | ESP32-S3 引脚 | 供电与关键参数 |
| :--- | :---: | :--- |
| **X 轴水平滑台（TMC2209 #1）** | `STEP=15 / DIR=16 / EN=17` | 逻辑 `3.3 V` / 动力 `12 V`；实测 `3200 step/mm`；`Vref = 0.60–0.70 V` |
| **X 轴左端机械限位开关** | `GPIO 41` | 装于水平导轨最左端；右端软件软限位 `85 mm` 防撞 |
| **Z 轴垂直滑台（TMC2209 #2）** | `STEP=4 / DIR=5 / EN=6` | 逻辑 `3.3 V` / 动力 `12 V`；`Z_DIR_INVERT=true`（`+` 上移 / `-` 下压） |
| **Z 轴顶部机械限位开关** | `GPIO 42` | 装于竖直导轨最顶端；下压内置 **`800 g` 过载急停保护** |
| **HX711 称重测力底座** | `DT=8 / SCK=9` | `3.3 V` 供电；24-bit 法向力实时监测 |
| **GY-291 ADXL345（4 线 SPI）** | `CS=10 / SDA=11 / SCL=12 / SDO=13` | `3.3 V` 供电；`3200 Hz` 模式，`INT1/INT2` 悬空 |
| **D4184 双 MOS 加热开关** | `TRIG/PWM=40`（另接 `GND`） | `3.3 V` PWM 控制 `12 V 0.8 W` PI 加热膜；超 `55 °C` 自动切断 |
| **指尖 MF55 薄膜 NTC 测温** | `GPIO 1`（选配室温参考 `GPIO 2`） | `3.3 V → 10 kΩ(1%) → GPIO 1 → MF55 NTC → GND` |

> **安全红线**：面包板红轨全程**仅接 `3.3 V`**；`12 V` 电源红线只能进入两块 42 步进扩展板 `VIN` 与 D4184 `VIN+`，严禁接入面包板或 ESP32；首次通电前须**拔掉步进电机插头**并用万用表调准 TMC2209 `Vref` 至 `0.60–0.70 V`。

---

## 快速开始

### 1. 编译并烧录 ESP32-S3 固件

安装 VS Code + PlatformIO IDE（及 CH343 USB 串口驱动），用数据线连接开发板 **`UART / COM`** 口后执行：

```powershell
pio run -e tactileA -t upload --upload-port COM7
```

### 2. 启动本地 Web 实时调试与自动连测控制台

```powershell
pip install -r web_console/requirements.txt
python web_console/tactile_panel.py
```

Windows 用户也可直接双击 `web_console/启动本地控制台.bat`，随后浏览器访问 **`http://127.0.0.1:8796/`**：
- 点击 **「🏠 双轴归零 (先Z后X)」** 建立物理坐标系；
- 移动 X 轴至试样正上方并点击 **「📍 锁定当前 X 为秤台中心」** 永久保存；
- 选择当前试样标签、压力（默认 `250 g`）、短滑距离（`10 mm`）与连测次数（如 `5` 次），点击 **「🔥 预热38°C自动连测」**，系统自动完成三模态采集、实时材质判别并将结果落盘至 CSV。

### 3. 查看 3D 装配交互预览与打印悬臂

- 3D 打印模型：`hardware_3d/bionic_fingertip_arm_100mm.stl`（免支撑一体打印，法兰 `30 × 30 × 6 mm`，有效臂长 `100 mm`）。
- 交互式 3D 预览：在 `hardware_3d/preview_3d` 目录执行 `python -m http.server 8795` 并访问 `http://127.0.0.1:8795/`。

---

## 配套文档

- **实验参考手册（V2.0，含完整淘宝采购 BOM 与 12 周实训表）**：[Markdown](docs/多模态仿生指尖主动材质识别实验参考手册.md) ｜ [PDF](docs/多模态仿生指尖主动材质识别实验参考手册.pdf)
- **实操教学讲义（V2.0，含九道详细装配接线工序与高频 FAQ）**：[Markdown](docs/多模态仿生指尖主动材质识别教学讲义.md) ｜ [PDF](docs/多模态仿生指尖主动材质识别教学讲义.pdf)
