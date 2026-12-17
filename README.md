# OneWheel · TC264 V2.6 过渡主板

控制代码源于[哈工大（深圳）第 19 届摩托组项目](https://github.com/carInHITSZ/code/tree/1dd222e/TLD7002_TC264_Demo)。当前固件只运行角度环、增量角速度环和两路有刷后轮的平衡控制。姿态使用上一版 OneWheel 的 IMU660RB 六轴读取与 A+ r10h 融合。电磁门另行采集、滤波、解算和显示。

## 上电与屏幕菜单

上电进入 **OneWheel V2.6** 首页，电机输出为零。让车体静止完成 IMU 标定和融合预热，屏幕显示 **READY** 后可启动。停车时 **K1 上、K2 下、K3 确认、K4 返回**。带确认提示的操作再按一次 K3，运行中按 K3 直接停车。

| 菜单 | 用途 |
| --- | --- |
| Balance | 启动和停车、查看当前角度、目标角度、实际和目标角速度及两路 PWM |
| PID | 同页编辑角度环和增量角速度环，启动角速度测试或单轴平衡测试 |
| Zero | 在同一页独立设置 Roll Zero 和 Pitch Zero，也可扶到实际直立姿态后执行 Capture both upright。Save to Flash 保存两项 |
| Attitude | 查看姿态与 IMU 状态、停车重新标定 |
| Motor | 设置左右有符号 PWM，点动左、右或两路，查看实际 PWM、DIR 和编码器计数 |
| Gate Debug | 查看四路电磁 ADC、滤波值、信号质量、场强与方位 |
| WiFi SPI | 停车连接或断开、查看电脑地址、模块端口以及发送确认和错误计数 |
| Storage | 保存到 Flash、读取已保存参数或把默认值载入 RAM |

编辑参数时，K1/K2 加减并立即写入 RAM，短按 K3 切换步长，K4 退出编辑。需要断电保留时，在停车状态使用 Save to Flash。

电机点动在架空车轮时使用，指令范围为 ±3000，二次确认后持续输出，按 K3 或 K4 停车。Test Both 会使用独立的左右设定，可用于核对差动方向。

启动要求 IMU 就绪并处在目标角 ±12° 内。运行中超过目标角 ±35°、IMU 链路或姿态融合故障、按 K3 时切断两路 PWM。保存 Flash 后让车体保持静止，等 IMU 再次显示 READY。

IMU 和电磁 ADC 每 1 ms 更新，角速度环 2 ms，角度环 4 ms。单轴平衡使用所选姿态轴和角速度。Roll 模式使用等幅反号的左右 PWM，左倾时输出左正右负。Pitch 模式沿用两路同号的公共输出。在 PID 页选择 Balance axis，两种模式分别读取 Zero 页中对应的零点。电磁数据和编码器计数用于观测。电磁门启停测试时可比较 Gate Debug 的 RAW、FILT、方位与场强。

## WiFi SPI

- 复制 [配置模板](code/config_private.example.h) 为同目录的 `config_private.h`，填写热点、密码和电脑在同一网络内的 IPv4。此文件由 Git 忽略。
- 将模块接到 P10，停车时在主菜单进入 **WiFi SPI → Connect**。显示 **UDP CONFIGURED** 表示模块已配置 UDP，上位机收到数据后可确认链路。
- 电脑默认监听 UDP **1349**，模块本地 UDP 端口默认 **6666**。可在私有配置中覆盖 `STATION_WIFI_PC_PORT` 和 `STATION_WIFI_LOCAL_PORT`，以屏幕显示为准。
- 沿用上一版上位机的 `cfg v1` 参数握手、`att` 姿态和 `stat` 状态报文，支持停车读取和修改平衡参数、远程 Stop。启动、Flash 操作和 IMU 标定通过屏幕菜单执行。电磁门诊断可通过 `cfg:gate_status,<序号>` 查询。

门解算保持 A0/A1/A2/A3 的诊断顺序，内部按 A0/A1/A3/A2 输入模型。gate_status 末三项是采样时的 Pitch Zero − Pitch、Roll − Roll Zero、Yaw（度），假设直立零点对应接收板水平。IMU 未就绪时显示 IMU WAIT。方位右正，周期 180°，固定位置旋转时可检查方位减 Yaw 是否稳定。四路按 2026-12-17 直立旋转数据标定，F 为四路扣底后 ADC 之和除以 1000。OUT RANGE 表示信号或倾角超出标定工作范围，POOR FIT 表示四路组合与标定不符。

## 引脚

接口位号和编号按逐飞《TC264 主板原理图 V2.6.2.1》第 4、5 页。编码器每 25 ms 显示一次计数，T5/T6 按 A 相上升沿计数，B 相电平决定硬件计数方向（×1）。固件统一读数符号，左侧取反、右侧沿用原符号。每个电机给正 PWM 时，其编码器反馈应为正。

| 功能 | 插座 | TC264 与针脚 |
| --- | --- | --- |
| 左有刷驱动 | P5 | DIR P21.2（2），PWM P21.3（6），GND（4） |
| 右有刷驱动 | P5 | DIR P21.4（1），PWM P21.5（5），GND（3） |
| 左增量编码器 | P12 | A P10.3（4），B P10.1（3），3V3（5），GND（6） |
| 右增量编码器 | P14 | A P20.3（4），B P20.0（3），3V3（5），GND（6） |
| IMU SPI0 | P4 | SCK P20.11（3），MOSI P20.14（4），MISO P20.12（5），CS P20.13（6），3V3（1），GND（2） |
| IPS200 SPI2 | P3 | SCK P15.3（6），MOSI P15.5（8），RST P15.1（10），DC P15.0（12），CS P15.2（14），BL P15.4（16），3V3（4），GND（2） |
| WiFi SPI3 | P10 | MISO P22.1（1），SCK P22.3（3），CS P22.2（4），MOSI P22.0（5），INT P15.8（6），RST P23.1（10），5V（9），GND（7、8），NC（2） |
| 按键 | S3～S6 | K1 P20.6，K2 P20.7，K3 P11.2，K4 P11.3 |
| 拨码 / 蜂鸣器 | S2 / B1 | P33.11、P33.12 / P33.10，保持闲置 |
| 电磁接收 | P7 / OPA_MOD1 | P7.1 → A0 垂直，P7.3 → A1 前向，P7.4 → A2 左后 −120°，P7.6 → A3 右后 +120°，P7.2 和 P7.5 为地 |
| 舵机接口 | P1 | P33.9（1），当前闲置 |

P5 是外接有刷驱动的**信号口**。PWM 保持原项目的 500 Hz，限幅 9800/10000。P7 的电感信号要通过 OPA_MOD1，运放用板上独立的 VCCOP 电源。P8 是备用第二组运放输入。IMU 使用原 OneWheel 的 IMU660RB 和车体系默认映射。当前平衡轴选 Roll，零点以哈工大原程序的 0.8° 为初值。可在 [moto_board.h](code/moto_board.h) 修改轴选项 `MOTO_BALANCE_USE_PITCH`、零点 `MOTO_BALANCE_ZERO_DEG` 及两级 PID 参数。

## 编译

使用 AURIX Development Studio 1.10.10 的 Debug 配置，ADS 工程名为 `OneWheelUpright`。[moto_board.h](code/moto_board.h) 定义固件默认参数，[PID.c](code/PID.c) 实现控制器。有效的 Flash 参数记录会在上电时覆盖默认值。

VS Code 中的 CMake 配置只提供 C/C++ IntelliSense 所需的源文件和头文件路径，不用于生成 TC264 固件。固件仍需使用 ADS 中的 TASKING 工具链编译。
