# CLAUDE.md：SLAM 小车（ECE5725 Final）

在 Raspberry Pi 4 上做一辆差速小车：LD19 激光雷达 + 轮式编码器 + MPU6050，实时建 2D 占据栅格地图并保存。
本文件是项目的唯一依据；与旧文档（background.md / task.md）冲突时以本文件为准。

## 硬性约束
- Raspberry Pi 4 + Raspberry Pi OS + PREEMPT 实时内核（课程 Lab 编译，**不要动内核和 boot 配置**，除非我明确要求）
- 纯 Linux + Python 3，**不使用 ROS / ROS2**
- SLAM：BreezySLAM（`RMHC_SLAM`，从 GitHub `simondlevy/BreezySLAM` 安装）
- **没有 PiTFT**。地图通过 **WiFi 在电脑浏览器里显示**（Pi 上跑网页服务，见下方「远程网页显示」）；遥控用 SSH 键盘
- 目录：源码 `src/`，测试 / 标定脚本 `tests/`，文档 `docs/`，安装脚本 `setup/`

## 硬件与引脚（已锁定，不要改）

所有 GPIO 编号均为 BCM。代码里统一从 `src/config.py`（或 `config.yaml`）读取，不要在各模块里硬编码。

### 底盘
- **两轮差速 + 一个万向轮**：左右 TT 电机各驱动一个 65 mm 轮，万向轮只起支撑作用
- 运动学：v = (v_L + v_R) / 2，ω = (v_R − v_L) / 轮距；能原地转向（v_L = −v_R）
- 万向轮换向时会让车身轻微偏航，起步、反向时尤其明显 → 航向以陀螺仪为主，轮差只作校验
- 轮距待实测（O2 原地转圈标定），先用卡尺量轮胎中心距作为初值

### 电机驱动 TB6612FNG
```python
PINS = {
    "left":  {"in1": 5,  "in2": 6,  "pwm": 20},
    "right": {"in1": 13, "in2": 26, "pwm": 16},
}
```
| 功能 | GPIO | 物理脚 |
|---|---|---|
| 左 IN1 / IN2 / PWM | 5 / 6 / 20 | 29 / 31 / 38 |
| 右 IN1 / IN2 / PWM | 13 / 26 / 16 | 33 / 37 / 36 |

（2026-12-04 `tests/motor_pin_probe.py` 实测两根 PWM 线交叉：原设计左 16 / 右 20，实际左 20 / 右 16。按用户决定改配置、不改线。症状是单独驱动一个轮都不转、两轮一起才转。改配置后复测：40% 单轮各自能转，约 74 边沿 / 1.2 s，探测结果与配置一致）

- 真值表：IN1/IN2 = 1/0 正转，0/1 反转，1/1 刹车，0/0 滑行；PWM 高有效
- **STBY 不受 GPIO 控制**（视为常接 3.3 V）→ 停车只能靠 IN1=IN2=0 且 PWM=0。所有程序退出路径（正常结束、Ctrl-C、异常、SIGTERM）都必须执行这一步
- 停车保护已实现（`src/motor.py`）：atexit + SIGTERM/SIGHUP + 进程内看门狗线程 + **pigpiod 内看门狗脚本**（0.5 s 无心跳即拉低电机脚；kill -9、SIGSTOP 冻结实测 0.75 s 内停车）。手动急停：`tests/stop_motors.py`
- GPIO16 / 20 **不是硬件 PWM 引脚** → 用 **pigpio** 的 DMA 定时 PWM（`set_PWM_frequency` + `set_PWM_dutycycle`），频率 1–8 kHz；不要用 RPi.GPIO 的软件 PWM
- 电机：Adafruit TT Motor ×2（3–6 V，200 RPM），电源 4×AA → VM；新碱性电池约 6.4 V → 软件最大占空比限制约 90%
- 左右轮正方向可能需要在配置里各加一个 `invert` 标志，以实测为准

### 轮式编码器（码盘 + T-Slot 光电开关）
| 轮 | GPIO | 物理脚 |
|---|---|---|
| 左 | 24 | 18 |
| 右 | 23 | 16 |

（2026-12-03 实测左右与最初设计对调，以此表为准）

- 单通道，无方向：方向取自电机指令符号
- 双边沿计数约 40 tick/圈（以实测为准）；65 mm 轮 → 约 5 mm/tick
- 用 pigpio 回调（双边沿）+ 软件去抖；光电模块 3.3 V 供电

### IMU：MPU9250（原 MPU6050 未检出，已更换；寄存器与 MPU6050 兼容）
- I2C1，地址 0x68，SDA = GPIO2（脚 3），SCL = GPIO3（脚 5），VCC 3.3 V
- 库：smbus2。启动时静止标定陀螺零偏，积分 gyro_z 得航向 θ；**不做**加速度计位移积分

### 激光雷达：LDROBOT LD19（FHL-LD19，12 m）
- USB（CP2102 转接板），默认 `/dev/ttyUSB0`；udev 规则固定为 `/dev/ldlidar`（`setup/99-ldlidar.rules`）
- 230400 bps 8N1，单向，上电自动输出，无需指令；10 Hz，每圈约 450 点，量程 0.02–12 m
- 包：47 字节，头 `0x54 0x2C`；转速(2B) + 起始角(2B, 0.01°) + 12×[距离(2B, mm) + 强度(1B)] + 结束角(2B) + 时间戳(2B) + CRC8(1B)
- 每点角度由起始 / 结束角线性插值，处理 359°→0° 跨越
- **左手系**（0° 正前方，顺时针增大）→ 代码内转为右手系（角度取反）
- 参考资料（项目文件夹内）：LD19 开发手册第 3 节；官方 SDK `lipkg.cpp`（解包）、`tofbf.cpp`（滤波）

### 供电
- 4×AA → TB6612 VM → 电机；充电宝（USB-C 5 V/3 A）→ Pi 4 →（USB）LD19
- 两路共地，电机电源与 Pi 电源绝不共用
- 检查欠压：`vcgencmd get_throttled` 应为 `0x0`

## 软件结构（目标）
```
src/
  config.py      引脚、轮径、轮距、限幅等参数（唯一来源）
  ld19.py        LD19 解包 + 串口读取线程 + 整圈 360 格输出
  imu.py         MPU6050 驱动 + HeadingEstimator（≥100 Hz 积分）
  encoder.py     WheelEncoder：计数 + 轮速
  motor.py       TB6612 驱动（pigpio PWM）
  drive.py       set_velocity(v_mm_s, w_deg_s)、速度 PI 闭环、航向保持
  odometry.py    编码器位移 + 陀螺航向 → (dxy_mm, dtheta_deg, dt_s)
  safety.py      雷达前方 ±30° 扇区急停
  slam_main.py   LD19 + 里程计 → RMHC_SLAM.update()
  web_viewer.py  Flask 网页服务：电脑浏览器远程看地图 / 位姿 / 雷达点
  web/           前端静态文件（index.html + canvas JS，不依赖外网 CDN）
  teleop.py      SSH 键盘遥控
  main.py        多线程主程序，安全退出
```

## 远程网页显示
- Pi 上 `web_viewer.py` 用 Flask 监听 `0.0.0.0:8000`；电脑连同一 WiFi，浏览器打开 `http://<Pi 的 IP>:8000`——**始终用 IP，不用 `.local`**（eduroam 拦截 mDNS，`.local` 解析不了）。程序启动时用 `web_viewer.web_url()` 打印当前 IP 地址；换网后 IP 会变，可用 `hostname -I` 查
- 接口：
  - `/`：页面（canvas 画地图、小车位姿箭头、轨迹、当前一圈雷达点、状态栏）
  - `/map.png`：BreezySLAM 地图（`bytearray` → Pillow 编码 PNG），约 1–2 Hz 刷新，未变化时用缓存
  - `/state`：JSON，含位姿 (x, y, θ)、轨迹、当前雷达点、雷达转速、各循环频率、CPU 温度，前端 5–10 Hz 轮询
- 网页服务跑在独立线程，只读取共享状态的快照（加锁拷贝后立即释放），PNG 编码在网页线程里做，**不能拖慢雷达 / 控制 / SLAM 循环**
- 只在局域网用，无鉴权。**网页遥控已按要求加入（2026-12-03）**，只在 `src/main.py` 里启用；`slam_main.py` / `web_viewer.py` 单独运行时仍只读
  - `POST /api/cmd {v, w}`：按住才走，`WEB_CMD_TIMEOUT_S`（0.3 s）收不到即停；`/api/estop`、`/api/release`（急停锁定，须显式解除，急停期间指令丢弃）；`/api/limits`
  - 网页与 SSH 键盘由 `teleop.Commander` 仲裁：以最后发指令者为准，并清零另一方的保持值
  - 指令经 `safety.limit`（前 / 后 ±30° 扇区：600 mm 起减速，250 mm 内禁止朝该方向移动；雷达 > 0.5 s 无数据停车）再进 `Drive`；急停 / 阻挡 / 雷达失明时立即断电，普通松手按加速度限幅减速
- 前端不引外网 CDN（教室 WiFi 可能没外网），JS 写原生即可
- L3 雷达点云可视化也用同一个网页（只看雷达模式），不再单独用 pygame

## 工作约定
- **安全第一**：任何会让电机转动的脚本，先确认车轮已架空或我已同意；默认低速（≤30% 占空比）；用 `try/finally` + 信号处理保证停车
- 硬件相关命令（`sudo`、改 `/boot/config.txt`、装系统服务）先告诉我再执行
- 每个驱动模块都要带一个可单独运行的测试脚本（`tests/test_xxx.py`），并尽量把纯逻辑（如 LD19 解包、CRC、里程计公式）写成不依赖硬件的单元测试
- pigpio 需要守护进程：`sudo systemctl enable --now pigpiod`
- 实测得到的参数（tick/圈、零偏、噪声、轮径、轮距、雷达安装偏移）写回本文件「已测参数」一节和 `config.py`

## 任务顺序
1. H1 环境检查与依赖（`pyserial numpy smbus2 pigpio flask pillow`、`cmake build-essential`、I2C、udev 规则）
2. 并行：L1 → L2 → S1（雷达解包 → 整圈 → BreezySLAM 离线建图）；I1 → I2（IMU）；M1 → E1 → E2 → M2（电机、编码器、速度闭环）
3. O1 里程计 → S2 实时 SLAM → A1 主程序框架 → 网页显示 / 遥控 / 避障
4. O2 / M3 标定调优 → D1 测试 → D2 报告；有余力再做沿墙走 / 前沿探索 / A*

## 验收指标
| 项目 | 指标 |
|---|---|
| 雷达 | 10 Hz 稳定，长时间无丢包、无内存增长 |
| IMU | 静止 5 分钟漂移 < 几度；手转 90° 误差 < 3° |
| 速度闭环 | 200 mm/s 误差 < 10% |
| 航向保持 | 直行 2 m 侧偏 < 5 cm；转 90° 误差 < 3° |
| SLAM | 绕房间一圈闭环误差 < 20 cm |
| 网页显示 | 位姿 / 雷达点 ≥ 5 Hz 更新，地图 ≥ 1 Hz；开着网页时 SLAM 帧率不明显下降 |
| 稳定性 | 连续 30 分钟无卡死；退出必停车 |

## 已测参数
（实测后填写）
- 雷达设备名：`/dev/ldlidar` → `/dev/ttyUSB0`（CP2102 10c4:ea60，udev 规则已装）
- LD19 实测（L1，2026-12-03）：10.00 Hz（10 min 内 9.99–10.04），416 包/s，每圈 492–504 点（约 41 包），CRC 错误 0，RSS 恒定 22 MB
- 主机名：`shunshun213`；网页地址用 IP（如 eduroam 下 2026-12-03 为 `http://10.48.131.145:8000`，DHCP 会变）
- Python 环境：`.venv`（`--system-site-packages`），BreezySLAM 装在其中；pigpiod 为源码编译 `/usr/local/bin/pigpiod -l`
- 编码器 tick/圈（左 / 右）：手转 10 圈初测 42.2 / 40.6，去抖丢弃 0。单通道手转会把来回晃动计成前进、只会偏多 → 码盘 20 槽 → 理论 40 tick/圈（已确认），config 用 40；M2 电机单向转时再核对
- 轮径 / 轮距：外径 65 mm / 轮胎中心距 155 mm（尺量初值，2026-12-03）；待直线 2 m 与 O2 原地转圈标定有效值
- IMU：MPU9250 @ I2C1 0x68，WHO_AM_I=0x71；AK8963 磁力计 0x0C（bypass 模式）WIA=0x48。温度公式 raw/333.87+21（与 6050 不同）
- 陀螺零偏 / 噪声（I1，2026-12-03，27 °C）：Z 零偏 −0.319 °/s，噪声 σ 0.046 °/s；启动 3 s 标定后静止 5 min 漂移 −1.49°（−0.30 °/min），200 Hz 积分、最大间隔 9.3 ms、I2C 错误 0。X/Y 零偏约 +5.3 / +1.9 °/s（航向不用）
- 陀螺标度因子：**1.00959**（2026-12-04 `tests/calib_gyro.py --write`，陀螺少读 0.96%）。回放 `163824` 验证：SLAM−陀螺航向差末帧 −14.6° → −0.3~+1.9°，全程最大 16° → 5°；地图视觉无差别。早先记录（手转 90° 初测 +85.76°，当时量程 ±250 °/s 可能饱和；已改 ±1000 °/s。标定脚本 `tests/calib_gyro.py`：转 N 圈，前后静止扫描做点到线 ICP 求剩余角（静止实测 −0.02°，rms 1.8 mm），`--write` 写入 `config.IMU_GYRO_SCALE`）。航向符号 +1 已确认
- 雷达振动（2026-12-03）：LD19 转子在车身上引起 **10 Hz 偏航振动**，静止陀螺 Z 原始 σ 约 0.75 °/s（早先 0.05–0.15）；零均值，0.5 s 均值稳定在 ±0.01 °/s，零偏与航向不受影响（角度摆动约 0.02°）。静止判断改用 0.5 s 窗口均值极差（`calibrate_still`，阈值 0.05 °/s），不用原始 σ。若想减振，可在雷达底座加软垫
- 雷达安装偏移（相对车体中心）：偏航 +90°（雷达 0° 指向车左侧，`config.LIDAR_YAW_OFFSET_DEG`），前 / 左方向与手系已实测确认；平移待量
- 电机开环特性（2026-12-04，`test_drive.py ff --max 0.5` 架空）：起转占空比 左 0.15 / 右 0.25；拟合 duty = 0.028 + 0.00122·v（左）、0.072 + 0.00130·v（右），同占空比右轮约慢 15–20%（40% 时 312 / 250 mm/s）→ config 前馈改为每轮一组（`SPEED_KF` / `MOTOR_MIN_DUTY` / `MOTOR_START_DUTY`）。直行航向改为 PID（`HEADING_KP/KI/KD`，D 用陀螺角速度；无陀螺时用编码器里程差），地面首测（KP 3 / KI 1 / KD 0.3）：200 mm/s 直行 2 m，推算横向末端 −4 mm、最大 12 mm，起步航向超调 ±4.8° → 改 KI 0.5 / KD 0.8，待复测；速度环架空 150 mm/s 稳态误差 0.1–0.2%，编码器测速噪声 σ≈18 mm/s
- 电机正方向（2026-12-03，motor_keyboard 实测）：左不反转，**右反转**（正占空比时右轮往后）→ `config.MOTOR_INVERT = {"left": False, "right": True}`
- SLAM（S1，2026-12-03，原地转动 ±90° 录制）：陀螺 dθ 作 pose_change 后末航向误差约 1°（纯雷达 26°）；每帧 5 ms。**传给 BreezySLAM 的 dt 必须为 0**（LD19 顺时针扫，BreezySLAM 去畸变方向相反，见 `slam_main.Slam.update`）；σθ 20° / σxy 100 mm 保持默认（调小更差）。手持平移录制会被人体遮挡 149°–302°，不能用于评估
- 实时 SLAM（S2，2026-12-03，`src/slam_main.py`，静止 28 s）：10.0 Hz、跳帧 0、每帧 7–10 ms、雷达到位姿最大延迟 19 ms；网页 10 Hz 轮询 /state + 2 Hz /map.png 时帧率不变。退出 / 每 30 s 保存 `data/map_<时间>_map.png/.npz/_traj.csv`
- SLAM 漂移排查（2026-12-04，`map_20261204_162702`，遥控 7 min / 51 m，墙出现重影）：① **未去畸变**——轨迹里单帧转角达 10–14°，一圈内首尾点差这么多度，墙被扫歪，扫描匹配给错航向；仿真 120 °/s 原地转 4 s 再转回，即使陀螺完美，不去畸变末航向误差约 24°，去畸变约 0°。已加 `slam_main.deskew_bins`（按陀螺 dθ + 编码器 dxy，假设帧内匀速），`config.SLAM_DESKEW`；`120044` 录制上 SLAM−陀螺最大差 2.1° → 1.3°。② 地图 10 m 太小（走到离边 1 m）→ 改 20 m / 1000 px（仍 20 mm/px，每帧约 6 ms）。待做：录一段实车 `--record` 用 `tests/slam_offline.py --enc` 回放调 σθ（有陀螺后 20° 可能偏大）；陀螺标度因子仍未标定
- 去畸变后实车复测（2026-12-04，`lidar_20261204_163824.jsonl`，2 min / 20 m，开头原地转 3 圈 ≈105 °/s）：地图无明显重影；编码器路程与 SLAM 一致（逐帧比中位数 1.00）。回放对比（3 个种子，指标 = 扫描点落在最终地图墙上的比例）：现配置 31%，σθ 5 + σxy 50 → 40%，地图更清晰 → config 改为 σθ 5 / σxy 50（推翻 S1 时“调小更差”的结论，那时没去畸变）。不去畸变时 SLAM 末航向与陀螺差 +27°，去畸变后各配置稳定在 −11 ~ −15°（种子间一致）→ 更像陀螺标度因子偏小约 1%，仍需转 360° 标定
