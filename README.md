# SLAM 小车（ECE 5725 Final Project）

A differential-drive robot on a Raspberry Pi 4 that builds a 2D occupancy-grid map in real time
with an LDROBOT LD19 lidar, wheel encoders and an MPU9250 gyro (BreezySLAM, no ROS).
The map, robot pose and live point cloud are shown in a browser over Wi-Fi, which also offers
hold-to-drive remote control with lidar-based collision protection.

在树莓派 4 上做的一辆两轮差速小车：LD19 激光雷达 + 轮式编码器 + MPU9250 陀螺仪，用 BreezySLAM 实时建 2D 占据栅格地图并保存。不用 ROS，纯 Python 3。电脑浏览器通过 WiFi 看地图、位姿和实时雷达点云，也能在网页上遥控小车。

![实时地图：红点是当前一圈雷达点，按 SLAM 位姿叠加在地图上](docs/img/slam_map_overlay.png)

## 功能
- **实时 SLAM**：雷达每转一圈（10 Hz）更新一次，每帧 5–10 ms；里程计用编码器算位移、陀螺仪算转角
- **网页**（`http://<树莓派 IP>:8000`）：地图、轨迹、位姿、雷达点云叠加，可分别开关；状态栏显示各模块频率和 CPU 温度
- **遥控**：网页（按住才走，0.3 s 收不到指令就停车，有急停按钮）和 SSH 键盘都能控制，以最后发出指令的一方为准
- **避障**：车前、车后各 ±30° 扇区内有障碍时，600 mm 内减速，250 mm 内禁止朝该方向移动；雷达没有数据就停车
- **停车保护**：正常退出、Ctrl-C、SIGTERM、程序出错时都会停车；另有一个跑在 pigpiod 守护进程里的看门狗，Python 进程被 `kill -9` 或卡死时也能在 0.75 s 内停车

## 硬件
| 部件 | 型号 / 接法（GPIO 为 BCM 编号） |
|---|---|
| 主控 | Raspberry Pi 4，Raspberry Pi OS（Debian 13） |
| 激光雷达 | LDROBOT LD19，USB（CP2102 转串口），udev 规则把它固定为 `/dev/ldlidar` |
| 电机驱动 | TB6612FNG。左：IN1/IN2/PWM = 5/6/20，右：13/26/16；STBY 固定接 3.3 V |
| 电机 / 轮子 | Adafruit TT 电机 ×2，65 mm 轮子，轮距 155 mm，另有一个万向轮 |
| 编码器 | 20 槽码盘 + 光电开关（单通道），左 GPIO24，右 GPIO23，每圈 40 tick |
| IMU | MPU9250，I2C1 地址 0x68（寄存器与 MPU6050 兼容） |
| 电源 | 电机用 4×AA；树莓派用 USB-C 充电宝，雷达从树莓派的 USB 取电；两路共地 |

全部引脚和参数都在 [`src/config.py`](src/config.py) 里，其他代码不写死任何引脚。

## 安装
```bash
# 1. 系统依赖（需要 sudo）：flask、cmake、源码编译 pigpiod 并设为开机自启、雷达 udev 规则
ENABLE_I2C=1 ./setup/install.sh     # ENABLE_I2C=1 会在 /boot/firmware/config.txt 里打开 I2C，装完要重启
# 2. Python 虚拟环境 + BreezySLAM（不需要 sudo）
./setup/setup_venv.sh
```

## 使用
```bash
python src/main.py          # 完整程序：实时 SLAM + 网页遥控 + SSH 键盘 + 避障
```
- 启动后**先静止约 3 秒**，让陀螺仪标定零偏；然后在浏览器打开程序打印的 `http://<树莓派 IP>:8000`（用 IP，不用 `.local`：eduroam 等校园网不支持；IP 也可用 `hostname -I` 查）
- SSH 键盘：`w/s` 加减速，`a/d` 转向，空格停车，`x` 急停或解除，`q` 退出
- 退出时（以及运行中每 30 秒）把地图保存到 `data/map_<时间>_map.png`、`.npz`、`_traj.csv`
- 常用选项：`--record` 同时录原始数据；`--no-slam` 只看雷达并遥控；`--max-duty 0.5` 设占空比上限

只建图、不控制电机：`python src/slam_main.py`。只看雷达点云：`python src/web_viewer.py`。

## 代码结构
```
src/
  config.py      全部引脚和参数（唯一来源）
  ld19.py        LD19 解包（CRC8）、拼成整圈、串口读取线程；左手系转成车体右手系，并加安装角偏移
  imu.py         MPU9250 驱动 + 200 Hz 陀螺积分得航向（静止判断能区分雷达 10 Hz 振动和真的被碰）
  encoder.py     pigpio 双边沿回调计数、两级去抖、滑动窗口测速
  motor.py       TB6612 驱动（pigpio PWM）+ 多层停车保护（含 pigpiod 内的看门狗脚本）
  drive.py       set_velocity(v, ω)：差速运动学、加速度限制、两轮速度 PI + 前馈、直行航向保持
  odometry.py    编码器位移 + 陀螺转角 → BreezySLAM 需要的 pose_change
  slam_main.py   BreezySLAM 封装、实时 SLAM 运行器（SlamRunner）、地图保存
  safety.py      雷达前后扇区限速
  teleop.py      指令仲裁（网页 / 键盘 / 急停）+ SSH 键盘遥控
  web_viewer.py  Flask：/state、/map.png、遥控接口 /api/*
  web/           前端（原生 JS + canvas，不依赖外网 CDN）
  main.py        A1 主程序：多线程组装，安全退出
tests/           单元测试（test_*_logic.py、test_ld19_parse.py，不需要硬件）和各模块的硬件测试 / 标定脚本
setup/           系统安装脚本、udev 规则、pigpiod 服务
```

单元测试：
```bash
for t in tests/test_*logic*.py tests/test_ld19_parse.py; do .venv/bin/python -m unittest $t; done
```

## 实测结果
| 项目 | 结果 |
|---|---|
| 雷达 | 连续 10 分钟稳定 10.00 Hz，每秒 416 包，CRC 错误 0，内存不增长 |
| 陀螺 | 静止 5 分钟航向漂移 −1.5° |
| 实时 SLAM | 10 Hz 不跳帧；从拿到雷达数据到完成更新最多 19 ms；一直开着网页（每秒请求 10 次）时帧率不变 |
| 陀螺对 SLAM 的作用 | 原地 ±90° 转动后的航向误差：只用雷达 26°，加陀螺后约 1°（见下图） |
| 停车保护 | SIGTERM、`kill -9`、进程冻结时都能停车，最慢 0.75 s |

![左：只用雷达扫描匹配（墙歪斜、有重影）；右：加入陀螺转角后](docs/img/gyro_vs_scan_only.png)

开发过程中遇到并解决的问题：
- LD19 是顺时针扫描，而 BreezySLAM 修正扫描畸变时假设逆时针，修正方向反了，航向会持续往一边偏。解决办法：传给它的 `dt` 设为 0，关掉这项修正。
- 雷达转子造成 10 Hz 振动，不能再用原始陀螺数据的波动大小判断车是否静止，改成比较每 0.5 s 平均值之间的差异。
- 编码器测速有约 0.1 s 滞后，加速时积分项会过冲。解决办法：PI 用同样延迟的目标值来比较。

## 进度
- [x] 雷达、IMU、编码器、电机驱动、里程计、速度闭环、实时 SLAM、网页、遥控、避障、主程序
- [ ] 装上电池后的实车标定：前馈参数、轮径和轮距、陀螺标度因子、PI 参数
- [ ] 实车验收：直行 2 m 侧偏 < 5 cm、转 90° 误差 < 3°、绕房间一圈闭环误差 < 20 cm、连续运行 30 分钟
- [ ] 有余力再做：沿墙走、前沿探索、A* 路径规划

## 注意
- 网页遥控**没有登录验证**，同一局域网里的人都能控制小车，只适合在实验室或家里使用。
- 第一次让电机转起来之前，先把车轮架空，并用 `tests/test_drive.py`（`ff` → `step` → `spin`）完成标定。
