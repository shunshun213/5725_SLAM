"""项目参数唯一来源。引脚均为 BCM 编号，见 CLAUDE.md「硬件与引脚」。"""

# TB6612FNG 电机驱动
PINS = {
    "left":  {"in1": 5,  "in2": 6,  "pwm": 16},
    "right": {"in1": 13, "in2": 26, "pwm": 20},
}
MOTOR_DIR_PINS = [PINS[s][k] for s in ("left", "right") for k in ("in1", "in2")]
MOTOR_PWM_PINS = [PINS[s]["pwm"] for s in ("left", "right")]
MOTOR_PWM_FREQ = 2000              # Hz，pigpio DMA PWM（GPIO16/20 非硬件 PWM 脚）
MOTOR_PWM_RANGE = 1000             # 占空比分辨率（pigpio 内部按实际可用级数缩放）
MOTOR_MAX_DUTY = 0.9               # 6.4 V 新电池 → 限 90%，保护 6 V 电机
MOTOR_TEST_MAX_DUTY = 0.3          # 测试脚本默认上限（CLAUDE.md：默认 ≤30%）
MOTOR_INVERT = {"left": False, "right": True}    # 正占空比 = 车轮向前；右电机接线反向（2026-12-03 实测）
MOTOR_CMD_TIMEOUT_S = 0.5          # 看门狗：超过此时间没有新指令就停车
MOTOR_DAEMON_WD = True             # 在 pigpiod 内跑看门狗脚本：Python 被 kill -9 / 卡死也能停车

# 轮式编码器
ENCODER_PINS = {"left": 24, "right": 23}   # 实测 2026-12-03：左轮在 GPIO24，右轮在 GPIO23
ENCODER_TICKS_PER_REV = 40         # 码盘 20 槽 × 双边沿（已确认）
WHEEL_DIAMETER_MM = 65.0           # 实测外径 65 mm（2026-12-03）；直线跑 2 m 再标定有效滚动直径
WHEEL_SCALE = {"left": 1.0, "right": 1.0}   # 左右轮径差修正（直线标定后填）
ENCODER_GLITCH_US = 100            # pigpio 硬件去抖：电平须稳定这么久才算边沿
ENCODER_MIN_INTERVAL_US = 1000     # 软件去抖：两边沿最小间隔（全速约 133 tick/s → 7.5 ms）
ENCODER_SPEED_WINDOW_S = 0.2       # 轮速滑动窗口
ENCODER_STOP_TIMEOUT_S = 0.3       # 超过此时间无边沿视为速度 0

# IMU（MPU9250，与 MPU6050 寄存器兼容）
IMU_I2C_BUS = 1
IMU_ADDR = 0x68
IMU_RATE_HZ = 200          # 航向积分频率（芯片输出率同为 200 Hz）
IMU_CALIB_S = 3.0          # 启动时静止标定零偏的时长
IMU_GYRO_Z_SIGN = 1        # 芯片正面朝上安装为 +1（逆时针为正）；倒装改 -1（实测 +1 正确）
IMU_GYRO_SCALE = 1.0       # 标度因子修正：实转 360° / 读数；转圈标定后填

# LD19 激光雷达
LIDAR_PORT = "/dev/ldlidar"
LIDAR_BAUD = 230400
# 雷达安装偏航角：雷达 0° 在车体右手系中的角度（逆时针为正）。
# 实测（2026-12-03）：雷达正前方指向车的左侧 → +90
LIDAR_YAW_OFFSET_DEG = 90

# SLAM（BreezySLAM RMHC_SLAM）
SLAM_MAP_SIZE_PIXELS = 500         # 地图边长像素
SLAM_MAP_SIZE_M = 10.0             # 地图边长米 → 20 mm/像素
SLAM_MAP_QUALITY = 50              # 每帧对地图的更新强度（0–255）
SLAM_HOLE_WIDTH_MM = 400           # 比 hole_width/2 更近的点被忽略（挡掉车身）
SLAM_SIGMA_XY_MM = 100             # RMHC 位置搜索标准差
SLAM_SIGMA_THETA_DEG = 20          # RMHC 角度搜索标准差
SLAM_MAX_SEARCH_ITER = 1000
LIDAR_OFFSET_MM = 0                # 雷达相对车体中心向前的偏移（待量）

# 网页
WEB_PORT = 8000

# 底盘 / 里程计
TRACK_WIDTH_MM = 155.0             # 实测轮胎中心距 155 mm（2026-12-03）；O2 原地转圈再标定
ODOM_HEADING_SOURCE = "gyro"       # 航向来源："gyro"（主）或 "encoder"（陀螺不可用时）

# 速度闭环 / 驾驶（M2；参数待架空实测后调）
DRIVE_RATE_HZ = 50                 # 控制循环频率
DRIVE_MAX_V_MM_S = 400             # 线速度上限
DRIVE_MAX_W_DEG_S = 120            # 角速度上限
DRIVE_ACCEL_MM_S2 = 400            # 每轮目标速度变化率上限（起步 / 反向更平顺，也减轻万向轮甩尾）
SPEED_KF = 0.0015                  # 前馈：占空比 / (mm/s)。TT 200 RPM × 65 mm ≈ 680 mm/s @ 满占空比
SPEED_KP = 0.0008                  # 比例：占空比 / (mm/s)
SPEED_KI = 0.004                   # 积分：占空比 / (mm/s·s)
SPEED_I_LIMIT = 0.3                # 积分项限幅（占空比）
SPEED_MEAS_LAG_S = 0.1             # 测速滞后（≈ 编码器窗口 / 2）：PI 误差用同样延迟的目标，避免加速时积分过冲
MOTOR_MIN_DUTY = 0.12              # 克服静摩擦的最小占空比（目标非 0 时）；待 ff 扫描实测
HEADING_KP = 3.0                   # 航向保持：(°/s) / °，直行时把陀螺航向误差转成角速度修正
HEADING_MAX_CORR_DEG_S = 30        # 航向修正上限

# 安全（雷达扇区限速）。距离从雷达中心算，已含车身前伸量
SAFETY_HALF_ANGLE_DEG = 30         # 前方 / 后方扇区半角
SAFETY_STOP_MM = 250               # 扇区内障碍 < 此距离：禁止朝该方向移动（仍可原地转、反向）
SAFETY_SLOW_MM = 600               # STOP–SLOW 之间线性减速
SAFETY_IGNORE_MM = 120             # 比这更近的点视为车身 / 线缆自遮挡，忽略
SAFETY_MIN_POINTS = 2              # 至少这么多个格都很近才算障碍（滤单点噪声）
SAFETY_SCAN_TIMEOUT_S = 0.5        # 雷达数据超过此时间未更新 → 停车
SAFETY_REAR = True                 # 倒车时也检查后方扇区

# 遥控（SSH 键盘 + 网页）
TELEOP_V_STEP = 50                 # 键盘每按一次的速度增量 mm/s
TELEOP_W_STEP = 15                 # 键盘每按一次的角速度增量 °/s
TELEOP_MAX_V = 250                 # 遥控默认最大线速度（网页滑块可调，≤ DRIVE_MAX_V_MM_S）
TELEOP_MAX_W = 90                  # 遥控默认最大角速度（≤ DRIVE_MAX_W_DEG_S）
WEB_CMD_TIMEOUT_S = 0.3            # 网页“按住才走”：超过此时间没收到指令 → 停
CONTROL_RATE_HZ = 20               # 指令仲裁 + 安全过滤的频率

# 主程序
MAIN_MAX_DUTY = 0.6                # 主程序占空比上限（堵转时 PI 会把占空比推到上限）
