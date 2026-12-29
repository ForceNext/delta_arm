# delta_arm — Delta 并联机械臂

Linux 下用 **Modbus RTU**（RS485 / USB 转串口）控制 3 台 **正点原子 PDxxS1 闭环步进驱动器**。
上位机（`ros2_ws/` 里的 ROS 2 节点）负责**坐标正逆解**，通过共享内存把三个**关节角**交给底层；
底层 `delta_bottom` 只负责「关节角 → 电机计数 → 总线下发」。

```
末端目标 (x,y,z)  ──ROS 2 topic──▶  ros2_ws/Kinematics  ──逆解──▶  θ(关节角)
                                                                      │ 共享内存 /delta_arm
                                                                      ▼
                           电机 ◀──0xF2 绝对位置──  delta_bottom（限幅→偏置→方向→减速比→计数）
```

---

## 本地网页控制台

在机械臂主机的浏览器中打开 [http://127.0.0.1:8765](http://127.0.0.1:8765)。服务仅监听本机。使用 Python 3、PyYAML 和仓库已有的工具与运动学代码，无需 npm。以下命令从项目根目录运行。

### 先试模拟模式

```bash
cd /home/cat/delta_arm
python3 dashboard/server.py
```

确认页头显示“模拟模式”。点击“解锁控制”，按住 X、Y、Z 方向按钮移动，松开停发。Z 正向朝下。切换到“坐标定位”，输入毫米坐标，按住“前往目标”。“填入中心点”只填写 (0, 0, 250)，不会自动移动。速度可在 1–30 mm/s 调节，初次试用建议选低速。离开页面前按 Esc 锁定，终端 Ctrl+C 结束模拟服务。

### 连接实机

面板作为独立上位机直接读写共享内存。停掉 ROS 逆解节点、手柄和其他命令写入程序。确认机械臂已经校准，工作区清空，硬件急停可用。首次使用请停止旧下位机并重新启动更新后的程序，避免两个进程争用串口。下位机会初始化并使能三轴。

终端 1

```bash
cd /home/cat/delta_arm/delta_bottom
cmake --build build -j4
./build/delta_bottom
```

等到“三轴已就绪”，在终端 2 运行

```bash
cd /home/cat/delta_arm
python3 dashboard/server.py --live
```

刷新网页，确认“实机模式”、三轴在线、位置和实际姿态一致。只监控时保持锁定即可。初次点动建议用 1 mm/s 短按，检查方向。浏览器显示的是反馈计数换算的关节角和正解坐标，关节偏差为指令减反馈。主循环、写入、采样频率每秒更新，采样包含空闲只读反馈。运动时仍沿用 5 写 1 读的默认节奏。面板按仓库默认机构几何和 `delta_bottom/configs/hardware_config.yaml` 计算，使用自定义参数时先核对两端配置。

- 松开按钮结束本次下发。点击“停止下发”或按 Esc 停发并锁定。页面失焦或隐藏时请求锁定。服务运行期间，运动心跳中断约 300 ms、三轴离线或实测反馈超过 350 ms 时会中止面板控制。不要同时运行其他命令写入端。
- 软件停发只将面板发出的命令置为空闲，不能撤销已发送的位置、制动或切断使能。控制服务意外终止时没有独立硬件看门狗。紧急情况使用硬件急停。
- **绘图输出**：解锁后在画布中绘制（z=250 mm 平面、约 200×200 mm，前端按弧长重采样到最多 120 点）；点“发送到末端”后按当前末端速度沿折线行走，每个点等实测进入 0.5 mm 或 0.4 s 后继续，最后一个点到达后停发。路径或线段经过不可达区域会直接报错且不启动、不锁定。**多笔画之间会连成一条线**（没有抬笔动作），复杂图形建议用单笔画；绘制期间请保持页面在前台，心跳中断约 300 ms 会自动停发并锁定。
- 网页打不开时确认终端未退出且地址为 127.0.0.1。端口占用时先退出旧服务，或追加 `--port 8766` 并使用对应地址。无反馈时确认运行的是新版下位机，终端无电机离线警告。
- 无硬件测试命令为 `python3 -m unittest discover dashboard`。

## 当前状态

| 部分 | 状态 |
| --- | --- |
| 实时任务框架 `PeriodicTask`（timerfd 周期 + `SCHED_FIFO` + CPU 亲和） | ✅ 可用 |
| 串口 `SerialPort`（任意波特率、半双工收帧、帧间静默） | ✅ 可用 |
| Modbus 主站 `ModbusMaster`（组帧 + CRC + 事务 + 失败原因返回码） | ✅ 可用 |
| 电机封装 `MotorMapping`（探测 / 初始化 / 使能 / 下发 / 回读 / 角度换算 / 减速比 / 限幅 / 方向） | ✅ 可用 |
| 共享内存 `ArmSharedMemory`（128 字节，启动清零） | ✅ 可用 |
| 控制循环 `ArmDriveTask::run()` | ✅ 一个周期线程协调三个独立通信线程，同批下发 |
| 关节角限幅 / 方向系数 / 速度加减速 | ✅ 全部读配置 |
| 任一路下发失败后三轴停发、重探、空闲复位 | ✅ 可用 |
| 实测位置回读（`ArmStatus.theta/motor_pos/joint_theta`） | ✅ 默认每 5 批三轴写入回读一次，三轴整批发布 |
| ROS 2 逆解节点（`ros2_ws/src/Kinematics`：订阅 xyz → 逆解 → 写共享内存） | ✅ 可用 |

## 目录结构

```
delta_arm/
├── README.md
├── ros2_ws/                          # 上位机侧（ROS 2 Jazzy 工作区，做逆解/轨迹）
│   └── src/Kinematics/               #   订阅 (x,y,z) → 闭式逆解 → 写共享内存
└── delta_bottom/                     # 下位机工程（产物 build/delta_bottom）
    ├── build.sh                      # 一键编译：./build.sh [--clean|--debug|--run]
    ├── CMakeLists.txt                # 顶层构建（common / drives / user/task）
    ├── configs/
    │   ├── hardware_config.yaml      # 串口 + 电机（地址/细分/速度/加减速）+ 关节（减速比/方向/限幅）
    │   └── thread_config.yaml        # 线程：周期 / 绑定 CPU / 实时优先级
    ├── common/                       # libcommon.a：PeriodicTask、SharedMemory、Timer 等
    ├── drives/                       # libdrives.a：serial_port、modbus_*、MotorMapping
    ├── user/
    │   ├── main.cpp                  # 入口：读线程配置 → 建任务 → 保活 → 优雅退出
    │   └── task/                     # libtask.a：ArmDriveTask（控制循环）
    └── tools/                        # Python 脚本 + docs/（驱动器手册、协议表、机构简图）
```

## 构建与运行

```bash
cd delta_bottom
./build.sh                 # 编译（--clean 清空重编，--debug Debug，--run 编译后直接跑）
sudo ./build/delta_bottom  # 实时优先级与 /dev/cpu_dma_latency 需要 root；没权限会自动降级
```

- 启动前停掉下位机，在 delta_bottom 目录运行 `python3 tools/check_ports.py`，只读检查三路位置反馈。地址 1、2、3 依次对应 ACM0、ACM1、ACM2，ACM3 留空。三路独立并行通信。
- C++ 按 `serial.ports` 顺序分配串口。Python 工具默认映射在 `tools/motor_ports.py`，换线时需同步修改。角度、清零及 PID 工具指定 `--dev` 可共用单串口。
- 启动会**打开 `/dev/ttyACM0`、`/dev/ttyACM1`、`/dev/ttyACM2`、清零共享内存**，然后开始探测电机；运行期间串口被占用，**不要再跑工具脚本或第二个实例**。
- 可选参数依次为硬件配置路径、线程配置路径。默认使用 configs 下的 hardware_config.yaml 和 thread_config.yaml。

## 配置（`configs/hardware_config.yaml`）

| 字段 | 含义 |
| --- | --- |
| `serial.ports` / `serial.baudrate` | 串口设备与波特率（256000，非标准值，用 `termios2+BOTHER` 设置） |
| `motors[].addr` | 从站地址（1~3） |
| `motors[].microstep` | 细分（初始化时写入 `0x65`，默认 16） |
| `motors[].speed_rpm` | 下发速度，**电机轴** RPM（1~6000）。关节角速度 = `speed_rpm × 6 ÷ 减速比` |
| `motors[].accel` | 加减速**档位** 0~200（手册 4.4.3）：200 最猛，0 = 无加减速直接启停 |
| `joint.gear_ratio` | 三个主动臂减速比（电机角 = 关节角 × 减速比） |
| `joint.dir` | 每轴方向系数 `+1/-1`，用于匹配机械安装方向（某轴转反了就改这一轴） |
| `joint.offset` | 每轴**关节零位偏置**（度）：`关节角 = dir × 计数/(51200/360) ÷ 减速比 + offset`；用于把某个物理姿态标定成指定关节角 |
| `joint.min_pos` / `joint.max_pos` | 三个关节的**角度限幅**（度），每次下发前夹取。当前 `[-25] / [70]`：`θ=-25°` 对应 `z≈138.5 mm`；`θ=70°` 几何上到 `z≈404 mm`，但末端 z 由节点守卫限制在 `[138, 300]` |

缺失/非法时的回落：`speed_rpm`→300 RPM、`accel`→档位 30、`gear_ratio`→1.0、`dir`→+1、限幅→±180°，
全部会打印醒目告警；启动日志会回显 `减速比 / 关节方向 / 关节限幅 / 下发参数` 便于核对。

## 上位机 ROS 2 包（`ros2_ws/src/Kinematics`）

订阅末端目标点，做闭式逆解，把关节角写进共享内存。

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select Kinematics
source install/setup.bash
ros2 run Kinematics kinematics_node          # 默认订阅 /delta_arm/target_xyz
# 另一个终端发目标（mm，**z 向下为正**：z=186 ≈ 上臂水平，越大越深；规定 z ∈ [138, 300]）
ros2 topic pub --once /delta_arm/target_xyz geometry_msgs/msg/Point "{x: 0.0, y: 0.0, z: 250.0}"
```

| 参数 | 默认 | 说明 |
| --- | --- | --- |
**话题接口（只用话题，不用服务）**

| 方向 | 话题 | 类型 | 单位/说明 |
| --- | --- | --- | --- |
| 输入 | `/delta_arm/target_xyz` | `geometry_msgs/Point` | mm，**z 向下为正**，规定 `z ∈ [138, 300]` |
| 输出 | `/delta_arm/joint_states` | `sensor_msgs/JointState` | **rad**（ROS 标准），`name = joint1/2/3`；这是夹取后实际下发的角度 |
| 输出 | `/delta_arm/actual_xyz` | `geometry_msgs/Point` | mm，夹取后正解得到的落点（和请求值一比就知道差多少） |

```bash
ros2 topic echo /delta_arm/joint_states      # 看逆解结果（弧度）
ros2 topic echo /delta_arm/actual_xyz        # 看实际落点
ros2 topic list | grep delta_arm             # 三个话题
ros2 topic pub -r 20 /delta_arm/target_xyz geometry_msgs/msg/Point "{x: 0.0, y: 0.0, z: 250.0}"
```

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `d1/L1/L2/d2` | 115 / 150 / 292 / 40 | 机构几何（mm），对应旧配置的 `joint.jointlength` |
| `joint_min` / `joint_max` | `[-25,-25,-25]` / `[70,70,70]` | 关节角限幅（度），**必须与 `hardware_config.yaml` 一致**。竖直方向：`θ=-25° → z=138.512`、`θ=0° → z=186.116`、`θ=+70° → z=404.225` mm（但末端 z 仍被下面的 z 守卡在 [138,300]） |
| `z_min` / `z_max` | **`138.0` / `300.0`** | z 范围守卫（mm，**z 向下为正**）：**规定 z ∈ [138, 300]**，超出即丢弃目标。`-p z_min:=…` / `-p z_max:=…` 可改 |
| `cpu_affinity` | **`3`** | 节点绑定的 CPU 核（`delta_bottom` 的实时线程在 **CPU 4**，两者分开）；`-1` = 不绑定。若想用 `taskset`，请设 `-p cpu_affinity:=-1` |
| `radius_max` | **`150.0`** | 末端 **xy 圆形边界**（mm）：`r=√(x²+y²) ≤ radius_max`，超出即丢弃；`<=0` 关闭。`-p radius_max:=…` 可改 |
| `topic_rate_hz` | `50.0` | 状态话题（JointState / actual_xyz）的发布频率；实际下发由 `interp_rate_hz` 的插值定时器决定 |
| `interp_rate_hz` | **`100.0`** | 关节空间插值/写共享内存的频率（Hz）；`<1` 回落到 100 |
| `interp_time` | **`0.033`** | 每个新目标从当前角度线性走到目标的时间（秒），默认≈手柄 30 Hz 的周期；`0` = 不做时间插值（仍受 `max_joint_speed` 限速） |
| `max_joint_speed` | **`90.0`** | 插值最大关节速度（deg/s），防止 home/大跳变时冲太快；`<=0` 不限速。默认 90 低于驱动器 `50×6÷3=100°/s` 的上限 |
| `reach_tol_mm` | 1.0 | 关节角被夹取后回代正解，与请求点偏差超过该值即判定"超出可达空间"并丢弃目标 |
| `xyz_topic` | `/delta_arm/target_xyz` | 目标点话题（`geometry_msgs/Point`） |
| `joint_state_topic` | `/delta_arm/joint_states` | 输出：关节角（`sensor_msgs/JointState`，弧度） |
| `actual_xyz_topic` | `/delta_arm/actual_xyz` | 输出：夹取后正解落点（`geometry_msgs/Point`，mm） |
| `shm_name` / `sem_key` | `/delta_arm` / `0x5A11` | 与底层一致 |
| `dry_run` | false | true 时只算不写（调试/校核用） |
| `timeout_s` | 0（关闭） | >0：超过这么久没收到目标就写 `mode=0` |
| `self_check` | true | 首次收到目标时做一次 FK(IK(xyz)) 残差自检并打日志 |

```bash
# 传参示例：改几何 + 只算不写
ros2 run Kinematics kinematics_node --ros-args -p dry_run:=true -p L2:=290.0
```

### 手柄遥操作（`xbox_teleop`）

```bash
ros2 run Kinematics xbox_teleop                                  # 30 Hz 发布到 /delta_arm/target_xyz
ros2 run Kinematics xbox_teleop --ros-args -p dry_run:=true      # 只看摇杆读数，不发布
python3 ros2_ws/src/Kinematics/scripts/xbox_teleop.py --selftest # 验证映射方向/正逆解/可达性（不需要手柄/ROS）
```

| 输入 | 作用 |
| --- | --- |
| 左摇杆 X（右=+1） | 末端 **x**（右推 → +x） |
| 左摇杆 Y（上=-1） | 末端 **y**（上推 → +y） |
| 右摇杆 Y（上=-1） | 末端 **z**（上推 → 抬升，因 z 向下为正所以取 ry 本身） |
| 松开摇杆 | 速度为 0，目标保持不动 |
| A | 回 `home_x/home_y/home_z`（默认 0,0,250） |
| Y | 打印当前目标 |
| LB / RB | 精细 ×0.25 / 加速 ×2 |
| START | 退出节点（目标保持最后值） |

参数：`max_speed_xy`(30 mm/s) `max_speed_z`(20 mm/s) `deadzone`(0.08，带平方曲线)
`z_min/z_max`(138/300) `radius_max`(150) `home_x/home_y/home_z` `axis_lx/axis_ly/axis_ry`(默认 0/1/4)
`rate_hz`(30) `dry_run`(false)。手柄读数可用 `python3 delta_bottom/tools/xbox_test.py --text` 核对。
可达性检查参数：`d1/L1/L2/d2`(115/150/292/40) `joint_min/joint_max`(默认 [-25,70]，**必须与逆解节点一致**)。

要点：
- **逆解输出仍是关节角**，但共享内存里的 `theta` 是**插值后的当前目标**（`interp_time`/`interp_rate_hz` 决定）；减速比/方向/零位偏置仍由底层按 `hardware_config.yaml` 处理，本节点不做这些换算；
- **坐标/角度约定**：`z` 向上为正（动平台在基座下方为负）；`θ=0` = 上臂水平朝外，`θ>0` 下压；三臂方位角 0°/120°/240°；
- **不可达不写**：逆解失败（含"判别式合法但代回正解回不到原点"的假解）时保持上一次有效目标，只打限频告警；
- **手柄目标可达性防积累**：`xbox_teleop` 每步都做正/逆解 + 关节限幅检查（与节点同一套几何/限幅参数），目标只在真正可达时前进；推到真实边界（例如 z=180 时沿 +x 的 r≈49.6mm、沿 +y 约 60.6mm）会二分逼近后停住并打限频告警，**往回推立即响应**。旧逻辑只夹 z/r，推到关节限位后继续推会让内部目标在不可达区继续积累，回推要先把这段"欠账"走完——表现就是"回推一会儿才开始动"；
- **坐标约定**：`x` 指向 1 号臂，`y` 与它成右手系，**`z` 向下为正**（z=0 在肩关节轴线平面，动平台在下方 → z 为正值）；三臂方位角 0°/120°/240°；`θ=0` 上臂水平，`θ>0` 下压。
- **关节空间插值**：收到目标 → 四层守卫 → 逆解 → 按 `interp_time`（默认 0.033 s）在关节空间线性逼近，`interp_rate_hz`（默认 100 Hz）写共享内存；**不做笛卡尔 xyz 直线插值**。第一个目标仍直接到位，之后的新目标平滑过渡；`max_joint_speed`（默认 90°/s）限制 home/大跳变的速度。要完全恢复原来的直接跳变，需同时设 `interp_time:=0` 和 `max_joint_speed:=0`（只设前者仍受 90°/s 限速）。
- **末端活动范围**（关节 `[-25,70]` + `z ∈ [138,300]` 时，沿 **+x（1 号臂方向）** 的半径上限，保守值）：
  `z=180 → 49.5mm`、`z=200 → 84.5mm`、`z=220 → 140.5mm`、`z=240 → 188.5mm`、`z=260 → 180mm`、`z=280 → 169mm`、`z=300 → 155.5mm`。
  实际可达边界随方位角变化（三臂 120° 对称；如 z=180 沿 +y 约 60.6mm），以节点 IK + 关节限幅守卫为准；超出即拒绝（不是静默夹取）。
- **工作空间守卫**（三层）：① IK 自洽校验（代回正解必须回到请求点）；② 关节角限幅后**再回代正解**，若到不了请求点（偏差 > `reach_tol_mm`）就丢弃——避免"夹过的角度"变成另一个错误落点；③ **z 范围**（规定 `z ∈ [138, 300]`，mm，向下为正）与 **xy 圆形边界**（`r=√(x²+y²) ≤ 150 mm`）两道平面/柱面守卫，超出即丢弃。启动日志会打印参考点，例如 `z(θ=-25°)=138.512  z(θ=0°)=186.116  z(θ=+35°)=300.770 mm`；
- **零点一致性**：`θ` 与底层 `joint.offset` 是同一套坐标，标定见 `tools/calib_offset.py`。

## 控制循环（`ArmDriveTask::run()`）

1. 周期统计（每 1000 拍分别打印主循环、三轴写入和三轴回读频率）；
2. 读共享内存 `ArmCommand`（三个关节角 + `mode`）；
3. 发布 `ArmStatus`：`seq` 每拍递增（工具靠它判断底层是否在运行）、`state` bit0/bit1、`online[]`；
4. 三个常驻线程分别独占一路串口。三轴并行探测，全部应答后并行初始化，再全部确认后并行使能。失败时约 100 ms 后重新探测。
5. 仅在 `mode=1` 且三轴就绪时下发。任一角度为 NaN/Inf，整批跳过。每轴限幅后减零偏、乘方向与减速比，再转换为电机计数。
6. 三轴通信线程同时收到一批位置目标（`0xF2`）。`configs/hardware_config.yaml` 中的 `serial.read_every_n_writes` 为正整数，默认 5。前四批仅写，第五批每轴收到本轴写入确认后再读 `0x2A` 的两个寄存器，按高字在前合成有符号 32 位计数。改成 1 恢复逐批回读，重启下位机生效。按成功批次计数，空闲、忙跳拍和统计窗口切换不改变进度，重新使能后从头计数。当前主循环 2 ms（500 Hz），上一批未完成时只更新状态，不排队。
7. 任一路位置下发或回读失败（含超时、CRC 错、异常应答），三轴暂停后续位置命令。已发出的命令仍可能继续执行，软件停发不等于急停。
8. 故障后仅并行读位置探测。停止上位机持续写入，执行 `python3 tools/set_angle.py --idle` 并保持空闲。三轴探测通过且主线程读到 `mode=0` 后重新初始化和使能。等待“三轴已就绪”再发送新目标。

三轴写入和回读分别统计三轴全部确认的次数，包含空闲时间。回读失败时已确认的写入仍计入写入频率。连续运行时回读频率约为写入频率除以配置间隔，单个窗口可能有一批偏差。

### 如何看写读耗时

每 1000 个主循环汇总一次，当前约 2 秒。选择连续下发、没有初始化和空闲的窗口比较。耗时单位为 ms，默认显示平均值/峰值。只有成功完成的三轴批次参与耗时统计，失败批次单列。

- 整批从主线程分派开始，到最后一个轴完成该批任务（仅写或写后回读）为止。收尾等主循环从最后一个轴完成到主线程开始处理结果。两者相加近似连续下发时的更新周期。
- 4ms内表示整批耗时不超过 4 ms 的比例，不含收尾等待。忙跳拍表示仍有运动命令且上批未完成的主循环次数，不代表通信出错。
- 单轴依次看唤醒、写、读、等其他轴。读耗时仅按实际成功回读批次平均，未回读时显示 0。三轴并发，不能把三轴时间相加。末位表示该轴最后完成的批次数。
- 限速均值和发送均值均按写/读顺序列出，已包含在写、读耗时中。发送含 write 和 tcdrain。减去这两项的剩余时间包括等待应答、接收、校验和调度开销，不能直接当作驱动器内部处理时间。

## 共享内存契约（上位机 ↔ 底层）

POSIX 共享内存 `/delta_arm` + System V 信号量（key `0x5A11`），共 **128 字节**：

```c
struct ArmCommand {          // 上位机 → 底层
    uint64_t seq;            // 写入序号（每次写 +1）
    uint8_t  mode;           // 0=空闲  1=按 theta 下发
    uint8_t  reserved[3];    // 对齐填充
    uint32_t magic;          // 布局魔数 0x444C5431（'DLT1'）
    double   theta[3];       // 三个【关节角】（度），相对零点位形
};

struct ArmStatus {           // 底层 → 上位机
    uint64_t seq;            // = 控制循环计数（每拍递增，判活用）
    uint8_t  state;          // bit0=正在按命令下发；bit1=本拍有新的完整实测样本
    uint8_t  online[3];      // 各电机在线标志（真实值）
    uint16_t write_batches, read_batches; // 利用原对齐空隙，三轴写入和采样计数，按 65536 回绕
    double   theta[3];       // 电机角（度）
    double   motor_pos[3];   // 有符号电机计数
    double   joint_theta[3]; // 关节角（度）
};
```

- **每次启动整块清零**（`mode=0`）：所以顺序是「先启动底层，再让上位机发命令」，残留命令不会被执行；
- `magic` 不符（旧布局/别的程序留下的同尺寸内存）也会被清零；
- 仅在 `state & 0x02` 时使用本拍实测值。其余时间保留上一次完整样本，首次回读前为零。关节角 = 零偏 + 方向 × 电机角 ÷ 减速比。三轴完成初始化后，空闲时约 10 Hz 并行只读采样。运行中用 `python3 tools/read_angles.py` 查看完整反馈。

## 工具脚本（`tools/`）

| 脚本 | 用途 |
| --- | --- |
| `probe_bus.py` | 总线探测/排障：地址扫描、成功率、只听不发、`--raw` 注入任意帧（内置模式只发 `04H` 读，不会让电机动作） |
| `read_angles.py` | **只读**打印三台角度：自动选数据源（底层在跑读共享内存，没跑则直连串口）、CRC 校验 + 重试、应用 `joint.dir`；`--capture/--ref` 显示相对角度、`--json` 纯 JSON、`--dev` 指定串口 |
| `read_pid.py` | **只读**三台驱动器的 PID：`04H` 读 `0x25` 电流环（4 个 float）、`0x26` 速度环 / `0x27` 位置环（各 3 个 uint32），CRC 校验 + 重试；表格或 `--json`，`--axis`/`--loop`/`--raw` 可选 |
| `set_pid.py` | **设置 PID**：位置环 `10H 0x63` / 速度环 `10H 0x73`（P/I/D 各 uint32），写后自动读回校验；`--dry-run` 预览、`--save` 保存掉电不丢失、`--restore` 从备份恢复；自动备份旧值 + 坏帧重试 |
| `set_angle.py` | 向共享内存写三个关节角（`--idle` 置空闲、`--unit joint\|motor`、`--hint-jump` 只提示）；底层没在运行时拒绝写入 |
| `xbox_test.py` | **Xbox 手柄测试**（pygame）：图形窗口显示摇杆/扳机进度条、按键方块、十字键九宫格；`--text` 无显示器模式、`--rumble` 震动、`--shot a.png` 存一帧 |
| `calib_offset.py` | **关节零位偏置标定**：按"当前姿态 → 指定关节角"算出 `joint.offset`（`--write` 写回配置、`--counts` 可离线算） |
| `set_zero.py` | **以当前位置为零点**（驱动器 `0xF8`）：直接运行即可；`--dry-run` 只读、`--axis` 选轴、`--ask` 才询问；底层在跑时拒绝 |
| `testpy.py` | 串口直连调试（读版本/位置/转速/状态），参数写死，需要 `pyserial` |
| `docs/` | PDxxS1 用户手册、Modbus 协议表、机构简图 |

```bash
cd delta_bottom
python3 tools/probe_bus.py --baud 256000 --addr 1-3 --trials 5   # 三台是否都在线
python3 tools/read_angles.py                                     # 当前角度
python3 tools/read_pid.py                                        # 三台 PID（0x25/0x26/0x27）
python3 tools/set_pid.py --show                                  # 看当前 PID
python3 tools/set_pid.py --axis 1 --loop position 900 30 320      # 试调（不保存）
python3 tools/set_pid.py --axis 1 --loop position 900 30 320 --save  # 确认后保存
python3 tools/set_angle.py 5 0 0                                 # 下发关节角（写入即生效）
python3 tools/set_angle.py --idle                                # 置空闲
python3 tools/set_zero.py                                        # 以当前位置为零点
```

## Modbus 寄存器与总线时序

功能码：`04H` 读输入寄存器、`06H` 写单寄存器、`10H` 写多寄存器（自定义协议的功能码放在寄存器地址里）。

| 寄存器 | 作用 | 寄存器 | 作用 |
| --- | --- | --- | --- |
| `0x20` | 读软硬件版本 | `0x65` / `0x69` | 设置细分 / 设置协议 |
| `0x23 / 0x24` | 相电流 / 总线电压 | `0x67` | 设置串口波特率 |
| `0x29 / 0x2A / 0x2B` | 转速 / **位置** / 位置误差 | `0x6A / 0x6B` | 堵转保护 / 堵转电流 |
| `0x2C / 0x2D / 0x2E` | 运行状态 / 堵转标志 / 堵转电流 | `0xF2 / 0xF3` | 绝对 / 相对位置控制 |
| `0x2F / 0x30` | **使能状态** / 到位标志 | `0xF8 / 0xF9` | 位置清零 / 解除堵转保护 |
| `0x32` | 读驱动参数 | `0xFA / 0xFB / 0xFC` | 使能 / 清除状态 / 立即停止（刹车） |
| `0x91 / 0x92 / 0x96` | 限位回零 / 触发回零 / 回零状态 | | |

- `0x2C` 运行状态：0 停止、1 任务完成、2 运行中、**3 过载、4 堵转、5 欠压**。
- 手册 5.1.3 时序：**两条完整指令间隔 ≥ 2 ms**，整帧必须连续发送。
- 同一串口按请求发送起点计时，至少间隔 2 ms，等待应答的时间计入间隔。回读批次占用时间可能更长，实际频率取决于三路应答和调度时延。
- `0xF2` 的注意点（手册 4.4.3）：绝对位置模式下，到达目标后**重复发同一条指令不会继续动作**，除非改目标或清零位置。

## 零点标定

驱动器返回的是它自己的绝对计数，和「θ=0 的位形」无关；**不标定就发绝对角度会大幅乱动**。

1. 人工把机械臂摆到参考位形（例如三个上臂水平）；
2. 停掉 `delta_bottom`，执行 `python3 tools/set_zero.py`（以当前位置为零点）；
3. `python3 tools/read_angles.py` 确认三台都变成 0 附近。

等价的原始帧（`06H` 写 `0x00F8` = 1，可用 `probe_bus.py --raw` 发）：

```
01 06 00 F8 00 01 C9 FB     02 06 00 F8 00 01 C9 C8     03 06 00 F8 00 01 C8 19
```

> 这类驱动器**不是掉电记忆**的：重新上电后计数会回到 0，需要重新标定，或用 `0x91/0x92` 做回零。

**另一种标定方式（不改驱动器计数）**：用软件偏置把某个物理姿态定义成任意关节角，例如让当前姿态等于 35°/35°/35°：

```bash
python3 tools/calib_offset.py 35 35 35            # 只算，不改文件
python3 tools/calib_offset.py 35 35 35 --write    # 写回 hardware_config.yaml（备份 .bak）
```

原理：`offset = θ_target − dir × 计数 ÷ (51200/360) ÷ 减速比`，然后底层下发时用 `计数 = dir × (θ − offset) × 减速比 × (51200/360)`。
`joint.offset` 与 `set_zero.py`（改计数零点）是**两套机制，不要混用**：清零后读数会等于 `offset`。

## 已知问题（实测）

1. **驱动器偶发坏帧**：1 号（偶尔 2/3 号）返回的帧**最后一字节**会被破坏（实测 `CRC DA B5` 收到 `DA BD`，翻 1 bit），偶尔还会多吐异常帧（`01 84 04` / `01 84 01`）。位置下发遇到 CRC 错会暂停三轴后续指令，物理层需查**共地、120Ω 终端电阻、A/B 双绞与屏蔽**。
2. **停机后角度会缓慢漂移**（实测 2~3° 电机角）：停机后没有刚性保持，需要保持时得显式刹车/使能。
3. **没有硬件限位**：只做了指令级软件限幅；驱动器支持限位开关回零（`0x91/0x92/0x96/0x99`）但未使用。

## 待办

1. 基于回读做**实测越界检查**（超限停发/报警）；
2. **驱动器状态监控**：`0x2C`（过载/堵转/欠压）、`0x2D`、`0x2F`，异常时停机并给出原因；
3. 故障恢复：连续异常码时补 `0xF9`（解除堵转）+ `0xFB`（清状态）+ `0xFA`（使能）；
4. 限位开关回零（`0x91/0x92`）替代人工置零；
5. 串口单实例锁（`flock`），避免两个主站同时占总线。
