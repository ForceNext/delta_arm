#include "arm_drive_task.hpp"
#include <cmath>

// 下发速度/加减速来自 hardware_config.yaml：
//   motors[].speed_rpm（0~6000 RPM，电机轴）、motors[].accel（0~200 档位，200 = 最猛，0 = 直接启动）
// 由 MotorMapping::loadMotionParams() 读入，下发时用 MotorMapping::motorSpeed/motorAccel(轴号-1)。

// 共享内存里的 theta 是什么角度：
//   true  = 【关节角】，计数 = theta × 减速比 × 51200/360       ← 当前（下发时乘 joint.gear_ratio）
//   false = 【电机角】，计数 = theta × 51200/360
constexpr bool THETA_IS_JOINT_ANGLE = true;

ArmDriveTask::ArmDriveTask(PeriodicTaskManager* taskManager, float period, std::string name,
                           int argc, char** argv)
    : PeriodicTask(taskManager, period, name),
      hw_cfg_((argc > 1) ? argv[1] : "configs/hardware_config.yaml")
{
    const auto serial = YAML::LoadFile(hw_cfg_)["serial"];
    const auto paths = serial["ports"].as<std::vector<std::string>>();
    const int baud = serial["baudrate"].as<int>();
    if (paths.size() != 3 || paths[0] == paths[1] || paths[1] == paths[2] || paths[0] == paths[2])
        throw std::runtime_error("serial.ports 需要三个不同的串口");
    for (int i = 0; i < 3; ++i) {
        if (!ports_[i].open(paths[i], baud))
            throw std::runtime_error("无法打开电机串口 " + paths[i]);
        masters_[i].resp_timeout_ms = 20;
        masters_[i].byte_timeout_ms = 12;
        masters_[i].idle_gap_ms = 1;
    }

    int latency_target_fd = open("/dev/cpu_dma_latency", O_RDWR);
    if (latency_target_fd == -1) {
        printf("error: open /dev/cpu_dma_latency\n");
    } else {
        int latency_target_value = 0;
        int err = write(latency_target_fd, &latency_target_value, 4);
        if (err == -1) {
            printf("error: write /dev/cpu_dma_latency\n");
        } else {
            printf("set /dev/cpu_dma_latency %d\n", latency_target_value);
        }
    }
}

void ArmDriveTask::print_loop_rate()
{
    loop_counter_++;

    if (loop_counter_ == 1) {
        time_start_sec_ = time_ctrl.getSeconds();
        return;
    }
    if (loop_counter_ >= 1000) {
        double now = time_ctrl.getSeconds();
        double duration = now - time_start_sec_;
        double hz = 1000.0 / duration;

        printf_color(PrintColor::Green, "[DriveTask] 1000 loops: %.6f s  ->  %.2f Hz\n",
                     duration, hz);

        loop_counter_ = 0;
    }
}

void ArmDriveTask::init()
{
    // 周期统计
    loop_counter_ = 0;
    time_start_sec_ = 0.0;
    time_ctrl.start();
    cycle_ = 0;
    drives_ready_ = false;
    fault_ = stopping_ = in_flight_ = false;
    generation_ = remaining_ = 0;
    next_ = Job::Probe;
    retry_at_ = {};
    for (int i = 0; i < 3; ++i) {
        clamp_state_[i] = 0;
        MotorMapping::setOnline(i + 1, false);
    }

    // 上下位机共享内存（每次启动清零）
    shm_.connect();

    // 串口 + 电机地址 + 减速比
    MotorMapping::loadMotorAddrs(hw_cfg_);
    MotorMapping::loadGearRatios(hw_cfg_);
    MotorMapping::loadJointLimits(hw_cfg_);   // joint.min_pos / joint.max_pos
    MotorMapping::loadJointDirs(hw_cfg_);     // joint.dir（每轴 +1/-1）
    MotorMapping::loadJointOffsets(hw_cfg_);  // joint.offset（每轴零位偏置，度）
    MotorMapping::loadMotionParams(hw_cfg_);  // motors[].speed_rpm / accel

    try {
        for (int i = 0; i < 3; ++i)
            workers_[i] = std::thread(&ArmDriveTask::worker, this, i);
    } catch (...) {
        stopWorkers();
        throw;
    }
}

void ArmDriveTask::worker(int i)
{
    const int id = i + 1;
    auto& master = masters_[i];
    uint64_t seen = 0;
    std::unique_lock<std::mutex> lock(mutex_);
    for (;;) {
        wake_.wait(lock, [&] { return stopping_ || seen != generation_; });
        if (stopping_) return;
        seen = generation_;
        const Job job = job_;
        const uint32_t target = targets_[i];
        lock.unlock();

        // 串口收发期间不持锁，允许三路同时等待各自的应答。
        int rc = MB_RC_OK;
        switch (job) {
        case Job::Probe:
            rc = MotorMapping::probeMotorRc(master, id);
            break;
        case Job::Init:
            if (!MotorMapping::initMotor(master, id)) rc = MB_RC_TIMEOUT;
            break;
        case Job::Enable:
            if (!MotorMapping::setMotorEnable(master, id, true)) rc = MB_RC_TIMEOUT;
            break;
        case Job::Move:
            rc = MotorMapping::moveAbsoluteRc(master, id, target, 0,
                                              MotorMapping::motorAccel(i),
                                              MotorMapping::motorSpeed(i));
            break;
        }

        lock.lock();
        results_[i] = rc;
        --remaining_;
    }
}

// 三路全部完成后，仅主线程更新在线标记和下一个阶段。
void ArmDriveTask::finishBatch()
{
    in_flight_ = false;
    bool ok = true;
    for (int i = 0; i < 3; ++i) {
        const bool success = results_[i] == MB_RC_OK;
        MotorMapping::setOnline(i + 1, success);
        if (!success && job_ != Job::Probe) {
            printf_color(PrintColor::Red, "[DriveTask] 电机 %d %s失败：%s\n", i + 1,
                         job_ == Job::Move ? "下发" : (job_ == Job::Init ? "初始化" : "使能"),
                         job_ == Job::Move ? modbusRcName(results_[i]) : "未确认成功");
        }
        ok &= success;
    }
    if (!ok) {
        drives_ready_ = false;
        if (job_ == Job::Move) {
            fault_ = true;
            printf_color(PrintColor::Red, "[DriveTask] 三轴暂停下发，通信恢复后请先切换到 mode=0\n");
        }
        next_ = Job::Probe;
        retry_at_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
        return;
    }
    switch (job_) {
    case Job::Probe: next_ = Job::Init; break;
    case Job::Init: next_ = Job::Enable; break;
    case Job::Enable:
        drives_ready_ = true;
        next_ = Job::Move;
        printf_color(PrintColor::Green, "[DriveTask] 三轴已就绪\n");
        break;
    case Job::Move: break;
    }
}

bool ArmDriveTask::prepareTarget(int i, double req)
{
    const int id = i + 1;
    if (!std::isfinite(req)) {                                    // NaN/Inf：本拍跳过，免得 llround 出未定义值
        if (clamp_state_[i] != 2) {
            clamp_state_[i] = 2;
            printf_color(PrintColor::Red,
                         "[DriveTask] 电机 %d 收到非法角度（NaN/Inf），三轴跳过本拍\n", id);
        }
        return false;
    }
    if (clamp_state_[i] == 2) clamp_state_[i] = 0;                 // 恢复正常数值
    const double lo = MotorMapping::minJointAngle(i);
    const double hi = MotorMapping::maxJointAngle(i);
    const double theta = MotorMapping::clampJointAngle(i, req);    // 实际下发的角度
    const int8_t side = (req < lo) ? -1 : ((req > hi) ? 1 : 0);    // 只在状态变化时打印，避免刷屏
    if (side != clamp_state_[i]) {
        clamp_state_[i] = side;
        if (side != 0) {
            printf_color(PrintColor::Yellow,
                         "[DriveTask] 电机 %d 目标 %.2f° 超出限幅 [%.1f, %.1f]，已夹到 %.2f°\n",
                         id, req, lo, hi, theta);
        } else {
            printf_color(PrintColor::Green,
                         "[DriveTask] 电机 %d 目标回到限幅内（%.2f°）\n", id, theta);
        }
    }

    // ⑧ 角度 → 电机计数。用 int32 中转再转 uint32，负角度按补码编码（驱动器位置是 int32）
    //    关节角模式：先减零位偏置 joint.offset，再乘方向系数 joint.dir，再乘减速比
    const double motor_deg =
        THETA_IS_JOINT_ANGLE
            ? (theta - MotorMapping::jointOffset(i)) * MotorMapping::jointDir(i) *
                  MotorMapping::gearRatio(i)
            : theta;
    targets_[i] =
        (uint32_t)(int32_t)std::llround(MotorMapping::angleToMotorPos(motor_deg));

    return true;
}

void ArmDriveTask::publishStatus(bool active)
{
    ArmStatus st{};
    st.seq = cycle_++;
    st.state = active ? 0x01 : 0x00;
    for (int i = 0; i < 3; ++i)
        st.online[i] = MotorMapping::isOnline(i + 1);
    shm_.writeStatus(st);
}

void ArmDriveTask::run()
{
    print_loop_rate();
    ArmCommand cmd{};
    shm_.readCommand(cmd);
    bool busy;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        busy = remaining_ != 0;
    }
    // remaining_ == 0 时所有工作线程都在等下一代，结果与目标可独占访问。
    if (busy) {
        publishStatus(drives_ready_ && cmd.mode == 1);
        return;
    }
    if (in_flight_) finishBatch();

    if (fault_ && next_ == Job::Init) {
        // 故障期间只读探测，禁止旧的 mode=1 自动重新触发运动。
        if (cmd.mode == 0) {
            fault_ = false;
        } else {
            next_ = Job::Probe;
            retry_at_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
        }
    }
    bool send = std::chrono::steady_clock::now() >= retry_at_;
    if (next_ == Job::Move) {
        send = cmd.mode == 1;
        if (send) {
            for (int i = 0; i < 3; ++i)
                send &= prepareTarget(i, cmd.theta[i]);
        }
    }
    if (send) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            job_ = next_;
            in_flight_ = true;
            remaining_ = 3;
            ++generation_;
        }
        wake_.notify_all();
    }
    publishStatus(send && drives_ready_);
}

void ArmDriveTask::stopWorkers()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    wake_.notify_all();
    for (auto& worker : workers_)
        if (worker.joinable()) worker.join();
}

void ArmDriveTask::cleanup()
{
    stopWorkers();
    publishStatus(false);
    printf_color(PrintColor::Green, "[DriveTask] cleanup\n");
}
