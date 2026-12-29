#include "arm_drive_task.hpp"
#include <cmath>
#include <algorithm>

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
    if (serial["read_every_n_writes"])
        read_every_n_writes_ = serial["read_every_n_writes"].as<int>();
    if (read_every_n_writes_ < 1)
        throw std::runtime_error("serial.read_every_n_writes 必须为正整数");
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

// 每批只在主线程累计一次，通信线程不打印、不分配统计缓冲区。
void ArmDriveTask::recordBatch(Clock::time_point collected)
{
    using Ms = std::chrono::duration<double, std::milli>;
    const auto* last = std::max_element(samples_, samples_ + 3,
        [](const AxisSample& a, const AxisSample& b) { return a.finished < b.finished; });
    const double elapsed = Ms(last->finished - dispatched_).count();
    stats_.batch.add(elapsed);
    stats_.poll.add(Ms(collected - last->finished).count());
    stats_.within_4ms += elapsed <= 4.0;
    for (int i = 0; i < 3; ++i) {
        const auto& s = samples_[i];
        auto& a = stats_.axes[i];
        a.wake.add(Ms(s.started - dispatched_).count());
        a.write.add(Ms(s.written - s.started).count());
        if (read_this_batch_) {
            a.read.add(Ms(s.finished - s.written).count());
            a.read_gap += s.read.gap_ms;
            a.read_tx += s.read.tx_ms;
        }
        a.sync.add(Ms(last->finished - s.finished).count());
        a.write_gap += s.write.gap_ms;
        a.write_tx += s.write.tx_ms;
        a.slowest += &s == last;
    }
}

void ArmDriveTask::print_loop_rate()
{
    if (++loop_counter_ < 1000) return;
    const double seconds = time_ctrl.getSeconds();
    printf_color(PrintColor::Green,
                 "[DriveTask] 主循环 %.2f Hz，三轴写入 %.2f Hz（%u 批），回读 %.2f Hz（%u 批）\n",
                 loop_counter_ / seconds, stats_.writes / seconds, stats_.writes,
                 stats_.reads / seconds, stats_.reads);
    const double n = stats_.completed;
    const auto readMean = [this](double total) {
        return stats_.reads ? total / stats_.reads : 0.0;
    };
    if (n > 0) {
        printf("[Timing ms 平均/峰值] 整批 %.3f/%.3f 收尾等主循环 %.3f/%.3f "
               "4ms内 %.1f%% 忙跳拍 %u 失败 %u\n",
               stats_.batch.sum/n, stats_.batch.peak, stats_.poll.sum/n, stats_.poll.peak,
               100.0*stats_.within_4ms/n, stats_.busy_ticks, stats_.failures);
        for (int i = 0; i < 3; ++i) {
            const auto& a = stats_.axes[i];
            printf("[轴%d ms] 唤醒 %.3f/%.3f 写 %.3f/%.3f 读 %.3f/%.3f 等其他轴 %.3f/%.3f "
                   "末位 %u 批 | 写/读限速均值 %.3f/%.3f 发送均值 %.3f/%.3f\n",
                   i+1, a.wake.sum/n, a.wake.peak, a.write.sum/n, a.write.peak,
                   readMean(a.read.sum), a.read.peak, a.sync.sum/n, a.sync.peak, a.slowest,
                   a.write_gap/n, readMean(a.read_gap), a.write_tx/n, readMean(a.read_tx));
        }
    } else if (stats_.failures) {
        printf("[Timing] 无成功写读，失败 %u 批，忙跳拍 %u\n", stats_.failures, stats_.busy_ticks);
    }
    stats_ = {};
    loop_counter_ = 0;
    time_ctrl.start();
}

void ArmDriveTask::init()
{
    // 周期统计
    loop_counter_ = 0;
    writes_since_read_ = 0;
    read_this_batch_ = false;
    stats_ = {};
    feedback_ = {};
    time_ctrl.start();
    cycle_ = 0;
    drives_ready_ = false;
    fault_ = stopping_ = in_flight_ = false;
    generation_ = remaining_ = 0;
    next_ = Job::Probe;
    retry_at_ = {};
    next_idle_read_ = {};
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
        const bool read_position = read_this_batch_;
        const uint32_t target = targets_[i];
        lock.unlock();

        // 串口收发期间不持锁，允许三路同时等待各自的应答。
        int rc = MB_RC_OK;
        int32_t position = 0;
        bool read_failed = false;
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
        case Job::IdleRead:
            rc = MotorMapping::readMotorPosRc(master, id, position);
            break;
        case Job::Move: {
            auto& sample = samples_[i];
            sample.started = Clock::now();
            rc = MotorMapping::moveAbsoluteRc(master, id, target, 0,
                                              MotorMapping::motorAccel(i),
                                              MotorMapping::motorSpeed(i));
            sample.written = Clock::now();
            sample.write = master.lastTiming();
            sample.finished = sample.written;
            // 采样批次在本轴确认写入后直接读位置，其他批次到此结束。
            if (read_position && rc == MB_RC_OK) {
                rc = MotorMapping::readMotorPosRc(master, id, position);
                sample.finished = Clock::now();
                sample.read = master.lastTiming();
                read_failed = rc != MB_RC_OK;
            }
            break;
        }
        }

        lock.lock();
        results_[i] = rc;
        positions_[i] = position;
        read_failed_[i] = read_failed;
        --remaining_;
    }
}

// 三路全部完成后，仅主线程更新在线标记和下一个阶段。
void ArmDriveTask::finishBatch()
{
    const auto collected = Clock::now();
    in_flight_ = false;
    bool ok = true;
    bool all_written = true;
    for (int i = 0; i < 3; ++i) {
        const bool success = results_[i] == MB_RC_OK;
        MotorMapping::setOnline(i + 1, success);
        if (!success && job_ != Job::Probe && job_ != Job::IdleRead) {
            printf_color(PrintColor::Red, "[DriveTask] 电机 %d %s失败：%s\n", i + 1,
                         job_ == Job::Move ? (read_failed_[i] ? "位置回读" : "下发")
                                           : (job_ == Job::Init ? "初始化" : "使能"),
                         job_ == Job::Move ? modbusRcName(results_[i]) : "未确认成功");
        }
        ok &= success;
        all_written &= success || read_failed_[i];
    }
    // 回读失败时，已获三轴确认的写入仍计入写入频率。
    if (job_ == Job::Move && all_written) {
        ++stats_.writes;
        ++feedback_.write_batches;
    }
    if (!ok) {
        // 空闲读取失败时仅重试读取，不为监控反复初始化或使能。
        if (job_ == Job::IdleRead) return;
        drives_ready_ = false;
        if (job_ == Job::Move) {
            ++stats_.failures;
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
        writes_since_read_ = 0;
        drives_ready_ = true;
        next_ = Job::Move;
        printf_color(PrintColor::Green, "[DriveTask] 三轴已就绪，每 %d 批写入回读一次\n", read_every_n_writes_);
        break;
    case Job::Move:
        recordBatch(collected);
        ++stats_.completed;
        if (!read_this_batch_) {
            ++writes_since_read_;
            break;
        }
        writes_since_read_ = 0;
        ++stats_.reads;
        [[fallthrough]];
    case Job::IdleRead:
        for (int i = 0; i < 3; ++i) {
            feedback_.motor_pos[i] = positions_[i];
            feedback_.theta[i] = MotorMapping::motorPosToAngle(positions_[i]);
            feedback_.joint_theta[i] = MotorMapping::jointOffset(i)
                + MotorMapping::jointDir(i) * feedback_.theta[i] / MotorMapping::gearRatio(i);
        }
        ++feedback_.read_batches;
        feedback_.state = 0x02;
        break;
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
    ArmStatus st = feedback_;
    feedback_.state = 0;  // bit1 只在发布新三轴样本的这一拍有效
    st.seq = cycle_++;
    if (active) st.state |= 0x01;
    for (int i = 0; i < 3; ++i)
        st.online[i] = MotorMapping::isOnline(i + 1);
    shm_.writeStatus(st);
    if (!stopping_) print_loop_rate();
}

void ArmDriveTask::run()
{
    ArmCommand cmd{};
    shm_.readCommand(cmd);
    bool busy;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        busy = remaining_ != 0;
    }
    // remaining_ == 0 时所有工作线程都在等下一代，结果与目标可独占访问。
    if (busy) {
        if (job_ == Job::Move && cmd.mode == 1) ++stats_.busy_ticks;
        publishStatus(drives_ready_ && cmd.mode == 1);
        return;
    }
    if (in_flight_) finishBatch();

    // 空闲监测发现掉线时，重新探测三轴后才允许恢复运动。
    if (next_ == Job::Move && cmd.mode == 1 && !MotorMapping::allOnline()) {
        fault_ = true;
        drives_ready_ = false;
        next_ = Job::Probe;
    }
    if (fault_ && next_ == Job::Init) {
        // 故障期间只读探测，禁止旧的 mode=1 自动重新触发运动。
        if (cmd.mode == 0) {
            fault_ = false;
        } else {
            next_ = Job::Probe;
            retry_at_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
        }
    }
    const auto now = Clock::now();
    const bool idle_read = next_ == Job::Move && cmd.mode == 0 && now >= next_idle_read_;
    bool send = now >= retry_at_;
    if (next_ == Job::Move) {
        send = cmd.mode == 1;
        if (send) {
            for (int i = 0; i < 3; ++i)
                send &= prepareTarget(i, cmd.theta[i]);
        }
    }
    if (idle_read || send) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            job_ = idle_read ? Job::IdleRead : next_;
            next_idle_read_ = now + std::chrono::milliseconds(100);
            read_this_batch_ = job_ == Job::Move && writes_since_read_ == read_every_n_writes_ - 1;
            in_flight_ = true;
            remaining_ = 3;
            dispatched_ = Clock::now();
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
