#ifndef ARM_DRIVE_TASK_HPP
#define ARM_DRIVE_TASK_HPP

#include "Utilities/PeriodicTask.h"
#include "Utilities/SharedMemory.h"
#include "MotorMapping.hpp"
#include "serial_port.hpp"
#include "modbus_master.hpp"
#include "Utilities/Timer.h"
#include "Utilities/Utilities_print.h"

#include <condition_variable>
#include <mutex>
#include <thread>
#include <chrono>

// 主线程读取共享内存，三条串口各由一个常驻线程独占。
class ArmDriveTask : public PeriodicTask
{
public:
    ArmDriveTask(PeriodicTaskManager* taskManager, float period, std::string name,
                 int argc, char** argv);
    ~ArmDriveTask() override { stop(); stopWorkers(); }
    void init() override;
    void run() override;
    void cleanup() override;
    void print_loop_rate();
private:
    Timer time_ctrl;                       // 周期统计用（print_loop_rate）
    uint16_t loop_counter_ = 0;
    int read_every_n_writes_ = 5;
    int writes_since_read_ = 0;  // 仅主线程推进，跨统计窗口保留
    bool read_this_batch_ = false;  // 与本批三轴目标一起分派

    SerialPort ports_[3];
    ModbusMaster masters_[3] = {
        ModbusMaster(ports_[0]), ModbusMaster(ports_[1]), ModbusMaster(ports_[2])
    };
    ArmSharedMemory shm_;                  // 上下位机共享内存（命令/状态）
    std::string hw_cfg_;                   // 硬件配置文件路径（串口 + 电机地址 + 减速比）

    // —— 下发逻辑状态 ——
    uint64_t cycle_ = 0;                   // 循环计数（发布到 ArmStatus.seq，上位机靠它判活）
    bool drives_ready_ = false;            // 三台已探测到、已初始化并使能
    int8_t clamp_state_[3]{};
    bool fault_ = false;
    enum class Job { Probe, Init, Enable, IdleRead, Move };
    std::chrono::steady_clock::time_point next_idle_read_{};
    Job next_ = Job::Probe;
    std::chrono::steady_clock::time_point retry_at_{};

    // 仅一批在途。remaining_ 归零之前主线程不覆盖任务和目标。
    std::thread workers_[3];
    std::mutex mutex_;
    std::condition_variable wake_;
    bool stopping_ = false;
    uint64_t generation_ = 0;
    int remaining_ = 0;
    bool in_flight_ = false;
    Job job_ = Job::Probe;
    uint32_t targets_[3]{};
    int results_[3]{};
    int32_t positions_[3]{};  // 工作线程各写一轴，主线程在整批完成后复制
    bool read_failed_[3]{};
    ArmStatus feedback_{};    // 仅主线程访问，避免与下一批回读并发

    using Clock = std::chrono::steady_clock;
    struct AxisSample {
        Clock::time_point started, written, finished;
        ModbusMaster::Timing write, read;
    };
    Clock::time_point dispatched_{};
    AxisSample samples_[3]{};  // 各线程写本轴，主线程在整批完成后汇总
    struct Metric {
        double sum = 0, peak = 0;
        void add(double ms) {
            sum += ms;
            if (ms > peak) peak = ms;
        }
    };
    struct Window {
        struct Axis {
            Metric wake, write, read, sync;
            double write_gap = 0, read_gap = 0, write_tx = 0, read_tx = 0;
            unsigned slowest = 0;
        } axes[3];
        Metric batch, poll;
        unsigned writes = 0, reads = 0, completed = 0;
        unsigned busy_ticks = 0, failures = 0, within_4ms = 0;
    } stats_{};

    void recordBatch(Clock::time_point collected);
    void worker(int i);
    void stopWorkers();
    bool prepareTarget(int i, double req);
    void finishBatch();
    void publishStatus(bool active);
};

#endif
