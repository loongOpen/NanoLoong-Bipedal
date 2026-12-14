#include "core/gripper_device.h"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <iomanip>
#include <mutex>
#include <string>
#include <thread>

namespace
{
constexpr int kControlHz = 50;
constexpr auto kLoopPeriod = std::chrono::milliseconds(1000 / kControlHz);

std::atomic<bool> g_running{true};

void onSignal(int)
{
    g_running = false;
}

void printUsage(const char* prog)
{
    std::cout
        << "用法:\n"
        << "  " << prog << " [串口] [--addr N] [初始开口mm]\n"
        << "\n"
        << "示例:\n"
        << "  " << prog << " /dev/ttyACM0\n"
        << "  " << prog << " /dev/ttyACM0 --addr 2\n"
        << "  " << prog << " /dev/ttyACM0 --addr 2 30\n"
        << "\n"
        << "运行后可在终端输入目标开口(mm)，回车下发；输入 q 退出。\n"
        << "也支持: open / close / stop\n";
}

struct TargetCommand
{
    bool has_value = false;
    float opening_mm = 0.0f;
    bool is_stop = false;
};

class InputThread
{
public:
  explicit InputThread(float min_mm, float max_mm)
      : min_mm_(min_mm), max_mm_(max_mm)
    {
    }

    void start()
    {
        thread_ = std::thread([this]() { run(); });
    }

    void stop()
    {
        if (thread_.joinable())
        {
            thread_.join();
        }
    }

    bool pop(TargetCommand& out)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!pending_.has_value && !pending_.is_stop)
        {
            return false;
        }
        out = pending_;
        pending_ = TargetCommand{};
        return true;
    }

private:
    void run()
    {
        std::string line;
        while (g_running && std::getline(std::cin, line))
        {
            if (line.empty())
            {
                continue;
            }

            if (line == "q" || line == "quit" || line == "exit")
            {
                g_running = false;
                return;
            }

            TargetCommand cmd;
            if (line == "open")
            {
                cmd.has_value = true;
                cmd.opening_mm = max_mm_;
            }
            else if (line == "close")
            {
                cmd.has_value = true;
                cmd.opening_mm = min_mm_;
            }
            else if (line == "stop")
            {
                cmd.is_stop = true;
            }
            else
            {
                try
                {
                    const float value = std::stof(line);
                    if (value < min_mm_ - 1e-3f || value > max_mm_ + 1e-3f)
                    {
                        std::cout << "[输入] 开口 " << value
                                  << " mm 超出范围 [" << min_mm_ << ", " << max_mm_
                                  << "] mm\n";
                        continue;
                    }
                    cmd.has_value = true;
                    cmd.opening_mm = value;
                }
                catch (const std::exception&)
                {
                    std::cout << "[输入] 无法解析: " << line
                              << "，请输入数字(mm)、open、close、stop 或 q\n";
                    continue;
                }
            }

            {
                std::lock_guard<std::mutex> lock(mutex_);
                pending_ = cmd;
            }

            if (cmd.is_stop)
            {
                std::cout << "[输入] 已请求停止\n";
            }
            else
            {
                std::cout << "[输入] 目标开口 = " << std::fixed << std::setprecision(2)
                          << cmd.opening_mm << " mm ("
                          << cmd.opening_mm / 10.0f << " cm)\n";
            }
        }
    }

    float min_mm_;
    float max_mm_;
    std::thread thread_;
    std::mutex mutex_;
    TargetCommand pending_{};
};

} // namespace

int main(int argc, char* argv[])
{
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    const char* port = "/dev/ttyACM0";
    uint8_t device_address = 0x01;
    float initial_target_mm = -1.0f;

    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help")
        {
            printUsage(argv[0]);
            return 0;
        }
        if (arg == "--addr" && i + 1 < argc)
        {
            device_address = static_cast<uint8_t>(std::stoi(argv[++i], nullptr, 0));
            continue;
        }
        if (arg.rfind("/dev/", 0) == 0)
        {
            port = argv[i];
            continue;
        }
        try
        {
            initial_target_mm = std::stof(arg);
        }
        catch (const std::exception&)
        {
            std::cerr << "未知参数: " << arg << '\n';
            printUsage(argv[0]);
            return 1;
        }
    }

    gripper::GripperDeviceConfig cfg;
    cfg.port_name = port;
    cfg.baudrate = 115200;
    cfg.device_address = device_address;
    cfg.timeout_ms = 300;

    gripper::GripperDevice device(cfg);

    std::cout << "串口: " << cfg.port_name
              << ", 设备地址: 0x" << std::hex << static_cast<int>(device_address)
              << std::dec << '\n';

    if (!device.connect())
    {
        std::cerr << "连接失败: " << device.lastError() << '\n';
        return 1;
    }

    gripper::GripperStatus probe{};
    if (!device.readStatus(probe))
    {
        std::cerr << "设备无应答 @ 0x" << std::hex << static_cast<int>(device_address)
                  << std::dec << ": " << device.lastError() << '\n'
                  << "提示: 先用 sudo ./example_dual_cpp --scan 确认地址\n";
        device.disconnect();
        return 1;
    }
    std::cout << "设备在线, 当前开口=" << probe.opening_mm << " mm\n";

    const float min_opening = device.minOpeningMm();
    const float max_opening = device.maxOpeningMm();
    std::cout << "开口范围: [" << min_opening << ", " << max_opening << "] mm ("
              << min_opening / 10.0f << " ~ " << max_opening / 10.0f << " cm)\n";

    gripper::GripperInitializeConfig init_cfg;
    init_cfg.search_speed_mm_s = 50.0f;
    init_cfg.search_direction = +1;
    init_cfg.poll_interval_ms = 20;
    init_cfg.timeout_ms = 15000;
    init_cfg.speed_epsilon_mm_s = 0.25f;
    init_cfg.current_threshold_a = 0.3f;
    init_cfg.position_epsilon_mm = 0.05f;
    init_cfg.detect_consecutive_samples = 4;
    init_cfg.clear_fault_before_start = true;
    init_cfg.set_zero_after_detect = true;
    init_cfg.backoff_after_zero_mm = 2.0f;

    std::cout << "开始回零初始化...\n";
    gripper::GripperInitializeResult init_result;
    if (!device.initialize(init_cfg, &init_result))
    {
        std::cerr << "初始化失败: " << device.lastError() << '\n';
        device.disconnect();
        return 1;
    }
    std::cout << "初始化完成, 张开限位=" << init_result.limit_opening_mm_before_zero
              << " mm, 初始化后开口=" << init_result.final_status.opening_mm << " mm\n";

    InputThread input(min_opening, max_opening);
    input.start();

    if (initial_target_mm >= 0.0f)
    {
        TargetCommand initial;
        initial.has_value = true;
        initial.opening_mm = initial_target_mm;
        if (initial.opening_mm < min_opening || initial.opening_mm > max_opening)
        {
            std::cerr << "初始开口超出范围\n";
            input.stop();
            device.disconnect();
            return 1;
        }
        std::cout << "初始目标开口: " << initial.opening_mm << " mm\n";
        if (!device.moveToOpeningMmWithLimits(initial.opening_mm, 100.0f, 0.5f, nullptr))
        {
            std::cerr << "下发目标失败: " << device.lastError() << '\n';
        }
    }

    std::cout << "\n控制循环 " << kControlHz << " Hz，输入目标开口(mm) 后回车下发。\n"
              << "命令: 数字(mm) | open | close | stop | q\n\n";

    float last_sent_target = -1.0f;
    bool have_last_sent = false;

  auto next_tick = std::chrono::steady_clock::now();
    while (g_running)
    {
        TargetCommand cmd;
        if (input.pop(cmd))
        {
            if (cmd.is_stop)
            {
                if (!device.stop(nullptr))
                {
                    std::cerr << "停止失败: " << device.lastError() << '\n';
                }
            }
            else if (cmd.has_value)
            {
                if (!device.moveToOpeningMmWithLimits(cmd.opening_mm, 100.0f, 0.5f, nullptr))
                {
                    std::cerr << "下发目标失败: " << device.lastError() << '\n';
                }
                else
                {
                    last_sent_target = cmd.opening_mm;
                    have_last_sent = true;
                }
            }
        }

        gripper::GripperStatus status;
        if (!device.readStatus(status))
        {
            std::cerr << "读状态失败: " << device.lastError() << '\n';
            break;
        }

        std::cout << std::fixed << std::setprecision(2)
                  << "[50Hz] 实际开口=" << status.opening_mm << " mm ("
                  << status.opening_mm / 10.0f << " cm)"
                  << ", 速度=" << status.opening_speed_mm_s << " mm/s"
                  << ", 电流=" << status.q_current_amp << " A";

        if (have_last_sent)
        {
            const float err = status.opening_mm - last_sent_target;
            std::cout << ", 目标=" << last_sent_target << " mm, 误差=" << err << " mm";
        }

        if (status.fault_code != 0)
        {
            std::cout << ", 故障=0x" << std::hex << static_cast<int>(status.fault_code)
                      << std::dec;
        }
        std::cout << '\n';

        next_tick += kLoopPeriod;
        std::this_thread::sleep_until(next_tick);
    }

    std::cout << "正在退出...\n";
    device.stop(nullptr);
    input.stop();
    device.disconnect();
    return 0;
}
