#include "core/gripper_device.h"
#include "transport/rs485_transport.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cerrno>
#include <cstring>
#include <iostream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace
{
constexpr int kControlHz = 50;
constexpr auto kLoopPeriod = std::chrono::milliseconds(1000 / kControlHz);

constexpr uint8_t kGripper1Address = 0x01;
constexpr uint8_t kGripper2Address = 0x02;
constexpr int kBaudrate = 115200;
constexpr const char* kDefaultPort = "/dev/ttyUSB0";

std::atomic<bool> g_running{true};

void onSignal(int)
{
    g_running = false;
}

void printUsage(const char* prog)
{
    std::cout
        << "用法:\n"
        << "  " << prog << " [串口]                 # 双夹爪控制 (50Hz 状态 + 交互命令)\n"
        << "  " << prog << " --setup-addresses [串口] # 首次接线时配置 RS485 地址\n"
        << "  " << prog << " --scan [串口]            # 扫描总线上哪些地址有应答\n"
        << "\n"
        << "地址规划 (程序内固定):\n"
        << "  夹爪1 = 0x" << std::hex << static_cast<int>(kGripper1Address) << std::dec << '\n'
        << "  夹爪2 = 0x" << std::hex << static_cast<int>(kGripper2Address) << std::dec << '\n'
        << "\n"
        << "控制命令 (运行中输入):\n"
        << "  1 30        # 夹爪1 到 30mm\n"
        << "  2 close     # 夹爪2 完全闭合\n"
        << "  1 open | 2 stop | 2 0\n"
        << "  q           # 退出\n";
}

bool ensureSerialPortAccess(const std::string& port_path)
{
    if (port_path.empty())
    {
        std::cerr << "串口路径为空\n";
        return false;
    }

    if (access(port_path.c_str(), F_OK) != 0)
    {
        std::cerr << "串口不存在: " << port_path << " (" << std::strerror(errno) << ")\n";
        return false;
    }

    if (access(port_path.c_str(), R_OK | W_OK) == 0)
    {
        return true;
    }

    struct stat st{};
    if (stat(port_path.c_str(), &st) == 0)
    {
        const mode_t desired = S_IRUSR | S_IWUSR | S_IRGRP | S_IWGRP | S_IROTH | S_IWOTH;
        if (chmod(port_path.c_str(), desired) == 0)
        {
            std::cout << "已在程序内设置串口权限: " << port_path << " -> 0666\n";
        }
        else
        {
            std::cerr << "程序内 chmod 失败 (" << std::strerror(errno)
                      << ")，请使用 sudo 运行，或手动: sudo chmod 666 "
                      << port_path << '\n';
        }
    }

    if (access(port_path.c_str(), R_OK | W_OK) == 0)
    {
        return true;
    }

    std::cerr << "仍无串口读写权限: " << port_path << '\n'
              << "建议: sudo ./example_dual_cpp  或将用户加入 dialout 组\n";
    return false;
}

class SharedBusTransport final : public gripper::ITransport
{
public:
    SharedBusTransport(std::shared_ptr<gripper::Rs485Transport> inner,
                       std::shared_ptr<std::mutex> bus_mutex)
        : inner_(std::move(inner)), bus_mutex_(std::move(bus_mutex))
    {
    }

    bool open() override
    {
        std::lock_guard<std::mutex> lock(*bus_mutex_);
        return inner_->open();
    }

    void close() override
    {
        std::lock_guard<std::mutex> lock(*bus_mutex_);
        inner_->close();
    }

    bool isOpen() const override
    {
        std::lock_guard<std::mutex> lock(*bus_mutex_);
        return inner_->isOpen();
    }

    int writeBytes(const uint8_t* data, std::size_t size) override
    {
        std::lock_guard<std::mutex> lock(*bus_mutex_);
        return inner_->writeBytes(data, size);
    }

    int readBytes(uint8_t* data, std::size_t size, int timeout_ms) override
    {
        std::lock_guard<std::mutex> lock(*bus_mutex_);
        return inner_->readBytes(data, size, timeout_ms);
    }

private:
    std::shared_ptr<gripper::Rs485Transport> inner_;
    std::shared_ptr<std::mutex> bus_mutex_;
};

struct SharedBus
{
    std::shared_ptr<std::mutex> mutex = std::make_shared<std::mutex>();
    std::shared_ptr<gripper::Rs485Transport> transport;

    std::unique_ptr<SharedBusTransport> makeLockedTransport()
    {
        return std::make_unique<SharedBusTransport>(transport, mutex);
    }
};

bool openSharedBus(const std::string& port, SharedBus& bus)
{
    if (!ensureSerialPortAccess(port))
    {
        return false;
    }

    bus.transport = std::make_shared<gripper::Rs485Transport>(port, kBaudrate);
    if (!bus.transport->open())
    {
        std::cerr << "打开 RS485 失败: " << port << '\n';
        return false;
    }

    return true;
}

gripper::GripperDevice makeDevice(const std::string& port,
                                  uint8_t address,
                                  SharedBus& bus,
                                  int timeout_ms = 300)
{
    gripper::GripperDeviceConfig cfg;
    cfg.port_name = port;
    cfg.baudrate = kBaudrate;
    cfg.device_address = address;
    cfg.timeout_ms = timeout_ms;
    return gripper::GripperDevice(cfg, bus.makeLockedTransport());
}

std::vector<uint8_t> scanBusAddresses(const std::string& port,
                                        SharedBus& bus,
                                        uint8_t start_addr = 0x01,
                                        uint8_t end_addr = 0x0A,
                                        int timeout_ms = 800)
{
    std::vector<uint8_t> found;
    for (uint8_t addr = start_addr; addr <= end_addr; ++addr)
    {
        auto device = makeDevice(port, addr, bus, timeout_ms);
        if (!device.connect())
        {
            continue;
        }

        gripper::GripperStatus status{};
        if (device.readStatus(status))
        {
            found.push_back(addr);
            std::cout << "  0x" << std::hex << static_cast<int>(addr) << std::dec
                      << " 在线, 开口=" << std::fixed << std::setprecision(2)
                      << status.opening_mm << " mm\n";
        }
    }
    return found;
}

void printProbeFailureHints(const std::vector<uint8_t>& found,
                            uint8_t expected_addr)
{
    std::cerr << "\n诊断: 在 0x01~0x0A 扫描结果如下\n";
    if (found.empty())
    {
        std::cerr << "  (无任何应答)\n"
                  << "请检查:\n"
                  << "  1. 夹爪是否上电 (24V)\n"
                  << "  2. RS485 A/B 是否接好\n"
                  << "  3. 是否只接了一台且 RS485 线已连通\n"
                  << "  4. 先用单夹爪测试: sudo ./example_cpp /dev/ttyACM0\n";
        return;
    }

    for (uint8_t addr : found)
    {
        std::cerr << "  发现设备 @ 0x" << std::hex << static_cast<int>(addr)
                  << std::dec << '\n';
    }

    if (expected_addr == kGripper1Address)
    {
        const bool has_expected =
            std::find(found.begin(), found.end(), expected_addr) != found.end();
        const bool only_at_0x02 =
            found.size() == 1 && found[0] == kGripper2Address;

        if (!has_expected && only_at_0x02)
        {
            std::cerr << "\n当前只有 0x02 应答。可能情况:\n"
                      << "  - 接上的是已改址的夹爪2，请改接另一台(默认0x01)的夹爪1\n"
                      << "  - 或只有一台夹爪且已被改成 0x02，无法做双夹爪配置\n";
        }
        else if (found.size() > 1 && !has_expected)
        {
            std::cerr << "\n发现多个地址，但 0x01 无应答，请检查地址配置。\n";
        }
        else if (found.size() >= 1 && !has_expected)
        {
            std::cerr << "\n0x01 无应答，但其他地址有设备。步骤1需要一台仍在 0x01 的夹爪。\n";
        }
    }

    std::cerr << "\n常见原因:\n"
              << "  - 两台夹爪同时接在总线上且地址相同(都是0x01)，会冲突导致超时\n"
              << "  - 步骤1/2 必须【只接一台】，另一台断电或断开 RS485\n";
}

bool connectDevice(gripper::GripperDevice& device, const char* label)
{
    if (!device.connect())
    {
        std::cerr << label << " 连接失败: " << device.lastError() << '\n';
        return false;
    }
    return true;
}

bool probeDeviceAt(gripper::GripperDevice& device,
                   const char* label,
                   uint8_t expected_addr,
                   const std::string& port,
                   SharedBus& bus)
{
    gripper::GripperStatus status{};
    if (!device.readStatus(status))
    {
        std::cerr << label << " 无应答 @ 0x" << std::hex
                  << static_cast<int>(expected_addr) << std::dec << ": "
                  << device.lastError() << '\n';
        std::cout << "正在扫描总线地址 0x01~0x0A ...\n";
        const std::vector<uint8_t> found =
            scanBusAddresses(port, bus, 0x01, 0x0A, 800);
        printProbeFailureHints(found, expected_addr);
        return false;
    }

    std::cout << label << " 在线 @ 0x" << std::hex << static_cast<int>(expected_addr)
              << std::dec << ", 开口=" << std::fixed << std::setprecision(2)
              << status.opening_mm << " mm\n";
    return true;
}

bool probeDevice(gripper::GripperDevice& device, const char* label)
{
    gripper::GripperStatus status{};
    if (!device.readStatus(status))
    {
        std::cerr << label << " 无应答: " << device.lastError() << '\n';
        return false;
    }

    std::cout << label << " 在线, 开口=" << std::fixed << std::setprecision(2)
              << status.opening_mm << " mm\n";
    return true;
}

bool assignAddress(gripper::GripperDevice& device,
                   uint8_t target_address,
                   const char* label)
{
    if (!device.setCommunicationConfig(target_address, kBaudrate))
    {
        const std::string err = device.lastError();
        if (err.find("may have been applied") != std::string::npos)
        {
            std::cout << label << " 地址可能已写入 0x" << std::hex
                      << static_cast<int>(target_address) << std::dec
                      << "，请按新地址继续\n";
            return true;
        }

        std::cerr << label << " 写地址失败: " << err << '\n';
        return false;
    }

    std::cout << label << " 地址已设为 0x" << std::hex
              << static_cast<int>(target_address) << std::dec << '\n';
    return true;
}

bool initializeDevice(gripper::GripperDevice& device, const char* label)
{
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

    gripper::GripperInitializeResult result;
    std::cout << label << " 开始回零...\n";
    if (!device.initialize(init_cfg, &result))
    {
        std::cerr << label << " 回零失败: " << device.lastError() << '\n';
        return false;
    }

    std::cout << label << " 回零完成"
              << ", 张开限位=" << result.limit_opening_mm_before_zero << " mm"
              << ", 初始化后开口=" << result.final_status.opening_mm << " mm\n";
    return true;
}

int runBusScan(const std::string& port)
{
    SharedBus bus;
    if (!openSharedBus(port, bus))
    {
        return 1;
    }

    std::cout << "扫描 RS485 总线地址 0x01~0x0A ...\n";
    const std::vector<uint8_t> found = scanBusAddresses(port, bus, 0x01, 0x0A, 800);
    if (found.empty())
    {
        std::cout << "未发现任何设备。\n";
        printProbeFailureHints(found, kGripper1Address);
        bus.transport->close();
        return 1;
    }

    std::cout << "共发现 " << found.size() << " 个设备。\n";
    bus.transport->close();
    return 0;
}

void waitEnter(const char* prompt)
{
    std::cout << prompt;
    std::string line;
    std::getline(std::cin, line);
}

int runAddressSetup(const std::string& port)
{
    std::cout << "=== RS485 地址配置 ===\n"
              << "目标: 夹爪1=0x" << std::hex << static_cast<int>(kGripper1Address)
              << ", 夹爪2=0x" << static_cast<int>(kGripper2Address) << std::dec << '\n'
              << "同一 USB-RS485 上两台设备出厂默认可能都是 0x01，必须逐个改址。\n\n";

    SharedBus bus;
    if (!openSharedBus(port, bus))
    {
        return 1;
    }

    waitEnter("步骤1: 只接【夹爪1】RS485+电源，另一台必须断电或断线，按回车...");
    {
        auto device = makeDevice(port, kGripper1Address, bus, 800);
        if (!connectDevice(device, "夹爪1") ||
            !probeDeviceAt(device, "夹爪1", kGripper1Address, port, bus))
        {
            bus.transport->close();
            return 1;
        }
        std::cout << "夹爪1 保持地址 0x01\n";
    }

    waitEnter("步骤2: 断开夹爪1，只接【夹爪2】(出厂默认0x01)，按回车将其改为0x02...");
    {
        auto device = makeDevice(port, kGripper1Address, bus, 800);
        if (!connectDevice(device, "夹爪2(临时0x01)") ||
            !probeDeviceAt(device, "夹爪2", kGripper1Address, port, bus) ||
            !assignAddress(device, kGripper2Address, "夹爪2"))
        {
            bus.transport->close();
            return 1;
        }
    }

    waitEnter("步骤3: 两个夹爪都接上 RS485，按回车验证...");
    {
        auto gripper1 = makeDevice(port, kGripper1Address, bus);
        auto gripper2 = makeDevice(port, kGripper2Address, bus);
        if (!connectDevice(gripper1, "夹爪1") || !probeDevice(gripper1, "夹爪1"))
        {
            return 1;
        }
        if (!connectDevice(gripper2, "夹爪2") || !probeDevice(gripper2, "夹爪2"))
        {
            return 1;
        }
    }

    bus.transport->close();
    std::cout << "地址配置完成。可运行: ./example_dual_cpp " << port << '\n';
    return 0;
}

struct GripperCommand
{
    int gripper_id = 0;
    bool has_opening = false;
    float opening_mm = 0.0f;
    bool is_stop = false;
    bool is_open = false;
    bool is_close = false;
};

class CommandInput
{
public:
    explicit CommandInput(float min_mm, float max_mm)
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

    bool pop(GripperCommand& out)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!has_pending_)
        {
            return false;
        }
        out = pending_;
        has_pending_ = false;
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

            GripperCommand cmd;
            std::string action;
            if (!(std::istringstream(line) >> cmd.gripper_id >> action))
            {
                std::cout << "[输入] 格式: <1|2> <mm|open|close|stop>\n";
                continue;
            }

            if (cmd.gripper_id != 1 && cmd.gripper_id != 2)
            {
                std::cout << "[输入] 夹爪编号只能是 1 或 2\n";
                continue;
            }

            if (action == "stop")
            {
                cmd.is_stop = true;
            }
            else if (action == "open")
            {
                cmd.is_open = true;
            }
            else if (action == "close")
            {
                cmd.is_close = true;
            }
            else
            {
                try
                {
                    cmd.opening_mm = std::stof(action);
                    if (cmd.opening_mm < min_mm_ - 1e-3f || cmd.opening_mm > max_mm_ + 1e-3f)
                    {
                        std::cout << "[输入] 开口超出 [" << min_mm_ << ", " << max_mm_
                                  << "] mm\n";
                        continue;
                    }
                    cmd.has_opening = true;
                }
                catch (const std::exception&)
                {
                    std::cout << "[输入] 无法解析: " << line << '\n';
                    continue;
                }
            }

            {
                std::lock_guard<std::mutex> lock(mutex_);
                pending_ = cmd;
                has_pending_ = true;
            }
        }
    }

    float min_mm_;
    float max_mm_;
    std::thread thread_;
    std::mutex mutex_;
    GripperCommand pending_{};
    bool has_pending_ = false;
};

bool applyCommand(gripper::GripperDevice& device,
                  const GripperCommand& cmd,
                  float min_mm,
                  float max_mm,
                  float& last_target,
                  bool& have_last_target,
                  const char* label)
{
    if (cmd.is_stop)
    {
        if (!device.stop(nullptr))
        {
            std::cerr << label << " 停止失败: " << device.lastError() << '\n';
            return false;
        }
        return true;
    }

    float target = cmd.opening_mm;
    if (cmd.is_open)
    {
        target = max_mm;
    }
    else if (cmd.is_close)
    {
        target = min_mm;
    }
    else if (!cmd.has_opening)
    {
        return true;
    }

    if (!device.moveToOpeningMmWithLimits(target, 100.0f, 0.5f, nullptr))
    {
        std::cerr << label << " 下发失败: " << device.lastError() << '\n';
        return false;
    }

    last_target = target;
    have_last_target = true;
    std::cout << label << " 目标=" << target << " mm\n";
    return true;
}

void printStatusLine(int id,
                     const gripper::GripperStatus& status,
                     bool have_target,
                     float target_mm)
{
    std::cout << std::fixed << std::setprecision(2)
              << "G" << id
              << " 开口=" << status.opening_mm << " mm ("
              << status.opening_mm / 10.0f << " cm)"
              << ", 速度=" << status.opening_speed_mm_s << " mm/s"
              << ", 电流=" << status.q_current_amp << " A";

    if (have_target)
    {
        std::cout << ", 目标=" << target_mm << " mm";
    }

    if (status.fault_code != 0)
    {
        std::cout << ", 故障=0x" << std::hex << static_cast<int>(status.fault_code)
                  << std::dec;
    }
}

int runDualControl(const std::string& port)
{
    SharedBus bus;
    if (!openSharedBus(port, bus))
    {
        return 1;
    }

    auto gripper1 = makeDevice(port, kGripper1Address, bus);
    auto gripper2 = makeDevice(port, kGripper2Address, bus);

    if (!connectDevice(gripper1, "夹爪1") || !connectDevice(gripper2, "夹爪2"))
    {
        bus.transport->close();
        return 1;
    }

    if (!probeDevice(gripper1, "夹爪1") || !probeDevice(gripper2, "夹爪2"))
    {
        std::cerr << "双夹爪探测失败。若尚未分址，请先运行:\n"
                  << "  ./example_dual_cpp --setup-addresses " << port << '\n';
        bus.transport->close();
        return 1;
    }

    const float min_mm = gripper1.minOpeningMm();
    const float max_mm = gripper1.maxOpeningMm();
    std::cout << "开口范围: [" << min_mm << ", " << max_mm << "] mm\n";

    if (!initializeDevice(gripper1, "夹爪1") || !initializeDevice(gripper2, "夹爪2"))
    {
        bus.transport->close();
        return 1;
    }

    CommandInput input(min_mm, max_mm);
    input.start();

    std::cout << "\n50Hz 双夹爪监控。输入示例: 1 30 | 2 close | 1 open | 2 stop | q\n\n";

    float target1 = 0.0f;
    float target2 = 0.0f;
    bool have_target1 = false;
    bool have_target2 = false;

    auto next_tick = std::chrono::steady_clock::now();
    while (g_running)
    {
        GripperCommand cmd;
        if (input.pop(cmd))
        {
            if (cmd.gripper_id == 1)
            {
                applyCommand(gripper1, cmd, min_mm, max_mm, target1, have_target1, "夹爪1");
            }
            else
            {
                applyCommand(gripper2, cmd, min_mm, max_mm, target2, have_target2, "夹爪2");
            }
        }

        gripper::GripperStatus status1{};
        gripper::GripperStatus status2{};
        if (!gripper1.readStatus(status1))
        {
            std::cerr << "夹爪1 读状态失败: " << gripper1.lastError() << '\n';
            break;
        }
        if (!gripper2.readStatus(status2))
        {
            std::cerr << "夹爪2 读状态失败: " << gripper2.lastError() << '\n';
            break;
        }

        std::cout << "[50Hz] ";
        printStatusLine(1, status1, have_target1, target1);
        std::cout << " | ";
        printStatusLine(2, status2, have_target2, target2);
        std::cout << '\n';

        next_tick += kLoopPeriod;
        std::this_thread::sleep_until(next_tick);
    }

    std::cout << "正在退出...\n";
    gripper1.stop(nullptr);
    gripper2.stop(nullptr);
    input.stop();
    bus.transport->close();
    return 0;
}

} // namespace

int main(int argc, char* argv[])
{
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    if (argc > 1 &&
        (std::string(argv[1]) == "-h" || std::string(argv[1]) == "--help"))
    {
        printUsage(argv[0]);
        return 0;
    }

    bool setup_mode = false;
    bool scan_mode = false;
    std::string port = kDefaultPort;

    if (argc > 1)
    {
        const std::string arg1 = argv[1];
        if (arg1 == "--setup-addresses" || arg1 == "--setup")
        {
            setup_mode = true;
            if (argc > 2)
            {
                port = argv[2];
            }
        }
        else if (arg1 == "--scan")
        {
            scan_mode = true;
            if (argc > 2)
            {
                port = argv[2];
            }
        }
        else
        {
            port = arg1;
        }
    }

    std::cout << "串口: " << port << '\n';

    if (scan_mode)
    {
        return runBusScan(port);
    }

    if (setup_mode)
    {
        return runAddressSetup(port);
    }

    return runDualControl(port);
}
