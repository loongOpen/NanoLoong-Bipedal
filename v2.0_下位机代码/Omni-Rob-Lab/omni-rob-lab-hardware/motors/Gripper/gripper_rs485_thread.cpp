#include "core/gripper_device.h"
#include "transport/rs485_transport.h"
#include "base_struct.h"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <unistd.h>

namespace {

constexpr int kGripperSlot = 7;
// 测试模式：1=未上使能也可发运动指令；正式部署改 0
#ifndef GRIPPER_RS485_TEST_IGNORE_ENABLE
#define GRIPPER_RS485_TEST_IGNORE_ENABLE 0
#endif
// 共享内存约定：set_q / q_now 均为 0~1，0=完全闭合，1=完全张开

float normalizedToOpeningMm(float norm_q, float min_mm, float max_mm)
{
    const float ratio = LIMIT(norm_q, 0.0f, 1.0f);
    return min_mm + ratio * (max_mm - min_mm);
}

float openingMmToNormalized(float opening_mm, float min_mm, float max_mm)
{
    if (max_mm <= min_mm + 1e-4f)
        return 0.0f;
    return LIMIT((opening_mm - min_mm) / (max_mm - min_mm), 0.0f, 1.0f);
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

struct SideContext
{
    int can_idx = -1;
    uint8_t address = 0x01;
    std::unique_ptr<gripper::GripperDevice> device;
    bool initialized = false;
    float min_mm = 0.0f;
    float max_mm = 0.0f;
    float last_cmd_mm = -1.0f;
};

bool ensureSerialPortAccess(const char* port_path)
{
    if (port_path == nullptr || port_path[0] == '\0')
        return false;

    if (access(port_path, F_OK) != 0)
    {
        std::fprintf(stderr, "gripper_rs485: 串口不存在 %s (%s)\n", port_path, std::strerror(errno));
        return false;
    }

    if (access(port_path, R_OK | W_OK) == 0)
        return true;

    std::fprintf(stderr,
                 "gripper_rs485: 无串口读写权限 %s，请加入 dialout 或 chmod 666\n",
                 port_path);
    return false;
}

gripper::GripperDevice makeDevice(const gripper_rs485_config_t& cfg,
                                  uint8_t address,
                                  SharedBus& bus)
{
    gripper::GripperDeviceConfig dev_cfg;
    dev_cfg.port_name = cfg.port;
    dev_cfg.baudrate = cfg.baudrate;
    dev_cfg.device_address = address;
    dev_cfg.timeout_ms = cfg.timeout_ms;
    return gripper::GripperDevice(dev_cfg, bus.makeLockedTransport());
}

bool initSide(SideContext& side, SharedBus& bus, const gripper_rs485_config_t& cfg)
{
    if (side.device == nullptr)
        return false;

    if (!side.device->connect())
    {
        std::fprintf(stderr,
                     "gripper_rs485: ch%d 连接失败 addr=0x%02X (%s)\n",
                     side.can_idx,
                     side.address,
                     side.device->lastError().c_str());
        return false;
    }

    gripper::GripperInitializeConfig init_cfg;
    init_cfg.search_speed_mm_s = cfg.search_speed_mm_s;
    init_cfg.search_direction = +1;
    init_cfg.poll_interval_ms = 20;
    init_cfg.timeout_ms = 5000;
    init_cfg.speed_epsilon_mm_s = 0.25f;
    init_cfg.current_threshold_a = cfg.max_current_amp;
    init_cfg.position_epsilon_mm = 0.05f;
    init_cfg.detect_consecutive_samples = 4;
    init_cfg.clear_fault_before_start = true;
    init_cfg.set_zero_after_detect = true;
    init_cfg.backoff_after_zero_mm = 5.0f;

    gripper::GripperInitializeResult init_result;
    if (!side.device->initialize(init_cfg, &init_result))
    {
        std::fprintf(stderr,
                     "gripper_rs485: ch%d 寻零失败 (%s)\n",
                     side.can_idx,
                     side.device->lastError().c_str());
        return false;
    }

    side.min_mm = side.device->minOpeningMm();   // 闭合端
    side.max_mm = side.device->maxOpeningMm();   // 张开端
    side.initialized = true;
    side.last_cmd_mm = -1.0f;

    std::printf("gripper_rs485: ch%d 就绪 addr=0x%02X opening=[%.2f, %.2f] mm (norm 0=关 1=开)\n",
                side.can_idx,
                side.address,
                side.min_mm,
                side.max_mm);
    return true;
}

void pollSide(SideContext& side, const gripper_rs485_config_t& cfg)
{
    motor_measure_t* motor = &motor_chassis[side.can_idx][kGripperSlot];

    if (!side.initialized || side.device == nullptr || !side.device->isConnected())
    {
        motor->param.connect = 0;
        return;
    }

    gripper::GripperStatus status{};
    if (!side.device->readStatus(status))
    {
        std::fprintf(stderr,
                     "gripper_rs485: ch%d 读状态失败 (%s)\n",
                     side.can_idx,
                     side.device->lastError().c_str());
        motor->param.connect = 0;
        return;
    }

    side.min_mm = side.device->minOpeningMm();
    side.max_mm = side.device->maxOpeningMm();

    const float cmd_norm = LIMIT(motor->set_q, 0.0f, 1.0f);
    const float target_mm = normalizedToOpeningMm(cmd_norm, side.min_mm, side.max_mm);
    const float pos_norm = openingMmToNormalized(status.opening_mm, side.min_mm, side.max_mm);

    motor->q_now = pos_norm;
    motor->q_now_flt = pos_norm;
    motor->qd_now = status.opening_speed_mm_s;
    motor->t_now = status.q_current_amp;
    motor->t_now_flt = status.q_current_amp;
    motor->param.connect = 1;
    motor->param.loss_cnt = 0;
    motor->motor.temperature = static_cast<char>(status.temperature_c);
    motor->motor.err_code = status.fault_code;

#if !GRIPPER_RS485_TEST_IGNORE_ENABLE
    if (!motor->en_cmd)
        return;
#endif

    if (std::fabs(target_mm - side.last_cmd_mm) < 0.05f)
        return;

    side.last_cmd_mm = target_mm;
    if (!side.device->moveToOpeningMmWithLimits(target_mm,
                                                cfg.max_speed_mm_s,
                                                cfg.max_current_amp,
                                                &status))
    {
        std::fprintf(stderr,
                     "gripper_rs485: ch%d 运动失败 target=%.2f mm (%s)\n",
                     side.can_idx,
                     target_mm,
                     side.device->lastError().c_str());
    }
}

}  // namespace

void* Thread_Gripper(void*)
{
    if (!gripper_rs485_any_enabled())
        return nullptr;

    const gripper_rs485_config_t cfg = gripper_rs485_cfg;
    if (!ensureSerialPortAccess(cfg.port))
        return nullptr;

    SharedBus bus;
    bus.transport = std::make_shared<gripper::Rs485Transport>(cfg.port, cfg.baudrate);
    if (!bus.transport->open())
    {
        std::fprintf(stderr, "gripper_rs485: 打开 RS485 失败 %s\n", cfg.port);
        return nullptr;
    }

    SideContext left;
    SideContext right;
    left.can_idx = 0;
    right.can_idx = 1;

    if (gripper_rs485_side_enabled(0))
    {
        left.address = cfg.left_address;
        left.device = std::make_unique<gripper::GripperDevice>(
            makeDevice(cfg, left.address, bus));
    }
#if MAX_CAN_CHANNELS >= 2
    if (gripper_rs485_side_enabled(1))
    {
        right.address = cfg.right_address;
        right.device = std::make_unique<gripper::GripperDevice>(
            makeDevice(cfg, right.address, bus));
    }
#endif

    std::printf("gripper_rs485: 线程启动 port=%s\n", cfg.port);

    while (true)
    {
        if (left.device && !left.initialized)
            initSide(left, bus, cfg);
#if MAX_CAN_CHANNELS >= 2
        if (right.device && !right.initialized)
            initSide(right, bus, cfg);
#endif

        if (left.device)
            pollSide(left, cfg);
#if MAX_CAN_CHANNELS >= 2
        if (right.device)
            pollSide(right, cfg);
#endif

        usleep(20000);  // 50Hz
    }

    return nullptr;
}
