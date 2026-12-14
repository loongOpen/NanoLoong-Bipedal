#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace linker_hand {

enum class HandSide : std::uint8_t { Left = 0x28, Right = 0x27 };

/// O6 灵巧手 Linux SocketCAN 封装（协议与 Python `LinkerHand/core/can/linker_hand_o6_can.py` 对齐）
class LinkerHandO6Can {
public:
  /// @param interface 例如 "can0"；需已由用户执行 `ip link set can0 up type can bitrate 1000000`
  explicit LinkerHandO6Can(HandSide side, std::string interface = "can0");
  LinkerHandO6Can(const LinkerHandO6Can&) = delete;
  LinkerHandO6Can& operator=(const LinkerHandO6Can&) = delete;
  LinkerHandO6Can(LinkerHandO6Can&&) = delete;
  LinkerHandO6Can& operator=(LinkerHandO6Can&&) = delete;
  ~LinkerHandO6Can();

  [[nodiscard]] std::uint32_t can_id() const noexcept { return static_cast<std::uint32_t>(side_); }

  void set_joint_positions(const std::array<std::uint8_t, 6>& angles);
  void set_torque(const std::array<std::uint8_t, 6>& torque);
  void set_speed(const std::array<std::uint8_t, 6>& speed);

  void request_normal_force();
  void request_tangential_force();
  void request_tangential_force_dir();
  void request_approach_inc();
  void request_motor_temperature();
  void request_motor_fault_code();
  void request_current();

  /// 触发一次位置回读（与 Python get_current_status 一致：发 0x01 空载据）
  void request_positions();

  void request_version();
  void request_serial_number();

  [[nodiscard]] std::array<std::uint8_t, 6> positions() const;
  [[nodiscard]] std::array<std::uint8_t, 6> motor_fault_codes() const;
  [[nodiscard]] std::array<float, 6> normal_force() const;
  [[nodiscard]] std::array<float, 6> tangential_force() const;
  [[nodiscard]] std::vector<std::uint8_t> firmware_version() const;

  /// 序列号字符串；失败返回 "-1"（与实现一致）
  [[nodiscard]] std::string serial_number_string() const;

  [[nodiscard]] int touch_type() const noexcept { return touch_type_; }
  [[nodiscard]] std::uint8_t touch_code() const noexcept { return touch_code_; }

  /// 近期是否收到该手 CAN 反馈（与使能无关，仅表示硬件在线）
  [[nodiscard]] bool is_online(int timeout_ms = 1000) const;

  void close();

private:
  void recv_loop();
  void process_frame(const std::uint8_t* data, std::uint8_t len);
  void send_frame(std::uint8_t cmd, const std::uint8_t* payload, std::uint8_t payload_len);
  void sleep_ms(int ms) const;

  HandSide side_;
  std::string iface_;
  int sock_{-1};
  std::atomic<bool> running_{false};
  std::thread rx_thread_;

  mutable std::mutex mu_;

  std::array<std::uint8_t, 6> x01_{};
  std::array<std::uint8_t, 6> motor_fault_{};
  std::array<float, 6> normal_force_{};
  std::array<float, 6> tangential_force_{};
  std::array<float, 6> tangential_force_dir_{};
  std::array<float, 6> approach_inc_{};
  std::vector<std::uint8_t> version_;

  std::vector<std::uint8_t> serial_parts_;
  int touch_type_{0};
  std::uint8_t touch_code_{0};

  std::atomic<std::int64_t> last_rx_steady_ms_{0};

  static constexpr std::size_t kMatrixRows = 12;
  std::array<std::array<std::int16_t, 4>, kMatrixRows> thumb_matrix_{};
  std::array<std::array<std::int16_t, 4>, kMatrixRows> index_matrix_{};
  std::array<std::array<std::int16_t, 4>, kMatrixRows> middle_matrix_{};
  std::array<std::array<std::int16_t, 4>, kMatrixRows> ring_matrix_{};
  std::array<std::array<std::int16_t, 4>, kMatrixRows> little_matrix_{};

  static int matrix_row_from_flag(std::uint8_t flag);
};

}  // namespace linker_hand
