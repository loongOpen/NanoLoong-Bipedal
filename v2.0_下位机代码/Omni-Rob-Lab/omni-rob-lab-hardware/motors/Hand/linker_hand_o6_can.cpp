#include "linker_hand_o6_can.hpp"

#include <cctype>
#include <chrono>
#include <cstring>
#include <sstream>
#include <stdexcept>
#include <thread>

#if defined(LINKERHAND_HAS_LINUX_CAN)
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace linker_hand {

namespace {

std::int64_t steady_ms_now() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

void fill_minus_one(std::array<float, 6>& a) {
  a.fill(-1.f);
}

}  // namespace

int LinkerHandO6Can::matrix_row_from_flag(std::uint8_t flag) {
  static const std::uint8_t kKeys[] = {0, 16, 32, 48, 64, 80, 96, 112, 128, 144, 160, 176};
  for (std::size_t i = 0; i < sizeof(kKeys); ++i) {
    if (kKeys[i] == flag) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

LinkerHandO6Can::LinkerHandO6Can(HandSide side, std::string interface)
    : side_(side), iface_(std::move(interface)) {
  fill_minus_one(normal_force_);
  fill_minus_one(tangential_force_);
  fill_minus_one(tangential_force_dir_);
  fill_minus_one(approach_inc_);

  for (auto& row : thumb_matrix_) {
    row.fill(-1);
  }
  for (auto& row : index_matrix_) {
    row.fill(-1);
  }
  for (auto& row : middle_matrix_) {
    row.fill(-1);
  }
  for (auto& row : ring_matrix_) {
    row.fill(-1);
  }
  for (auto& row : little_matrix_) {
    row.fill(-1);
  }

#if !defined(LINKERHAND_HAS_LINUX_CAN)
  (void)side_;
  throw std::runtime_error("LinkerHandO6Can: Linux SocketCAN required.");
#else
  sock_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (sock_ < 0) {
    throw std::runtime_error("LinkerHandO6Can: socket(PF_CAN) failed");
  }

  struct ifreq ifr {};
  std::strncpy(ifr.ifr_name, iface_.c_str(), IFNAMSIZ - 1);
  if (::ioctl(sock_, SIOCGIFINDEX, &ifr) < 0) {
    ::close(sock_);
    sock_ = -1;
    throw std::runtime_error("LinkerHandO6Can: SIOCGIFINDEX failed for " + iface_);
  }

  struct sockaddr_can addr {};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (::bind(sock_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
    ::close(sock_);
    sock_ = -1;
    throw std::runtime_error("LinkerHandO6Can: bind failed");
  }

  struct can_filter filters[1] {};
  filters[0].can_id = static_cast<std::uint32_t>(side_);
  filters[0].can_mask = CAN_SFF_MASK;
  if (::setsockopt(sock_, SOL_CAN_RAW, CAN_RAW_FILTER, &filters, sizeof(filters)) < 0) {
    ::close(sock_);
    sock_ = -1;
    throw std::runtime_error("LinkerHandO6Can: CAN_RAW_FILTER failed");
  }

  running_ = true;
  rx_thread_ = std::thread([this] { recv_loop(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  request_serial_number();
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  std::optional<std::string> sn_opt;
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (!serial_parts_.empty()) {
      std::string out;
      out.reserve(serial_parts_.size());
      for (unsigned char b : serial_parts_) {
        if (b <= 127) {
          out.push_back(static_cast<char>(b));
        }
      }
      sn_opt = out.empty() ? std::optional<std::string>(std::string("-1")) : std::optional<std::string>(std::move(out));
    }
  }

  if (sn_opt && *sn_opt != "-1" && !sn_opt->empty()) {
    std::stringstream ss(*sn_opt);
    std::string part;
    std::vector<std::string> parts;
    while (std::getline(ss, part, '-')) {
      parts.push_back(part);
    }
    if (parts.size() > 4) {
      const std::string& code = parts[4];
      if (code == "A") {
        touch_type_ = 1;
      } else if (code == "B") {
        touch_type_ = 2;
        touch_code_ = 0xA4;
      } else if (code == "J") {
        touch_type_ = 3;
      } else if (code == "F") {
        touch_type_ = 4;
        touch_code_ = 0xA4;
      } else if (code == "Z") {
        touch_type_ = -1;
      }
    }
  }
#endif
}

LinkerHandO6Can::~LinkerHandO6Can() {
  close();
}

void LinkerHandO6Can::close() {
#if defined(LINKERHAND_HAS_LINUX_CAN)
  running_ = false;
  if (sock_ >= 0) {
    ::shutdown(sock_, SHUT_RDWR);
  }
  if (rx_thread_.joinable()) {
    rx_thread_.join();
  }
  if (sock_ >= 0) {
    ::close(sock_);
    sock_ = -1;
  }
#endif
}

void LinkerHandO6Can::sleep_ms(int ms) const {
  std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

void LinkerHandO6Can::send_frame(std::uint8_t cmd, const std::uint8_t* payload, std::uint8_t payload_len) {
#if defined(LINKERHAND_HAS_LINUX_CAN)
  if (sock_ < 0) {
    return;
  }
  if (payload_len > 7) {
    payload_len = 7;
  }
  struct can_frame frame {};
  frame.can_id = static_cast<std::uint32_t>(side_);
  frame.can_dlc = static_cast<std::uint8_t>(1 + payload_len);
  frame.data[0] = cmd;
  if (payload_len > 0 && payload != nullptr) {
    std::memcpy(frame.data + 1, payload, payload_len);
  }
  ssize_t n = ::write(sock_, &frame, sizeof(frame));
  (void)n;
#endif
}

void LinkerHandO6Can::recv_loop() {
#if defined(LINKERHAND_HAS_LINUX_CAN)
  while (running_.load()) {
    struct pollfd pfd {};
    pfd.fd = sock_;
    pfd.events = POLLIN;
    int pr = ::poll(&pfd, 1, 500);
    if (pr <= 0) {
      continue;
    }
    struct can_frame frame {};
    ssize_t n = ::read(sock_, &frame, sizeof(frame));
    if (n < 0) {
      continue;
    }
    if (frame.can_id != static_cast<std::uint32_t>(side_)) {
      continue;
    }
    if (frame.can_dlc == 0) {
      continue;
    }
    process_frame(frame.data, frame.can_dlc);
  }
#endif
}

void LinkerHandO6Can::process_frame(const std::uint8_t* data, std::uint8_t len) {
  if (len < 1) {
    return;
  }
  last_rx_steady_ms_.store(steady_ms_now(), std::memory_order_relaxed);
  const std::uint8_t frame_type = data[0];
  const std::uint8_t* payload = data + 1;
  const std::uint8_t plen = static_cast<std::uint8_t>(len - 1);

  std::lock_guard<std::mutex> lk(mu_);

  if (frame_type == 0x01 && plen >= 6) {
    for (int i = 0; i < 6; ++i) {
      x01_[static_cast<std::size_t>(i)] = payload[i];
    }
  } else if (frame_type == 0x20 && plen >= 6) {
    for (int i = 0; i < 6; ++i) {
      normal_force_[static_cast<std::size_t>(i)] = static_cast<float>(payload[i]);
    }
  } else if (frame_type == 0x21 && plen >= 6) {
    for (int i = 0; i < 6; ++i) {
      tangential_force_[static_cast<std::size_t>(i)] = static_cast<float>(payload[i]);
    }
  } else if (frame_type == 0x22 && plen >= 6) {
    for (int i = 0; i < 6; ++i) {
      tangential_force_dir_[static_cast<std::size_t>(i)] = static_cast<float>(payload[i]);
    }
  } else if (frame_type == 0x23 && plen >= 6) {
    for (int i = 0; i < 6; ++i) {
      approach_inc_[static_cast<std::size_t>(i)] = static_cast<float>(payload[i]);
    }
  } else if (frame_type == 0x33 && plen >= 6) {
    // temperature — reserved if needed
  } else if (frame_type == 0x35 && plen >= 6) {
    for (int i = 0; i < 6; ++i) {
      motor_fault_[static_cast<std::size_t>(i)] = payload[i];
    }
  } else if (frame_type == 0x36 && plen >= 6) {
    // current
  } else if (frame_type == 0x64 || frame_type == 0xC2) {
    //version_.emplace(payload, payload + plen);
  } else if (frame_type == 0xC0 && plen > 0) {
    const std::uint8_t key = payload[0];
    if (key <= 3U && plen > 1) {
      serial_parts_.insert(serial_parts_.end(), payload + 1, payload + plen);
    } else {
      serial_parts_.insert(serial_parts_.end(), 6, static_cast<std::uint8_t>(255));
    }
  } else if (frame_type >= 0xb1 && frame_type <= 0xb5 && plen > 0) {
    auto* target = &thumb_matrix_;
    if (frame_type == 0xb2) {
      target = &index_matrix_;
    } else if (frame_type == 0xb3) {
      target = &middle_matrix_;
    } else if (frame_type == 0xb4) {
      target = &ring_matrix_;
    } else if (frame_type == 0xb5) {
      target = &little_matrix_;
    }
    if (plen == 2) {
      (void)payload;
    } else if (plen >= 5) {
      int row = matrix_row_from_flag(payload[0]);
      if (row >= 0 && row < static_cast<int>(kMatrixRows)) {
        for (int c = 0; c < 4; ++c) {
          (*target)[static_cast<std::size_t>(row)][static_cast<std::size_t>(c)] =
              static_cast<std::int16_t>(payload[static_cast<std::size_t>(1 + c)]);
        }
      }
    }
  }
}

void LinkerHandO6Can::set_joint_positions(const std::array<std::uint8_t, 6>& angles) {
  send_frame(0x01, angles.data(), 6);
  sleep_ms(3);
}

void LinkerHandO6Can::set_torque(const std::array<std::uint8_t, 6>& torque) {
  send_frame(0x02, torque.data(), 6);
}

void LinkerHandO6Can::set_speed(const std::array<std::uint8_t, 6>& speed) {
  for (int k = 0; k < 2; ++k) {
    std::this_thread::sleep_for(std::chrono::microseconds(1000));
    send_frame(0x05, speed.data(), 6);
  }
}

void LinkerHandO6Can::request_normal_force() {
  send_frame(0x20, nullptr, 0);
  sleep_ms(10);
}

void LinkerHandO6Can::request_tangential_force() {
  send_frame(0x21, nullptr, 0);
  sleep_ms(10);
}

void LinkerHandO6Can::request_tangential_force_dir() {
  send_frame(0x22, nullptr, 0);
  sleep_ms(10);
}

void LinkerHandO6Can::request_approach_inc() {
  send_frame(0x23, nullptr, 0);
  sleep_ms(10);
}

void LinkerHandO6Can::request_motor_temperature() {
  send_frame(0x33, nullptr, 0);
}

void LinkerHandO6Can::request_motor_fault_code() {
  send_frame(0x35, nullptr, 0);
}

void LinkerHandO6Can::request_current() {
  send_frame(0x36, nullptr, 0);
  sleep_ms(5);
}

void LinkerHandO6Can::request_positions() {
  send_frame(0x01, nullptr, 0);
  sleep_ms(5);
}

void LinkerHandO6Can::request_version() {
  send_frame(0x64, nullptr, 0);
  sleep_ms(100);
  bool need_alt = false;
  {
    std::lock_guard<std::mutex> lk(mu_);
    need_alt = false;//!version_.has_value();
  }
  if (need_alt) {
    send_frame(0xC2, nullptr, 0);
    sleep_ms(100);
  }
}

void LinkerHandO6Can::request_serial_number() {
  send_frame(0xC0, nullptr, 0);
  sleep_ms(5);
}

bool LinkerHandO6Can::is_online(int timeout_ms) const {
  const std::int64_t last_ms = last_rx_steady_ms_.load(std::memory_order_relaxed);
  if (last_ms <= 0) {
    return false;
  }
  return (steady_ms_now() - last_ms) <= static_cast<std::int64_t>(timeout_ms);
}

std::array<std::uint8_t, 6> LinkerHandO6Can::positions() const {
  std::lock_guard<std::mutex> lk(mu_);
  return x01_;
}

std::array<std::uint8_t, 6> LinkerHandO6Can::motor_fault_codes() const {
  std::lock_guard<std::mutex> lk(mu_);
  return motor_fault_;
}

std::array<float, 6> LinkerHandO6Can::normal_force() const {
  std::lock_guard<std::mutex> lk(mu_);
  return normal_force_;
}

std::array<float, 6> LinkerHandO6Can::tangential_force() const {
  std::lock_guard<std::mutex> lk(mu_);
  return tangential_force_;
}

std::vector<std::uint8_t> LinkerHandO6Can::firmware_version() const {
  std::lock_guard<std::mutex> lk(mu_);
  return version_;
}

std::string LinkerHandO6Can::serial_number_string() const {
  std::lock_guard<std::mutex> lk(mu_);
  if (serial_parts_.empty()) {
    return std::string("-1");//nullopt;
  }
  std::string out;
  for (unsigned char b : serial_parts_) {
    if (b <= 127 && std::isprint(static_cast<int>(b)) != 0) {
      out.push_back(static_cast<char>(b));
    }
  }
  if (out.empty()) {
    return std::string("-1");
  }
  return out;
}

}  // namespace linker_hand
