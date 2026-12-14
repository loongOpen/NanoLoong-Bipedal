#include "linker_hand_o6_can.hpp"
#include <base_struct.h>
#include "spi_node.h"
#include <unistd.h>
#include <array>
#include <memory>
#include <chrono>
#include <ctime>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

namespace {

std::string ts_millis() {
  using clock = std::chrono::system_clock;
  const auto t = clock::now();
  const auto tt = clock::to_time_t(t);
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(t.time_since_epoch()) % 1000;
  std::ostringstream o;
  o << std::put_time(std::localtime(&tt), "%H:%M:%S") << '.' << std::setfill('0') << std::setw(3)
    << ms.count();
  return o.str();
}

void print_arr(const char* label, const std::array<std::uint8_t, 6>& a) {
  std::cout << label << "=[";
  for (std::size_t i = 0; i < 6; ++i) {
    if (i) {
      std::cout << ',';
    }
    std::cout << static_cast<unsigned>(a[i]);
  }
  std::cout << ']';
}

constexpr const char* kHandJointName[6] = {
    "thumb_pitch", "thumb_yaw", "index", "middle", "ring", "little",
};

void print_hand_fault_if_changed(int hand_sel,
                                 const std::array<std::uint8_t, 6>& faults,
                                 std::array<std::uint8_t, 6>& last_faults) {
  bool changed = false;
  for (std::size_t i = 0; i < 6; ++i) {
    if (faults[i] != last_faults[i]) {
      changed = true;
      break;
    }
  }
  if (!changed) {
    return;
  }

  const char side = (hand_sel == 0) ? 'L' : 'R';
  std::cout << '[' << ts_millis() << "] HAND_FAULT " << side << " codes=[";
  for (std::size_t i = 0; i < 6; ++i) {
    if (i) {
      std::cout << ',';
    }
    std::cout << static_cast<unsigned>(faults[i]);
  }
  std::cout << ']';
  for (std::size_t i = 0; i < 6; ++i) {
    if (faults[i] != 0) {
      std::cout << ' ' << kHandJointName[i] << '=' << static_cast<unsigned>(faults[i]);
    }
  }
  std::cout << '\n';
  last_faults = faults;
}

/// 打印左右手「期望关节」与「反馈关节」；内部按 Python get_state 语义轮询 0x01 后再读 positions()
void print_expected_vs_actual(linker_hand::LinkerHandO6Can& left,
                                linker_hand::LinkerHandO6Can& right,
                                const std::array<std::uint8_t, 6>& exp_l,
                                const std::array<std::uint8_t, 6>& exp_r) {
  left.request_positions();
  right.request_positions();
  std::this_thread::sleep_for(std::chrono::milliseconds(8));
  const auto act_l = left.positions();
  const auto act_r = right.positions();
  const std::string t = ts_millis();
  std::cout << '[' << t << "] ";
  print_arr("exp_L", exp_l);
  std::cout << " | ";
  print_arr("act_L", act_l);
  std::cout << '\n';
  std::cout << '[' << t << "] ";
  print_arr("exp_R", exp_r);
  std::cout << " | ";
  print_arr("act_R", act_r);
  std::cout << '\n';
}

}  // namespace

int hand_update(std::string can_sel, int hand_sel, int chassis_chan, int chassis_motor) {
    const linker_hand::HandSide side =
        (hand_sel == 0) ? linker_hand::HandSide::Left : linker_hand::HandSide::Right;
    const int idx = (hand_sel == 0) ? 0 : 1;

    // 每周期都构造/析构会：① 构造函数内累计约 250ms 阻塞 ② 反复 bind/关套接字，指令几乎发不出去。
    // 左右各保留一个长寿命实例，只在首次或网口名变化时重建。
    static std::unique_ptr<linker_hand::LinkerHandO6Can> s_hand[2];
    static std::string s_iface[2];
    static bool s_speed_done[2] = {false, false};
    static std::array<std::uint8_t, 6> s_last_fault[2] = {};

    if (!s_hand[idx] || s_iface[idx] != can_sel) {
        s_hand[idx].reset();
        s_hand[idx] = std::make_unique<linker_hand::LinkerHandO6Can>(side, can_sel);
        s_iface[idx] = can_sel;
        s_speed_done[idx] = false;
        s_last_fault[idx] = {};
    }
    linker_hand::LinkerHandO6Can& hand = *s_hand[idx];

    if (!s_speed_done[idx]) {
        const std::array<std::uint8_t, 6> speed6 = {180, 180, 180, 180, 180, 180};
        hand.set_speed(speed6);
        s_speed_done[idx] = true;
    }

    const int mem_channel = (hand_sel == 0) ? HAND_MEM_LEFT_CHANNEL : HAND_MEM_RIGHT_CHANNEL;
    const bool hand_control_enabled = (spi_tx.en_motor != 0);

    std::array<std::uint8_t, 6> exp_cmd = {0, 0, 0, 0, 0, 0};
    for (int i = 0; i < 6; i++) {
        const float target = hand_control_enabled
                                 ? LIMIT(spi_tx.q_set[mem_channel][i], 0.f, 1.f)
                                 : HAND_DEFAULT_Q[i];
        exp_cmd[static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(
            target * 255.0f);
    }
    hand.set_joint_positions(exp_cmd);
    hand.request_positions();
    hand.request_motor_fault_code();
    std::this_thread::sleep_for(std::chrono::milliseconds(3));
    const auto act = hand.positions();
    const auto faults = hand.motor_fault_codes();
    const char hand_connect = hand.is_online(1000) ? 1 : 0;

    print_hand_fault_if_changed(hand_sel, faults, s_last_fault[idx]);

    for (int i = 0; i < 6; i++) {
        spi_rx.q[mem_channel][i] = hand_control_enabled
                                       ? (static_cast<float>(act[static_cast<std::size_t>(i)]) / 255.0f)
                                       : HAND_DEFAULT_Q[i];
        spi_rx.dq[mem_channel][i] = 0;
        spi_rx.tau[mem_channel][i] = 0;
        spi_rx.temp[mem_channel][i] = 0;
        spi_rx.connect_motor[mem_channel][i] = hand_connect;
        spi_rx.err[mem_channel][i] = static_cast<char>(faults[static_cast<std::size_t>(i)]);
    }
    for (int i = 6; i < HAND_DEFAULT_JOINT_NUM; i++) {
        spi_rx.q[mem_channel][i] = hand_control_enabled ? 0.f : HAND_DEFAULT_Q[i];
        spi_rx.dq[mem_channel][i] = 0;
        spi_rx.tau[mem_channel][i] = 0;
        spi_rx.temp[mem_channel][i] = 0;
        spi_rx.connect_motor[mem_channel][i] = hand_connect;
        spi_rx.err[mem_channel][i] = 0;
    }
    for (int i = HAND_DEFAULT_JOINT_NUM; i < MAX_MEM_CHANNLE; i++) {
        spi_rx.q[mem_channel][i] = 0;
        spi_rx.dq[mem_channel][i] = 0;
        spi_rx.tau[mem_channel][i] = 0;
        spi_rx.temp[mem_channel][i] = 0;
        spi_rx.connect_motor[mem_channel][i] = 0;
        spi_rx.err[mem_channel][i] = 0;
    }
    return 1;
}

void* Thread_Hand(void*)
{
    while (1)
    {
        if (motor_chassis[0][7].motor.type == LINK_HAND)
        {
            hand_update(
                HAND_MAIN_CAN_IF_LEFT,
                0,
                0,
                7);
        }

        if (motor_chassis[1][7].motor.type == LINK_HAND)
        {
            hand_update(
                HAND_MAIN_CAN_IF_RIGHT,
                1,
                1,
                7);
        }

        usleep(10000);   // 100Hz 
    }
    return nullptr;
}

