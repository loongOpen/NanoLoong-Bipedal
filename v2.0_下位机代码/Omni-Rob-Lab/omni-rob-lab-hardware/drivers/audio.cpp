#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <string>
#include <sys/time.h>
#include "base_struct.h"
#include "spi_node.h"
#include "global_config.h"

#ifdef _WIN32
#include <windows.h>
#else
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <iconv.h>
#endif

#define FRAME_HEAD 0xFD
#define COMMAND_BYTE 0x01
#define ENCODING_GBK 0x01

#ifdef _WIN32
#define SERIAL_PORT "COM5"
#else
#define SERIAL_PORT "/dev/ttyUSB_Audio"
#endif

// ========== UTF-8 to GBK conversion ==========
size_t encode_gbk(const char* utf8_str, unsigned char* out_buf, size_t out_buf_size) {
#ifdef _WIN32
    int wlen = MultiByteToWideChar(CP_UTF8, 0, utf8_str, -1, NULL, 0);
    if (wlen == 0) return 0;

    wchar_t* wbuf = (wchar_t*)malloc(wlen * sizeof(wchar_t));
    if (!wbuf) return 0;

    MultiByteToWideChar(CP_UTF8, 0, utf8_str, -1, wbuf, wlen);

    int gbk_len = WideCharToMultiByte(936, 0, wbuf, -1, NULL, 0, NULL, NULL);
    if (gbk_len == 0) {
        free(wbuf);
        return 0;
    }

    if (gbk_len > out_buf_size) gbk_len = out_buf_size;
    WideCharToMultiByte(936, 0, wbuf, -1, (char*)out_buf, gbk_len, NULL, NULL);

    free(wbuf);
    return strlen((char*)out_buf);
#else
    iconv_t cd = iconv_open("GBK//IGNORE", "UTF-8");
    if (cd == (iconv_t)-1) {
        perror("iconv_open failed");
        return 0;
    }

    size_t inlen = strlen(utf8_str);
    char* inbuf = (char*)utf8_str;
    char* out_ptr = (char*)out_buf;
    size_t outlen = out_buf_size;

    if (iconv(cd, &inbuf, &inlen, &out_ptr, &outlen) == (size_t)-1) {
        perror("iconv conversion failed");
        iconv_close(cd);
        return 0;
    }

    size_t written = out_buf_size - outlen;
    iconv_close(cd);
    return written;
#endif
}

// ========== Open serial port ==========
#ifdef _WIN32
HANDLE open_serial(const char* port) {
    HANDLE hSerial = CreateFileA(port, GENERIC_READ | GENERIC_WRITE, 0, NULL,
                                 OPEN_EXISTING, 0, NULL);
    if (hSerial == INVALID_HANDLE_VALUE) {
        fprintf(stderr, "Failed to open serial port\n");
        return INVALID_HANDLE_VALUE;
    }

    DCB dcbSerialParams = {0};
    dcbSerialParams.DCBlength = sizeof(dcbSerialParams);
    GetCommState(hSerial, &dcbSerialParams);
    dcbSerialParams.BaudRate = CBR_115200;
    dcbSerialParams.ByteSize = 8;
    dcbSerialParams.StopBits = ONESTOPBIT;
    dcbSerialParams.Parity = NOPARITY;
    SetCommState(hSerial, &dcbSerialParams);

    COMMTIMEOUTS timeouts = {0};
    timeouts.ReadIntervalTimeout = 50;
    timeouts.ReadTotalTimeoutConstant = 50;
    timeouts.WriteTotalTimeoutConstant = 50;
    SetCommTimeouts(hSerial, &timeouts);

    return hSerial;
}
#else
int open_serial(const char* port) {
    int fd = open(port, O_RDWR | O_NOCTTY | O_SYNC);
    if (fd < 0) {
        perror("Failed to open serial port");
        return -1;
    }

    struct termios tty;
    tcgetattr(fd, &tty);
    cfsetospeed(&tty, B115200);
    cfsetispeed(&tty, B115200);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;

    tcsetattr(fd, TCSANOW, &tty);
    return fd;
}
#endif

// ========== Send text ==========
void send_custom_text(const char* text) {
    unsigned char encoded_data[512];
    size_t data_len = encode_gbk(text, encoded_data, sizeof(encoded_data));

    if (data_len == 0) {
        printf("Encoding failed.\n");
        return;
    }

    uint16_t total_data_len = (uint16_t)(data_len + 2);
    unsigned char frame[1024];
    size_t idx = 0;

    frame[idx++] = FRAME_HEAD;
    frame[idx++] = (total_data_len >> 8) & 0xFF;
    frame[idx++] = total_data_len & 0xFF;
    frame[idx++] = COMMAND_BYTE;
    frame[idx++] = ENCODING_GBK;
    memcpy(frame + idx, encoded_data, data_len);
    idx += data_len;

#ifdef _WIN32
    HANDLE serial = open_serial(SERIAL_PORT);
    if (serial == INVALID_HANDLE_VALUE) return;

    DWORD bytes_written;
    WriteFile(serial, frame, idx, &bytes_written, NULL);
    printf("Sent command: ");
    for (size_t i = 0; i < idx; i++) printf("%02X ", frame[i]);
    printf("\n");

    Sleep(10);

    unsigned char response[256];//    usleep(500000); // 500ms

    //    unsigned char response[256];
    //    int n = read(serial, response, sizeof(response));
    //    if (n > 0) {
    //        printf("Received response: ");
    //        for (int i = 0; i < n; i++) printf("%02X ", response[i]);
    //        printf("\n");
    //    }

    //    close(serial);
    DWORD bytes_read;
    if (ReadFile(serial, response, sizeof(response), &bytes_read, NULL) && bytes_read > 0) {
        printf("Received response: ");
        for (DWORD i = 0; i < bytes_read; i++) printf("%02X ", response[i]);
        printf("\n");
    }

    CloseHandle(serial);
#else
    int serial = open_serial(SERIAL_PORT);
    if (serial < 0) return;

    write(serial, frame, idx);
    printf("Sent command: ");
    for (size_t i = 0; i < idx; i++) printf("%02X ", frame[i]);
    printf("\n");

    close(serial);
#endif
}

int test_audio() {
    send_custom_text("你好，世界！");
    return 0;
}


void *Thread_Audio(void *) //Audio Thread
{
    int get_ip = 0;
    int cnt_temp[4]={0};
    int cnt_temp_reg[4]={0};
    int audio_lsm=0;
    int robot_id=0;
    std::string all;
    static char audio_tag_prev[2] = {1, 1};
    static struct timeval last_vr_voice = {0}, last_chassis_voice = {0};
    static struct timeval audio_start_time = {0};
    static struct timeval remote_ip_announce_time = {0};
    static struct timeval missing_state_since = {0};
    static std::string missing_state_timing_key = "";
    static int missing_state_reported = 0;
    static int remote_ip_announced = 0;
    static int battery_initial_announced = 0;
    static int last_battery_multiple_announced = -1;
    static int last_mode3 = -1; // audio_tag_rx[3]: 0正常模式/1归纳模式
    static int last_mode4 = -1; // audio_tag_rx[4]: 0VR模式/1自主模式
    gettimeofday(&audio_start_time, NULL);
    while (1)
    {
        struct timeval now;
        gettimeofday(&now, NULL);
        double vr_elapsed = (last_vr_voice.tv_sec == 0 && last_vr_voice.tv_usec == 0)
                                ? 1e9
                                : (now.tv_sec - last_vr_voice.tv_sec) + (now.tv_usec - last_vr_voice.tv_usec) / 1e6;
        double chassis_elapsed = (last_chassis_voice.tv_sec == 0 && last_chassis_voice.tv_usec == 0)
                                     ? 1e9
                                     : (now.tv_sec - last_chassis_voice.tv_sec) + (now.tv_usec - last_chassis_voice.tv_usec) / 1e6;
        int allow_vr_voice = (vr_elapsed >= 30.0);
        int allow_chassis_voice = (chassis_elapsed >= 30.0);
        auto append_missing_detail = [&](std::string &dst, const std::string &group_name, int can_idx, int start_idx, int end_idx, int total_cnt) {
            (void)total_cnt;
            std::string miss;
            int miss_cnt = 0;
            int effective_total = 0;
            for (int i = start_idx; i <= end_idx; ++i) {
                // 约定：若臂部第8电机槽位类型是 LINK_HAND / GRIPPER_RS485，则该侧“缺少电机8”不参与语音播报
                const bool ignore_missing_motor8 =
                    (i == 7) &&
                    ((can_idx == 0 && (motor_chassis[0][7].motor.type == LINK_HAND ||
                                       motor_chassis[0][7].motor.type == GRIPPER_RS485)) ||
                     (can_idx == 1 && (motor_chassis[1][7].motor.type == LINK_HAND ||
                                       motor_chassis[1][7].motor.type == GRIPPER_RS485)));
                if (ignore_missing_motor8)
                    continue;

                effective_total++;
                if (!motor_chassis[can_idx][i].param.connect) {
                    miss_cnt++;
                    if (!miss.empty())
                        miss += "、";
                    miss += std::to_string(i + 1);
                }
            }
            if (effective_total <= 0)
                return;
            if (!miss.empty()) {
                if (!dst.empty())
                    dst += "--";
                if (miss_cnt >= effective_total)
                    dst += group_name + "电机完全丢失";
                else
                    dst += group_name + "缺少电机" + miss;
            }

        };

        auto append_hand_status_detail = [&](std::string &dst) {
            auto append_hand_fault = [&](const char* hand_name, int mem_channel) {
                std::string fault_joints;
                for (int i = 0; i < 6; ++i) {
                    if (static_cast<unsigned char>(spi_rx.err[mem_channel][i]) != 0) {
                        if (!fault_joints.empty())
                            fault_joints += "、";
                        fault_joints += std::to_string(i + 1);
                    }
                }
                if (!fault_joints.empty()) {
                    if (!dst.empty())
                        dst += "--";
                    dst += std::string(hand_name) + "关节" + fault_joints + "故障";
                }
            };

            if (motor_chassis[0][7].motor.type == LINK_HAND) {
                if (!spi_rx.connect_motor[HAND_MEM_LEFT_CHANNEL][0]) {
                    if (!dst.empty())
                        dst += "--";
                    dst += "左手未连接";
                }
                append_hand_fault("左手", HAND_MEM_LEFT_CHANNEL);
            }
#if MAX_CAN_CHANNELS >= 2
            if (motor_chassis[1][7].motor.type == LINK_HAND) {
                if (!spi_rx.connect_motor[HAND_MEM_RIGHT_CHANNEL][0]) {
                    if (!dst.empty())
                        dst += "--";
                    dst += "右手未连接";
                }
                append_hand_fault("右手", HAND_MEM_RIGHT_CHANNEL);
            }
#endif
        };
        auto build_missing_motor_text = [&]() -> std::string {
            std::string msg;
            append_missing_detail(msg, "左臂", 0, 0, 7, 8);   // CAN0: 左臂 8个
            append_missing_detail(msg, "右臂", 1, 0, 7, 8);   // CAN1: 右臂 8个
#if MAX_CAN_CHANNELS>=3
            append_missing_detail(msg, "腰部", 2, 0, 3, 4);   // CAN2: 前4个
#endif
#if MAX_CAN_CHANNELS>=4
            append_missing_detail(msg, "颈部", 3, 2, 3, 2);   // CAN3: 第3和第4个
#endif
            append_hand_status_detail(msg);
            return msg;
        };
        auto get_missing_voice_delay_us = [&](const std::string &) -> int {
            // 与主文件保持一致: 当前统一15秒
            return 15 * 1000000;
        };
        switch(audio_lsm){
            case 0:
                local_ip = getLocalIP();
                if (!local_ip.empty())
                {
                    robot_id=config_hardware["system_param"]["robot_id"].as<float>();
                    all = "我是" + std::to_string(robot_id) + "号机器人";
                    send_custom_text(all.c_str());
                    usleep(5 * 1000000);
                    send_custom_text("IP是");
                    usleep(1 * 1000000);
                    send_custom_text(local_ip.c_str());
                    usleep(5 * 1000000);


                    if (use_usb_imu>0)
                        send_custom_text("IMU外置");
                    else
                        send_custom_text("IMU内置");
                    usleep(2 * 1000000);
                    all = "--IMU类型是 " + std::to_string(use_usb_imu);
                    send_custom_text(all.c_str());
                    usleep(2 * 1000000);
                    audio_lsm++;
                }
            break;
            case 1://check motor num
            {
                for (int i = 0; i < 4; i++)
                {
                    cnt_temp[i]=0;
                }
                for (int i = 0; i < MAX_MOTOR_NUM; i++)
                {
                    if (motor_chassis[0][i].param.connect)
                        cnt_temp[0]++;
                    if (motor_chassis[1][i].param.connect)
                        cnt_temp[1]++;
#if MAX_CAN_CHANNELS>=3
                    if (motor_chassis[2][i].param.connect)
                        cnt_temp[2]++;
#endif
#if MAX_CAN_CHANNELS>=4
                    if (motor_chassis[3][i].param.connect)
                        cnt_temp[3]++;
#endif
                }
                for (int i = 0; i < 4; i++)
                {
                    cnt_temp_reg[i]=cnt_temp[i];
                }
                std::string missing_motor_text = build_missing_motor_text();
                if (!missing_motor_text.empty()) {
                    all = "--" + missing_motor_text;
                    send_custom_text(all.c_str());
                    usleep(get_missing_voice_delay_us(missing_motor_text));
                }
                audio_lsm++;
            break;
            }
            case 2://disable
            {
                for (int i = 0; i < 4; i++)
                {
                    cnt_temp[i]=0;
                }
                for (int i = 0; i < MAX_MOTOR_NUM; i++)
                {
                    if (motor_chassis[0][i].param.connect)
                        cnt_temp[0]++;
                    if (motor_chassis[1][i].param.connect)
                        cnt_temp[1]++;
#if MAX_CAN_CHANNELS>=3
                    if (motor_chassis[2][i].param.connect)
                        cnt_temp[2]++;
#endif
#if MAX_CAN_CHANNELS>=4
                    if (motor_chassis[3][i].param.connect)
                        cnt_temp[3]++;
#endif
                }

                std::string missing_motor_text_case2 = build_missing_motor_text();
                if (missing_motor_text_case2.empty()) {
                    missing_state_timing_key.clear();
                    missing_state_reported = 0;
                } else if (missing_motor_text_case2 != missing_state_timing_key) {
                    missing_state_timing_key = missing_motor_text_case2;
                    missing_state_since = now;
                    missing_state_reported = 0;
                }
                double missing_elapsed = missing_state_timing_key.empty()
                    ? 0.0
                    : (now.tv_sec - missing_state_since.tv_sec) + (now.tv_usec - missing_state_since.tv_usec) / 1e6;
                int sustained_missing_lost = (!missing_state_timing_key.empty() &&
                                              !missing_state_reported &&
                                              missing_elapsed >= 0.1);
                if (sustained_missing_lost) {
                    audio_lsm=1;
                    all = "--" + missing_motor_text_case2;
                    send_custom_text(all.c_str());
                    usleep(get_missing_voice_delay_us(missing_motor_text_case2));
                    missing_state_reported = 1;
                }

                if (spi_tx.en_motor == 1){
                    send_custom_text("--机器人使能");
                    audio_lsm=3;
                    usleep(2 * 1000000);
                }

                if (audio_tag_prev[0] == 0 && audio_tag_rx[0] == 1) {
                    if (allow_vr_voice) {
                        send_custom_text("--VR已连接");
                        usleep(3 * 1000000);
                        last_vr_voice = now;
                    }
                }
                if (audio_tag_prev[1] == 0 && audio_tag_rx[1] == 1) {
                    if (allow_chassis_voice) {
                        send_custom_text("--底盘已连接");
                        usleep(3 * 1000000);
                        last_chassis_voice = now;
                    }
                }
                if (audio_tag_rx[0] == 0) {
                    if (allow_vr_voice) {
                        send_custom_text("--VR未连接");
                        usleep(3 * 1000000);
                        last_vr_voice = now;
                    }
                }
                if (audio_tag_rx[1] == 0) {
                    if (allow_chassis_voice) {
                        send_custom_text("--底盘未连接");
                        usleep(3 * 1000000);
                        last_chassis_voice = now;
                    }
                }
            break;
            }

            case 3://enable 
            {
                for (int i = 0; i < 4; i++)
                {
                    cnt_temp[i]=0;
                }
                for (int i = 0; i < MAX_MOTOR_NUM; i++)
                {
                    if (motor_chassis[0][i].param.connect)
                        cnt_temp[0]++;
                    if (motor_chassis[1][i].param.connect)
                        cnt_temp[1]++;
#if MAX_CAN_CHANNELS>=3
                    if (motor_chassis[2][i].param.connect)
                        cnt_temp[2]++;
#endif
#if MAX_CAN_CHANNELS>=4
                    if (motor_chassis[3][i].param.connect)
                        cnt_temp[3]++;
#endif
                }

                std::string missing_motor_text_case3 = build_missing_motor_text();
                if (missing_motor_text_case3.empty()) {
                    missing_state_timing_key.clear();
                    missing_state_reported = 0;
                } else if (missing_motor_text_case3 != missing_state_timing_key) {
                    missing_state_timing_key = missing_motor_text_case3;
                    missing_state_since = now;
                    missing_state_reported = 0;
                }
                double missing_elapsed = missing_state_timing_key.empty()
                    ? 0.0
                    : (now.tv_sec - missing_state_since.tv_sec) + (now.tv_usec - missing_state_since.tv_usec) / 1e6;
                int sustained_missing_lost = (!missing_state_timing_key.empty() &&
                                              !missing_state_reported &&
                                              missing_elapsed >= 0.1);
                if (sustained_missing_lost) {
                    audio_lsm=1;
                    all = "--" + missing_motor_text_case3;
                    send_custom_text(all.c_str());
                    usleep(get_missing_voice_delay_us(missing_motor_text_case3));
                    missing_state_reported = 1;
                }

                if ( spi_tx.en_motor == 0){
                    send_custom_text("--机器人断电");
                    audio_lsm=2;
                    usleep(2 * 1000000);
                }

                if (audio_tag_prev[0] == 0 && audio_tag_rx[0] == 1) {
                    if (allow_vr_voice) {
                        send_custom_text("--VR已连接");
                        usleep(3 * 1000000);
                        last_vr_voice = now;
                    }
                }
                if (audio_tag_prev[1] == 0 && audio_tag_rx[1] == 1) {
                    if (allow_chassis_voice) {
                        send_custom_text("--底盘已连接");
                        usleep(3 * 1000000);
                        last_chassis_voice = now;
                    }
                }
                if (audio_tag_rx[0] == 0) {
                    if (allow_vr_voice) {
                        send_custom_text("--VR未连接");
                        usleep(3 * 1000000);
                        last_vr_voice = now;
                    }
                }
                if (audio_tag_rx[1] == 0) {
                    if (allow_chassis_voice) {
                        send_custom_text("--底盘未连接");
                        usleep(3 * 1000000);
                        last_chassis_voice = now;
                    }
                }
            break;
            }

        }
        if (!remote_ip_announced && local_ip_rx[0] != '\0') {
            double startup_elapsed = (now.tv_sec - audio_start_time.tv_sec)
                                   + (now.tv_usec - audio_start_time.tv_usec) / 1e6;
            if (startup_elapsed >= 20.0) {
                send_custom_text("--外部IP是");
                usleep(2 * 1000000);
                send_custom_text(local_ip_rx);
                usleep(3 * 1000000);
                remote_ip_announced = 1;
                remote_ip_announce_time = now;
            }
        }

        // 电量播报:
        // 1) 外部IP播报完成后延迟3秒首播一次
        // 2) 之后仅在电量进入新的10%档位时播报
        int battery_percent = (unsigned char)audio_tag_rx[2];
        if (battery_percent >= 0 && battery_percent <= 100 && remote_ip_announced) {
            double after_ip_elapsed = (now.tv_sec - remote_ip_announce_time.tv_sec)
                                    + (now.tv_usec - remote_ip_announce_time.tv_usec) / 1e6;
            if (!battery_initial_announced && after_ip_elapsed >= 3.0) {
                all = "--当前电量是百分之" + std::to_string(battery_percent);
                send_custom_text(all.c_str());
                usleep(2 * 1000000);
                battery_initial_announced = 1;
                if (battery_percent % 10 == 0)
                    last_battery_multiple_announced = battery_percent;
            } else if (battery_initial_announced &&
                       battery_percent % 10 == 0 &&
                       battery_percent != last_battery_multiple_announced) {
                all = "--当前电量是百分之" + std::to_string(battery_percent);
                send_custom_text(all.c_str());
                usleep(2 * 1000000);
                last_battery_multiple_announced = battery_percent;
            }
        }

        // 模式播报:
        // 1) 首次检测到有效模式值(0/1)时播报一次
        // 2) 后续模式切换时立即播报一次
        int mode3 = (unsigned char)audio_tag_rx[3];
        if (mode3 == 0 || mode3 == 1) {
            if (last_mode3 == -1 || mode3 != last_mode3) {
                all = (mode3 == 0) ? "--正常模式" : "--归纳模式";
                send_custom_text(all.c_str());
                usleep(2 * 1000000);
            }
            last_mode3 = mode3;
        }

        int mode4 = (unsigned char)audio_tag_rx[4];
        if (mode4 == 0 || mode4 == 1) {
            if (last_mode4 == -1 || mode4 != last_mode4) {
                all = (mode4 == 0) ? "--摇操模式" : "--自主模式";
                send_custom_text(all.c_str());
                usleep(2 * 1000000);
            }
            last_mode4 = mode4;
        }
        audio_tag_prev[0] = audio_tag_rx[0];
        audio_tag_prev[1] = audio_tag_rx[1];

        usleep(1000*10);
    }
    return 0;
}
