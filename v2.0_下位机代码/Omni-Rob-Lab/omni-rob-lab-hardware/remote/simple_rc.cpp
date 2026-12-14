#include <iostream>
#include <thread>
#include <vector>
#include <atomic>
#include <csignal>
#include <cstring>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <errno.h>
#include "base_struct.h"
// 全局运行标志
std::atomic<bool> running(true);
// 串口文件描述符
int serial_fd = -1;

// 按键状态存
int keyOld = 0;

// -------------------- 数据结构 --------------------
rc_data_t simple_rc;
// -------------------- CRC16 --------------------
uint16_t crc16_ccitt(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; ++i)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; j++)
        {
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
        }
    }
    return crc;
}

// -------------------- 串口初始化 --------------------
bool initSerial(const char* dev, speed_t baudrate)
{
    serial_fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (serial_fd < 0)
    {
        std::cerr << "Failed to open serial port: " << strerror(errno) << std::endl;
        return false;
    }

    struct termios tty;
    memset(&tty, 0, sizeof(tty));
    if (tcgetattr(serial_fd, &tty) != 0)
    {
        std::cerr << "tcgetattr error: " << strerror(errno) << std::endl;
        close(serial_fd);
        serial_fd = -1;
        return false;
    }

    // 设置波特率
    cfsetospeed(&tty, baudrate);
    cfsetispeed(&tty, baudrate);

    // 8N1配置
    tty.c_cflag &= ~PARENB;    // 无校验
    tty.c_cflag &= ~CSTOPB;    // 1个停止位
    tty.c_cflag &= ~CSIZE;     // 清除数据位掩码
    tty.c_cflag |= CS8;        // 8位数据位
    tty.c_cflag &= ~CRTSCTS;   // 无硬件流控
    tty.c_cflag |= CREAD | CLOCAL; // 启用接收、忽略调制解调器状态

    // 禁用规范模式、回显、信号
    tty.c_lflag &= ~ICANON;
    tty.c_lflag &= ~ECHO;
    tty.c_lflag &= ~ECHOE;
    tty.c_lflag &= ~ECHONL;
    tty.c_lflag &= ~ISIG;

    // 禁用软件流控
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_iflag &= ~(IGNBRK|BRKINT|PARMRK|ISTRIP|INLCR|IGNCR|ICRNL);

    // 原始输出
    tty.c_oflag &= ~OPOST;
    tty.c_oflag &= ~ONLCR;

    // 超时配置
    tty.c_cc[VTIME] = 1;    // 100ms超时
    tty.c_cc[VMIN] = 0;     // 最小读取字节数

    // 应用配置
    if (tcsetattr(serial_fd, TCSANOW, &tty) != 0)
    {
        std::cerr << "tcsetattr error: " << strerror(errno) << std::endl;
        close(serial_fd);
        serial_fd = -1;
        return false;
    }

    tcflush(serial_fd, TCIOFLUSH);
    return true;
}

// -------------------- 串口数据处理线程 --------------------
void *Thread_RC(void *)
{
    if (!initSerial("/dev/ttyUSB_RC", B9600))
    {
         std::cout << "No RC Serial port opened successfully." << std::endl;
    }
    std::vector<uint8_t> buffer;
    const size_t FRAME_LEN = 2 + sizeof(rc_data_t) + 2; // 帧头(2) + 数据 + CRC(2)

    while (running)
    {
        uint8_t byte;
        ssize_t n = read(serial_fd, &byte, 1);

        if (n > 0)
        {
            buffer.push_back(byte);

            // 查找帧头 AA 55
            while (buffer.size() >= 2)
            {
                if (buffer[0] == 0xAA && buffer[1] == 0x55)
                    break;
                buffer.erase(buffer.begin());
            }

            // 帧长度足够时校验CRC
            if (buffer.size() >= FRAME_LEN)
            {
                // 提取完整帧
                std::vector<uint8_t> frame(buffer.begin(), buffer.begin() + FRAME_LEN);

                // 计算CRC
                uint16_t crc_calc = crc16_ccitt(frame.data() + 2, sizeof(rc_data_t));
                uint16_t crc_recv = (frame[FRAME_LEN - 2] << 8) | frame[FRAME_LEN - 1];

                if (crc_calc == crc_recv)
                {
                    rc_data_t rc{};
                    memcpy(&rc, frame.data() + 2, sizeof(rc));
                    memcpy(&simple_rc, frame.data() + 2, sizeof(simple_rc));
                }
                // 移除已处理的帧数据
                buffer.erase(buffer.begin(), buffer.begin() + FRAME_LEN);
            }
        }
        else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
        {
            std::cerr << "Serial read error: " << strerror(errno) << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        // 降低CPU占用
        std::this_thread::sleep_for(std::chrono::microseconds(20));
    }
}

// -------------------- 信号处理 --------------------
void handleSignal(int sig)
{
    if (sig == SIGINT)
    {
        std::cout << "\nCaught Ctrl+C, exiting safely..." << std::endl;
        running = false;
    }
}

// -------------------- 资源清理 --------------------
void cleanup()
{
    if (serial_fd >= 0)
    {
        close(serial_fd);
        serial_fd = -1;
    }
    std::cout << "All resources closed." << std::endl;
}

