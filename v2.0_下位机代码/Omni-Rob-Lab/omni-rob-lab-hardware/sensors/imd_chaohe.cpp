#include <iostream>
#include <vector>
#include <cstring>
#include <fcntl.h>      // open
#include <unistd.h>     // close, read
#include <termios.h>    // termios
#include <cstdint>
#include <cstdio>
#include "spi_node.h"
#include "imu_cmd.h"
#include "global_config.h"
// ================== 数据结构定义 ==================

struct IMUData {
    float temperature = 0.0f;
    float pressure = 0.0f;
    float acc[3] = {0};
    float gyr[3] = {0};
    float mag[3] = {0};
    float quat[4] = {0};
    float roll = 0.0f;
    float pitch = 0.0f;
    float yaw = 0.0f;
    uint32_t timestamp = 0;

    uint8_t frame_type = 0;

    void print() const {
#if 0
        printf("Frame Type: HI%02X\n", frame_type);
        if (temperature != 0) printf("Temperature (C): %.2f\n", temperature);
        if (pressure != 0) printf("Pressure (Pa): %.3f\n", pressure);
        if (acc[0] != 0 || acc[1] != 0 || acc[2] != 0)
            printf("Acceleration (G): %.3f, %.3f, %.3f\n", acc[0], acc[1], acc[2]);
        if (gyr[0] != 0 || gyr[1] != 0 || gyr[2] != 0)
            printf("Gyroscope (deg/s): %.3f, %.3f, %.3f\n", gyr[0], gyr[1], gyr[2]);
        if (quat[0] != 0 || quat[1] != 0 || quat[2] != 0 || quat[3] != 0)
            printf("Quaternion: %.3f, %.3f, %.3f, %.3f\n", quat[0], quat[1], quat[2], quat[3]);
        if (roll != 0 || pitch != 0 || yaw != 0)
            printf("Roll/Pitch/Yaw: %.3f, %.3f, %.3f deg\n", roll, pitch, yaw);
        printf("----------------------------------------\n");
#endif
      
        imu_o.att[0]=roll;imu_o.att[1]=pitch;imu_o.att[2]=yaw;
        imu_o.gyro[0]=gyr[0];imu_o.gyro[1]=gyr[1];imu_o.gyro[2]=gyr[2];
        imu_o.acc[0]=acc[0];imu_o.acc[1]=acc[1];imu_o.acc[2]=acc[2]; 
    }
};

// ================== CRC 校验 ==================

uint16_t crc16_update(uint16_t crc, const uint8_t* data, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int j = 0; j < 8; ++j) {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x1021;
            else
                crc <<= 1;
        }
    }
    return crc & 0xFFFF;
}

// ================== 串口配置 ==================

int configureSerialPort(int fd, int baudRate) {
    if (fd < 0) return -1;

    struct termios options;
    if (tcgetattr(fd, &options) != 0) {
        perror("Error getting port attributes");
        return -1;
    }

    speed_t baudConstant = B0;
    switch (baudRate) {
        case 9600: baudConstant = B9600; break;
        case 19200: baudConstant = B19200; break;
        case 38400: baudConstant = B38400; break;
        case 57600: baudConstant = B57600; break;
        case 115200: baudConstant = B115200; break;
        case 460800: baudConstant = B460800; break;
        default:
            std::cerr << "Unsupported baud rate: " << baudRate << std::endl;
            return -1;
    }

    if (cfsetispeed(&options, baudConstant) < 0 || cfsetospeed(&options, baudConstant) < 0) {
        perror("Error setting baud rate");
        return -1;
    }

    options.c_cflag &= ~PARENB;
    options.c_cflag &= ~CSTOPB;
    options.c_cflag &= ~CSIZE;
    options.c_cflag |= CS8;
    options.c_cflag |= CLOCAL | CREAD;

    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    options.c_iflag &= ~(IXON | IXOFF | IXANY);
    options.c_oflag &= ~OPOST;

    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 10;

    if (tcsetattr(fd, TCSANOW, &options) != 0) {
        perror("Error setting port attributes");
        return -1;
    }

    tcflush(fd, TCIOFLUSH);
    return 0;
}

// ================== 串口读取函数 ==================

std::vector<uint8_t> readSerialData(int fd, size_t expectedSize, int timeoutMs) {
    std::vector<uint8_t> buffer(expectedSize);
    fd_set readfds;
    FD_ZERO(&readfds);
    FD_SET(fd, &readfds);

    timeval tv;
    tv.tv_sec = timeoutMs / 1000;
    tv.tv_usec = (timeoutMs % 1000) * 1000;

    int ret = select(fd + 1, &readfds, nullptr, nullptr, &tv);
    if (ret <= 0) return {};

    ret = read(fd, buffer.data(), expectedSize);
    if (ret < 0) return {};
    buffer.resize(ret);
    return buffer;
}

// ================== 协议解析器 ==================

class HipnucParser {
public:
    static const uint8_t CHSYNC1 = 0x5A;
    static const uint8_t CHSYNC2 = 0xA5;
    static const size_t CH_HDR_SIZE = 6;

    enum FrameType : uint8_t {
        FRAME_TAG_HI91 = 0x91,
        FRAME_TAG_HI92 = 0x92,
        FRAME_TAG_HI81 = 0x81
    };

    std::vector<IMUData> parse(const std::vector<uint8_t>& new_data) {
        buffer.insert(buffer.end(), new_data.begin(), new_data.end());
        std::vector<IMUData> results;

        while (buffer.size() >= CH_HDR_SIZE) {
            if (buffer[0] == CHSYNC1 && buffer[1] == CHSYNC2) {
                uint16_t length = *(uint16_t*)(buffer.data() + 2);
                if (buffer.size() >= CH_HDR_SIZE + length) {
                    std::vector<uint8_t> frame(buffer.begin(), buffer.begin() + CH_HDR_SIZE + length);

                    uint16_t received_crc = *(uint16_t*)(frame.data() + 4);
                    uint16_t calculated_crc = crc16_update(0, frame.data(), 4); // header
                    calculated_crc = crc16_update(calculated_crc, frame.data() + 6, length);

                    if (received_crc == calculated_crc||1) {
                        IMUData imu;
                        imu.frame_type = frame[6];
                        parseItem(imu, frame[6], frame.data() + CH_HDR_SIZE, length);
                        results.push_back(imu);
                    } else {
                        std::cerr << "CRC check failed\n";
                    }

                    buffer.erase(buffer.begin(), buffer.begin() + CH_HDR_SIZE + length);
                } else {
                    break;
                }
            } else {
                buffer.erase(buffer.begin());
            }
        }

        return results;
    }

private:
    std::vector<uint8_t> buffer;

    void parseItem(IMUData& imu, uint8_t item_type, const uint8_t* data, size_t length) {
        switch (item_type) {
            case FRAME_TAG_HI91:
                parseHi91(imu, data, length);
                break;
            case FRAME_TAG_HI92:
                parseHi92(imu, data, length);
                break;
            case FRAME_TAG_HI81:
                parseHi81(imu, data, length);
                break;
            default:
                std::cerr << "Unknown frame type: " << std::hex << (int)item_type << std::dec << "\n";
                break;
        }
    }

    void parseHi91(IMUData& imu, const uint8_t* data, size_t length) {
        memcpy(&imu.temperature, data + 3, 1);
        memcpy(&imu.pressure, data + 4, 4);
        memcpy(&imu.timestamp, data + 8, 4);
        memcpy(imu.acc, data + 12, 12);
        for (int i = 0; i < 3; ++i) {
            imu.acc[i] *= 9.80665f;  // 转换为 m/s²
        }
        memcpy(imu.gyr, data + 24, 12);
        memcpy(imu.mag, data + 36, 12);

        float roll_temp = 0.0f, pitch_temp = 0.0f;

        memcpy(&roll_temp, data + 48, 4);
        memcpy(&pitch_temp, data + 52, 4);
        imu.roll = pitch_temp;
        imu.pitch = roll_temp;
        memcpy(&imu.yaw, data + 56, 4);
        memcpy(imu.quat, data + 60, 16);
    }

    void parseHi92(IMUData& imu, const uint8_t* data, size_t length) {
        imu.temperature = (int8_t)data[3];

        imu.pressure = (int16_t)(data[6] | (data[7] << 8)) + 100000;

        imu.gyr[0] = (int16_t)(data[10] | (data[11] << 8)) * 0.001f * 57.29577951308232f;
        imu.gyr[1] = (int16_t)(data[12] | (data[13] << 8)) * 0.001f * 57.29577951308232f;
        imu.gyr[2] = (int16_t)(data[14] | (data[15] << 8)) * 0.001f * 57.29577951308232f;

        imu.acc[0] = (int16_t)(data[16] | (data[17] << 8)) * 0.0048828f / 9.80665f;
        imu.acc[1] = (int16_t)(data[18] | (data[19] << 8)) * 0.0048828f / 9.80665f;
        imu.acc[2] = (int16_t)(data[20] | (data[21] << 8)) * 0.0048828f / 9.80665f;

        imu.mag[0] = (int16_t)(data[22] | (data[23] << 8)) * 0.030517f;
        imu.mag[1] = (int16_t)(data[24] | (data[25] << 8)) * 0.030517f;
        imu.mag[2] = (int16_t)(data[26] | (data[27] << 8)) * 0.030517f;

        float roll_temp = (int32_t)(data[28] | (data[29] << 8) | (data[30] << 16) | (data[31] << 24)) * 0.001f;
        float pitch_temp = (int32_t)(data[32] | (data[33] << 8) | (data[34] << 16) | (data[35] << 24)) * 0.001f;

        imu.roll = pitch_temp;
        imu.pitch = roll_temp;     // 原来的 roll -> pitch
        imu.yaw = (int32_t)(data[36] | (data[37] << 8) | (data[38] << 16) | (data[39] << 24)) * 0.001f;

        imu.quat[0] = (int16_t)(data[40] | (data[41] << 8)) * 0.0001f;
        imu.quat[1] = (int16_t)(data[42] | (data[43] << 8)) * 0.0001f;
        imu.quat[2] = (int16_t)(data[44] | (data[45] << 8)) * 0.0001f;
        imu.quat[3] = (int16_t)(data[46] | (data[47] << 8)) * 0.0001f;
    }

    void parseHi81(IMUData& imu, const uint8_t* data, size_t length) {
        imu.frame_type = data[0];  // FRAME_TAG_HI81
        imu.temperature = (int8_t)data[3];

        float roll_temp = (int16_t)(data[42] | (data[43] << 8)) * 0.01f;
        float pitch_temp = (int16_t)(data[44] | (data[45] << 8)) * 0.01f;

        imu.roll = pitch_temp;     // 原来的 pitch -> roll
        imu.pitch = roll_temp;     // 原来的 roll -> pitch
        imu.yaw = (int16_t)(data[46] | (data[47] << 8)) * 0.01f;

        imu.quat[0] = (int16_t)(data[48] | (data[49] << 8)) * 0.0001f;
        imu.quat[1] = (int16_t)(data[50] | (data[51] << 8)) * 0.0001f;
        imu.quat[2] = (int16_t)(data[52] | (data[53] << 8)) * 0.0001f;
        imu.quat[3] = (int16_t)(data[54] | (data[55] << 8)) * 0.0001f;
    }
};
// ================== 主函数 ==================

int test_uart1() {
    //const char* portName = "/dev/ttyUSB0";  // 修改为你的设备路径
    const char* portName = "/dev/ttyUSB_IMU";  // 修改为你的设备路径
    int baudRate = 115200; // 默认波特率，可在 param_imu.yaml 的 system_param.imu_baudrate 中配置
    if (config_hardware["system_param"]["imu_baudrate"])
        baudRate = config_hardware["system_param"]["imu_baudrate"].as<int>();
    printf("CHAOHE IMU :: Opening serial port %s with baud rate %d\n", portName, baudRate);
    int serialPort = open(portName, O_RDWR | O_NOCTTY | O_SYNC);
    if (serialPort < 0) {
        perror("Failed to open serial port");
        return 1;
    }

    if (configureSerialPort(serialPort, baudRate) != 0) {
        std::cerr << "Failed to configure serial port" << std::endl;
        close(serialPort);
        return 1;
    }

    HipnucParser parser;

    while (true) {
        std::vector<uint8_t> chunk = readSerialData(serialPort, 128, 100);
        if (!chunk.empty()) {
            auto frames = parser.parse(chunk);
            for (const auto& frame : frames) {
                frame.print();
            }
        }
    }

    close(serialPort);
    return 0;
}
