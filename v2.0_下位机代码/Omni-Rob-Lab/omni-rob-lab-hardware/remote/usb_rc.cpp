#include <fcntl.h>
#include <unistd.h>
#include <linux/input.h>
#include <iostream>
#include <cstring>
#include <errno.h>
#include <atomic>
#include <thread>
#include <dirent.h>
#include <vector>

// 设备路径将通过自动检测获取

// 全局运行标志
extern std::atomic<bool> running;

// 声明raw controller数据结构
typedef struct {
    int16_t ch[4];
    uint16_t key_state;
} raw_controller_data_t;

// 声明raw controller数据变量
raw_controller_data_t raw_controller_data;

// 手柄文件描述符
int controller_fd = -1;

// 打印指定轴的数值区间
void print_axis_info(int fd, int axis_code) {
    struct input_absinfo abs_info;
    if (ioctl(fd, EVIOCGABS(axis_code), &abs_info) < 0) {
        std::cerr << "无法获取轴 " << axis_code << " 的信息：" << strerror(errno) << std::endl;
        return;
    }
    std::cout << "轴 " << axis_code << " 数值区间：" 
              << "最小值=" << abs_info.minimum 
              << " | 最大值=" << abs_info.maximum 
              << " | 中立值=" << abs_info.flat << std::endl;
}

// 检查设备是否为手柄
bool isController(const char* devicePath) {
    int fd = open(devicePath, O_RDONLY);
    if (fd < 0) {
        return false;
    }

    // 检查是否支持按键和轴事件
    unsigned long bitmask[EV_MAX / 8 + 1];
    memset(bitmask, 0, sizeof(bitmask));
    if (ioctl(fd, EVIOCGBIT(0, sizeof(bitmask)), bitmask) < 0) {
        close(fd);
        return false;
    }

    // 检查是否支持按键事件
    bool hasKeys = (bitmask[EV_KEY / 8] & (1 << (EV_KEY % 8))) != 0;
    // 检查是否支持轴事件
    bool hasAbs = (bitmask[EV_ABS / 8] & (1 << (EV_ABS % 8))) != 0;

    close(fd);
    return hasKeys && hasAbs;
}

// 自动检测手柄设备
std::string findControllerDevice() {
    static int cnt_p;
    DIR* dir = opendir("/dev/input");
    if (!dir) {
        std::cerr << "无法打开 /dev/input 目录：" << strerror(errno) << std::endl;
        return "";
    }

    struct dirent* entry;
    std::vector<std::string> potentialDevices;

    while ((entry = readdir(dir)) != NULL) {
        if (strncmp(entry->d_name, "event", 5) == 0) {
            std::string devicePath = "/dev/input/" + std::string(entry->d_name);
            if (isController(devicePath.c_str())) {
                potentialDevices.push_back(devicePath);
            }
        }
    }

    closedir(dir);

    if (potentialDevices.empty()) {
        if(cnt_p++>1000){
            cnt_p=0;
            std::cerr << "未找到手柄设备" << std::endl;
        }
        return "";
    }

    // 返回第一个找到的手柄设备
    std::cout << "找到手柄设备：" << potentialDevices[0] << std::endl;
    return potentialDevices[0];
}

// 初始化手柄
bool initController() {
    std::string devicePath = findControllerDevice();
    if (devicePath.empty()) {
        return false;
    }

    controller_fd = open(devicePath.c_str(), O_RDONLY);
    if (controller_fd < 0) {
        std::cerr << "无法打开手柄设备：" << strerror(errno) << std::endl;
        return false;
    }

    std::cout << "=== 手柄轴数值区间 ===" << std::endl;
    // 打印常见摇杆轴的区间
    print_axis_info(controller_fd, ABS_X);   // 左摇杆水平
    print_axis_info(controller_fd, ABS_Y);   // 左摇杆垂直
    print_axis_info(controller_fd, ABS_RX);  // 右摇杆水平
    print_axis_info(controller_fd, ABS_RY);  // 右摇杆垂直
    print_axis_info(controller_fd, ABS_RZ);  // 扳机键（如有）

    return true;
}

// 手柄数据处理线程
void *Thread_USB_RC(void *) {
    while (!initController()) {
        //std::cout << "No Raw Controller opened successfully." << std::endl;
        //return NULL;
    }

    struct input_event ev;
    while (running) {
        ssize_t bytes = read(controller_fd, &ev, sizeof(ev));
        if (bytes == sizeof(ev)) {
            switch (ev.type) {
                case EV_KEY:
                    // 处理按键事件
                    if (ev.code >= BTN_A && ev.code <= BTN_TRIGGER_HAPPY4) {
                        int key_index = ev.code - BTN_A;
                        if (key_index >= 0 && key_index < 16) {
                            if (ev.value) {
                                raw_controller_data.key_state |= (1 << key_index);
                            } else {
                                raw_controller_data.key_state &= ~(1 << key_index);
                            }
                        }
                    }
                    break;
                case EV_ABS:
                    // 处理轴事件
                    std::cout << "轴事件 | 轴码：" << ev.code << " | 值：" << ev.value << std::endl;
                    switch (ev.code) {
                        case ABS_X:
                            raw_controller_data.ch[0] = ev.value -128;
                            break;
                        case ABS_Y:
                            raw_controller_data.ch[1] = ev.value -128;
                            break;
                        case ABS_Z:
                            raw_controller_data.ch[2] = ev.value -128;
                            break;
                        case ABS_RY:
                            raw_controller_data.ch[3] = ev.value ;
                            break;
                    }
                    break;
                case EV_SYN:
                    break;
                default:
                    break;
            }
        } else if (bytes < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
            std::cerr << "读取手柄事件失败：" << strerror(errno) << std::endl;
            initController();
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        }

        // 降低CPU占用
        std::this_thread::sleep_for(std::chrono::microseconds(20));
    }

    return NULL;
}

// 清理手柄资源
void cleanupRawController() {
    if (controller_fd >= 0) {
        close(controller_fd);
        controller_fd = -1;
    }
    std::cout << "Raw Controller resources closed." << std::endl;
}
