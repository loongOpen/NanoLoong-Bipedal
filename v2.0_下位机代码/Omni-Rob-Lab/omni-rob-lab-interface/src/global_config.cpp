// global_config.cpp
#include "global_config.h"
#include <unistd.h>
#include <limits.h>

// ✅ 定义全局变量
YAML::Node config_hardware;
YAML::Node config_hardware1;
std::string hardware_yaml;

std::string getExecutablePath()
{
    char result[1024];
    ssize_t count = readlink("/proc/self/exe", result, 1024);
    if (count != -1)
    {
        result[count] = '\0';
        std::string exe_path(result);
        return exe_path.substr(0, exe_path.find_last_of("/\\"));
    }
    // fallback: 当前目录
    return ".";
}

void hardware_param_read(void)
{
    int i = 0;
    printf("--Load Hardware Yaml--\n");

    // 获取可执行文件所在目录
    std::string exec_dir = getExecutablePath();

    // 构造相对路径
    hardware_yaml = exec_dir + "/Param/param_imu.yaml";
    // 加载 YAML
    try
    {
        config_hardware = YAML::LoadFile(hardware_yaml);
        printf("Loaded YAML files from:\n %s\n", hardware_yaml.c_str());
    }
    catch (const YAML::Exception &e)
    {
        printf("Error loading YAML files: %s\n", e.what());
        exit(1);
    }
}
