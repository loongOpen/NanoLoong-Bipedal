// global_config.cpp
#include "global_config.h"
#include <unistd.h>
#include <limits.h>
#include <cstdio>
#include <base_struct.h>
// ✅ 定义全局变量
YAML::Node config_hardware;
YAML::Node config_hardware1;
YAML::Node config_motors;
std::string hardware_yaml;

gripper_rs485_config_t gripper_rs485_cfg = {};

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


void motors_param_read(void)
{
    int i = 0;

    std::string yaml;
    printf("--Load Motors Yaml--\n");

    // 获取可执行文件所在目录
    std::string exec_dir = getExecutablePath();

    // 构造相对路径
    yaml = exec_dir + "/Param/param_motors.yaml";
    // 加载 YAML
    try
    {
        printf("Motor-Type:"
               "AK80_6=%d AK80_9=%d AK10_9=%d AK80_8=%d "
               "DM_3508=%d DM_J4310=%d DM_J4340=%d DM_6006=%d DM_6248P=%d DM_8006=%d "
               "EC_10020_12=%d EC_10020_24=%d EC_6408=%d EC_8112=%d EC_8116=%d "
               "LZ_RS00=%d LZ_RS01=%d LZ_RS02=%d LZ_RS06=%d LZ_EL05=%d "
               "WEITAI=%d AGICAP=%d GRIPPER_RS485=%d LINK_HAND=%d\n",
               AK80_6, AK80_9, AK10_9, AK80_8,
               DM_3508, DM_J4310, DM_J4340, DM_6006, DM_6248P, DM_8006,
               EC_10020_12, EC_10020_24, EC_6408, EC_8112, EC_8116,
               LZ_RS00, LZ_RS01, LZ_RS02, LZ_RS06, LZ_EL05,
               WEITAI, AGICAP, GRIPPER_RS485, LINK_HAND);

        config_motors = YAML::LoadFile(yaml);
        fast_motor_cal=config_motors["system"]["fast_reset"].as<float>();
        printf("[fast_motor_cal=%d]Loaded YAML files from:\n %s\n", fast_motor_cal, yaml.c_str());
        for(int i=0;i<MAX_MOTOR_NUM;i++){
            motor_chassis[0][i].motor.type=config_motors["can0"]["motor_types"][i].as<float>();
            motor_chassis[0][i].param.q_flag=config_motors["can0"]["motor_qflag"][i].as<float>();
            motor_chassis[0][i].max_t=config_motors["can0"]["motor_mTau"][i].as<float>();
            if (config_motors["can0"]["motor_q_off"][i])
                motor_chassis[0][i].q_now_off=config_motors["can0"]["motor_q_off"][i].as<float>();
            if(fast_motor_cal)
                motor_chassis[0][i].cal_div=config_motors["can0"]["motor_cal"][i].as<float>();
            motor_chassis[0][i].param.control_mode=config_motors["can0"]["motor_mode"][i].as<float>();
            printf("can0:motor[%d]_type=%d reset=%d\n",i,motor_chassis[0][i].motor.type,motor_chassis[0][i].cal_div);
        }
#if MAX_CAN_CHANNELS>=2
        for(int i=0;i<MAX_MOTOR_NUM;i++){
            motor_chassis[1][i].motor.type=config_motors["can1"]["motor_types"][i].as<float>();
            motor_chassis[1][i].param.q_flag=config_motors["can1"]["motor_qflag"][i].as<float>();
            motor_chassis[1][i].max_t=config_motors["can1"]["motor_mTau"][i].as<float>();
            if (config_motors["can1"]["motor_q_off"][i])
                motor_chassis[1][i].q_now_off=config_motors["can1"]["motor_q_off"][i].as<float>();
            if(fast_motor_cal)
                motor_chassis[1][i].cal_div=config_motors["can1"]["motor_cal"][i].as<float>();
            motor_chassis[1][i].param.control_mode=config_motors["can1"]["motor_mode"][i].as<float>();
            printf("can1:motor[%d]_type=%d reset=%d\n",i,motor_chassis[1][i].motor.type,motor_chassis[1][i].cal_div);
        }
#endif
#if MAX_CAN_CHANNELS>=3
        for(int i=0;i<MAX_MOTOR_NUM;i++){
            motor_chassis[2][i].motor.type=config_motors["can2"]["motor_types"][i].as<float>();
            motor_chassis[2][i].param.q_flag=config_motors["can2"]["motor_qflag"][i].as<float>();
            motor_chassis[2][i].max_t=config_motors["can2"]["motor_mTau"][i].as<float>();
            if (config_motors["can2"]["motor_q_off"][i])
                motor_chassis[2][i].q_now_off=config_motors["can2"]["motor_q_off"][i].as<float>();
            if(fast_motor_cal)
                motor_chassis[2][i].cal_div=config_motors["can2"]["motor_cal"][i].as<float>();
            motor_chassis[2][i].param.control_mode=config_motors["can2"]["motor_mode"][i].as<float>();
            printf("can2:motor[%d]_type=%d reset=%d\n",i,motor_chassis[2][i].motor.type,motor_chassis[2][i].cal_div);
        }
#endif
#if MAX_CAN_CHANNELS>=4
        for(int i=0;i<MAX_MOTOR_NUM;i++){
            motor_chassis[3][i].motor.type=config_motors["can3"]["motor_types"][i].as<float>();
            motor_chassis[3][i].param.q_flag=config_motors["can3"]["motor_qflag"][i].as<float>();
            motor_chassis[3][i].max_t=config_motors["can3"]["motor_mTau"][i].as<float>();
            if (config_motors["can3"]["motor_q_off"][i])
                motor_chassis[3][i].q_now_off=config_motors["can3"]["motor_q_off"][i].as<float>();
            if(fast_motor_cal)
                motor_chassis[3][i].cal_div=config_motors["can3"]["motor_cal"][i].as<float>();
            motor_chassis[3][i].param.control_mode=config_motors["can3"]["motor_mode"][i].as<float>();
            printf("can3:motor[%d]_type=%d reset=%d\n",i,motor_chassis[3][i].motor.type,motor_chassis[3][i].cal_div);
        }
#endif
        gripper_rs485_param_read();
    }
    catch (const YAML::Exception &e)
    {
        printf("Error loading YAML files: %s\n", e.what());
        exit(1);
    }
}

void gripper_rs485_param_read(void)
{
    gripper_rs485_cfg.baudrate = 115200;
    gripper_rs485_cfg.timeout_ms = 200;
    gripper_rs485_cfg.left_address = 0x01;
    gripper_rs485_cfg.right_address = 0x02;
    gripper_rs485_cfg.search_speed_mm_s = 50.0f;
    gripper_rs485_cfg.max_speed_mm_s = 170.0f;
    gripper_rs485_cfg.max_current_amp = 0.6f;
    std::snprintf(gripper_rs485_cfg.port, sizeof(gripper_rs485_cfg.port), "%s", "/dev/ttyACM0");

    if (!gripper_rs485_any_enabled())
        return;

    if (!config_motors["gripper_rs485"])
    {
        printf("gripper_rs485: ch0/ch1[7]=21 但未找到 gripper_rs485 配置段，使用默认串口 %s\n",
               gripper_rs485_cfg.port);
        return;
    }

    try
    {
        const YAML::Node node = config_motors["gripper_rs485"];
        if (node["port"])
            std::snprintf(gripper_rs485_cfg.port, sizeof(gripper_rs485_cfg.port), "%s",
                          node["port"].as<std::string>().c_str());
        if (node["baudrate"])
            gripper_rs485_cfg.baudrate = node["baudrate"].as<int>();
        if (node["timeout_ms"])
            gripper_rs485_cfg.timeout_ms = node["timeout_ms"].as<int>();
        if (node["left_address"])
            gripper_rs485_cfg.left_address = static_cast<uint8_t>(node["left_address"].as<int>());
        if (node["right_address"])
            gripper_rs485_cfg.right_address = static_cast<uint8_t>(node["right_address"].as<int>());
        if (node["search_speed_mm_s"])
            gripper_rs485_cfg.search_speed_mm_s = node["search_speed_mm_s"].as<float>();
        if (node["max_speed_mm_s"])
            gripper_rs485_cfg.max_speed_mm_s = node["max_speed_mm_s"].as<float>();
        if (node["max_current_amp"])
            gripper_rs485_cfg.max_current_amp = node["max_current_amp"].as<float>();

        printf("gripper_rs485: port=%s baud=%d left=0x%02X right=0x%02X max_current=%.2fA\n",
               gripper_rs485_cfg.port,
               gripper_rs485_cfg.baudrate,
               gripper_rs485_cfg.left_address,
               gripper_rs485_cfg.right_address,
               gripper_rs485_cfg.max_current_amp);
    }
    catch (const YAML::Exception &e)
    {
        printf("gripper_rs485 yaml parse error: %s (use defaults)\n", e.what());
    }
}
