#include "locomotion_header.h"
#include "base_struct.h"
#include "can.h"
#include <yaml-cpp/yaml.h>
#include <yaml-cpp/node/parse.h>
#include <iostream>

#include "global_config.h"
#include <unistd.h>
#include <limits.h>
using namespace std;

// ✅ 定义全局变量
YAML::Node config_robot;
YAML::Node config_gait;
YAML::Node config_hardware;

std::string robot_yaml;
std::string gait_yaml;
std::string imu_yaml;

std::string getExecutablePath(void)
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

void robot_param_read(void)
{
    int i = 0;
    printf("--Load Robot Yaml--\n");
    // 获取可执行文件所在目录
    std::string exec_dir = getExecutablePath();
    // 构造相对路径
    robot_yaml = exec_dir + "/Param/param_robot.yaml";
    gait_yaml = exec_dir + "/Param/param_gait.yaml";
    imu_yaml = exec_dir + "/Param/param_imu.yaml";
    // 加载 YAML
    try
    {
        config_robot = YAML::LoadFile(robot_yaml);
        config_gait = YAML::LoadFile(gait_yaml);
        printf("Loaded YAML files from:\n  %s\n  %s\n", robot_yaml.c_str(), gait_yaml.c_str());
    }
    catch (const YAML::Exception &e)
    {
        printf("Error loading YAML files: %s\n", e.what());
        exit(1);
    }

    // IMU 源配置: 0=stm32内置, 1=weixue USB, 2=hip/超核
    // RL 步态按此值选择 IMU 轴/符号映射, 真机必须与硬件实际 IMU 保持一致
    try
    {
        config_hardware = YAML::LoadFile(imu_yaml);
        robotwb.use_usb_imu = config_hardware["mems_param"]["imu_usb_enable"].as<int>();
    }
    catch (const YAML::Exception &e)
    {
        robotwb.use_usb_imu = 0;
        printf("[WARN] param_imu.yaml load failed (%s), use_usb_imu=0\n", e.what());
    }
    printf("robotwb::use_usb_imu=%d\n", (int)robotwb.use_usb_imu);

    vmc_all.param.soft_weight = 1;

    robotwb.type = config_robot["robot_param"]["type"].as<float>();
    MAX_SPD_X = config_gait["vmc_param"]["max_spd_x"].as<float>();
    MAX_SPD_Y = config_gait["vmc_param"]["max_spd_y"].as<float>();
    MAX_SPD_RAD = config_gait["vmc_param"]["max_spd_rotate"].as<float>();
    printf("MAX_SPD_X=%f MAX_SPD_Y=%f MAX_SPD_RAD=%f\n", MAX_SPD_X, MAX_SPD_Y, MAX_SPD_RAD);
    //----------------------------底层伺服参数--------------------------------
    leg_motor_all.stiff_init = config_gait["imp_param"]["stiff_init"].as<float>();
    leg_motor_all.stiff_stand = config_gait["imp_param"]["stiff_stand"].as<float>();

    leg_motor_all.kp[0] = config_gait["imp_param"]["kp_q00"].as<float>();
    leg_motor_all.kp[1] = config_gait["imp_param"]["kp_q01"].as<float>();
    leg_motor_all.kp[2] = config_gait["imp_param"]["kp_q02"].as<float>();
    leg_motor_all.kp[3] = config_gait["imp_param"]["kp_q03"].as<float>();
    leg_motor_all.kp[4] = config_gait["imp_param"]["kp_q04"].as<float>();
    leg_motor_all.kp[5] = config_gait["imp_param"]["kp_q05"].as<float>();
    leg_motor_all.kp[6] = config_gait["imp_param"]["kp_q06"].as<float>();
    leg_motor_all.kp[7] = config_gait["imp_param"]["kp_q07"].as<float>();

    leg_motor_all.kp[10] = config_gait["imp_param"]["kp_q10"].as<float>();
    leg_motor_all.kp[11] = config_gait["imp_param"]["kp_q11"].as<float>();
    leg_motor_all.kp[12] = config_gait["imp_param"]["kp_q12"].as<float>();
    leg_motor_all.kp[13] = config_gait["imp_param"]["kp_q13"].as<float>();
    leg_motor_all.kp[14] = config_gait["imp_param"]["kp_q14"].as<float>();
    leg_motor_all.kp[15] = config_gait["imp_param"]["kp_q15"].as<float>();
    leg_motor_all.kp[16] = config_gait["imp_param"]["kp_q16"].as<float>();
    leg_motor_all.kp[17] = config_gait["imp_param"]["kp_q17"].as<float>();
    printf("param kp loading...\n");
    leg_motor_all.kd[0] = config_gait["imp_param"]["kd_q00"].as<float>();
    leg_motor_all.kd[1] = config_gait["imp_param"]["kd_q01"].as<float>();
    leg_motor_all.kd[2] = config_gait["imp_param"]["kd_q02"].as<float>();
    leg_motor_all.kd[3] = config_gait["imp_param"]["kd_q03"].as<float>();
    leg_motor_all.kd[4] = config_gait["imp_param"]["kd_q04"].as<float>();
    leg_motor_all.kd[5] = config_gait["imp_param"]["kd_q05"].as<float>();
    leg_motor_all.kd[6] = config_gait["imp_param"]["kd_q06"].as<float>();
    leg_motor_all.kd[7] = config_gait["imp_param"]["kd_q07"].as<float>();

    leg_motor_all.kd[10] = config_gait["imp_param"]["kd_q10"].as<float>();
    leg_motor_all.kd[11] = config_gait["imp_param"]["kd_q11"].as<float>();
    leg_motor_all.kd[12] = config_gait["imp_param"]["kd_q12"].as<float>();
    leg_motor_all.kd[13] = config_gait["imp_param"]["kd_q13"].as<float>();
    leg_motor_all.kd[14] = config_gait["imp_param"]["kd_q14"].as<float>();
    leg_motor_all.kd[15] = config_gait["imp_param"]["kd_q15"].as<float>();
    leg_motor_all.kd[16] = config_gait["imp_param"]["kd_q16"].as<float>();
    leg_motor_all.kd[17] = config_gait["imp_param"]["kd_q17"].as<float>();
    printf("param kd loading...\n");
    leg_motor_all.stiff[0] = config_gait["imp_param"]["stiff_q00"].as<float>();
    leg_motor_all.stiff[1] = config_gait["imp_param"]["stiff_q01"].as<float>();
    leg_motor_all.stiff[2] = config_gait["imp_param"]["stiff_q02"].as<float>();
    leg_motor_all.stiff[3] = config_gait["imp_param"]["stiff_q03"].as<float>();
    leg_motor_all.stiff[4] = config_gait["imp_param"]["stiff_q04"].as<float>();
    leg_motor_all.stiff[5] = config_gait["imp_param"]["stiff_q05"].as<float>();
    leg_motor_all.stiff[6] = config_gait["imp_param"]["stiff_q06"].as<float>();
    leg_motor_all.stiff[7] = config_gait["imp_param"]["stiff_q07"].as<float>();

    leg_motor_all.stiff[10] = config_gait["imp_param"]["stiff_q10"].as<float>();
    leg_motor_all.stiff[11] = config_gait["imp_param"]["stiff_q11"].as<float>();
    leg_motor_all.stiff[12] = config_gait["imp_param"]["stiff_q12"].as<float>();
    leg_motor_all.stiff[13] = config_gait["imp_param"]["stiff_q13"].as<float>();
    leg_motor_all.stiff[14] = config_gait["imp_param"]["stiff_q14"].as<float>();
    leg_motor_all.stiff[15] = config_gait["imp_param"]["stiff_q15"].as<float>();
    leg_motor_all.stiff[16] = config_gait["imp_param"]["stiff_q16"].as<float>();
    leg_motor_all.stiff[17] = config_gait["imp_param"]["stiff_q17"].as<float>();
    printf("param stiff loading...\n");

    //------servo_imp_param (底层伺服阻抗参数)
    leg_motor_all.kp_servo[0] = config_gait["servo_imp_param"]["servo_kp_00"].as<float>();
    leg_motor_all.kp_servo[1] = config_gait["servo_imp_param"]["servo_kp_01"].as<float>();
    leg_motor_all.kp_servo[2] = config_gait["servo_imp_param"]["servo_kp_02"].as<float>();
    leg_motor_all.kp_servo[3] = config_gait["servo_imp_param"]["servo_kp_03"].as<float>();
    leg_motor_all.kp_servo[4] = config_gait["servo_imp_param"]["servo_kp_04"].as<float>();
    leg_motor_all.kp_servo[5] = config_gait["servo_imp_param"]["servo_kp_05"].as<float>();
    leg_motor_all.kp_servo[6] = config_gait["servo_imp_param"]["servo_kp_06"].as<float>();
    leg_motor_all.kp_servo[7] = config_gait["servo_imp_param"]["servo_kp_07"].as<float>();

    leg_motor_all.kp_servo[10] = config_gait["servo_imp_param"]["servo_kp_10"].as<float>();
    leg_motor_all.kp_servo[11] = config_gait["servo_imp_param"]["servo_kp_11"].as<float>();
    leg_motor_all.kp_servo[12] = config_gait["servo_imp_param"]["servo_kp_12"].as<float>();
    leg_motor_all.kp_servo[13] = config_gait["servo_imp_param"]["servo_kp_13"].as<float>();
    leg_motor_all.kp_servo[14] = config_gait["servo_imp_param"]["servo_kp_14"].as<float>();
    leg_motor_all.kp_servo[15] = config_gait["servo_imp_param"]["servo_kp_15"].as<float>();
    leg_motor_all.kp_servo[16] = config_gait["servo_imp_param"]["servo_kp_16"].as<float>();
    leg_motor_all.kp_servo[17] = config_gait["servo_imp_param"]["servo_kp_17"].as<float>();

    leg_motor_all.kd_servo[0] = config_gait["servo_imp_param"]["servo_kd_00"].as<float>();
    leg_motor_all.kd_servo[1] = config_gait["servo_imp_param"]["servo_kd_01"].as<float>();
    leg_motor_all.kd_servo[2] = config_gait["servo_imp_param"]["servo_kd_02"].as<float>();
    leg_motor_all.kd_servo[3] = config_gait["servo_imp_param"]["servo_kd_03"].as<float>();
    leg_motor_all.kd_servo[4] = config_gait["servo_imp_param"]["servo_kd_04"].as<float>();
    leg_motor_all.kd_servo[5] = config_gait["servo_imp_param"]["servo_kd_05"].as<float>();
    leg_motor_all.kd_servo[6] = config_gait["servo_imp_param"]["servo_kd_06"].as<float>();
    leg_motor_all.kd_servo[7] = config_gait["servo_imp_param"]["servo_kd_07"].as<float>();

    leg_motor_all.kd_servo[10] = config_gait["servo_imp_param"]["servo_kd_10"].as<float>();
    leg_motor_all.kd_servo[11] = config_gait["servo_imp_param"]["servo_kd_11"].as<float>();
    leg_motor_all.kd_servo[12] = config_gait["servo_imp_param"]["servo_kd_12"].as<float>();
    leg_motor_all.kd_servo[13] = config_gait["servo_imp_param"]["servo_kd_13"].as<float>();
    leg_motor_all.kd_servo[14] = config_gait["servo_imp_param"]["servo_kd_14"].as<float>();
    leg_motor_all.kd_servo[15] = config_gait["servo_imp_param"]["servo_kd_15"].as<float>();
    leg_motor_all.kd_servo[16] = config_gait["servo_imp_param"]["servo_kd_16"].as<float>();
    leg_motor_all.kd_servo[17] = config_gait["servo_imp_param"]["servo_kd_17"].as<float>();

    leg_motor_all.stiff_servo[0] = config_gait["servo_imp_param"]["servo_stiff_00"].as<float>();
    leg_motor_all.stiff_servo[1] = config_gait["servo_imp_param"]["servo_stiff_01"].as<float>();
    leg_motor_all.stiff_servo[2] = config_gait["servo_imp_param"]["servo_stiff_02"].as<float>();
    leg_motor_all.stiff_servo[3] = config_gait["servo_imp_param"]["servo_stiff_03"].as<float>();
    leg_motor_all.stiff_servo[4] = config_gait["servo_imp_param"]["servo_stiff_04"].as<float>();
    leg_motor_all.stiff_servo[5] = config_gait["servo_imp_param"]["servo_stiff_05"].as<float>();
    leg_motor_all.stiff_servo[6] = config_gait["servo_imp_param"]["servo_stiff_06"].as<float>();
    leg_motor_all.stiff_servo[7] = config_gait["servo_imp_param"]["servo_stiff_07"].as<float>();

    leg_motor_all.stiff_servo[10] = config_gait["servo_imp_param"]["servo_stiff_10"].as<float>();
    leg_motor_all.stiff_servo[11] = config_gait["servo_imp_param"]["servo_stiff_11"].as<float>();
    leg_motor_all.stiff_servo[12] = config_gait["servo_imp_param"]["servo_stiff_12"].as<float>();
    leg_motor_all.stiff_servo[13] = config_gait["servo_imp_param"]["servo_stiff_13"].as<float>();
    leg_motor_all.stiff_servo[14] = config_gait["servo_imp_param"]["servo_stiff_14"].as<float>();
    leg_motor_all.stiff_servo[15] = config_gait["servo_imp_param"]["servo_stiff_15"].as<float>();
    leg_motor_all.stiff_servo[16] = config_gait["servo_imp_param"]["servo_stiff_16"].as<float>();
    leg_motor_all.stiff_servo[17] = config_gait["servo_imp_param"]["servo_stiff_17"].as<float>();
    printf("param servo_imp loading...\n");
    leg_motor_all.q_init[0] = config_robot["kin_param"]["init_q00"].as<float>();
    leg_motor_all.q_init[1] = config_robot["kin_param"]["init_q01"].as<float>();
    leg_motor_all.q_init[2] = config_robot["kin_param"]["init_q02"].as<float>();
    leg_motor_all.q_init[3] = config_robot["kin_param"]["init_q03"].as<float>();
    leg_motor_all.q_init[4] = config_robot["kin_param"]["init_q04"].as<float>();
    leg_motor_all.q_init[5] = config_robot["kin_param"]["init_q05"].as<float>();
    leg_motor_all.q_init[6] = config_robot["kin_param"]["init_q06"].as<float>();
    leg_motor_all.q_init[7] = config_robot["kin_param"]["init_q07"].as<float>();

    leg_motor_all.q_init[10] = config_robot["kin_param"]["init_q10"].as<float>();
    leg_motor_all.q_init[11] = config_robot["kin_param"]["init_q11"].as<float>();
    leg_motor_all.q_init[12] = config_robot["kin_param"]["init_q12"].as<float>();
    leg_motor_all.q_init[13] = config_robot["kin_param"]["init_q13"].as<float>();
    leg_motor_all.q_init[14] = config_robot["kin_param"]["init_q14"].as<float>();
    leg_motor_all.q_init[15] = config_robot["kin_param"]["init_q15"].as<float>();
    leg_motor_all.q_init[16] = config_robot["kin_param"]["init_q16"].as<float>();
    leg_motor_all.q_init[17] = config_robot["kin_param"]["init_q17"].as<float>();
  
    leg_motor_all.q_reset[0] = config_robot["kin_param"]["reset_q00"].as<float>();
    leg_motor_all.q_reset[1] = config_robot["kin_param"]["reset_q01"].as<float>();
    leg_motor_all.q_reset[2] = config_robot["kin_param"]["reset_q02"].as<float>();
    leg_motor_all.q_reset[3] = config_robot["kin_param"]["reset_q03"].as<float>();
    leg_motor_all.q_reset[4] = config_robot["kin_param"]["reset_q04"].as<float>();
    leg_motor_all.q_reset[5] = config_robot["kin_param"]["reset_q05"].as<float>();
    leg_motor_all.q_reset[6] = config_robot["kin_param"]["reset_q06"].as<float>();
    leg_motor_all.q_reset[7] = config_robot["kin_param"]["reset_q07"].as<float>();

    leg_motor_all.q_reset[10] = config_robot["kin_param"]["reset_q10"].as<float>();
    leg_motor_all.q_reset[11] = config_robot["kin_param"]["reset_q11"].as<float>();
    leg_motor_all.q_reset[12] = config_robot["kin_param"]["reset_q12"].as<float>();
    leg_motor_all.q_reset[13] = config_robot["kin_param"]["reset_q13"].as<float>();
    leg_motor_all.q_reset[14] = config_robot["kin_param"]["reset_q14"].as<float>();
    leg_motor_all.q_reset[15] = config_robot["kin_param"]["reset_q15"].as<float>();
    leg_motor_all.q_reset[16] = config_robot["kin_param"]["reset_q16"].as<float>();
    leg_motor_all.q_reset[17] = config_robot["kin_param"]["reset_q17"].as<float>();
    printf("param reset loading...\n");
    leg_motor_all.q_max[0] = config_robot["kin_param"]["max_q00"].as<float>();
    leg_motor_all.q_max[1] = config_robot["kin_param"]["max_q01"].as<float>();
    leg_motor_all.q_max[2] = config_robot["kin_param"]["max_q02"].as<float>();
    leg_motor_all.q_max[3] = config_robot["kin_param"]["max_q03"].as<float>();
    leg_motor_all.q_max[4] = config_robot["kin_param"]["max_q04"].as<float>();
    leg_motor_all.q_max[5] = config_robot["kin_param"]["max_q05"].as<float>();
    leg_motor_all.q_max[6] = config_robot["kin_param"]["max_q06"].as<float>();
    leg_motor_all.q_max[7] = config_robot["kin_param"]["max_q07"].as<float>();

    leg_motor_all.q_max[10] = config_robot["kin_param"]["max_q10"].as<float>();
    leg_motor_all.q_max[11] = config_robot["kin_param"]["max_q11"].as<float>();
    leg_motor_all.q_max[12] = config_robot["kin_param"]["max_q12"].as<float>();
    leg_motor_all.q_max[13] = config_robot["kin_param"]["max_q13"].as<float>();
    leg_motor_all.q_max[14] = config_robot["kin_param"]["max_q14"].as<float>();
    leg_motor_all.q_max[15] = config_robot["kin_param"]["max_q15"].as<float>();
    leg_motor_all.q_max[16] = config_robot["kin_param"]["max_q16"].as<float>();
    leg_motor_all.q_max[17] = config_robot["kin_param"]["max_q17"].as<float>();
    printf("param qmax loading...\n");
    leg_motor_all.q_min[0] = config_robot["kin_param"]["min_q00"].as<float>();
    leg_motor_all.q_min[1] = config_robot["kin_param"]["min_q01"].as<float>();
    leg_motor_all.q_min[2] = config_robot["kin_param"]["min_q02"].as<float>();
    leg_motor_all.q_min[3] = config_robot["kin_param"]["min_q03"].as<float>();
    leg_motor_all.q_min[4] = config_robot["kin_param"]["min_q04"].as<float>();
    leg_motor_all.q_min[5] = config_robot["kin_param"]["min_q05"].as<float>();
    leg_motor_all.q_min[6] = config_robot["kin_param"]["min_q06"].as<float>();
    leg_motor_all.q_min[7] = config_robot["kin_param"]["min_q07"].as<float>();

    leg_motor_all.q_min[10] = config_robot["kin_param"]["min_q10"].as<float>();
    leg_motor_all.q_min[11] = config_robot["kin_param"]["min_q11"].as<float>();
    leg_motor_all.q_min[12] = config_robot["kin_param"]["min_q12"].as<float>();
    leg_motor_all.q_min[13] = config_robot["kin_param"]["min_q13"].as<float>();
    leg_motor_all.q_min[14] = config_robot["kin_param"]["min_q14"].as<float>();
    leg_motor_all.q_min[15] = config_robot["kin_param"]["min_q15"].as<float>();
    leg_motor_all.q_min[16] = config_robot["kin_param"]["min_q16"].as<float>();
    leg_motor_all.q_min[17] = config_robot["kin_param"]["min_q17"].as<float>();
    printf("param qmin loading...\n");
    //---------------------------------servo
    leg_motor_all.q_set_servo_init[0] = config_robot["servo_param"]["init_q00"].as<float>();
    leg_motor_all.q_set_servo_init[1] = config_robot["servo_param"]["init_q01"].as<float>();
    leg_motor_all.q_set_servo_init[2] = config_robot["servo_param"]["init_q02"].as<float>();
    leg_motor_all.q_set_servo_init[3] = config_robot["servo_param"]["init_q03"].as<float>();
    leg_motor_all.q_set_servo_init[4] = config_robot["servo_param"]["init_q04"].as<float>();
    leg_motor_all.q_set_servo_init[5] = config_robot["servo_param"]["init_q05"].as<float>();
    leg_motor_all.q_set_servo_init[6] = config_robot["servo_param"]["init_q06"].as<float>();
    leg_motor_all.q_set_servo_init[7] = config_robot["servo_param"]["init_q07"].as<float>();

    leg_motor_all.q_set_servo_init[10] = config_robot["servo_param"]["init_q10"].as<float>();
    leg_motor_all.q_set_servo_init[11] = config_robot["servo_param"]["init_q11"].as<float>();
    leg_motor_all.q_set_servo_init[12] = config_robot["servo_param"]["init_q12"].as<float>();
    leg_motor_all.q_set_servo_init[13] = config_robot["servo_param"]["init_q13"].as<float>();
    leg_motor_all.q_set_servo_init[14] = config_robot["servo_param"]["init_q14"].as<float>();
    leg_motor_all.q_set_servo_init[15] = config_robot["servo_param"]["init_q15"].as<float>();
    leg_motor_all.q_set_servo_init[16] = config_robot["servo_param"]["init_q16"].as<float>();
    leg_motor_all.q_set_servo_init[17] = config_robot["servo_param"]["init_q17"].as<float>();
    printf("param q_servo_init loading...\n");
    leg_motor_all.q_set_servo_off[0] = config_robot["servo_param"]["reset_q00"].as<float>();
    leg_motor_all.q_set_servo_off[1] = config_robot["servo_param"]["reset_q01"].as<float>();
    leg_motor_all.q_set_servo_off[2] = config_robot["servo_param"]["reset_q02"].as<float>();
    leg_motor_all.q_set_servo_off[3] = config_robot["servo_param"]["reset_q03"].as<float>();
    leg_motor_all.q_set_servo_off[4] = config_robot["servo_param"]["reset_q04"].as<float>();
    leg_motor_all.q_set_servo_off[5] = config_robot["servo_param"]["reset_q05"].as<float>();
    leg_motor_all.q_set_servo_off[6] = config_robot["servo_param"]["reset_q06"].as<float>();
    leg_motor_all.q_set_servo_off[7] = config_robot["servo_param"]["reset_q07"].as<float>();

    leg_motor_all.q_set_servo_off[10] = config_robot["servo_param"]["reset_q10"].as<float>();
    leg_motor_all.q_set_servo_off[11] = config_robot["servo_param"]["reset_q11"].as<float>();
    leg_motor_all.q_set_servo_off[12] = config_robot["servo_param"]["reset_q12"].as<float>();
    leg_motor_all.q_set_servo_off[13] = config_robot["servo_param"]["reset_q13"].as<float>();
    leg_motor_all.q_set_servo_off[14] = config_robot["servo_param"]["reset_q14"].as<float>();
    leg_motor_all.q_set_servo_off[15] = config_robot["servo_param"]["reset_q15"].as<float>();
    leg_motor_all.q_set_servo_off[16] = config_robot["servo_param"]["reset_q16"].as<float>();
    leg_motor_all.q_set_servo_off[17] = config_robot["servo_param"]["reset_q17"].as<float>();
    printf("param q_servo_off loading...\n");
    leg_motor_all.q_servo_max[0] = config_robot["servo_param"]["max_q00"].as<float>();
    leg_motor_all.q_servo_max[1] = config_robot["servo_param"]["max_q01"].as<float>();
    leg_motor_all.q_servo_max[2] = config_robot["servo_param"]["max_q02"].as<float>();
    leg_motor_all.q_servo_max[3] = config_robot["servo_param"]["max_q03"].as<float>();
    leg_motor_all.q_servo_max[4] = config_robot["servo_param"]["max_q04"].as<float>();
    leg_motor_all.q_servo_max[5] = config_robot["servo_param"]["max_q05"].as<float>();
    leg_motor_all.q_servo_max[6] = config_robot["servo_param"]["max_q06"].as<float>();
    leg_motor_all.q_servo_max[7] = config_robot["servo_param"]["max_q07"].as<float>();

    leg_motor_all.q_servo_max[10] = config_robot["servo_param"]["max_q10"].as<float>();
    leg_motor_all.q_servo_max[11] = config_robot["servo_param"]["max_q11"].as<float>();
    leg_motor_all.q_servo_max[12] = config_robot["servo_param"]["max_q12"].as<float>();
    leg_motor_all.q_servo_max[13] = config_robot["servo_param"]["max_q13"].as<float>();
    leg_motor_all.q_servo_max[14] = config_robot["servo_param"]["max_q14"].as<float>();
    leg_motor_all.q_servo_max[15] = config_robot["servo_param"]["max_q15"].as<float>();
    leg_motor_all.q_servo_max[16] = config_robot["servo_param"]["max_q16"].as<float>();
    leg_motor_all.q_servo_max[17] = config_robot["servo_param"]["max_q17"].as<float>();

    leg_motor_all.q_servo_min[0] = config_robot["servo_param"]["min_q00"].as<float>();
    leg_motor_all.q_servo_min[1] = config_robot["servo_param"]["min_q01"].as<float>();
    leg_motor_all.q_servo_min[2] = config_robot["servo_param"]["min_q02"].as<float>();
    leg_motor_all.q_servo_min[3] = config_robot["servo_param"]["min_q03"].as<float>();
    leg_motor_all.q_servo_min[4] = config_robot["servo_param"]["min_q04"].as<float>();
    leg_motor_all.q_servo_min[5] = config_robot["servo_param"]["min_q05"].as<float>();
    leg_motor_all.q_servo_min[6] = config_robot["servo_param"]["min_q06"].as<float>();
    leg_motor_all.q_servo_min[7] = config_robot["servo_param"]["min_q07"].as<float>();

    leg_motor_all.q_servo_min[10] = config_robot["servo_param"]["min_q10"].as<float>();
    leg_motor_all.q_servo_min[11] = config_robot["servo_param"]["min_q11"].as<float>();
    leg_motor_all.q_servo_min[12] = config_robot["servo_param"]["min_q12"].as<float>();
    leg_motor_all.q_servo_min[13] = config_robot["servo_param"]["min_q13"].as<float>();
    leg_motor_all.q_servo_min[14] = config_robot["servo_param"]["min_q14"].as<float>();
    leg_motor_all.q_servo_min[15] = config_robot["servo_param"]["min_q15"].as<float>();
    leg_motor_all.q_servo_min[16] = config_robot["servo_param"]["min_q16"].as<float>();
    leg_motor_all.q_servo_min[17] = config_robot["servo_param"]["min_q17"].as<float>();
    printf("param servo loading...\n");

    for (int i = 0; i < 20; i++)
    {
        leg_motor_all.servo_flag[i] = 1;
        leg_motor_all.q_set_servo_off[i] = 0;

        leg_motor_all.q_set_servo[i] = leg_motor_all.q_set_servo_init[i];
        leg_motor_all.q_set_servo_out[i] = leg_motor_all.q_set_servo[i] + leg_motor_all.q_set_servo_off[i];
    }
    //--------------------------------RL
    vmc_all.net_run_dt = config_gait["rl_gait"]["net_run_dt"].as<float>();   
    // LSTM/RNN 策略可单独配置推理周期，未配置时与 net_run_dt 保持一致
    vmc_all.net_run_dt1 = config_gait["rl_gait"]["net_run_dt1"].IsDefined()
                              ? config_gait["rl_gait"]["net_run_dt1"].as<float>()
                              : vmc_all.net_run_dt;
    // 重力方向观测偏置（用于补偿 IMU 零偏），未配置时置 0
    vmc_all.gvec_bias[0] = config_gait["rl_gait"]["gvec_bias_x"].IsDefined() ? config_gait["rl_gait"]["gvec_bias_x"].as<float>() : 0.0f;
    vmc_all.gvec_bias[1] = config_gait["rl_gait"]["gvec_bias_y"].IsDefined() ? config_gait["rl_gait"]["gvec_bias_y"].as<float>() : 0.0f;
    vmc_all.gvec_bias[2] = config_gait["rl_gait"]["gvec_bias_z"].IsDefined() ? config_gait["rl_gait"]["gvec_bias_z"].as<float>() : 0.0f;
    vmc_all.action_scale = config_gait["rl_gait"]["action_scale"].as<float>();
    vmc_all.rl_gait_duty = config_gait["rl_gait"]["rl_gait_duty"].as<float>();
    vmc_all.rl_flt = config_gait["rl_gait"]["rl_flt"].as<float>(); // 1kHz

    vmc_all.rl_commond_off[4] = config_gait["rl_gait"]["en_vel_off"].as<float>();
    vmc_all.rl_commond_off[0] = config_gait["rl_gait"]["vel_x_off"].as<float>();
    vmc_all.rl_commond_off[1] = config_gait["rl_gait"]["vel_y_off"].as<float>();

    vmc_all.default_action[0] = config_gait["rl_gait"]["def_act0"].as<float>();
    vmc_all.default_action[1] = config_gait["rl_gait"]["def_act1"].as<float>();
    vmc_all.default_action[2] = config_gait["rl_gait"]["def_act2"].as<float>();
    vmc_all.default_action[3] = config_gait["rl_gait"]["def_act3"].as<float>();
    vmc_all.default_action[4] = config_gait["rl_gait"]["def_act4"].as<float>();
    vmc_all.default_action[5] = config_gait["rl_gait"]["def_act5"].as<float>();
    vmc_all.default_action[6] = config_gait["rl_gait"]["def_act6"].as<float>();
    vmc_all.default_action[7] = config_gait["rl_gait"]["def_act7"].as<float>();

    // def_act8, def_act9 在 YAML 中不存在，跳过
    vmc_all.default_action[10] = config_gait["rl_gait"]["def_act10"].as<float>();
    vmc_all.default_action[11] = config_gait["rl_gait"]["def_act11"].as<float>();
    vmc_all.default_action[12] = config_gait["rl_gait"]["def_act12"].as<float>();
    vmc_all.default_action[13] = config_gait["rl_gait"]["def_act13"].as<float>();
    vmc_all.default_action[14] = config_gait["rl_gait"]["def_act14"].as<float>();
    vmc_all.default_action[15] = config_gait["rl_gait"]["def_act15"].as<float>();
    vmc_all.default_action[16] = config_gait["rl_gait"]["def_act16"].as<float>();
    vmc_all.default_action[17] = config_gait["rl_gait"]["def_act17"].as<float>();

    // arm_q_scale 先给安全默认值：未知机型时不能留 0（下面要拿它做除数）
    leg_motor_all.arm_q_scale = 1;
    if (robotwb.type == TINKER)
    {
        printf("robotwb.type==TinkerV2\n");
        leg_motor_all.arm_q_scale = 1;
    }
    if (robotwb.type == TINKERV3)
    {
        printf("robotwb.type==TinkerV3\n");
        leg_motor_all.arm_q_scale = 1;
    }
    // TinkerV4 双足 / TinkerV4W 轮足：腿部电机同样占 can0/can1 的 0-4 / 10-14 通道，
    // 上肢减速比 1:1；RL 专用增益(kp/kd/max_t)由 gait_src 内的 Gait_RL_Active 自己维护。
    if (robotwb.type == TINKER_V4)
    {
        printf("robotwb.type==TinkerV4 (biped mjlab)\n");
        leg_motor_all.arm_q_scale = 1;
    }
    if (robotwb.type == TINKER_V4W)
    {
        printf("robotwb.type==TinkerV4W (wheel-legged mjlab)\n");
        leg_motor_all.arm_q_scale = 1;
    }
    if (robotwb.type == RL_BOY)
    {
        printf("robotwb.type==RL_Boy\n");
        leg_motor_all.arm_q_scale = 1;
    }
    if (robotwb.type == LING_LOONG)
    {
        printf("robotwb.type==Ling_Loong\n");
        leg_motor_all.arm_q_scale = 1;
    }

    // 编译机型宏与 yaml type 的一致性自检：历史上宏开了新机型但 Param 里 type 还是旧值，
    // 输出通路/增益整套错位而且全程静默，这里直接报出来。
#if ROBOT_TINKERV4_ONNX_MJLAB
    if (robotwb.type != TINKER_V4)
        printf("[WARN] built for ROBOT_TINKERV4_ONNX_MJLAB but param_robot.yaml type=%d (expect %d)\n",
               (int)robotwb.type, TINKER_V4);
#endif
#if ROBOT_TINKERV4W_ONNX_MJLAB
    if (robotwb.type != TINKER_V4W)
        printf("[WARN] built for ROBOT_TINKERV4W_ONNX_MJLAB but param_robot.yaml type=%d (expect %d)\n",
               (int)robotwb.type, TINKER_V4W);
#endif
    //---------------------VMC 全局参数
    vmc_all.att_measure_bias[PITr] = config_gait["vmc_param"]["att_bias_pit"].as<float>();
    vmc_all.att_measure_bias[ROLr] = config_gait["vmc_param"]["att_bias_rol"].as<float>();
    printf("IMU att fix bias is:P=%f R=%f Y=%f\n", vmc_all.att_measure_bias[PITr], vmc_all.att_measure_bias[ROLr], vmc_all.att_measure_bias[YAWr]);

    RL_Modle_load_test();
}
