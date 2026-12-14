#ifndef ROBOT_DEFINITION
#define ROBOT_DEFINITION

#include "common.hpp"
#include <string>
#include "global_config.h" // 假设 getExecutablePath() 定义在此
#define THIS_COM GetURDFPath().c_str() // 兼容旧代码的 char* 类型
#define NUM_DOF 7
#define NUM_Q NUM_DOF + 6 + 1
#define NUM_DQ NUM_DOF + 6

// 动态获取 URDF 路径（相对可执行文件位置）
inline std::string GetURDFPath()
{
    std::string exe_dir = getExecutablePath();
    return exe_dir + "/urdf/TinyArm.urdf";
}

namespace robot
{
    constexpr int num_q = NUM_DOF + 6 + 1; // 6+1+dof
    constexpr int num_qdot = NUM_DOF + 6;  // 6+dof
    constexpr int num_act_joint = NUM_DOF;
    constexpr int num_virtual = 6;
};

namespace robot_link
{
    constexpr int base_link = 2;
    constexpr int L1_Link = 3;
    constexpr int L2_Link = 4;
    constexpr int L3_Link = 5;
    constexpr int L4_Link = 6;
    constexpr int L5_Link = 7;
    constexpr int L6_Link = 8;
    constexpr int L7_Link = 9;
};
namespace robot_joint
{
    constexpr int virtual_X = 0;
    constexpr int virtual_Y = 1;
    constexpr int virtual_Z = 2;
    constexpr int virtual_Rx = 3;
    constexpr int virtual_Ry = 4;
    constexpr int virtual_Rz = 5;

    constexpr int L1_Link = 6;
    constexpr int L2_Link = 7;
    constexpr int L3_Link = 8;
    constexpr int L4_Link = 9;
    constexpr int L5_Link = 10;
    constexpr int L6_Link = 11;
    constexpr int L7_Link = 12;
    constexpr int virtual_Rw = 13;
};
extern const char *link_name[];

#endif
