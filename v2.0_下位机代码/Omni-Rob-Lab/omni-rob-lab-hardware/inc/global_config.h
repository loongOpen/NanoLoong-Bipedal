#include <yaml-cpp/yaml.h>
#include <yaml-cpp/node/parse.h>
#include <unistd.h>
#include <limits.h>
#include <cstdlib>
#include <libgen.h> // for dirname()
#include <string>

using namespace std;
extern YAML::Node config_hardware;
extern YAML::Node config_hardware1;
extern YAML::Node config_motors;
extern std::string hardware_yaml;

// audio 相关全局变量 (定义在 main.cpp)
static constexpr int AUDIO_TAG_LEN = 16;
static constexpr int LOCAL_IP_RX_LEN = 16;
extern std::string local_ip;
extern char audio_tag_rx[];
extern char local_ip_rx[];
std::string getLocalIP();

std::string getExecutablePath(void);
void hardware_param_read(void);
void motors_param_read(void);
void gripper_rs485_param_read(void);
