#include <yaml-cpp/yaml.h>
#include <yaml-cpp/node/parse.h>
#include <unistd.h>
#include <limits.h>
#include <cstdlib>
#include <libgen.h> // for dirname()
#include <string>

using namespace std;

// YAML::Node config_hardware = YAML::LoadFile("/home/odroid/Tinker/Param/param_hardware.yaml");
// YAML::Node config_hardware=YAML::LoadFile("/home/sunrise/Tinker/Param/param_hardware.yaml");
extern YAML::Node config_hardware;
extern YAML::Node config_hardware1;
extern std::string hardware_yaml;

// YAML::Node config_hardware;
// YAML::Node config_hardware1;
// std::string hardware_yaml;

std::string getExecutablePath(void);
void hardware_param_read(void);