#include <yaml-cpp/yaml.h>
#include <yaml-cpp/node/parse.h>
#include <unistd.h>
#include <limits.h>
#include <cstdlib>
#include <libgen.h> // for dirname()
#include <string>

using namespace std;

extern YAML::Node config_robot;
extern YAML::Node config_gait;
extern std::string robot_yaml;
extern std::string gait_yaml;

std::string getExecutablePath(void);
void robot_param_read(void);
