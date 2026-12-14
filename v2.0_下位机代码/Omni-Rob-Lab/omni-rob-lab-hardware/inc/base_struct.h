#pragma once

#include <math.h>
#include <stdint.h>
#include <thread>
#include <algorithm>
#include <cassert>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <vector>

#define MAX_CAN_CHANNELS 4      // 普通电机 CAN 通道：can0~can3
#define HAND_MEM_LEFT_CHANNEL  4
#define HAND_MEM_RIGHT_CHANNEL 5

#define MAX_MEM_CHANNELS 6     // 共享内存通道：0~3 普通电机，4~5 特殊执行器
#define MAX_MOTOR_NUM    8
#define MAX_MEM_CHANNLE  8//for share memory max-channle=*4  should same to control task!!! same to MAX_MOTOR_NUM

#define CAN_DEBUG_LEVEL  0

// 未使能时灵巧手默认关节位置（归一化 0~1），6 个 CAN 关节 + 第 7 槽仅反馈
#define HAND_DEFAULT_JOINT_NUM 7
static constexpr float HAND_DEFAULT_Q[HAND_DEFAULT_JOINT_NUM] = {
    0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};

// 灵巧手 SocketCAN 接口名（can_init 在检测到 ch0[7]/ch1[7] 为 LINK_HAND 时配置）；编译期可用 -D 覆盖
#ifndef HAND_MAIN_CAN_IF_LEFT
#define HAND_MAIN_CAN_IF_LEFT "can4"
#endif
#ifndef HAND_MAIN_CAN_IF_RIGHT
#define HAND_MAIN_CAN_IF_RIGHT "can5"
#endif

#define ABS(x) ( (x)>0?(x):-(x) )
#define LIMIT( x,min,max ) ( (x) < (min)  ? (min) : ( (x) > (max) ? (max) : (x) ) )
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))

extern int use_usb_imu ;
extern int use_usb_rc ;
extern int use_audio ;
extern int fast_motor_cal ;

// 电机类型定义
#define     AK80_6 0
#define     AK80_9 1
#define     AK10_9 2
#define     AK80_8 3

#define     DM_3508 10
#define     DM_J4310 11
#define     DM_J4340 12
#define     DM_6006 13
#define     DM_6248P 14
#define     DM_8006 15

#define     EC_10020_12 20
#define     EC_10020_24 21
#define     EC_6408 22
#define     EC_8112 23
#define     EC_8116 24
    
#define     LZ_RS00 30
#define     LZ_RS01 31
#define     LZ_RS02 32
#define     LZ_RS06 33
#define     LZ_EL05 34

#define     WEITAI 40

#define     AGICAP 50
#define     GRIPPER_RS485 51  //槽位 ch0[7]/ch1[7] 占位，实际走 RS485

#define     LINK_HAND 60

#define     FT_SERVO  70

#define ABS(x) ( (x)>0?(x):-(x) )
#define LIMIT( x,min,max ) ( (x) < (min)  ? (min) : ( (x) > (max) ? (max) : (x) ) )
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))

// RS485 夹爪参数（从 param_motors.yaml 的 gripper_rs485 段读取）
typedef struct
{
    char port[128];
    int baudrate;
    int timeout_ms;
    uint8_t left_address;
    uint8_t right_address;
    float search_speed_mm_s;
    float max_speed_mm_s;
    float max_current_amp;
} gripper_rs485_config_t;

typedef struct
{
    uint16_t motor_id;
    uint8_t INS_code;		//instruction code.
    uint8_t motor_fbd;	//motor CAN communication feedback.
}MotorCommFbd;

typedef struct
{
    uint16_t    angle_actual_int;
    uint16_t    angle_desired_int;
    int16_t     speed_actual_int;
    int16_t     speed_desired_int;
    int16_t     current_actual_int;
    int16_t     current_desired_int;
    float       speed_actual_rad;
    float       speed_desired_rad;
    float       angle_actual_rad;
    float       angle_desired_rad;
    uint16_t	motor_id;
    uint8_t 	temperature;
    uint8_t		error;
    float       angle_actual_float;
    float 		speed_actual_float;
    float 		current_actual_float;
    float       angle_desired_float;
    float 		speed_desired_float;
    float 		current_desired_float;
    float		power;
    uint16_t	acceleration;
    uint16_t	linkage_KP;
    uint16_t 	speed_KI;
    uint16_t	feedback_KP;
    uint16_t	feedback_KD;
}OD_Motor_Msg;

typedef struct{
    char id,init,connect;
    float loss_cnt;
    int usb_cmd_mode;
    int control_mode;
    float rx_dt;
    float q_reset_angle;
    int16_t	 	speed_rpm;
    int over_t_flag;
    float over_t_reg;
    float  	real_current;
    float  	given_current;
    float   given_torque;
    int32_t		round_cnt;
    int cnt_rotate;
    float set_q;
    float total_angle_out,total_angle_out_single,total_angle_out_reg;
    float total_angle_out_off;
    float t_scale;

    float q_now_reg;
    float qd_now_reg;
    float t_now_reg;

    float flt_q;
    float flt_qd;
    float flt_t;

    float bat_v;
    int t_inv_flag_measure;
    int t_inv_flag_cmd;
    int q_flag;
    int err_flag;
    int heart_cnt;
    // 诊断专用（仅日志用，不参与任何控制/计时逻辑；非共享内存）：
    // 最近一次收到该电机有效帧的时刻(CLOCK_MONOTONIC, us)，用于 MOTOR_OFFLINE 事件
    int64_t last_valid_mono_us;
}motor_param_t;

typedef struct{
char ready;
char cal_zero_state;
float cal_zero_spd;
float cal_zero_thr;
float temperature;
char err_code;
char type;
char anal_type;
}motor_param_m;

typedef struct{
    char en_cmd,en_cmd_ocu;
    char reset_q,reset_q_rx,reset_q_en;
    char reset_q_lock;
    char reset_q_cnt;
    char cmd_mode,cal_div;
    float reset_q_delay_timer;
    char clear_err;
    char en_pos_trig;
    float set_q,set_q_test,set_q_test_bias;
    float set_q_mit_off;
    float set_qd;
    float set_t;
    float q_now,q_now_flt,q_now_flt_real,q_now_off;
    float qd_now,qd_now_flt;
    float t_now,t_now_flt;
    float stiff;
    float kp;
    float ki;
    float kd;

    float max_t;
    float cmd_t,given_current_cmd,current_cmd_tx;

    motor_param_t param;
    motor_param_m motor;
}motor_measure_t;

extern motor_measure_t  motor_chassis[4][MAX_MOTOR_NUM];

extern gripper_rs485_config_t gripper_rs485_cfg;

inline bool gripper_rs485_side_enabled(int can_idx)
{
    if (can_idx < 0 || can_idx >= MAX_CAN_CHANNELS)
        return false;
    return motor_chassis[can_idx][7].motor.type == GRIPPER_RS485;
}

inline bool gripper_rs485_any_enabled(void)
{
#if MAX_CAN_CHANNELS >= 2
    return gripper_rs485_side_enabled(0) || gripper_rs485_side_enabled(1);
#else
    return gripper_rs485_side_enabled(0);
#endif
}

void *Thread_Gripper(void *);

typedef struct
{
  uint32_t StdId;  /*!< Specifies the standard identifier.
                        This parameter can be a value between 0 to 0x7FF. */

  uint32_t ExtId;  /*!< Specifies the extended identifier.
                        This parameter can be a value between 0 to 0x1FFFFFFF. */

  uint8_t IDE;     /*!< Specifies the type of identifier for the message that 
                        will be transmitted. This parameter can be a value 
                        of @ref CAN_identifier_type */

  uint8_t RTR;     /*!< Specifies the type of frame for the message that will 
                        be transmitted. This parameter can be a value of 
                        @ref CAN_remote_transmission_request */

  uint8_t DLC;     /*!< Specifies the length of the frame that will be 
                        transmitted. This parameter can be a value between 
                        0 to 8 */

  uint8_t Data[8]; /*!< Contains the data to be transmitted. It ranges from 0 
                        to 0xFF. */
} CanTxMsg;

/** 
  * @brief  CAN Rx message structure definition  
  */
typedef struct
{
  uint32_t StdId;  /*!< Specifies the standard identifier.
                        This parameter can be a value between 0 to 0x7FF. */

  uint32_t ExtId;  /*!< Specifies the extended identifier.
                        This parameter can be a value between 0 to 0x1FFFFFFF. */

  uint8_t IDE;     /*!< Specifies the type of identifier for the message that 
                        will be received. This parameter can be a value of 
                        @ref CAN_identifier_type */

  uint8_t RTR;     /*!< Specifies the type of frame for the received message.
                        This parameter can be a value of 
                        @ref CAN_remote_transmission_request */

  uint8_t DLC;     /*!< Specifies the length of the frame that will be received.
                        This parameter can be a value between 0 to 8 */

  uint8_t Data[8]; /*!< Contains the data to be received. It ranges from 0 to 
                        0xFF. */

  uint8_t FMI;     /*!< Specifies the index of the filter the message stored in 
                        the mailbox passes through. This parameter can be a 
                        value between 0 to 0xFF */
} CanRxMsg;

#define CAN_Id_Standard             ((uint32_t)0x00000000)  /*!< Standard Id */
#define CAN_Id_Extended             ((uint32_t)0x00000004)  /*!< Extended Id */
#define IS_CAN_IDTYPE(IDTYPE) (((IDTYPE) == CAN_Id_Standard) || \
                               ((IDTYPE) == CAN_Id_Extended))

/* Legacy defines */
#define CAN_ID_STD      CAN_Id_Standard
#define CAN_ID_EXT      CAN_Id_Extended

/** @defgroup CAN_remote_transmission_request
  * @{
  */
#define CAN_RTR_Data                ((uint32_t)0x00000000)  /*!< Data frame */
#define CAN_RTR_Remote              ((uint32_t)0x00000002)  /*!< Remote frame */
#define IS_CAN_RTR(RTR) (((RTR) == CAN_RTR_Data) || ((RTR) == CAN_RTR_Remote))

/* Legacy defines */
#define CAN_RTR_DATA     CAN_RTR_Data
#define CAN_RTR_REMOTE   CAN_RTR_Remote


inline std::string get_timestring() {
    auto now = std::chrono::system_clock::now();
    auto now_c = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&now_c), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

inline uint64_t get_millisecond_now() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}
inline uint64_t get_microsecond_now() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

template <typename T>
constexpr inline T limit(T val, const T& min, const T& max) {
//    if(val>max)val=max;
//    if(val<min)val=min;
    return val;
}

template <typename T>
constexpr inline T limit(T val, const T& limit) {
    T max = limit < 0 ? -limit : limit;
    T min = limit > 0 ? -limit : limit;
    if(val>max)val=max;
    if(val<min)val=min;
    return val;
}

template <typename T, typename U>
constexpr inline U range_map(T val, T in_min, T in_max, U out_min, U out_max) {
    return static_cast<U>(static_cast<double>((val - in_min)) * (out_max - out_min) / (in_max - in_min) +
                          out_min);
}

template <typename T>
constexpr inline T bitmax(uint64_t n) {
    static_assert(std::is_integral<T>::value, "T must be an integral type");
    return static_cast<T>((1ULL << n) - 1);
}

template <typename T>
inline double l1norm(const T& a, const T& b) {
    assert(a.size() == b.size());
    double sum = 0;
    for (size_t i = 0; i < a.size(); i++) sum += fabs(a[i] - b[i]);
    return sum;
}

template <typename T>
inline double l2norm(const T& a, const T& b) {
    assert(a.size() == b.size());
    double sum = 0;
    for (size_t i = 0; i < a.size(); i++) sum += (a[i] - b[i]) * (a[i] - b[i]);
    return sqrt(sum);
}

class Timer {
   private:
    std::chrono::time_point<std::chrono::high_resolution_clock> start_t_;
    std::chrono::time_point<std::chrono::high_resolution_clock> end_t_;

    std::chrono::milliseconds step_;

   public:
    Timer(int step) : step_(step) {}
    ~Timer() {}

    inline void sleep_until() { std::this_thread::sleep_until(end_t_); }

    inline void update_next() {
        start_t_ = std::chrono::high_resolution_clock::now();
        end_t_ = start_t_ + step_;
    }

    static inline void sleep_for(int num_steps) {
        std::this_thread::sleep_for(std::chrono::milliseconds(num_steps));
    }
    static inline void sleep_for_us(int num_steps) {
        std::this_thread::sleep_for(std::chrono::microseconds(num_steps));
    }
};

//----------------------------
void wt_bldc_thread(int can_channle,char en_all,float dt);
void data_can_wt_anal(motor_measure_t *ptr,uint8_t buf_rx[8],uint8_t can_id);
//-------------------------------------------------------------------------

int can_init();
int can_init_sel(int channle);
int can_channel_send(int channel, uint32_t can_id, uint8_t *data, int len);
void mit_bldc_thread(char channle,char en_all,float dt);
void data_can_mit_anal(char channle,motor_measure_t *ptr,uint8_t buf_rx[8]);
void data_can_agicap_anal(char channle,motor_measure_t *ptr,uint8_t buf_rx[8]);
void motor_data_convert(float dt);

void mit_bldc_thread_rv(char socket_can,char en_all,float dt);
void RV_can_data_repack(char socket_can, CanRxMsg *RxMessage,uint8_t comm_mode);

//-----------------------------------------------------------------------
/// can_sel: SocketCAN 接口名；hand_sel: 0 左 / 1 右；从 motor_chassis[chassis_chan][chassis_motor] 读 set_q 作增益
int hand_update(std::string can_sel, int hand_sel, int chassis_chan, int chassis_motor);
//----------------------------------------------------------------------------
struct rc_data_t
{
    int16_t ch[4];
    uint16_t key_state;
    uint8_t rc_mode;
    uint16_t robot_id;
    uint8_t reserve[3];
};
void init_remote(void);
extern rc_data_t simple_rc;
void *Thread_RC(void *);
void *Thread_FT_Servo(void *);
