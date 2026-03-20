//
// Created by fish on 2024/11/15.
//

#include "dev_motor_dji.h"

#include <cmath>
#include <cstdio>

#include "bsp_can.h"
#include "bsp_def.h"
#include "bsp_time.h"
#include <cstring>

using namespace Motor;

//constexpr 关键字，在编译时，就已经运算完成，提高性能
static constexpr uint16_t ctrl_id_map[] = { 0x2ff, 0x1ff, 0x2fe, 0x1fe, 0x200 };//控制(广播)id数组
static constexpr size_t ctrl_id_map_size = sizeof(ctrl_id_map) / sizeof(uint16_t);//控制(广播)id数量

/*!
 * @brief 控制(广播)id选择
 * @param x 控制(广播)id
 * @return 控制(广播)id在ctrl_id_map数组中的位置
 */
static uint8_t id_trans(uint16_t x) {
    for(uint8_t i = 0; i < ctrl_id_map_size; i++) if(ctrl_id_map[i] == x) return i;
    BSP_ASSERT(false); return 0;
}

// Device Class Ptr & Device Cnt (以 can_e 分类，保证一条 can 总线上的设备 id 不冲突)
static DJIMotor* device_ptr[BSP_CAN_ENUM_SIZE][DJI_MOTOR_LIMIT];//创建DJIMotor类的数组指针
static uint8_t device_cnt[BSP_CAN_ENUM_SIZE];
static uint8_t can_tx_buf[BSP_CAN_ENUM_SIZE][ctrl_id_map_size + 1][8];
static bool ctrl_id_used[BSP_CAN_ENUM_SIZE][ctrl_id_map_size + 1];//构建数组，存储使用了哪个控制(广播)id

/*!
 * @brief 电机参数初始化
 * @param name 电机名称
 * @param model 电机类型的枚举
 * @param param 电机的id，接口，模式配置
 * @param power_param 功率模型系数
 * @param power_control 是否进行功率控制
 * @return 无
 */
DJIMotor::DJIMotor(const char *name, const Model &model, const Param &param, const power_param &power_param, bool power_control)
                    : model_(model), param_(param), output_(0)
                    /*model_(model), param_(param), output_(0)...这是初始化列表，在构造函数时，直接初始化，const，引用类的参数必须使用*/
{
    BSP_ASSERT(model == GM6020 or model == M3508 or model == M2006);//检测电机类型
    BSP_ASSERT(0 <= param.port and param.port < BSP_CAN_ENUM_SIZE);//检测can总线

    power_control_ = power_control;
    power_param_= power_param;

    // GM6020电机初始化
    strcpy(name_, name);
    if(model == GM6020) {
        BSP_ASSERT(1 <= param.id and param.id <= 7);//检测id是否正确
        BSP_ASSERT(param.mode == CURRENT or param.mode == VOLTAGE);//检测电机模式是否正确
        if(param.mode == VOLTAGE) {
            ctrl_id = param.id < 5 ? 0x1ff : 0x2ff;//分配控制(广播)id，具体查看电机手册
        }
        if(param.mode == CURRENT) {
            ctrl_id = param.id < 5 ? 0x1fe : 0x2fe;//同上
        }
        feedback_id = 0x204 + param.id;//分配反馈id
    }
    //M3508或M2006电机初始化，解释同上
    if(model == M3508 || model == M2006) {
        BSP_ASSERT(1 <= param.id and param.id <= 8);
        // WARNING: M3508 (C620) 仅支持电流控制模式，请不要填写 VOLTAGE 迷惑自己，为了保证一致性，这将导致下面的 ASSERT 死循环。
        BSP_ASSERT(param.mode == CURRENT);
        ctrl_id = param.id < 5 ? 0x200 : 0x1ff;
        feedback_id = 0x200 + param.id;
    }

    device_ptr[param.port][device_cnt[param.port] ++] = this;//赋值DJIMotor类的地址
    ctrl_id_used[param.port][id_trans(ctrl_id)] = true;//使能控制(广播)id
}

/*!
 * @brief 电机接口初始化
 * @param 无
 * @return 无
 */
void DJIMotor::init() {
    // Can Register
    bsp_can_set_callback(param_.port, feedback_id, dev_dji_motor_can_callback);
    // Enable the motor
    enable();
}

/*!
 * @brief 电机接口初始化
 * @param output 传输值
 * @return 无
 */
void DJIMotor::update(float output) {
    if(!enabled_) return;//判断电机是否使能
    output_ = output;
    uint8_t cid = id_trans(ctrl_id), mid = param_.id < 5 ? param_.id : param_.id - 4;
    //static_cast<新类型>(表达式)用于在编译时进行类型转换，编译器会检查转换的合理性，比C语言的直接转换更安全
    can_tx_buf[param_.port][cid][(mid - 1) << 1] = static_cast <int16_t> (output) >> 8;//发送output高8位
    can_tx_buf[param_.port][cid][(mid - 1) << 1 | 1] = static_cast <int16_t> (output) & 0xff;//发送output后8位
}

//Pin(W) = Pm(W) + k0 + k1×|扭矩|² + k2×ω² + k3×扭矩×ω + k4×|扭矩|
/*!
 * @brief 电机接口初始化
 * @param current 目标电流值
 * @return 无
 */
void DJIMotor::update_power(float current) {
    power = current * power_param_.current_to_toque * status.speed * power_param_.speed_cut / 9.55f +
            power_param_.k0 +
            power_param_.k1 * current * power_param_.current_to_toque * current * power_param_.current_to_toque +
            power_param_.K2 * status.speed * power_param_.speed_cut * status.speed * power_param_.speed_cut +
            power_param_.k3 * current * power_param_.current_to_toque * status.speed * power_param_.speed_cut +
            power_param_.k4 * std::fabs(current * power_param_.current_to_toque);
}


/*!
 * @brief 电机反馈参数和output输出置0
 * @param 无
 * @return 无
 */
void DJIMotor::clear() {
    update(0);
    status.angle = status.current = status.speed = status.temperature = 0;
}

/*!
 * @brief 电机使能
 * @param 无
 * @return 无
 */
void DJIMotor::enable() {
    if(enabled_) return;
    enabled_ = true;
}

/*!
 * @brief 电机不使能，且电机反馈参数和output输出置0
 * @param 无
 * @return 无
 */
void DJIMotor::disable() {
    if(!enabled_) return;
    clear();
    enabled_ = false;
}

/*!
 * @brief 电机的回调函数
 * @param msg CAN 消息接收类
 * @return 无
 */
void dev_dji_motor_can_callback(bsp_can_msg_t *msg) {
    if(!device_cnt[msg->port]) return;//判断电机参数是否初始化

    DJIMotor *p = nullptr;//定义一个类指针为空
    for(uint8_t i = 0; i < device_cnt[msg->port]; i++) {
        if(device_ptr[msg->port][i]->feedback_id == msg->header.StdId) {//判断是否为当前电机的反馈id
            p = device_ptr[msg->port][i];//地址赋值
            break;
        }
    }
    if(p == nullptr) return;

    uint8_t *s = msg->data;

    //具体看手册，不解释
    p->feedback_.angle = static_cast <int16_t> (s[0] << 8 | s[1]);//角度
    p->feedback_.speed = static_cast <int16_t> (s[2] << 8 | s[3]);//角速度
    p->feedback_.current = static_cast <int16_t> (s[4] << 8 | s[5]);//电流
    p->feedback_.temp = s[6];//温度

    p->status.angle = p->feedback_.angle;
    p->status.speed = p->feedback_.speed;
    p->status.current = p->feedback_.current;
    p->status.temperature = p->feedback_.temp;
    p->status.torque = p->status.current * p->power_param_.current_to_toque;

    p->status.last_online_time = bsp_time_get_ms();//系统当前时间

//    Pin(W) = Pm(W) + k0 + k1×|扭矩|² + k2×ω² + k3×扭矩×ω + k4×|扭矩|
     p->now_power = p->status.torque * p->status.speed * p->power_param_.speed_cut / 9.55f +
                    p->power_param_.k0 +
                    p->power_param_.k1 * p->status.torque * p->status.torque +
                    p->power_param_.K2 * p->status.speed * p->power_param_.speed_cut * p->status.speed * p->power_param_.speed_cut +
                    p->power_param_.k3 * p->status.torque * p->status.speed * p->power_param_.speed_cut +
                    p->power_param_.k4 *  std::fabs(p->status.torque);
}


/*!
 * @brief 发送电机控制参数的任务
 * @param msg CAN 消息接收类
 * @return 无
 */
void dev_dji_motor_task(void *arg) {
    UNUSED(arg);//UNUSED(arg); 是一个宏或标识，用于告诉编译器："这个参数是我故意不使用的，不要产生警告"因为该项目已开启 `-Werror` 编译选项，任何警告都会被视为错误。
    while(true) {
        for(uint8_t i = 0; i < BSP_CAN_ENUM_SIZE; i++) {
            if(!device_cnt[i]) continue;
            // Send Control Message
            for(uint8_t j = 0; j < ctrl_id_map_size; j++) {
                if(ctrl_id_used[i][j]) {
                    bsp_can_send(static_cast <bsp_can_e> (i), ctrl_id_map[j], can_tx_buf[i][j]);
                }
            }
        }
        // For freertos tasks, a delay of 1ms is important.
        osDelay(1);
    }
}