//
// Created by fish on 2024/11/17.
//

#include "app_gimbal.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <distance_functions.h>

#include "alg_filter.h"
#include "alg_quaternion_ekf.h"
#include "app_ins.h"
#include "app_motor.h"
#include "app_msg.h"
#include "app_sys.h"
#include "app_vision.h"
#include "bsp_rc.h"
#include "bsp_time.h"
#include "ctrl_motor_base_pid.h"
#include "ctrl_pid.h"
#include "dev_motor_dji.h"
#include "sys_task.h"

#ifdef COMPILE_GIMBAL

#define multi_shot_count 50

using namespace Motor;

DJIMotor yaw("gimbal_yaw", DJIMotor::GM6020, { 0x01, E_CAN1, DJIMotor::VOLTAGE }, {0}, false);
Controller::PID yaw_angle_init(20, 0, 0.01, 25000, 0);
Controller::PID yaw_speed(145, 3, 0, 25000, 20000);
Controller::PID yaw_angle(11, 0, 0, 720, 0);

DJIMotor pit("gimbal_pit", DJIMotor::GM6020, { 0x02, E_CAN1, DJIMotor::VOLTAGE }, {0}, false);
Controller::PID pit_speed(115, 2, 0, 25000, 20000);
Controller::PID pit_angle(9, 0, 0, 180, 0);

Controller::PID m_trigger_location(5, 0, 0.2, 1600, 0);

MotorController m_trigger(std::make_unique <DJIMotor>(
    "trigger",
    DJIMotor::M2006,
    (DJIMotor::Param) {.id = 0x03,.port = E_CAN1,.mode = DJIMotor::CURRENT},
    (power_param){0},
    false
));

MotorController m_left_shoot(std::make_unique <DJIMotor>(
    "trigger",
    DJIMotor::M3508,
    (DJIMotor::Param) {.id = 0x01,.port = E_CAN1,.mode = DJIMotor::CURRENT},
    (power_param){0},
    false
));

MotorController m_right_shoot(std::make_unique <DJIMotor>(
    "trigger",
    DJIMotor::M3508,
    (DJIMotor::Param) {.id = 0x02,.port = E_CAN1,.mode = DJIMotor::CURRENT},
    (power_param){0},
    false
));

LowPassFilter pit_filter(100);
fire_fsm shoot(4);

app_msg_chassis_to_gimbal_rc chassis_rc;// 从底盘接收遥控器的消息（遥控器信号）
app_msg_chassis_to_gimbal_Keyboard chassis_keyboard;// 从底盘接收键鼠的消息（遥控器信号）
void msg_recv_from_chassis_rc(bsp_can_msg_t *msg) {
    memcpy(&chassis_rc, msg->data, sizeof chassis_rc);// 解析CAN消息到chassis_rc结构体
}

void msg_recv_from_chassis_keyboard(bsp_can_msg_t *msg) {
    memcpy(&chassis_keyboard, msg->data, sizeof chassis_keyboard);// 解析CAN消息到chassis_keyboard结构体
}
// 计算角度差（将差值限制在[-180, 180]）
static float degree_delta(float current, float target) {
    float dt = target - current;
    // 0 - 359
    if(dt >  180) dt -= 360;
    if(dt < -180) dt += 360;
    return dt;
}

const auto ins = app_ins_data();   // IMU数据（姿态角、角速度）
const auto aim = vision::data();// 视觉模块数据（自瞄目标信息）
const auto vis_gimbal = vision::vision_to_gimbal();
vision::GimbalToVision gimbal_to_vis = {};


// 云台目标角度与输出
float yaw_target = 0, pit_target = 0;
float yaw_output = 0, pit_output = 0;
float yaw_reserve = 0;
float yaw_lst_angle = 0; // 上一次偏航角（用于积分）
float yaw_sum_angle = 0;  // 偏航角累积（可能用于积分控制）
float yaw_location_now, yaw_location_last = 0, apart = 0;
int8_t yaw_rc_control = 0;//执行遥控器控制
float m_trigger_update = 0;
float m_trigger_angle_per = 0;
bool turning = false;
uint16_t trigger_num = 0;
// 向底盘发送云台状态（通过CAN总线）
void send_msg_to_chassis() {
    app_msg_gimbal_to_chassis pkg = {};
    app_msg_gimbal_to_chassis_flag pkg_flag = {};
    pkg.yaw_motor_angle = yaw.status.angle;// 当前云台电机角度
    pkg.yaw_ins = ins->yaw;                // IMU测量的偏航角
    pkg_flag.init_finish = init_finish;
    bsp_can_send(E_CAN2, 0x122, reinterpret_cast <uint8_t *> (&pkg));
    bsp_can_send(E_CAN2, 0x125, reinterpret_cast <uint8_t *> (&pkg_flag));
}

void fire_fsm::TIM_Calculate_PeriodElapsedCallback() {
    switch(chassis_rc.s_l)
    { case -1:   m_left_shoot.update(-5500);
        m_right_shoot.update(5500);
        break;
    case 0:      m_left_shoot.update(0);
            m_trigger.update(0);
            m_right_shoot.update(0);
        Set_Status(fire_flag_disable);
        break;
    case 1:      m_left_shoot.update(-5500);
        m_right_shoot.update(5500);
        break;
    default:
        break;
    }
    if(chassis_rc.s_l ) {
        switch(Now_Status_Serial) {
        case fire_flag_disable:
        {
            m_trigger.update(0);
            if (chassis_rc.s_r || chassis_keyboard.mouse_l) {
                Set_Status(fire_flag_cease_fire);
            }
            break;
        }
        case fire_flag_single_shot:
        {
            m_trigger_update = m_trigger_location.update(m_trigger.angle, m_trigger_angle_per);
            m_trigger.update(m_trigger_update);
            if(fabs(std::fabs(m_trigger.angle - m_trigger_angle_per)) < 36.0f)  {
                status[Now_Status_Serial].Count_Time++;
                if(status[Now_Status_Serial].Count_Time > 50) {
                    Set_Status(fire_flag_disable);
                    m_trigger_location.clear();
                    m_trigger_angle_per = 0;
                }
            }
            else {
                status[Now_Status_Serial].Count_Time = 0;
            }
            break;
        }
        case fire_flag_multi_shot:
        {
            if (chassis_rc.s_r || chassis_keyboard.mouse_l) {
                m_trigger.update(-500);  // 持续触发
            } else {
                // 鼠标左键松开，停止连发，返回待射击状态
                m_trigger.update(0);
                Set_Status(fire_flag_disable);
                trigger_num = (m_trigger_angle_per - m_trigger.angle) / 60.0f * 19.20321;
            }
            break;
        }
        case fire_flag_cease_fire:
        {
            status[Now_Status_Serial].Count_Time++;
            if (chassis_rc.s_r|| chassis_keyboard.mouse_l) {
                // 鼠标左键按住：判断是否达到长按阈值
                if (status[Now_Status_Serial].Count_Time >= multi_shot_count) {
                    // 长按进入连发状态l
                    Set_Status(fire_flag_multi_shot);
                    m_trigger_angle_per = m_trigger.angle;
                }
            }
            else {
                // 鼠标左键松开：判断是否为短按（单发）
                if (status[Now_Status_Serial].Count_Time > 0 && status[Now_Status_Serial].Count_Time < multi_shot_count) {
                    // 短按进入单发状态（仅射击一次）
                    Set_Status(fire_flag_single_shot);
                    m_trigger_angle_per = m_trigger.angle - 60.0f * 19.20321;
                }
                else {
                        // 无操作超时，返回禁用状态
                    Set_Status(fire_flag_disable);
                }
            }
            m_trigger.update(0);
            break;
        }
        default:
            Set_Status(fire_flag_disable);
        }
    }
}

static void app_shoot() {
    switch(chassis_rc.s_l)
    { case -1:   m_left_shoot.update(-5500);
        m_right_shoot.update(5500);
        break;
    case 0:      m_left_shoot.update(0);
        m_right_shoot.update(0);
        break;
    case 1:      m_left_shoot.update(-5500);
        m_right_shoot.update(5500);
        break;
    default:
        break;
    }
    if(chassis_rc.s_l == 1) {
        switch(chassis_rc.s_r) {
        case -1:  m_trigger.update(-500);
            break;
        case 0:      m_trigger.update(0);
            break;
        case 1:      m_trigger.update(500);
            break;
        default:
            break;
        }
    }
    else {
        m_trigger.update(0);
    }
}

float lst_aim_yaw = 0, lst_aim_pit = 0;

// 静态任务，在 CubeMX 中配置
void app_gimbal_task(void *args) {
    // Wait for system init.
    while(!app_sys_ready()) OS::Task::SleepMilliseconds(10);

    OS::Task::SleepSeconds(3);

#ifdef USE_DUAL_CONTROLLER
    bsp_can_set_callback(E_CAN2, 0x123, msg_recv_from_chassis_rc);
    bsp_can_set_callback(E_CAN2, 0x124, msg_recv_from_chassis_keyboard);
#endif
    uint8_t yaw_count = 0;
    // 初始化目标角度为当前IMU角度
    pit_target = 0; // 俯仰初始角度为0（水平）

    OS::Task::SleepMilliseconds(500);

    int count = 0;// 用于调试信息发送频率控制

    bool aimed = false; // 自瞄是否激活标志
    int aim_count = 0;// 自瞄状态稳定计数器

    int freq = 0;       // 视觉数据接收频率
    int freq_count = 0;// 频率计数器

    while(true) {
        // 每1000次循环计算一次视觉数据接收频率
        if(++freq_count == 1000) {
            freq = aim->recv_count;
            aim->recv_count = 0;
            freq_count = 0;
        }

        /* Yaw Control */
        if(yaw_rc_control == 0) {
            yaw_output = static_cast<int16_t>(yaw.status.angle + 4096) % 8096;
            yaw_output = yaw_angle_init.update(yaw_output, 4000);
            yaw.update(yaw_output);
            yaw_count ++;
            yaw_reserve += yaw.status.angle;
            if(yaw_count == 5) {
                if(yaw.status.angle == yaw_reserve / 5) {
                    yaw_rc_control = 1;
                    yaw_target = ins->yaw; // 初始化目标角度为当前IMU角度
                    yaw_count = 0;
                    yaw_reserve = 0;
                }
                else {
                    yaw_count = 0;
                    yaw_reserve = 0;
                }
            }
        }
        else {
            if(turning == false) {
                yaw_target -= static_cast <float> (chassis_rc.rc_r[0]) * 0.008f; // 左右摇杆控制偏航
            }
            yaw_sum_angle += degree_delta(yaw_lst_angle, ins->yaw);// 计算偏航角累积（用于积分控制）
            yaw_lst_angle = ins->yaw;
           //一键掉头
            if(chassis_keyboard.keyboard & 0x20 && turning == false) {
                turning = true;
                yaw_target = yaw_sum_angle + 180;
            }
            if(turning == true) {
                yaw_count ++;
                yaw_reserve += degree_delta(yaw_lst_angle, ins->yaw);
                if(yaw_count == 100) {
                    if(yaw_reserve / 100 == 0) {
                        turning = false;
                        yaw_count = 0;
                        yaw_reserve = 0;
                    }
                    else {
                        yaw_count = 0;
                        yaw_reserve = 0;
                    }
                }
            }
            yaw_output = yaw_target;
            yaw_output = yaw_angle.update(yaw_sum_angle, yaw_output);
            yaw_output = yaw_speed.update(static_cast <float> (ins->raw.gyro[2] * 180.0 / M_PI), yaw_output);
            yaw.update(-yaw_output);
        }

        /* Pitch Control */
        pit_target -= static_cast <float> (chassis_rc.rc_r[1]) * 0.0008f;// 上下摇杆控制俯仰
        if(pit_target < -23) pit_target = -23;
        if(pit_target >  25) pit_target =  25; // 限制俯仰角度范围

        pit_output = pit_target;
        pit_output = pit_angle.update(0.0f, degree_delta(ins->roll, pit_output));
        pit_output = pit_speed.update(static_cast <float> (ins->raw.gyro[0] * 180.0 / M_PI), pit_output);
        pit.update(static_cast <float> (pit_filter.update(pit_output, 0.001)));
        OS::Task::SleepMilliseconds(10);

        shoot.TIM_Calculate_PeriodElapsedCallback();
        //app_shoot();

        gimbal_to_vis.mode = 1;
        gimbal_to_vis.q[0] = QEKF_INS.q[0];
        gimbal_to_vis.q[1] = QEKF_INS.q[1];
        gimbal_to_vis.q[2] = QEKF_INS.q[2];
        gimbal_to_vis.q[3] = QEKF_INS.q[3];
        gimbal_to_vis.yaw = static_cast<float>(ins->yaw / 180.0f * M_PI);
        gimbal_to_vis.yaw_vel = static_cast<float>(ins->raw.gyro[2]);
        gimbal_to_vis.pitch = static_cast<float>(ins->roll / 180.0f * M_PI);
        gimbal_to_vis.pitch_vel = static_cast<float>(ins->raw.gyro[0]);
        gimbal_to_vis.bullet_speed = 18;
        gimbal_to_vis.bullet_count = 10;
        vision::send(gimbal_to_vis);

        if(vis_gimbal->pitch_vel > 1e-6 || vis_gimbal->yaw_vel > 1e-6) {
            yaw_target = vis_gimbal->yaw / PI * 180.0f;
            pit_target = vis_gimbal->pitch / PI * 180.0f;
        }

        // if(count)
            // vision::send(0, false);
        count ^= 1;
        // pitch 下正，yaw 右正

        // if(!aimed) {
        //     if(aim->activate) {
        //         if(++aim_count == 250)
        //             aimed = true, aim_count = 0;
        //     } else {
        //         aim_count = 0;
        //     }
        // } else {
        //     if(!aim->activate) {
        //         if(++aim_count == 250)
        //             aimed = false, aim_count = 0;
        //     } else {
        //         aim_count = 0;
        //     }
        // }
        //
        // if(aim->activate and chassis_rc.s_r == 1 and bsp_time_get_ms() - aim->time_stamp < 100) {
        //     // yaw_target = ins->yaw + aim->yaw;
        //     // pit_target = ins->roll + aim->pitch;
        //     yaw_target = aim->yaw, pit_target = -aim->pitch;
        // }
        //
        // lst_aim_yaw = aim->yaw, lst_aim_pit = aim->pitch;
        //
        // app_msg_vofa_send(E_UART_VISION, {
        //     m_trigger.angle,
        //     m_trigger_angle_per,
        //     m_trigger_update
        // });

        if(chassis_keyboard.keyboard & 0x8000)
        {
            HAL_NVIC_SystemReset();
            while(1);
        }

#ifdef USE_DUAL_CONTROLLER
        send_msg_to_chassis();
#endif

        OS::Task::SleepMilliseconds(1);
    }
}

void app_gimbal_init() {
    yaw.init(); pit.init();
    // m_trigger.init(); m_left_shoot.init(); m_right_shoot.init();
    // m_trigger.relax(); m_left_shoot.relax(); m_right_shoot.relax();

    m_trigger.add_controller(std::make_unique <Controller::MotorBasePID> (
        Controller::MotorBasePID::PID_SPEED,
        std::make_unique <Controller::PID> (10.0, 1.0, 0.0, 16384, 10000),
        nullptr
    ));
    m_trigger.init();
    m_trigger.use_extend_angle = true;
    m_trigger.use_degree_angle = true;

    m_left_shoot.add_controller(std::make_unique <Controller::MotorBasePID> (
        Controller::MotorBasePID::PID_SPEED,
        std::make_unique <Controller::PID> (15.0, 1.0, 0.0, 16384, 10000),
        nullptr
    ));
    m_left_shoot.init();

    m_right_shoot.add_controller(std::make_unique <Controller::MotorBasePID> (
        Controller::MotorBasePID::PID_SPEED,
        std::make_unique <Controller::PID> (15.0, 1.0, 0.0, 16384, 10000),
        nullptr
    ));
    m_right_shoot.init();

    vision::init();
}

#endif