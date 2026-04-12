//
// Created by fish on 2024/12/18.
//

#include "app_chassis.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "app_ins.h"
#include "app_motor.h"
#include "app_msg.h"
#include "app_sys.h"
#include "arm_math.h"
#include "bsp_can.h"
#include "bsp_rc.h"
#include "bsp_sys.h"
#include "bsp_time.h"
#include "ctrl_motor_base_pid.h"
#include "ctrl_pid.h"
#include "dev_motor_dji.h"
#include "sys_task.h"

/*
 *  全向轮
 *  ^ vy
 *  |       LU              RU
 *  |           / ------ \
 *  |           |        |
 *  |           |        |
 *  |           \ ------ /
 *  |       LD              RD
 *  O------------------------------> vx
 *
 *  不改变轮子正方向（默认为顺时针方向）
 *
 *  v_LU = rotate + vy * sqrt(2) + vx * sqrt(2)
 *  v_RU = rotate - vy * sqrt(2) + vx * sqrt(2)
 *  v_RD = rotate - vy * sqrt(2) - vx * sqrt(2)
 *  v_LD = rotate + vy * sqrt(2) - vx * sqrt(2)
 *
 *  对于全向轮步兵来说，该视图下 C板 在 LU 和 LD 之间
 */

#ifdef COMPILE_CHASSIS

using namespace Motor;

MotorController LU(std::make_unique <DJIMotor> (
    "chassis_left_up",
    DJIMotor::M3508,
    (DJIMotor::Param) { .id = 0x01, .port = E_CAN1, .mode = DJIMotor::CURRENT },
    (power_param) { .k0 = 0.624204409122467f, .k1 = 4.76481659989357e-12f, .K2 = 8.727654814720154e-05f, .k3 = 1.3001587390899658f, .k4 = 70.11034870147705f, .current_to_toque = 2.479207688483639e-5f, .speed_cut = 0.0520746310219994f },
    POWER_STATUS
));
MotorController RU(std::make_unique <DJIMotor> (
    "chassis_right_up",
    DJIMotor::M3508,
    (DJIMotor::Param) { .id = 0x02, .port = E_CAN1, .mode = DJIMotor::CURRENT },
    (power_param) { .k0 = 0.624204409122467f, .k1 = 4.76481659989357e-12f, .K2 = 8.727654814720154e-05f, .k3 = 1.3001587390899658f, .k4 = 70.11034870147705f, .current_to_toque = 2.479207688483639e-5f, .speed_cut = 0.0520746310219994f },
    POWER_STATUS
));
MotorController RD(std::make_unique <DJIMotor> (
    "chassis_right_down",
    DJIMotor::M3508,
    (DJIMotor::Param) { .id = 0x04, .port = E_CAN1, .mode = DJIMotor::CURRENT },
    (power_param) { .k0 = 0.624204409122467f, .k1 = 4.76481659989357e-12f, .K2 = 8.727654814720154e-05f, .k3 = 1.3001587390899658f, .k4 = 70.11034870147705f, .current_to_toque = 2.479207688483639e-5f, .speed_cut = 0.0520746310219994f },
    POWER_STATUS
));
MotorController LD(std::make_unique <DJIMotor> (
    "chassis_left_down",
    DJIMotor::M3508,
    (DJIMotor::Param) { .id = 0x03, .port = E_CAN1, .mode = DJIMotor::CURRENT },
    (power_param) { .k0 = 0.624204409122467f, .k1 = 4.76481659989357e-12f, .K2 = 8.727654814720154e-05f, .k3 = 1.3001587390899658f, .k4 = 70.11034870147705f, .current_to_toque = 2.479207688483639e-5f, .speed_cut = 0.0520746310219994f },
    POWER_STATUS
));
Controller::PID chassis_follow(8, 0, 0, 3000, 3000);

// 直角坐标系下的底盘速度，符合人类直觉，y 轴正方向为机体前进方向。
double vx = 0, vy = 0;
// 旋转速度
double rotate = 0;
//电机速度
double v_LU = 0, v_RU = 0, v_RD = 0, v_LD = 0, v_chassis_follow = 0;
int16_t yaw_location_now = 0;
//遥控器连接状态
bool rc_connect = true;
uint8_t rc_go_missing = 0;
uint32_t rc_time_now = 0;
uint32_t rc_time_last = 0;

#ifdef  POWER_CONTROL
//最大功率
float sum_power = 0;
float max_power = 120;
MotorController* motor_status[4] = {};
float temp_power[2] = {};
float damping = 0;
#endif

const auto rc = bsp_rc_data();//遥控器数据指针
const auto ins = app_ins_data();//IMU数据指针

//从云台接收消息
app_msg_gimbal_to_chassis gimbal;
app_msg_gimbal_to_chassis_flag gimbal_flag;
Struct_Powermeter_UART_Data get_power_data;
void msg_recv_from_gimbal(bsp_can_msg_t *msg) {
	memcpy(&gimbal, msg->data, sizeof gimbal);
}
void msg_recv_from_gimbal_flag(bsp_can_msg_t *msg) {
    memcpy(&gimbal_flag, msg->data, sizeof gimbal_flag);
}

void get_power(bsp_uart_e e, uint8_t *s, uint16_t l) {
    std::copy_n(s, sizeof get_power_data, reinterpret_cast <uint8_t *> (&get_power_data));
}

// 向云台发送消息（遥控器右侧摇杆和拨杆状态）
bool send_msg_to_gimbal() {
	app_msg_chassis_to_gimbal_rc pkg_rc = {};
    app_msg_chassis_to_gimbal_Keyboard pkg_keyboard = {};
	memcpy(pkg_rc.rc_r, rc->rc_r, 2 * sizeof(int16_t)); // 右侧摇杆原始数据
	pkg_rc.s_r = rc->s_r; // 右侧拨杆状态
    pkg_rc.s_l = rc->s_l; // 左侧拨杆状态
    pkg_rc.reserved = rc->reserved;
    pkg_keyboard.mouse_l = rc->mouse_l;
    pkg_keyboard.mouse_r = rc->mouse_r;
    pkg_keyboard.keyboard = rc->keyboard;
	bsp_can_send(E_CAN2, 0x123, reinterpret_cast <uint8_t *> (&pkg_rc)); // 发送CAN消息
    bsp_can_send(E_CAN2, 0x124, reinterpret_cast <uint8_t *> (&pkg_keyboard)); // 发送CAN消息
    return true;
}

// 云台电机零位角度（编码器原始值）
constexpr int16_t yaw_zero_position = 8096;

// 静态任务，在 CubeMX 中配置
void app_chassis_task(void *args) {
	// Wait for system init.
	while(!app_sys_ready()) OS::Task::SleepMilliseconds(10);

#ifdef USE_DUAL_CONTROLLER
    // 注册CAN回调，接收云台消息（ID 0x122）
	bsp_can_set_callback(E_CAN2, 0x122, msg_recv_from_gimbal);
    bsp_can_set_callback(E_CAN2, 0x125, msg_recv_from_gimbal_flag);
    bsp_uart_set_callback(E_UART_DEBUG, get_power);
#endif

	while(true) {
	    rc_time_now = rc->time_stamp;
	    if(rc_time_now == rc_time_last) {
	        rc_go_missing ++;
	    }
	    else {
	        rc_go_missing = 0;
	    }
	    if(rc_go_missing > 20) {
	        bsp_rc_clear_all();
	        rc_go_missing = 0;
	        rc_connect = false;
	    }
	    else {
	        rc_connect = true;
	    }
	    rc_time_last = rc_time_now;
		vx = -1.0 * rc->rc_l[0] * 6 , vy = -1.0 * rc->rc_l[1] * 6;// 左侧摇杆水平 -> vy（右为正）左侧摇杆垂直 -> vx（前为正）
	    rotate = rc->reserved * 3000.0 / 660.0;// 保留通道 -> 旋转速度
        // 2. 坐标变换：根据云台偏航角调整底盘运动方向
		auto theta = std::atan2(vy, vx), r = std::sqrt((vx * vx) + (vy * vy));
        double COMPENSATION_ANGLE = -1.5; // 例如0.1弧度，具体值需通过实验校准
		theta -= ((yaw_zero_position + static_cast <int16_t> (gimbal.yaw_motor_angle) + 8192) % 8192) * M_PI / 4096+ M_PI / 2+ COMPENSATION_ANGLE;
		vx = r * std::cos(theta), vy = r * std::sin(theta);
	    // 3.计算底盘跟随速度
	    if(gimbal_flag.init_finish == true) {
	        yaw_location_now = static_cast<int16_t>(gimbal.yaw_motor_angle + 4096) % 8192;
	        v_chassis_follow = chassis_follow.update(yaw_location_now, 4000);
	        if(fabs(chassis_follow.err[0]) < 20) v_chassis_follow = 0;
	    }
        // 4. 计算各电机目标速度（麦轮运动学模型）
	    if(rotate != 0) v_chassis_follow = 0;
	    v_LU = +vy + vx + rotate - v_chassis_follow;
	    v_RU = -vy + vx + rotate - v_chassis_follow;
	    v_RD = -vy - vx + rotate - v_chassis_follow;
	    v_LD = +vy - vx + rotate - v_chassis_follow;
	    //将正方向反转，速度赋值给电机的位置改变
        RU.update( v_LD);
        LU.update( v_RD);
        RD.update( v_LU);
        LD.update( v_RU);

	    //功率控制
#ifdef POWER_CONTROL
        motor_status[0] = &LU;
	    motor_status[1] = &RD;
	    motor_status[2] = &LD;
	    motor_status[3] = &RU;
	    for(auto & motor_status_ : motor_status) {
            sum_power += motor_status_->forecast_power;
	    }
        if(sum_power > max_power) {
            damping = max_power / sum_power;
            sum_power = 0;
            for(auto & motor_status_ : motor_status) {
                const float result = motor_status_->target();
                const float a = motor_status_->power_param_.k1;
                const float b = motor_status_->power_param_.k3 * motor_status_->speed * motor_status_->power_param_.speed_cut +
                                motor_status_->speed * motor_status_->power_param_.speed_cut / 9.55f +
                                (motor_status_->torque > 0 ? motor_status_->power_param_.k4 : -motor_status_->power_param_.k4);
                const float c = -damping * motor_status_->forecast_power +
                                motor_status_->power_param_.k0 +
                                motor_status_->power_param_.K2 * motor_status_->speed * motor_status_->power_param_.speed_cut * motor_status_->speed * motor_status_->power_param_.speed_cut;
                if(fabs(a) > 1e-6f) {
                    float disc = b * b - 4 * a * c;
                    if(disc < 0) {
                        motor_status_->power_output = 0;
                    }
                    else if(disc == 0) {
                        motor_status_->power_output = -b / (2 * a) / motor_status_->power_param_.current_to_toque;
                    }
                    else {
                        arm_sqrt_f32(disc, &disc);
                        if(result > 0) {
                            const float x = (-b + disc) / (2 * a) / motor_status_->power_param_.current_to_toque;
                            motor_status_->power_output = x > 16384 ? 16384 : x;
                        }
                        else {
                            const float x = (-b - disc) / (2 * a) / motor_status_->power_param_.current_to_toque;
                            motor_status_->power_output = x < -16384 ? -16384 : x;
                        }
                    }
                }
                else {
                    motor_status_->power_output = -c / b / motor_status_->power_param_.current_to_toque;
                }
                motor_status_->power_update(motor_status_->power_output);
            }
        }
        else {
            for(auto & motor_status_ : motor_status) {
                sum_power = 0;
                const float result = motor_status_->target();
                motor_status_->power_update(result);
            }
        }
#endif

#ifdef USE_DUAL_CONTROLLER
		send_msg_to_gimbal();// 向云台发送消息
#endif
        // 4. 发送电机目标值到VOFA+调试工具
	    // app_msg_vofa_send(E_UART_VISION, {
	    //     // max_power,
	    //     // get_power_data.Power,
	    //     // RD.forecast_power + LD.forecast_power + RU.forecast_power +LU.forecast_power,
	    //     // RD.now_power + LD.now_power + RU.now_power +LU.now_power,
	    //     // damping
	    // });

	    if(rc->keyboard & 0x8000)
	    {
	        send_msg_to_gimbal();
	        OS::Task::SleepMilliseconds(100);
	        bsp_sys_reset();
	        while(1);
	    }

		OS::Task::SleepMilliseconds(1);
	}
}

void app_chassis_init() {
    // 为每个电机配置速度环PID控制器
    LU.add_controller(std::make_unique <Controller::MotorBasePID> (
        Controller::MotorBasePID::PID_SPEED,
        std::make_unique <Controller::PID> (14.5, 0.08, 0.03, 16384, 1000),
        nullptr
    ));
    LD.add_controller(std::make_unique <Controller::MotorBasePID> (
        Controller::MotorBasePID::PID_SPEED,
        std::make_unique <Controller::PID> (14.5, 0.08, 0.03, 16384, 1000),
        nullptr
    ));
    RU.add_controller(std::make_unique <Controller::MotorBasePID> (
        Controller::MotorBasePID::PID_SPEED,
        std::make_unique <Controller::PID> (14.5, 0.08, 0.03, 16384, 1000),
        nullptr
    ));
    RD.add_controller(std::make_unique <Controller::MotorBasePID> (
        Controller::MotorBasePID::PID_SPEED,
        std::make_unique <Controller::PID> (14.5, 0.08, 0.03, 16384, 1000),
        nullptr
    ));
	LU.init(); LD.init(); RU.init(); RD.init();
//    LU.relax(); LD.relax(); RU.relax(); RD.relax();
}

#endif