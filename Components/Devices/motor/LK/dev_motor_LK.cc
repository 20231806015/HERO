//
// Created by PC on 2025/10/31.
//

#include "dev_motor_LK.h"

#include "bsp_def.h"
#include "bsp_time.h"
#include <cstring>

using namespace Motor;

static LKMotor *device_ptr[BSP_CAN_ENUM_SIZE];
static uint8_t device_cnt[BSP_CAN_ENUM_SIZE];

LKMotor::LKMotor(const char *name, const Model &model, const Param &param) : model_(model), param_(param){
    BSP_ASSERT(model == MS or model == MF or model == MG);
    BSP_ASSERT(0 <= param.port and param.port < BSP_CAN_ENUM_SIZE);
    ctrl_id = 0x140 + param.slave_id;
    feedback_id = 0x140 + param.slave_id;
    device_ptr[device_cnt[param.port] ++] = this;
}

void LKMotor::init() {
    bsp_can_set_callback(param_.port, feedback_id, dev_LK_motor_can_callback);
    enabled_ = true;
}

void LKMotor::enable() {
    if(enabled_) return;
    uint8_t msg[] = { 0x88, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    bsp_can_send(param_.port, ctrl_id, msg);
    enabled_ = true;
}

void LKMotor::disable() {
    if(!enabled_) return;
    uint8_t msg[] = { 0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    bsp_can_send(param_.port, ctrl_id, msg);
    enabled_ = false;
}

void LKMotor::update(float output) {

}

void LKMotor::update_power(float current) {

}

void LKMotor::Torque_Control(int16_t torque) const {
    BSP_ASSERT(param_.mode == Torque);
    if(!enabled_) return;
    uint8_t msg[8] = { 0 };
    msg[0] = 0xA1;
    msg[4] = torque & 0xFF;
    msg[5] = (torque >> 8) & 0xFF;
    bsp_can_send(param_.port, ctrl_id, msg);
}

void LKMotor::Speed_Control(uint32_t speed) const {
    BSP_ASSERT(param_.mode == Speed);
    if(!enabled_) return;
    uint8_t msg[8] = { 0 };
    int16_t const torque = param_.max_torque;
    msg[0] = 0xA2;
    msg[2] = torque & 0xFF;
    msg[3] = (torque >> 8) & 0xFF;
    msg[4] = speed & 0xFF;
    msg[5] = (speed >> 8) & 0xFF;
    msg[6] = (speed >> 16) & 0xFF;
    msg[7] = (speed >> 24) & 0xFF;
    bsp_can_send(param_.port, ctrl_id, msg);
}

void LKMotor::Multi_Loop_Angle_Control1(int32_t angleControl) const {
    BSP_ASSERT(param_.mode == Multi_Loop_Angle1);
    if(!enabled_) return;
    uint8_t msg[8] = { 0 };
    msg[0] = 0xA3;
    msg[4] = angleControl & 0xFF;
    msg[5] = (angleControl >> 8) & 0xFF;
    msg[6] = (angleControl >> 16) & 0xFF;
    msg[7] = (angleControl >> 24) & 0xFF;
    bsp_can_send(param_.port, ctrl_id, msg);
}

void LKMotor::Multi_Loop_Angle_Control2(int32_t angleControl) const {
    BSP_ASSERT(param_.mode == Multi_Loop_Angle2);
    if(!enabled_) return;
    uint8_t msg[8] = { 0 };
    uint16_t const maxSpeed = param_.max_speed;
    msg[0] = 0xA4;
    msg[2] = maxSpeed & 0xFF;
    msg[3] = (maxSpeed >> 8) & 0xFF;
    msg[4] = angleControl & 0xFF;
    msg[5] = (angleControl >> 8) & 0xFF;
    msg[6] = (angleControl >> 16) & 0xFF;
    msg[7] = (angleControl >> 24) & 0xFF;
    bsp_can_send(param_.port, ctrl_id, msg);
}

void LKMotor::Single_Loop_Angle_Control1(SpinDirection SpinDirection_Status, uint32_t angleControl) const {
    BSP_ASSERT(param_.mode == Single_Loop_Angle1);
    if(!enabled_) return;
    uint8_t msg[8] = { 0 };
    msg[0] = 0xA5;
    msg[1] = (SpinDirection_Status == anticlockwise) ? 0x01 : 0x00;
    msg[4] = angleControl & 0xFF;
    msg[5] = (angleControl >> 8) & 0xFF;
    msg[6] = (angleControl >> 16) & 0xFF;
    msg[7] = (angleControl >> 24) & 0xFF;
    bsp_can_send(param_.port, ctrl_id, msg);
}

void LKMotor::Single_Loop_Angle_Control2(SpinDirection SpinDirection_Status, uint32_t angleControl) const {
    BSP_ASSERT(param_.mode == Single_Loop_Angle2);
    if(!enabled_) return;
    uint8_t msg[8] = { 0 };
    uint16_t const maxSpeed = param_.max_speed;
    msg[0] = 0xA6;
    msg[1] = (SpinDirection_Status == anticlockwise) ? 0x01 : 0x00;
    msg[2] = maxSpeed & 0xFF;
    msg[3] = (maxSpeed >> 8) & 0xFF;
    msg[4] = angleControl & 0xFF;
    msg[5] = (angleControl >> 8) & 0xFF;
    msg[6] = (angleControl >> 16) & 0xFF;
    msg[7] = (angleControl >> 24) & 0xFF;
    bsp_can_send(param_.port, ctrl_id, msg);
}

void LKMotor::Increment_Angle_Control1(int32_t angleIncrement) const {
    BSP_ASSERT(param_.mode == Increment_Angle1);
    if(!enabled_) return;
    uint8_t msg[8] = { 0 };
    msg[0] = 0xA7;
    msg[4] = angleIncrement & 0xFF;
    msg[5] = (angleIncrement >> 8) & 0xFF;
    msg[6] = (angleIncrement >> 16) & 0xFF;
    msg[7] = (angleIncrement >> 24) & 0xFF;
    bsp_can_send(param_.port, ctrl_id, msg);
}

void LKMotor::Increment_Angle_Control2(int32_t angleIncrement) const {
    BSP_ASSERT(param_.mode == Increment_Angle2);
    if(!enabled_) return;
    uint8_t msg[8] = { 0 };
    uint16_t const maxSpeed = param_.max_speed;
    msg[0] = 0xA8;
    msg[2] = maxSpeed & 0xFF;
    msg[3] = (maxSpeed >> 8) & 0xFF;
    msg[4] = angleIncrement & 0xFF;
    msg[5] = (angleIncrement >> 8) & 0xFF;
    msg[6] = (angleIncrement >> 16) & 0xFF;
    msg[7] = (angleIncrement >> 24) & 0xFF;
    bsp_can_send(param_.port, ctrl_id, msg);
}
void dev_LK_motor_can_callback(bsp_can_msg_t* msg) {
    if(!device_cnt[msg->port]) return;

    LKMotor *p = nullptr;
    for(uint8_t i = 0; i < device_cnt[msg->port]; i++) {
        if(msg->header.StdId == device_ptr[i]->feedback_id) {
            p = device_ptr[i];
            break;
        }
    }

    if(p == nullptr) return;

    const auto s = msg->data;
    p->feedback_.id = s[0];
    p->feedback_.temperature = static_cast <int8_t> (s[1]);
    p->feedback_.iq_or_power = static_cast <int16_t> (s[3] << 8 | s[2]);
    p->feedback_.speed = static_cast <int16_t> (s[5] << 8 | s[4]);
    p->feedback_.encoder = s[7] << 8 | s[6];

    p->status.id = p->feedback_.id;
    p->status.temperature = p->feedback_.temperature;
    p->status.iq_or_power = p->feedback_.iq_or_power;
    p->status.speed = p->feedback_.speed;
    p->status.encoder = p->feedback_.encoder;
    p->status.last_online_time = bsp_time_get_ms();//系统当前时间
}