//
// Created by fish on 2024/11/17.
//

#ifndef APP_MSG_H
#define APP_MSG_H

#include <cstdint>
#include <initializer_list>
#include "bsp_uart.h"
#include "app_conf.h"

/*!
 * 通过 Vofa+ 的 Justfloat 协议发送调试数据
 * @param e 串口枚举类
 * @param f 待发送数据列表 (数据需为 float 或 double)
 * @note app_msg_vofa_send(E_UART_DEBUG, { data1, data2, data3 });
 */
void app_msg_vofa_send(bsp_uart_e e, std::initializer_list<double> f);

#ifdef USE_DUAL_CONTROLLER

struct app_msg_chassis_to_gimbal_rc {
    int16_t rc_r[2];
    int8_t s_l;
    int8_t s_r;
    uint32_t reserved : 16;
} __attribute__((packed));

struct app_msg_chassis_to_gimbal_Keyboard {
    int16_t mouse_x,mouse_y;
    int8_t  mouse_l, mouse_r;
    uint16_t keyboard;
} __attribute__((packed));

struct app_msg_gimbal_to_chassis {
    float yaw_motor_angle, yaw_ins;
} __attribute__((packed));

struct app_msg_gimbal_to_chassis_flag {
    bool init_finish;
} __attribute__((packed));

struct Struct_Powermeter_UART_Data {
    uint8_t Frame_Header;
    float Current;
    float Voltage;
    float Power;
    uint8_t Checksum;
} __attribute__((packed));

#endif

#endif //APP_MSG_H