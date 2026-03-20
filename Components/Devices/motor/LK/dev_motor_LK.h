//
// Created by PC on 2025/10/31.
//

#pragma once

#include "motor_base.h"
#include "bsp_can.h"
#include <cstdint>

/*
 *  LK Motor Driver
 */

namespace Motor {
    class LKMotor : public Base {
    public:
        LKMotor() = default;
        ~LKMotor() override = default;

        enum ControlMode {
            Torque, Speed,
            Multi_Loop_Angle1, Multi_Loop_Angle2,
            Single_Loop_Angle1, Single_Loop_Angle2,
            Increment_Angle1, Increment_Angle2
        };

        enum Model {
            MODEL_DEFAULT, MS, MF, MG
        };

        enum SpinDirection {
            anticlockwise, //逆时针
            clockwise//顺时针
        };

        struct Param {
            uint8_t slave_id;
            bsp_can_e port;
            ControlMode mode;
            int16_t max_torque, max_speed;

        };

        struct LK_Motor_Err_Status {
            uint8_t  motorState, errState;
            uint8_t id;
            int8_t temperature;
            int16_t iq_or_power;
            int16_t speed;
            uint16_t encoder;
            unsigned int last_online_time;
        };

        struct Feedback {
            uint8_t id;
            int8_t temperature;
            int16_t iq_or_power;
            int16_t speed;
            uint16_t encoder;
        };

        LK_Motor_Err_Status status = { 0 };

        LKMotor(const char *name, const Model &model, const Param &param);

        void init() override;

        // Base Control
        void enable() override;
        void disable() override;
        void update(float output) override;
        void update_power(float current) override;
        void Torque_Control(int16_t torque) const;
        void Speed_Control(uint32_t speed) const;
        void Multi_Loop_Angle_Control1(int32_t angleControl) const;
        void Multi_Loop_Angle_Control2(int32_t angleControl) const;
        void Single_Loop_Angle_Control1(SpinDirection SpinDirection_Status, uint32_t angleControl) const;
        void Single_Loop_Angle_Control2(SpinDirection SpinDirection_Status, uint32_t angleControl) const;
        void Increment_Angle_Control1(int32_t angleIncrement) const;
        void Increment_Angle_Control2(int32_t angleIncrement) const;

        uint16_t ctrl_id = 0, feedback_id = 0;
        Feedback feedback_ = Feedback();
        char name_[128] = { 0 };
    private:
        Model model_ = MODEL_DEFAULT;
        Param param_ = Param();
    };
}

#ifdef __cplusplus
extern "C" {
#endif

    void dev_LK_motor_can_callback(bsp_can_msg_t *msg);
    void dev_LK_motor_task(void *arg);

#ifdef __cplusplus
}
#endif