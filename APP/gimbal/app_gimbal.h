//
// Created by fish on 2024/11/16.
//

#pragma once

#include "app_conf.h"
#include "app_fsm.h"

class fire_fsm : public Class_FSM {
public:
    explicit fire_fsm(uint8_t Status_Number) {
        Init(Status_Number);
    }
    void TIM_Calculate_PeriodElapsedCallback() override;
    ~fire_fsm() override = default;
private:
    enum fire_flag {
        fire_flag_disable = 0,
        fire_flag_single_shot = 1,
        fire_flag_multi_shot = 2,
        fire_flag_cease_fire = 3,
    };
};

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * 云台初始化 (随系统初始化调用)
 */
void app_gimbal_init();

/*!
 * 云台任务
 * @param args RTOS 任务参数
 */
void app_gimbal_task(void *args);

#ifdef __cplusplus
}
#endif