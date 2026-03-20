//
// Created by fish on 2025/1/3.
//

#include "ctrl_motor_base_pid.h"

#include "app_motor.h"

using namespace Controller;

/*!
 * @brief pid计算(这里的pid运算将相当于在ctrl_pid.cc外套个壳，与其并无两样，不过这个算法中提供了功率控制的接口,不过目前没有启用，后续将会在此加入功率控制)
 * @param motor MotorController类的指针
 * @param target 目标值
 * @return pid计算值
 */
float MotorBasePID::update(const MotorController *motor, float target) {
    if((mode_ & PID_ANGLE) and angle_ != nullptr)
        target = angle_->update(motor->angle, target);//获取电机的角度值进行角度环计算
    if((mode_ & PID_SPEED) and speed_ != nullptr)
        target = speed_->update(motor->speed, target);//获取电机的速度值进行速度环计算
    if((mode_ & PID_PARATAXIS) and speed_ != nullptr and angle_ != nullptr) {

    }
    return target;
}

/*!
 * @brief pid中间参数清0
 * @param motor MotorController类的指针
 * @param target 目标值
 * @return pid计算值
 */
void MotorBasePID::clear() const {
    speed_->clear(); angle_->clear();
}

