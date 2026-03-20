//
// Created by fish on 2025/1/3.
//

#include "ctrl_pid.h"

#define Limit(input, max) { input = input > max ? max : (input < -max ? -max : input); }

using namespace Controller;

/*!具有改进空间，后面有需要会更改
 * @brief pid输出计算
 * @param current 当前值
 * @param target 目标值
 * @return pid计算后的结果
 */
float PID::update(float current, float target) {
	err[2] = err[1], err[1] = err[0], err[0] = target - current;
	p_out =  Kp_ * err[0];
	i_out += Ki_ * err[0];
	d_out =  Kd_ * (err[0] - err[1]);
	Limit(i_out, iout_limit_);
	out = p_out + i_out + d_out;
	Limit(out, out_limit_);
	return static_cast <float> (out);
}

/*!
 * @brief pid中间参数清0
 * @param 无
 * @return 无
 */
void PID::clear() {
	err[0] = err[1] = err[2] = p_out = i_out = d_out = out = 0;
}

