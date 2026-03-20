//
// Created by fish on 2025/1/3.
//

#include "ctrl_forward_feed.h"

using namespace Controller;

/*!
 * @brief 前馈控制(但是并没有启用，后续我将在此添加前馈算法)
 * @param current 当前值
 * @param target 目标值
 * @return 前馈控制输出
 */
float ForwardFeed::update(float current, float target) {
	return current + target;
}
