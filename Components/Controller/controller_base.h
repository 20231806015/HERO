//
// Created by fish on 2025/1/3.
//

#pragma once

#include <string>
#include <memory>

#include "motor_base.h"

class MotorController;//前向声明，之后会在 app_motor.h 中给出完整定义

namespace Controller {//创建命名空间
	class Base {
	public:
		std::string type;//给不同文件中的pid算法其不同的名称，好区分
	    //以下接在 motor_base.h 中讲解过，之后遇到相同的代码将不做解释
		virtual ~Base() = default;
		virtual float update(float current, float target) = 0;
		virtual float update(const MotorController *motor, float target) = 0;
	};
}
