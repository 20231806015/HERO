//
// Created by fish on 2025/1/3.
//

#pragma once
#include "controller_base.h"
#include "ctrl_pid.h"

namespace Controller {
	class MotorBasePID : public Base {
	public:
		typedef enum {
			PID_NONE  = 0b00,
			PID_SPEED = 0b01,
			PID_ANGLE = 0b10,
		    PID_PARATAXIS = 0b11
		} Mode;
		MotorBasePID() = default;
		~MotorBasePID() override = default;
	    /*std::unique_ptr <参数> 智能指针 这里不多赘述，只需知道与指针的效果差不多，但不能随意指定其他地址变量，除非使用std::move(变量)进行移动，
	    想要了解的更多，请上网查找*/
		MotorBasePID(uint8_t mode, std::unique_ptr <PID> speed, std::unique_ptr <PID> angle)
			: mode_(mode), speed_(std::move(speed)), angle_(std::move(angle))
		{
			type = "MotorBasePID";
		}
		void clear() const;
		float update(float current, float target) override { return 0; };//无用，返会0
		float update(const MotorController *motor, float target) override;
	private:
		uint8_t mode_ = 0;
		std::unique_ptr <PID> speed_, angle_;
	};
}
