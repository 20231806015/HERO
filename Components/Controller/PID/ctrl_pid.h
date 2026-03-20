//
// Created by fish on 2025/1/3.
//

#pragma once
#include "controller_base.h"

//完善命名空间
namespace Controller {
	class PID : public Base {
	public:
		typedef struct {
			double Kp, Ki, Kd, out_limit, iout_limit;
		} pid_param_t;
		PID() = default;
		~PID() override = default;
		PID(double Kp, double Ki, double Kd, double out_limit, double iout_limit)
			: Kp_(Kp), Ki_(Ki), Kd_(Kd), out_limit_(out_limit), iout_limit_(iout_limit)//构造函数，相当于初始化
		{
			type = "PID";
		}
	    //explicit 防止隐形转换 也是构造函数，通过结构体初始化
		explicit PID(const pid_param_t& param)
			: Kp_(param.Kp), Ki_(param.Ki), Kd_(param.Kd), out_limit_(param.out_limit), iout_limit_(param.iout_limit)
		{
			type = "PID";
		}
		void clear();
		float update(float current, float target) override;
		float update(const MotorController *motor, float target) override { return 0; }//没用上，直接返回0
	    //将中间参数的参数清零，重新设置pid参数
		void set_para(const double Kp, const double Ki, const double Kd, const double out_limit, const double iout_limit) {
			Kp_ = Kp, Ki_ = Ki, Kd_ = Kd, out_limit_ = out_limit, iout_limit_ = iout_limit;
			clear();
		}
	// private:
		double Kp_, Ki_, Kd_, out_limit_, iout_limit_;
		double err[3]{}, p_out = 0, i_out = 0, d_out = 0, out = 0;
	};
}
