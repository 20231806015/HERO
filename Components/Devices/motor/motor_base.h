//
// Created by fish on 2024/11/15.
//

#pragma once

typedef struct {
    float speed, angle, current, torque, temperature;
    unsigned int last_online_time;
} MotorStatus;//定义电机状态的结构体，储存电机的返回值

struct power_param {
    float k0, k1, K2, k3, k4, current_to_toque, speed_cut;
};

//定义电机的命名空间
namespace Motor {
    //创建一个基类
    class Base {
    public:
        virtual ~Base() = default;//默认虚析构函数
        virtual void init() = 0;//创建纯虚函数，方便子类可以重写
        virtual void enable() = 0;//创建纯虚函数，方便子类可以重写
        virtual void disable() = 0;//创建纯虚函数，方便子类可以重写
        virtual void update(float output) = 0;//创建纯虚函数，方便子类可以重写
        virtual void update_power(float current) = 0;
        MotorStatus status = MotorStatus();
        bool power_control_ = false;
        power_param power_param_ = {};
        float power = 0, now_power = 0;

        // 保护空间，只有分类和子类可以调用，外部不允许调用
    protected:
        bool enabled_ = false;//是否使能
    };
}