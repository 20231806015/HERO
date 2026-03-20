//
// Created by PC on 2025/10/26.
//

#ifndef APP_FSM_H
#define APP_FSM_H
#include <cstdint>

#define STATUS_MAX (10)

/**
 * @brief 状态所处阶段
 */
enum Enum_Status_Stage {
    Status_Stage_DISABLE = 0,
    Status_Stage_ENABLE = 1,
};

/**
 * @brief 状态结构体
 */
struct Struct_Status {
    Enum_Status_Stage status_stage;
    uint32_t Count_Time;
};

class Class_FSM {
public:
    virtual ~Class_FSM() = default;
    Struct_Status status[STATUS_MAX];
    void Init(uint8_t __Status_Number, uint8_t __Now_Status_Serial = 0) {
        if (__Status_Number > STATUS_MAX) __Status_Number = STATUS_MAX;
        Status_Number = __Status_Number;
        Now_Status_Serial = __Now_Status_Serial;
        // 所有状态全刷0
        for (int i = 0; i < Status_Number; i++)
        {
            status[i].status_stage = Status_Stage_DISABLE;
            status[i].Count_Time = 0;
        }
        // 使能初始状态
        status[__Now_Status_Serial].status_stage = Status_Stage_ENABLE;
    }

    inline uint8_t Get_Now_Status_Serial() {
        return (Now_Status_Serial);
    }


    inline void Set_Status(uint8_t Next_Status_serial) {
        // 失能当前状态, 计数器清零
        status[Now_Status_Serial].status_stage = Status_Stage_DISABLE;
        status[Now_Status_Serial].Count_Time = 0;
        // 转到下一个状态
        status[Next_Status_serial].status_stage = Status_Stage_ENABLE;
        Now_Status_Serial = Next_Status_serial;
    }

    virtual void TIM_Calculate_PeriodElapsedCallback() = 0;

protected:
    // 状态数量
    uint8_t Status_Number = 0;

    // FSM当前状态
    uint8_t Now_Status_Serial = 0;


};
#endif
