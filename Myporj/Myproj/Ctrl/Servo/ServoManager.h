#ifndef SERVO_MANAGER_HPP
#define SERVO_MANAGER_HPP

#include "main.h"

// 对应原项目的偏置定义 （从实际角度到逻辑角度的转换偏置。舵机臂朝内与底板平行视作逻辑零度，逻辑角度和实际角度都以逆时针为正）
#define MOTOR_BIAS_VALUE_1    35
#define MOTOR_BIAS_VALUE_2    121
#define MOTOR_BIAS_VALUE_3    48
#define MOTOR_BIAS_VALUE_4    130
#define MOTOR_BIAS_VALUE_5    40
#define MOTOR_BIAS_VALUE_6    130

//舵机臂和舵机的齿轮装配的时候，是随机装的，所以偏置值是要自己根据实际情况一点点测试的。如果装配位置一样的话，偏置值就一样了。如果让所有舵机都到实际零位，然后再装舵机臂，这样才会统一。

class ServoManager
{
public:
    static void Init();

    static void UpdateAll(uint8_t *rawData);

    static int16_t Control(uint8_t chn,
                           float deg);

private:
    static float motorDegrees[6];
};

#endif
