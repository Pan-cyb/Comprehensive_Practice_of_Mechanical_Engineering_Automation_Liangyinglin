#include "ServoManager.h"
#include <string.h>
#include <stdlib.h>

float ServoManager::motorDegrees[6] = {0};

extern TIM_HandleTypeDef htim2; //
extern TIM_HandleTypeDef htim3; //
extern UART_HandleTypeDef huart1;

void ServoManager::Init()
{
    // Prime each channel to its bias position before enabling PWM output.
    for (uint8_t ch = 1; ch <= 6; ch++)
    {
        Control(ch, 0.0f);
    }

    //
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
}

int16_t ServoManager::Control(uint8_t chn,
                              float deg)
{
    float tempDeg;
    int16_t settingValue;

    if (deg > 30 || deg < -150)
        return 0; //
    switch (chn)
    {
        case 1: tempDeg = -1.0f * deg + MOTOR_BIAS_VALUE_1;
            break;
        case 2: tempDeg = 1.0f * deg + MOTOR_BIAS_VALUE_2;
            break;
        case 3: tempDeg = -1.0f * deg + MOTOR_BIAS_VALUE_3;
            break;
        case 4: tempDeg = 1.0f * deg + MOTOR_BIAS_VALUE_4;
            break;
        case 5: tempDeg = -1.0f * deg + MOTOR_BIAS_VALUE_5;
            break;
        case 6: tempDeg = 1.0f * deg + MOTOR_BIAS_VALUE_6;
            break;
        default: return 0;
    }
    settingValue = (int16_t) ((2000.0f / 180.0f) * tempDeg + 500.0f);

    if (chn <= 4)
        __HAL_TIM_SET_COMPARE(&htim2, (TIM_CHANNEL_1 + (chn - 1) * 4), settingValue);
    else
        __HAL_TIM_SET_COMPARE(&htim3, (TIM_CHANNEL_1 + (chn - 5) * 4), settingValue);

    return 1;
}

void ServoManager::UpdateAll(uint8_t *rawData)
{
    uint8_t tempstr[7];
    for (uint8_t ch = 1; ch <= 6; ch++)
    {
        memcpy(tempstr, rawData + (ch - 1) * 7, 6); //
        tempstr[6] = '\0';
        motorDegrees[ch - 1] = (float) atof((char *) tempstr);

        HAL_UART_Transmit_IT(&huart1, tempstr, 6);
        Control(ch, motorDegrees[ch - 1]);
    }
}



