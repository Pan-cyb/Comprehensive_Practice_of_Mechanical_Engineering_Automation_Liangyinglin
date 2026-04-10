//
// Created by 0 on 2026/4/9.
//

#ifndef F401_6CH_PWM_RTOS_APP_H
#define F401_6CH_PWM_RTOS_APP_H
#include "Servo/ServoManager.h"
#include "usart.h"
#include "stm32f4xx_hal.h"

class app
{
#define UART1_RECV_BUFF_LEN 43

public:
    static app &Instance(); //

    void Init();

    void StartTask6CHPWM();

    void UART_RxCpltCallback(UART_HandleTypeDef *huart);

private:
    ServoManager servoManager;

    volatile uint8_t NewSettingFlag = 0;

    uint8_t UART1RecvBuff[UART1_RECV_BUFF_LEN];
};

#endif //F401_6CH_PWM_RTOS_APP_H
