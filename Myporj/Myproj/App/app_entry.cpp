//
// Created by 0 on 2026/4/9.
//

#include "app_entry.h"
#include "app.h"

volatile uint8_t NewSettingFlag = 0;

extern "C" void StartTask6CHPWM(void *argument)
{
    (void) argument;

    app::Instance().StartTask6CHPWM();

}

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    app::Instance().UART_RxCpltCallback(huart);
}

// extern "C" void StartDefaultTask(void *argument)
// {
//     (void) argument;
// }
//
// extern "C" void StartTaskComm(void *argument)
// {
//     (void) argument;
// }
