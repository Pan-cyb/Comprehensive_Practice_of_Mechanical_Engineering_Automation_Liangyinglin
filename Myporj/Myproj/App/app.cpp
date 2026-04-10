//
// Created by 0 on 2026/4/9.
//

#include "app.h"
#include "cmsis_os.h"

extern UART_HandleTypeDef huart1;

void app::StartTask6CHPWM()
{
    ServoManager::Init(); //
    // HAL_UART_Transmit(&huart1, (uint8_t *) "Hello\r\n", 12, 1000);
    HAL_UART_Receive_IT(&huart1, UART1RecvBuff, UART1_RECV_BUFF_LEN);

    for (;;)

    {
        if (NewSettingFlag)
        {
            ServoManager::UpdateAll(UART1RecvBuff);
            NewSettingFlag = 0;
        }
        osDelay(10);
    }
}

void app::UART_RxCpltCallback(UART_HandleTypeDef *huart)
{

    if (huart->Instance == USART1)
    {
        NewSettingFlag = 1;
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); //
        HAL_UART_Receive_IT(&huart1, UART1RecvBuff, UART1_RECV_BUFF_LEN);
    }

}

app &app::Instance()
{
    static app app;
    return app;
}
