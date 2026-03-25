#include "usart.h"
#include "Motor.h"
#include "Servo.h"
#include <stdio.h>
#include <string.h>

#define UNIT_PWM 3  // 与main.c中保持一致

// 全局变量声明（main.c中定义的全局变量）
extern uint8_t Arc_Pwm, Arc_LeftLimit, Arc_RightLimit;

// 串口接收缓冲区（仅支持字符串指令）
uint8_t uart_recv_buf[UART_RECV_BUF_LEN] = {0};
uint8_t uart_recv_idx = 0;      // 接收缓冲区索引
uint8_t uart_recv_complete = 0; // 指令接收完成标志（收到换行符）

// ========== USART3 初始化（核心指令接收） ==========
void Uart_Init(void)
{
    // 1. 使能时钟：USART3(APB1) + GPIOB(APB2)
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    // 2. 配置GPIO（PB10-TX，PB11-RX）
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    // 3. 配置USART3
    USART_InitTypeDef USART_InitStructure;
    USART_InitStructure.USART_BaudRate = 115200;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART3, &USART_InitStructure);

    // 4. 配置串口中断
    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    // 5. 使能USART3及接收中断
    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART3, ENABLE);
}

// ========== USART3 发送函数 ==========
void Uart_SendChar(uint8_t ch)
{
    while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);
    USART_SendData(USART3, ch);
}

void Uart_SendString(char *str)
{
    while (*str != '\0')
    {
        Uart_SendChar(*str);
        str++;
    }
}

// ========== 核心：字符串指令解析 ==========
void Uart_ParseStringCmd(char *cmd)
{
    // 如果是摄像头的TARGET视觉信息，直接跳过不处理
    if (strncmp(cmd, "TARGET", 6) == 0 || strncmp(cmd, "target", 6) == 0)
    {
        return; 
    }

    // 转大写（兼容Python小写指令）
    for (int i = 0; cmd[i] != '\0'; i++)
    {
        if (cmd[i] >= 'a' && cmd[i] <= 'z')
            cmd[i] -= 32;
    }

    // 指令匹配与执行
    if (strcmp(cmd, "FORWARD") == 0)
    {
        Car_Forward(500);
        Uart_SendString("Car Forward\r\n");
    }
    else if (strcmp(cmd, "BACKWARD") == 0)
    {
        Car_Backward(500);
        Uart_SendString("Car Backward\r\n");
    }
    else if (strcmp(cmd, "LEFT") == 0)
    {
        Car_TurnLeft(500);
        Uart_SendString("Car Turn Left\r\n");
    }
    else if (strcmp(cmd, "RIGHT") == 0)
    {
        Car_TurnRight(500);
        Uart_SendString("Car Turn Right\r\n");
    }
    else if (strcmp(cmd, "STOP") == 0)
    {
        Car_Stop();
        Uart_SendString("Car Stop\r\n");
    }
    else if (strcmp(cmd, "ARM_RAISE") == 0)
    {
        RobotArm_RaiseHand(UNIT_PWM);
        Uart_SendString("RobotArm Raise\r\n");
    }
    else if (strcmp(cmd, "ARM_DROP") == 0)
    {
        RobotArm_DropHand(UNIT_PWM);
        Uart_SendString("RobotArm Drop\r\n");
    }
    else if (strcmp(cmd, "ARM_STRETCH") == 0)
    {
        RobotArm_StretchHand(UNIT_PWM);
        Uart_SendString("RobotArm Stretch\r\n");
    }
    else if (strcmp(cmd, "ARM_SHRINK") == 0)
    {
        RobotArm_ShrinkHand(UNIT_PWM);
        Uart_SendString("RobotArm Shrink\r\n");
    }
    else if (strcmp(cmd, "ARM_SHAKE") == 0)
    {
        RobotArm_ShakeHand(UNIT_PWM);
        Uart_SendString("RobotArm Shake\r\n");
    }
    else if (strcmp(cmd, "ARM_LET") == 0)
    {
        RobotArm_LetHand(UNIT_PWM);
        Uart_SendString("RobotArm Let\r\n");
    }
    else if (strcmp(cmd, "ARM_GRIP") == 0)
    {
        Uart_SendString("RobotArm Grip\r\n");
    }
    else if (strcmp(cmd, "ARM_RELEASE") == 0)
    {
        Uart_SendString("RobotArm Release\r\n");
    }
    else if (strcmp(cmd, "ARC_LEFT") == 0)
    {
        Arc_Pwm -= UNIT_PWM;
        Arc_Pwm = Arc_Pwm < Arc_LeftLimit ? Arc_LeftLimit : Arc_Pwm;
        Arc_ServoPwm_Set(Arc_Pwm);
        Uart_SendString("Arc Servo Left\r\n");
    }
    else if (strcmp(cmd, "ARC_RIGHT") == 0)
    {
        Arc_Pwm += UNIT_PWM;
        Arc_Pwm = Arc_Pwm > Arc_RightLimit ? Arc_RightLimit : Arc_Pwm;
        Arc_ServoPwm_Set(Arc_Pwm);
        Uart_SendString("Arc Servo Right\r\n");
    }
    else
    {
        Uart_SendString("Unknown Cmd\r\n");
    }
}

// ========== USART3中断服务函数（仅处理字符串指令） ==========
void USART3_IRQHandler(void)
{
    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
    {
        uint8_t ch = USART_ReceiveData(USART3);
        
        // 仅在未完成上一条指令时接收新数据
        if (!uart_recv_complete) 
        {
            // 换行/回车 = 指令结束
            if (ch == '\n' || ch == '\r')
            {
                if (uart_recv_idx > 0) // 过滤空行
                {
                    uart_recv_buf[uart_recv_idx] = '\0';
                    uart_recv_complete = 1;
                }
            }
            // 缓冲区未满，接收字符
            else if (uart_recv_idx < UART_RECV_BUF_LEN - 1)
            {
                uart_recv_buf[uart_recv_idx++] = ch;
            }
            // 缓冲区满，重置
            else
            {
                uart_recv_idx = 0;
                memset(uart_recv_buf, 0, sizeof(uart_recv_buf));
            }
        }
        
        USART_ClearITPendingBit(USART3, USART_IT_RXNE);
    }
}