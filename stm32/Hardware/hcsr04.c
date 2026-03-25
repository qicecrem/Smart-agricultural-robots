#include "hcsr04.h"
#include "Delay.h"

void HCSR04_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    // PB1 -> Trig (输出)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    GPIO_ResetBits(GPIOB, GPIO_Pin_1);

    // PB0 -> Echo (输入)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU; // 下拉输入
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

// 测量距离，返回单位为 cm 的浮点数
float HCSR04_GetDistance(void)
{
    uint32_t count = 0;
    
    // 1. 发送触发信号
    GPIO_SetBits(GPIOB, GPIO_Pin_1);
    Delay_us(15);
    GPIO_ResetBits(GPIOB, GPIO_Pin_1);
    
    // 2. 等待回波高电平开始
    // 超时计数防止死锁
    uint32_t timeout_us = 0;
    while(GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_0) == RESET)
    {
        Delay_us(1);
    timeout_us++;
    if(timeout_us > 100000) return 0.0;
    }
    
    // 3. 测量高电平时间
    while(GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_0) == SET)
    {
        count++;
        Delay_us(10); // 每10微秒计数一次，提高测距稳定性
        if(count > 2500) return 0.0; // 超时防止死锁 (约60ms)
    }
    
    // 距离(cm) = (计数次数 * 10us * 声速340m/s) / 2
    // 简化为：count * 10 * 0.017 = count * 0.17
    return (float)count * 0.17f;
}