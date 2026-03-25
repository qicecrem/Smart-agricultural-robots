#ifndef _USART_H_
#define _USART_H_

#include "stm32f10x.h"

// ========== USART3 核心功能（字符串指令） ==========
// USART3初始化（PB10-TX、PB11-RX，波特率115200）
void Uart_Init(void);

// USART3发送单个字符
void Uart_SendChar(uint8_t ch);

// USART3发送字符串
void Uart_SendString(char *str);

// USART3字符串指令解析（核心）
void Uart_ParseStringCmd(char *cmd);

// ========== 全局接收缓冲区（字符串指令） ==========
#define UART_RECV_BUF_LEN 128
extern uint8_t uart_recv_buf[UART_RECV_BUF_LEN];  // 接收缓冲区
extern uint8_t uart_recv_complete;                // 指令接收完成标志
extern uint8_t uart_recv_idx;                     // 缓冲区当前索引

#endif