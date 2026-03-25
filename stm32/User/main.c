#include "stm32f10x.h"                  
#include "Delay.h"
#include "Motor.h"
#include "PS2.h"
#include "Servo.h"
#include "usart.h" 
#include <string.h>
#include "hcsr04.h"
#include <stdio.h> 

#define   UNIT_PWM	3

uint8_t KeyNum;
uint8_t PS2_Mode,Last_PS2_Mode;
uint8_t Arc_Pwm, Arc_LeftLimit,Arc_RightLimit;

// PC指令超时保护计数器
uint8_t pc_cmd_timeout = 0; 

int main(void)
{
	static uint8_t sonar_count = 0;
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	PS2_Init();
	Motor_Init();
	Servo_Init();
	Uart_Init();     // 初始化USART3（指令接收）
	HCSR04_Init(); 
	
	// 初始化全局变量
	PS2_Mode = ps2_mode_get();
	Last_PS2_Mode = PS2_Mode;
	Arc_Pwm = Arc_Servo_Param_Get(SERVO_MIDDLE);
	Arc_LeftLimit = Arc_Servo_Param_Get(SERVO_LEFT_LIMIT);
	Arc_RightLimit = Arc_Servo_Param_Get(SERVO_RIGHT_LIMIT);
	
	while(1)
	{	
		
				
		 
        if (++sonar_count >= 5) 
        {
            float dist = HCSR04_GetDistance();
            
            // 简单防抖：只有在 2cm ~ 400cm 的有效范围内才发送
            if(dist > 2.0 && dist < 400.0)
            {
                char buf[32];
                // 打印格式化为字符串，发送给 ESP32 (USART3)
                int d_int = (int)dist;
								int d_dec = (int)(dist * 10) % 10;
								sprintf(buf, "SONAR:%d.%d\n", d_int, d_dec);
                Uart_SendString(buf);
            }
            sonar_count = 0;
        }
		
		
				
        // ========== 1. 处理 PC 串口指令 ==========
        if (uart_recv_complete)
        {
            char temp_cmd[UART_RECV_BUF_LEN];
            strcpy(temp_cmd, (char*)uart_recv_buf);
            
            uart_recv_complete = 0;
            uart_recv_idx = 0;      
            memset(uart_recv_buf, 0, sizeof(uart_recv_buf));
            
            Uart_ParseStringCmd(temp_cmd);
            
            // 【关键】一旦收到PC指令，设置保护期为 15 (15 * 20ms = 300毫秒)
            // 在这 300ms 内，PS2 的默认停止动作将被屏蔽
            pc_cmd_timeout = 15; 
        }
        
		// ========== 2. 处理 PS2 手柄逻辑 ==========
		KeyNum = ps2_key_serch();
		PS2_Mode = ps2_mode_get();
		
		if (PS2_Mode != Last_PS2_Mode)
		{
            if (pc_cmd_timeout == 0) Car_Forward(0);
            if (pc_cmd_timeout == 0) 
            {
			    Arc_Pwm = Arc_Servo_Param_Get(SERVO_MIDDLE);
			    Arc_ServoPwm_Set(Arc_Pwm);
            }
		}
		
		if (PS2_Mode == PSB_REDLIGHT_MODE)
		{
			unsigned char ps2_lx,ps2_ly,ps2_rx,ps2_ry;
			
			ps2_lx = ps2_get_anolog_data(PSS_LX);
            // PS2主动操作时，也剥夺PC的控制权
            if (ps2_lx < 0x7F || ps2_lx > 0x8F) pc_cmd_timeout = 0;
            if (pc_cmd_timeout == 0)
            {
			    Arc_Pwm = (unsigned int)(ps2_lx*0.235 + Arc_LeftLimit);
			    Arc_ServoPwm_Set(Arc_Pwm);
            }
			
			ps2_ly = ps2_get_anolog_data(PSS_LY);
			if ( ps2_ly <= 0x6f)
			{
				Car_Forward(500);
                pc_cmd_timeout = 0; // PS2推摇杆，立即取消PC保护期
			}
			else if (ps2_ly >= 0x8f)
			{
				Car_Backward(500);
                pc_cmd_timeout = 0;
			}
			else
			{
                
				if (pc_cmd_timeout == 0) Car_Forward(0);		
			}
			
			ps2_rx = ps2_get_anolog_data(PSS_RX);
			if (ps2_rx == 0xFF)
			{
				RobotArm_RaiseHand(UNIT_PWM);
			}
			else if (ps2_rx == 0x00)
			{
				RobotArm_DropHand(UNIT_PWM);
			}
			
			ps2_ry = ps2_get_anolog_data(PSS_RY);			
			if (ps2_ry == 0x00)
			{
				RobotArm_StretchHand(UNIT_PWM);
			}
			else if (ps2_ry == 0xFF)
			{
				RobotArm_ShrinkHand(UNIT_PWM);
			}
			
			if (ps2_get_key_state(PSB_R1))
			{
				RobotArm_ShakeHand(UNIT_PWM);
			}
			else if (ps2_get_key_state(PSB_R2))
			{
				RobotArm_LetHand (UNIT_PWM);
			}
		}	
		else if (PS2_Mode == PSB_GREENLIGHT_MODE)
		{
			if (KeyNum)
			{
				if (ps2_get_key_state(PSB_PAD_UP) || ps2_get_key_state(PSB_L1))
				{
					Car_Forward(500);
                    pc_cmd_timeout = 0;
				}
				else if (ps2_get_key_state(PSB_PAD_DOWN) || ps2_get_key_state(PSB_L2))
				{
					Car_Backward(500);
                    pc_cmd_timeout = 0;
				}
				else
				{
					if (pc_cmd_timeout == 0) Car_Forward(0);
				}

				if (ps2_get_key_state(PSB_PAD_LEFT))
				{
					Arc_Pwm -= UNIT_PWM;
					if (Arc_Pwm < Arc_LeftLimit) Arc_Pwm = Arc_LeftLimit;
					else if (Arc_Pwm > Arc_RightLimit) Arc_Pwm = Arc_RightLimit;
					Arc_ServoPwm_Set(Arc_Pwm);
                    pc_cmd_timeout = 0;
				}
				else if (ps2_get_key_state(PSB_PAD_RIGHT))
				{
					Arc_Pwm += UNIT_PWM;
					if (Arc_Pwm < Arc_LeftLimit) Arc_Pwm = Arc_LeftLimit;
					else if (Arc_Pwm > Arc_RightLimit) Arc_Pwm = Arc_RightLimit;
					Arc_ServoPwm_Set(Arc_Pwm);
                    pc_cmd_timeout = 0;
				}

				if (ps2_get_key_state(PSB_RED)) RobotArm_RaiseHand(UNIT_PWM);
				else if (ps2_get_key_state(PSB_PINK)) RobotArm_DropHand(UNIT_PWM);
				else if (ps2_get_key_state(PSB_GREEN)) RobotArm_StretchHand(UNIT_PWM);
				else if (ps2_get_key_state(PSB_BLUE)) RobotArm_ShrinkHand(UNIT_PWM);
				else if (ps2_get_key_state(PSB_R1)) RobotArm_ShakeHand(UNIT_PWM);
				else if (ps2_get_key_state(PSB_R2)) RobotArm_LetHand (UNIT_PWM);
			}
			else
			{
                
				if (pc_cmd_timeout == 0) Car_Forward(0);
			}
		}
		else
		{
            // 在没有连接手柄 (LOSE) 的情况下，也要受保护期控制
			if (pc_cmd_timeout == 0) 
            {
                Car_Forward(0);
			    Arc_Pwm = Arc_Servo_Param_Get(SERVO_MIDDLE);
			    Arc_ServoPwm_Set(Arc_Pwm);
            }
		}
		
		Last_PS2_Mode = PS2_Mode;
        
        
        if (pc_cmd_timeout > 0)
        {
            pc_cmd_timeout--;
        }
        
		Delay_ms(20);
	}	
}