/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "board.h"
#include "ti_msp_dl_config.h"
#include "board.h"
#include "bsp_motor_hallencoder.h"
#include "motor.h"
#include "trail.h"

int main(void)
{
    SYSCFG_DL_init();

    // OLED_Init();
    // OLED_ColorTurn(0);
    // OLED_DisplayTurn(0);

    
    Motor_Init();
    Car_Init();
    Trail_Init();
    NVIC_EnableIRQ(TIMER_1_INST_INT_IRQN);

    // MPU6050_Init();
    // uint8_t ret = 1;
    // float pitch=0,roll=0,yaw=0;   //欧拉角
    // while( mpu_dmp_init() )
    // {
    //     lc_printf("dmp error\r\n");
    //     delay_ms(200);
    // }

    // lc_printf("Initialization Data Succeed \r\n");

    // lc_printf("\nDemo Start .....\r\n");

    // -- NEW: Setup Mode --
    // 等待用户通过按键设置目标圈数。
    // 在这个循环中，小车不动，只接收按键输入。
    // 按下按键，目标圈数+1，LED闪烁提示。
    // 再按一次，目标圈数变为2，以此类推。
    // 当用户设置好圈数后，可以再按一次某个启动按键（或等待超时）来开始。
    // 为简单起见，我们假设设置好后，等待5秒自动开始。
    
    lc_printf("Set target laps by pressing the button.\r\n");
    lc_printf("The run will start 5 seconds after the last button press.\r\n");

    uint32_t last_press_time = 0;
    bool setting_laps = true;

    while (setting_laps) {
        if (DL_GPIO_readPins(Key_PORT, Key_KEY_IN_PIN) == 0) {
            delay_ms(20); // 消抖
            if (DL_GPIO_readPins(Key_PORT, Key_KEY_IN_PIN) == 0) {
                handle_button_press(); // 增加目标圈数
                last_press_time = g_systick_ms_count; // 记录最后一次按键时间
                // 等待按键释放
                while(DL_GPIO_readPins(Key_PORT, Key_KEY_IN_PIN) == 0);
            }
            lc_printf("%d\r\n", g_systick_ms_count);
        }

        // 如果设置了圈数，并且距离上次按键超过5秒，则开始运行
        if (g_target_laps > 0 && (g_systick_ms_count - last_press_time > 5000)) {
            setting_laps = false;
        }
        delay_ms(10);
    }


    // -- NEW: Run Mode --
    lc_printf("Starting run for %d laps...\r\n", g_target_laps);
    
    while (1)
    {
        Trail_Task();
        
        // 检查是否完成
        if (g_run_completed) {
            lc_printf("Run completed!\r\n");
            Car_Stop();
            // 停在这里，任务完成
            while(1);
        }
    }
}

void TIMA0_IRQHandler(void)
{
    // 检查是否是零事件中断
    if (DL_TimerA_getPendingInterrupt(TIMER_1_INST) == DL_TIMER_IIDX_ZERO)
    {
        g_systick_ms_count++;
    }
}
