#include "trail.h"
#include "PID.h"
#include "motor.h"
#include "bsp_motor_hallencoder.h"
#include "ti_msp_dl_config.h"
#include "board.h"
#include <stdbool.h>
// 11， 2，-320
// -- MODIFIED: New variables for lap target, counting, and state --
volatile int g_target_laps = 0;  // 目标圈数 (由按键设置)
volatile int g_current_laps = 0; // 当前已完成圈数
volatile int g_turn_count = 0;   // 当前圈的转弯计数
volatile bool g_run_completed = false; // 运行完成标志
static bool g_is_in_turn = false;    // 用于避免在单次转弯中重复计数的标志
// -- END MODIFICATION --
// 定义循迹传感器对应的GPIO
#define TRAIL_SENSOR_1_PORT     GPIOB
#define TRAIL_SENSOR_1_PIN      DL_GPIO_PIN_7
#define TRAIL_SENSOR_2_PORT     GPIOB
#define TRAIL_SENSOR_2_PIN      DL_GPIO_PIN_8
#define TRAIL_SENSOR_3_PORT     GPIOB
#define TRAIL_SENSOR_3_PIN      DL_GPIO_PIN_15
#define TRAIL_SENSOR_4_PORT     GPIOB
#define TRAIL_SENSOR_4_PIN      DL_GPIO_PIN_17
#define TRAIL_SENSOR_5_PORT     GPIOB
#define TRAIL_SENSOR_5_PIN      DL_GPIO_PIN_12
#define TRAIL_SENSOR_6_PORT     GPIOB
#define TRAIL_SENSOR_6_PIN      DL_GPIO_PIN_13
#define TRAIL_SENSOR_7_PORT     GPIOB
#define TRAIL_SENSOR_7_PIN      DL_GPIO_PIN_20
#define TRAIL_SENSOR_8_PORT     GPIOB
#define TRAIL_SENSOR_8_PIN      DL_GPIO_PIN_19

PID_Controller trail_pid;
float trail_pid_out = 0;

void Trail_Init(void)
{
    // 初始化PID控制器，参数可根据实际情况调整
    // PID_Init(pid, Kp, Ki, Kd, output_min, output_max, integral_limit)
    PID_Init(&trail_pid, 11.0f, 0.0f, 2.0f, -200.0f, 200.0f, 100.0f);
}

/**
  * @brief  循迹任务 - 新增逻辑，模仿 haha.c
  * @note   此函数为循迹核心逻辑，通过读取8个传感器状态，计算出偏移误差，
  *         然后通过PID控制器计算出电机调整量，最终控制小车循迹。
  *         该版本模仿 haha.c 的逻辑，使用 switch-case 对传感器状态进行离散判断。
  *         传感器从左到右编号为1-8，对应数据位 7-0。
  *         黑线为1，白底为0。
  */
int Trail_Task(void)
{
    uint8_t sensor_state = 0;
    static int8_t last_error = 0; // 记录上一次的误差，用于丢失黑线时参考
    int8_t error = 0;

    // 1. 读取8个传感器的状态
    // 传感器从左到右为 1 -> 8, 对应数据位 7 -> 0
    // 读到黑线为1, 否则为0
    sensor_state |= DL_GPIO_readPins(TRAIL_SENSOR_1_PORT, TRAIL_SENSOR_1_PIN) ? 0x80 : 0; // S1 (最左)
    sensor_state |= DL_GPIO_readPins(TRAIL_SENSOR_2_PORT, TRAIL_SENSOR_2_PIN) ? 0x40 : 0; // S2
    sensor_state |= DL_GPIO_readPins(TRAIL_SENSOR_3_PORT, TRAIL_SENSOR_3_PIN) ? 0x20 : 0; // S3
    sensor_state |= DL_GPIO_readPins(TRAIL_SENSOR_4_PORT, TRAIL_SENSOR_4_PIN) ? 0x10 : 0; // S4
    sensor_state |= DL_GPIO_readPins(TRAIL_SENSOR_5_PORT, TRAIL_SENSOR_5_PIN) ? 0x08 : 0; // S5
    sensor_state |= DL_GPIO_readPins(TRAIL_SENSOR_6_PORT, TRAIL_SENSOR_6_PIN) ? 0x04 : 0; // S6
    sensor_state |= DL_GPIO_readPins(TRAIL_SENSOR_7_PORT, TRAIL_SENSOR_7_PIN) ? 0x02 : 0; // S7
    sensor_state |= DL_GPIO_readPins(TRAIL_SENSOR_8_PORT, TRAIL_SENSOR_8_PIN) ? 0x01 : 0; // S8 (最右)

    // 2. 根据传感器状态计算误差 (模仿 haha.c 的 switch-case 逻辑)
    // 误差值定义：中间为0，左偏为正(车身在黑线右侧)，右偏为负(车身在黑线左侧)
    switch (sensor_state)
    {
        // ============== 中心线附近 (误差小) ==============
        case 0b00011000: error = 0; break;  // S4, S5  正中

        // ============== 左偏 (需要向左调整) ==============
        case 0b00010000: error = 1; break;  // S4
        case 0b00110000: error = 2; break;  // S3, S4
        case 0b00100000: error = 3; break;  // S3
        case 0b01100000: error = 4; break;  // S2, S3
        case 0b01000000: error = 5; break;  // S2
        case 0b11000000: error = 6; break;  // S1, S2
        case 0b10000000: error = 8; break;  // S1 (最左)

        // ============== 右偏 (需要向右调整) ==============
        case 0b00001000: error = -1; break; // S5
        case 0b00001100: error = -2; break; // S5, S6
        case 0b00000100: error = -3; break; // S6
        case 0b00000110: error = -4; break; // S6, S7
        case 0b00000010: error = -5; break; // S7
        case 0b00000011: error = -6; break; // S7, S8
        case 0b00000001: error = -8; break; // S8 (最右)

        // ============== 左直角弯处理 (允许右侧S7,S8有信号) ==============
        // 当左侧多个传感器检测到黑线时，判定为左转
        
        case 0b00001111: // S1,S2,S3,S4
        case 0b00011111: // S2,S3,S4 + S7
        case 0b00111111: // S2,S3,S4 + S7,S8
        case 0b01111111:
        case 0b10011111:
        case 0b10111111:
            // 左转弯逻辑
            if (!g_is_in_turn) {
                g_turn_count++;
                g_is_in_turn = true; // 进入转弯状态
                if (g_turn_count >= 4) {
                    g_current_laps++;
                    g_turn_count = 0; // 新的一圈开始
                    if (g_current_laps >= g_target_laps) {
                        g_run_completed = true; // 达到目标圈数
                    }
                }
            }
            // 执行左转动作
            Car_Set_Speed(0, -320);
            delay_ms(500);
            return 0;

        // ============== 特殊情况处理 ==============
        case 0b00000000: // 全部未检测到黑线
            error = (last_error > 0) ? 8 : -8; // 根据上次方向大幅度转向
            break;
        case 0b11111111: // 全部检测到黑线 (十字路口或终点)
            Car_Stop();  // 暂时停车
            return 0;    // 停止并退出
        
        default: // 其他未定义情况，使用上次误差
            error = last_error;
            break;
    }

    // 如果车辆回到中心线附近，则认为转弯结束
    if (error == 0) {
        g_is_in_turn = false;
    }

    // 记录当前误差，供下次使用 (完全脱线时不更新)
    if (sensor_state != 0b00000000) {
        last_error = error;
    }

    // 3. PID 计算
    trail_pid.setpoint = 0; // 目标是误差为0
    trail_pid_out = PID_Calculate(&trail_pid, error);

    // 4. 速度控制
    int base_speed = 200; // 基础速度，可调
    int left_speed  = base_speed - (int)trail_pid_out;
    int right_speed = base_speed + (int)trail_pid_out;

    // 速度限幅
    if (left_speed > 800) left_speed = 800;
    if (left_speed < -800) left_speed = -800;
    if (right_speed > 800) right_speed = 800;
    if (right_speed < -800) right_speed = -800;

    Car_Set_Speed(-left_speed, -right_speed);

    return (int)trail_pid_out;
}
void handle_button_press(void)
{
    // -- MODIFIED: This function now sets the target laps before the run starts --
    if (!g_run_completed) // 只有在运行完成前才能设置圈数
    {
        g_target_laps++; // 按一次，目标圈数加1
        
        // 闪烁LED以提供反馈
        DL_GPIO_togglePins(LED_PORT, LED_PIN_PIN);
        delay_ms(500);
        DL_GPIO_togglePins(LED_PORT, LED_PIN_PIN);
    }
}