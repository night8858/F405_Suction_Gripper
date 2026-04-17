#include "main.h"
#include "math.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"

#include "DM_motor.h"
#include "arm_control.h"
#include "variables.h"



extern s_DMmotor_data_t DMmotor_4340[3];
extern s_DMmotor_data_t DMmotor_4310[3];


void arm_config_init(void)
{
    // 初始化机械臂各个关节的电机
    DM_motor_config(&DMmotor_4340[0], 0x01, &hcan1, DM4340, PID_control);
    DM_motor_config(&DMmotor_4340[1], 0x02, &hcan1, DM4340, PID_control);
    DM_motor_config(&DMmotor_4340[2], 0x03, &hcan1, DM4340, PID_control);
    DM_motor_config(&DMmotor_4310[0], 0x04, &hcan1, DM4310, PID_control);
    DM_motor_config(&DMmotor_4310[1], 0x05, &hcan1, DM4310, PID_control);
    DM_motor_config(&DMmotor_4310[2], 0x06, &hcan1, DM4310, PID_control);

    

}

void arm_enable(void)
{
    for (int i = 0; i < 3; i++) 
    {
        DM_motor_Enable(&DMmotor_4340[i]);
        osDelay(50);
        DM_motor_Enable(&DMmotor_4310[i]);
        osDelay(50);
    }
    // 使能机械臂各个关节的电机
    for (int i = 0; i < 3; i++)
    {
        DM_motor_Enable(&DMmotor_4340[i]);
        osDelay(200);
        DM_motor_Enable(&DMmotor_4340[i]);
        osDelay(50);
    }
    for (int i = 0; i < 3; i++)
    {
        DM_motor_Enable(&DMmotor_4310[i]);
        osDelay(200);
        DM_motor_Enable(&DMmotor_4310[i]);
        osDelay(50);
    }

}

void arm_motor_controlSend(void)
{
    // 控制机械臂各个关节的电机
    for (int i = 0; i < 3; i++) 
    {
        DM_motor_control(&DMmotor_4340[i]);
        osDelay(1);
        DM_motor_control(&DMmotor_4310[i]);
        osDelay(1);
    }

}
 
/**
  * @brief  机械臂正运动学计算函数
  * @note   根据各关节角度计算机械臂末端的位姿（位置和姿态）
  *         本函数目前是一个框架，需要根据实际的机械臂连杆参数完成具体实现
  * @param  joint1_angle: 关节1的角度（通常是基座旋转），单位：弧度
  * @param  joint2_angle: 关节2的角度（通常是大臂俯仰），单位：弧度
  * @param  joint3_angle: 关节3的角度（通常是小臂俯仰），单位：弧度
  * @param  joint4_angle: 关节4的角度（通常是腕部旋转），单位：弧度
  * @param  joint5_angle: 关节5的角度（通常是腕部俯仰），单位：弧度
  * @param  joint6_angle: 关节6的角度（通常是末端旋转），单位：弧度
  * @retval Arm_terminal: 包含末端位置(X,Y,Z)和姿态(YAW,PITCH,ROLL)的结构体
  */

Arm_terminal forward_kinematics(float joint1_angle, float joint2_angle, float joint3_angle,
                                float joint4_angle, float joint5_angle, float joint6_angle)
{
    /* 定义末端位姿结构体变量 */
    Arm_terminal terminal_position;

    /*
     * 正运动学计算过程通常包括：
     * 1. 定义机械臂的DH参数或连杆参数
     * 2. 构建各关节的变换矩阵
     * 3. 计算末端相对于基坐标系的总变换矩阵
     * 4. 从总变换矩阵中提取位置和姿态信息
     */
    
    // 此处需要根据实际机械臂的连杆参数实现具体的正运动学计算
    // 以下为占位符，实际应用中需要替换为正确的计算代码
    terminal_position.terminal_X = 0.0f;
    terminal_position.terminal_Y = 0.0f;
    terminal_position.terminal_Z = 0.0f;
    terminal_position.terminal_YAW = 0.0f;
    terminal_position.terminal_PITCH = 0.0f;
    terminal_position.terminal_ROLL = 0.0f;

    double terminal_X = (11*cos(joint1_angle)*cos(joint2_angle))/50 + (97*sin(joint5_angle)*(sin(joint1_angle)*sin(joint4_angle) - cos(joint4_angle)*(cos(joint1_angle)*sin(joint2_angle)*sin(joint3_angle) + cos(joint1_angle)*cos(joint2_angle)*cos(joint3_angle))))/1000 - (97*cos(joint5_angle)*(cos(joint1_angle)*cos(joint2_angle)*sin(joint3_angle) - cos(joint1_angle)*cos(joint3_angle)*sin(joint2_angle)))/1000 + (11*cos(joint1_angle)*sin(joint2_angle)*sin(joint3_angle))/200 + (11*cos(joint1_angle)*cos(joint2_angle)*cos(joint3_angle))/200 - (2969*cos(joint1_angle)*cos(joint2_angle)*sin(joint3_angle))/10000 + (2969*cos(joint1_angle)*cos(joint3_angle)*sin(joint2_angle))/10000;
    double terminal_Y = (11*cos(joint2_angle)*sin(joint1_angle))/50 - (97*sin(joint5_angle)*(cos(joint1_angle)*sin(joint4_angle) + cos(joint4_angle)*(sin(joint1_angle)*sin(joint2_angle)*sin(joint3_angle) + cos(joint2_angle)*cos(joint3_angle)*sin(joint1_angle))))/1000 - (97*cos(joint5_angle)*(cos(joint2_angle)*sin(joint1_angle)*sin(joint3_angle) - cos(joint3_angle)*sin(joint1_angle)*sin(joint2_angle)))/1000 - (2969*cos(joint2_angle)*sin(joint1_angle)*sin(joint3_angle))/10000 + (2969*cos(joint3_angle)*sin(joint1_angle)*sin(joint2_angle))/10000 + (11*sin(joint1_angle)*sin(joint2_angle)*sin(joint3_angle))/200 + (11*cos(joint2_angle)*cos(joint3_angle)*sin(joint1_angle))/200;
    double terminal_Z = (2969*cos(joint2_angle)*cos(joint3_angle))/10000 - (11*sin(joint2_angle))/50 + (11*cos(joint2_angle)*sin(joint3_angle))/200 - (11*cos(joint3_angle)*sin(joint2_angle))/200 + (2969*sin(joint2_angle)*sin(joint3_angle))/10000 + (97*cos(joint5_angle)*(cos(joint2_angle)*cos(joint3_angle) + sin(joint2_angle)*sin(joint3_angle)))/1000 - (97*cos(joint4_angle)*sin(joint5_angle)*(cos(joint2_angle)*sin(joint3_angle) - cos(joint3_angle)*sin(joint2_angle)))/1000 + 1/20;

    double terminal_YAW = atan(cos(joint6_angle)*(sin(joint5_angle)*(cos(joint2_angle)*cos(joint3_angle) + sin(joint2_angle)*sin(joint3_angle)) + cos(joint4_angle)*cos(joint5_angle)*(cos(joint2_angle)*sin(joint3_angle) - cos(joint3_angle)*sin(joint2_angle))) - sin(joint4_angle)*sin(joint6_angle)*(cos(joint2_angle)*sin(joint3_angle) - cos(joint3_angle)*sin(joint2_angle)));
    double terminal_PITCH = atan2(sin(joint6_angle)*(cos(joint1_angle)*cos(joint4_angle) - sin(joint4_angle)*(sin(joint1_angle)*sin(joint2_angle)*sin(joint3_angle) + cos(joint2_angle)*cos(joint3_angle)*sin(joint1_angle))) + cos(joint6_angle)*(cos(joint5_angle)*(cos(joint1_angle)*sin(joint4_angle) + cos(joint4_angle)*(sin(joint1_angle)*sin(joint2_angle)*sin(joint3_angle) + cos(joint2_angle)*cos(joint3_angle)*sin(joint1_angle))) - sin(joint5_angle)*(cos(joint2_angle)*sin(joint1_angle)*sin(joint3_angle) - cos(joint3_angle)*sin(joint1_angle)*sin(joint2_angle))), 
                                  - sin(joint6_angle)*(cos(joint4_angle)*sin(joint1_angle) + sin(joint4_angle)*(cos(joint1_angle)*sin(joint2_angle)*sin(joint3_angle) + cos(joint1_angle)*cos(joint2_angle)*cos(joint3_angle))) - cos(joint6_angle)*(cos(joint5_angle)*(sin(joint1_angle)*sin(joint4_angle) - cos(joint4_angle)*(cos(joint1_angle)*sin(joint2_angle)*sin(joint3_angle) + cos(joint1_angle)*cos(joint2_angle)*cos(joint3_angle))) + sin(joint5_angle)*(cos(joint1_angle)*cos(joint2_angle)*sin(joint3_angle) - cos(joint1_angle)*cos(joint3_angle)*sin(joint2_angle))));
    double terminal_ROLL = atan2(- sin(joint6_angle)*(sin(joint5_angle)*(cos(joint2_angle)*cos(joint3_angle) + sin(joint2_angle)*sin(joint3_angle)) + cos(joint4_angle)*cos(joint5_angle)*(cos(joint2_angle)*sin(joint3_angle) - cos(joint3_angle)*sin(joint2_angle))) - cos(joint6_angle)*sin(joint4_angle)*(cos(joint2_angle)*sin(joint3_angle) - cos(joint3_angle)*sin(joint2_angle)),
                                 cos(joint5_angle)*(cos(joint2_angle)*cos(joint3_angle) + sin(joint2_angle)*sin(joint3_angle)) - cos(joint4_angle)*sin(joint5_angle)*(cos(joint2_angle)*sin(joint3_angle) - cos(joint3_angle)*sin(joint2_angle)));

    terminal_position.terminal_X = terminal_X;
    terminal_position.terminal_Y = terminal_Y;
    terminal_position.terminal_Z = terminal_Z;
    terminal_position.terminal_YAW = terminal_YAW;
    terminal_position.terminal_PITCH = terminal_PITCH;
    terminal_position.terminal_ROLL = terminal_ROLL;

    return terminal_position;
}



/**
  * @brief  机械臂逆运动学计算函数
  * @note   根据末端的位姿（位置和姿态）计算各关节角度
  *         本函数目前是一个框架，需要根据实际的机械臂连杆参数完成具体实现
  * @param  target_terminal: 期望的末端位置(X,Y,Z)和姿态(YAW,PITCH,ROLL)的结构体
  * @retval Arm_motor_angle: 包含各关节角度的结构体，单位：弧度
  */
  Arm_motor_angle inverse_kinematics(Arm_terminal target_terminal)
  {
    Arm_motor_angle motor_angle;
    motor_angle.Joint1_angle = 0.0f;
    motor_angle.Joint2_angle = 0.0f;        
    motor_angle.Joint3_angle = 0.0f;
    motor_angle.Joint4_angle = 0.0f;
    motor_angle.Joint5_angle = 0.0f;
    motor_angle.Joint6_angle = 0.0f;

    return motor_angle;
  }


// void calculatr_error
