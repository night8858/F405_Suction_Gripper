#ifndef __ARM_CONTROL_H__
#define __ARM_CONTROL_H__


#include "main.h"

typedef struct
{
    float terminal_YAW;
    float terminal_PITCH;
    float terminal_ROLL;
    float terminal_X;
    float terminal_Y;
    float terminal_Z;

}Arm_terminal;


typedef struct
{
    float Joint1_angle;
    float Joint2_angle;
    float Joint3_angle;
    float Joint4_angle;
    float Joint5_angle;
    float Joint6_angle;

}Arm_motor_angle;

void arm_config_init(void);
void arm_enable(void);
void arm_motor_controlSend(void);
Arm_terminal forward_kinematics(float joint1_angle, float joint2_angle, float joint3_angle,
                                float joint4_angle, float joint5_angle, float joint6_angle);


#endif /* __ARM_CONTROL_H__ */
