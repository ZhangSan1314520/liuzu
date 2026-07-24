
#pragma once

#include "usart.h"
#include "tim.h"
#include "gpio.h"
#include "i2c.h"  
#include "ex_math.hpp"  


#define closed_loop_htim (&htim1)   //控制定时器
#define System_htim (&htim5)    //系统计时定时器

#define LEG1_huart (&huart1) 
#define LEG2_huart (&huart2) 
#define LEG3_huart (&huart3) 
#define LEG4_huart (&huart4) 
#define LEG5_huart (&huart5)
#define LEG6_huart (&huart6)
#define CLI_huart (&huart7)     //CLI打印输出

#define MPU9250_hi2c    (&hi2c1)      // 陀螺仪I2C句柄




