#ifndef INK6RSSV1_H
#define INK6RSSV1_H

#include<math.h>


#define	    M_PI                            3.14159265358979323846   // pi

#define     MOTOR_RANGE_LIMIT_MAX           double(45)
#define     MOTOR_RANGE_LIMIT_MIN           double(-225)

#define     MOTOR_RESET_ANGLE               30

#define     SJOINT_ANGLE_MAX                23

#define     LA                              30
#define     LB                              200

#define     R                               120
#define     r                               130

#define     THETA_A1                        20
#define     THETA_A2                        100
#define     THETA_A3                        140
#define     THETA_A4                        220
#define     THETA_A5                        260
#define     THETA_A6                        340

#define     THETA_C1                        45
#define     THETA_C2                        75
#define     THETA_C3                        165
#define     THETA_C4                        195
#define     THETA_C5                        285
#define     THETA_C6                        315

#define     X0                              0
#define     Y0                              0
#define     Z0                              168

#define     ERROR_TOR                       1

#define     cosd(x)                         cos( (M_PI*x)/180 )
#define     sind(x)                         sin( (M_PI*x)/180 )
#define     acosd(x)                        ( 180*acos(x)/M_PI )
#define     asind(x)                        ( 180*asin(x)/M_PI )
#define     atand(x)                        ( 180*atan(x)/M_PI )



#pragma once
extern "C" __declspec(dllexport)  void    rotx(double theta, double pMatrix[3][3]);
extern "C" __declspec(dllexport)  void    roty(double theta, double pMatrix[3][3]);
extern "C" __declspec(dllexport)  void    rotz(double theta, double pMatrix[3][3]);
extern "C" __declspec(dllexport)  void    TransM(double yaw, double pitch, double roll, double pMatrix[3][3]);
//__declspec(dllexport)  void    ParamCalculate(void);


/*反解函数 InK6RSS 的参数说明：
Px:     X方向的平移位移量，取值-70~70，单位：mm
Py:     Y方向的平移位移量，取值-60~65，单位：mm
Pz:     Z方向的平移位移量，取值168~223，单位：mm
yaw:    yaw方向的角度位移量，取值-35~35，单位：deg
pitch:  pitch方向的角度位移量，取值-15~15，单位：deg
roll:   roll方向的角度位移量，取值-15~15，单位：deg
ThetaMn[6]: 指针，指向6个元素的double数组，6个舵机的转角角度值，返回值应该在 -135~45 之间，单位：deg

InK6RSS函数返回值为int型，取值0或1，=0 表示反解失败，=1 表示反解成功

--------------------务必注意！！！！-------------------
一、以下情况之一，表示反解失败：
1、InK6RSS函数返回值为 0
2、ThetaMn[6]中，某个值 = -360

--------------------务必注意！！！！-------------------
二、反解失败的原因很有可能是，机器人不可能达到所指定的  Px,  Py,  Pz,  yaw,  pitch,  roll  这个目标位恣！！！

--------------------务必注意！！！！-------------------
三、位恣参数 Px,  Py,  Pz,  yaw,  pitch,  roll  的取值范围，指的是，在特定情况下某个位恣参数可能达到的范围，
并不代表可以对这 6个目标位恣参数 任意取值！！
比如，Px=-70，Py=-15，Pz=183，yaw=-10，pitch=-5，roll=5  这个目标位恣是可以反解成功的，即，机器人可以到达这个目标位恣
但是，Px=-70，Py=-50，Pz=183，yaw=-10，pitch=-5，roll=5  这个目标位恣却反解失败，即使 Py=-50 是在Py取值范围-60~65之中

*/
extern "C" __declspec(dllexport) int     InK6RSS(double Px, double Py, double Pz, double yaw, double pitch, double roll, double ThetaMn[6]);
//

#endif // INK6RSSV1_H
