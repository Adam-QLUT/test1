/*
 * @Author: Nas(1319621819@qq.com)
 * @Date: 2025-10-16 19:43:17
 * @LastEditors: Nas(1319621819@qq.com)
 * @LastEditTime: 2025-10-17 01:40:06
 * @FilePath: \Season-26-Code\User\Software\Auto_control.h
 */

#include "robot_param.h"
#if(AUTO_TYPE == AUTO_TJU)
#ifndef __AUTO_CONTROL_H__
#define __AUTO_CONTROL_H__

#include "stdint.h"

#pragma pack(1)

typedef struct
{
    struct
    {
        uint8_t sof;
        uint8_t crc8;
    } FrameHeader; // 2
    struct
    {
        float curr_yaw;
        float curr_pitch;
        float curr_omega;
        uint8_t state;// state 0是打车 1是打前哨站 2是打小符 3是打符
        uint8_t autoaim; // autoaim那个0是不用自瞄 1是开自瞄
        uint8_t enemy_color;// 0为蓝色，1为红色
    } To_minipc_data; // 15
    struct
    {
        uint16_t crc16;
    } FrameTailer;//2
    uint8_t enter;//1
} STM32_data_t;

typedef struct
{
    struct
    {
        uint8_t sof;
        uint8_t crc8;
    } FrameHeader; // 2
    struct
    {
        float shoot_yaw;
        float shoot_pitch;
        uint8_t fire;      // 发弹信号
        uint8_t target_id; // 目标ID,UI显示用
    } from_minipc_data;    // 15
    struct
    {
        uint16_t crc16;
    } FrameTailer;
} MINIPC_data_t;

#pragma pack(4)

void STM32_to_MINIPC(float yaw,float pitch,float omega);
void decodeMINIPCdata(MINIPC_data_t *target, unsigned char buff[], unsigned int len);
void Auto_control();
void MINIPC_to_STM32();

extern MINIPC_data_t fromMINIPC;
extern STM32_data_t toMINIPC;

#endif
#endif



#if(AUTO_TYPE == AUTO_CSU)
#ifndef __AUTO_CONTROL_H__
#define __AUTO_CONTROL_H__

#include "stdint.h"

#pragma pack(1)

typedef struct
{
    uint8_t header;   //帧头
    uint8_t mode;     //敌方红蓝模式选择
    float roll;       
    float pitch;
    float yaw;
    uint8_t fill;
    uint8_t ender;    //帧尾
} STM32_data_t;

typedef struct
{
    uint8_t header;   //帧头
    uint8_t fire;     //开火指令
    float pitch;
    float yaw;
    float distence;   //距敌方的距离
    uint8_t ender;    //帧尾
} MINIPC_data_t;

typedef struct
{
    uint8_t game_type;
    uint8_t game_progress;
    uint16_t remain_hp;
    uint16_t max_hp;
    uint16_t stage_remain_time;
    uint16_t bullet_remaining_num_17mm;
    uint16_t red_outpost_hp;
    uint16_t red_base_hp;
    uint16_t blue_outpost_hp;
    uint16_t blue_base_hp;
    uint32_t rfid_status;
} STM32ROS_data_t;


typedef struct
{
    uint8_t header;
    uint8_t checksum;
    float x_speed;
    float y_speed;
    float rotate;
    float yaw_speed;
    uint8_t running_state;
} Navigation_data_t;

#pragma pack(4)

void STM32_to_MINIPC();
void decodeMINIPCdata(MINIPC_data_t *target, unsigned char buff[], unsigned int len);
void Auto_control();
void MINIPC_to_STM32();
void Navigation_send_message();
void decodeNAVdata(Navigation_data_t *target, unsigned char buff[], unsigned int len);

extern MINIPC_data_t fromMINIPC;
extern STM32_data_t toMINIPC;
extern Navigation_data_t Navigation_receive_1;
extern STM32ROS_data_t stm32send_1;

#endif
#endif

