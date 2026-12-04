///**
// ****************************************************************************************************
// * @file        can.h
// * @author      正点原子团队(ALIENTEK)
// * @version     V1.0
// * @date        2020-04-24
// * @brief       CAN 驱动代码
// * @license     Copyright (c) 2020-2032, 广州市星翼电子科技有限公司
// ****************************************************************************************************
// * @attention
// *
// * 实验平台:正点原子 STM32F103开发板
// * 在线视频:www.yuanzige.com
// * 技术论坛:www.openedv.com
// * 公司网址:www.alientek.com
// * 购买地址:openedv.taobao.com
// *
// * 修改说明
// * V1.0 20200424
// * 第一次发布
// *
// ****************************************************************************************************
// */

//#ifndef __CAN_H
//#define __CAN_H

//#include "sys.h"


///******************************************************************************************/
///* CAN 引脚 定义 */

//#define CAN_RX_GPIO_PORT                GPIOA
//#define CAN_RX_GPIO_PIN                 SYS_GPIO_PIN11
//#define CAN_RX_GPIO_CLK_ENABLE()        do{ RCC->APB2ENR |= 1 << 2; }while(0)   /* PA口时钟使能 */

//#define CAN_TX_GPIO_PORT                GPIOA
//#define CAN_TX_GPIO_PIN                 SYS_GPIO_PIN12
//#define CAN_TX_GPIO_CLK_ENABLE()        do{ RCC->APB2ENR |= 1 << 2; }while(0)   /* PA口时钟使能 */

///******************************************************************************************/

///* CAN接收RX0中断使能 */
//#define CAN_RX0_INT_ENABLE      0               /* 0,不使能; 1,使能; */

///* 静态函数, 仅can.c可以调用 */
//static uint8_t can_pend_msg(uint8_t fifox);     /* CAN 查询数据 */
//static uint8_t can_tx_status(uint8_t mbox);     /* CAN 查询发送状态 */
//static uint8_t can_tx_msg(uint32_t id, uint8_t ide, uint8_t rtr, uint8_t len, uint16_t *data);
//static void can_rx_msg(uint8_t fifox, uint32_t *id, uint8_t *ide, uint8_t *rtr, uint8_t *len, uint8_t *data);

///* 对外接口函数 */
//uint8_t can_receive_msg(uint32_t id, uint8_t *buf);             /* CAN接收数据, 查询 */
//uint8_t can_send_msg(uint32_t id, uint16_t *msg, uint8_t len);   /* CAN发送数据 */
//uint8_t can_init(uint8_t tsjw,uint8_t tbs2,uint8_t tbs1,uint16_t brp,uint8_t mode); /* CAN初始化 */

//#endif






#ifndef __CAN_H
#define __CAN_H	 
#include "stm32f10x.h"   
//////////////////////////////////////////////////////////////////////////////////	 
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//ALIENTEK战舰STM32开发板
//CAN驱动 代码	   
//正点原子@ALIENTEK
//技术论坛:www.openedv.com
//创建日期:2014/5/7
//版本：V1.1 
//版权所有，盗版必究。
//Copyright(C) 广州市星翼电子科技有限公司 2014-2024
//All rights reserved	
//********************************************************************************
//V1.1修改说明 20150528
//修正了CAN初始化函数的相关注释，更正了波特率计算公式
////////////////////////////////////////////////////////////////////////////////// 	 
 
//CAN接收RX0中断使能
#define CAN_RX0_INT_ENABLE	0		//0,不使能;1,使能.								    
										 							 				    
u8 CAN_Mode_Init(u8 tsjw,u8 tbs2,u8 tbs1,u16 brp,u8 mode);//CAN初始化
 
u32 Can_Send_Msg(u8* msg,u8 len,u32 appid);

u8 Can_Receive_Msg(u8 *buf);							//接收数据
#endif




























