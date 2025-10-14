/*
 * menu.c
 *
 *  Created on: 2025年10月3日
 *      Author: 阴一平
 */


#include "zf_common_headfile.h"

uint8 key1_state = 1;                                                               // 按键动作状态
uint8 key2_state = 1;                                                               // 按键动作状态
uint8 key3_state = 1;                                                               // 按键动作状态
uint8 key4_state = 1;                                                               // 按键动作状态

uint8 key1_state_last = 0;                                                          // 上一次按键动作状态
uint8 key2_state_last = 0;                                                          // 上一次按键动作状态
uint8 key3_state_last = 0;                                                          // 上一次按键动作状态
uint8 key4_state_last = 0;

uint8 key1_flag;
uint8 key2_flag;
uint8 key3_flag;
uint8 key4_flag;

int row_num=0;
void key_scan()//按键扫描
    {


        //使用此方法优点在于，不需要使用while(1) 等待，避免处理器资源浪费

        //保存按键状态
        key1_state_last = key1_state;
        key2_state_last = key2_state;
        key3_state_last = key3_state;
        key4_state_last = key4_state;

        //读取当前按键状态
        key1_state = gpio_get_level(KEY1);
        key2_state = gpio_get_level(KEY2);
        key3_state = gpio_get_level(KEY3);
        key4_state = gpio_get_level(KEY4);


        //检测到按键按下之后  并放开置位标志位
        if(key1_state && !key1_state_last)   {key1_flag = 1;}
        if(key2_state && !key2_state_last)   {key2_flag = 1;}
        if(key3_state && !key3_state_last)   {key3_flag = 1;}
        if(key4_state && !key4_state_last)   {key4_flag = 1;}



    }


void Menu()//菜单函数
{

    key_scan();

    if(key1_flag)
    {
        key1_flag=0;
        if(movement_only==0)movement_only=1;
        else movement_only=0;
    }
    if(key2_flag)
    {
        key2_flag=0;
        if(display_mode==PARAMETER_DISPLAY)display_mode=SECTIONAL_DISPLAY;
        else if(display_mode==SECTIONAL_DISPLAY)display_mode=PARAMETER_DISPLAY;
    }
    if(key3_flag)
    {
        key3_flag=0;
        scale_length+=1000;
        if(scale_length>=12000)scale_length=12000;

    }
    if(key4_flag)
    {
        key4_flag=0;
        scale_length-=1000;
        if(scale_length<=1000)scale_length=1000;

    }


  }
