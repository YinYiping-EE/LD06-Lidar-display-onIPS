/*
 * radar_display.h
 *
 * 雷达显示模块头文件 - 定义显示相关的常量、数据结构和函数接口
 *
 * Created on: 2025年9月27日
 * Author: 阴一平
 */

#ifndef CODE_RADAR_DISPLAY_H_
#define CODE_RADAR_DISPLAY_H_

/* 屏幕显示参数定义 */
#define SCREEN_SIZE      239     // 屏幕尺寸（正方形）
#define SCREEN_RADIUS    118     // 屏幕半径
#define SCREEN_CENTER    119     // 屏幕中心坐标
#define SECTIONAL_HEIGHT 60      // 剖面显示高度
#define BEEP_PIN         P33_10  // 蜂鸣器引脚定义

/* 外部变量声明 */
extern int scan_direction;       // 扫描方向: 1-向右扫描, -1-向左扫描
extern uint16 current_column;    // 当前扫描的列索引
extern int scale_length;         // 屏幕显示最远距离
extern int movement_only;        // 运动物体显示模式标志位

/**
 * @brief 显示模式枚举
 *
 * 定义三种显示模式：
 * - SECTIONAL_DISPLAY: 剖面显示模式
 * - PARAMETER_DISPLAY: 参数显示模式
 * - NONE_DISPLAY: 无附加显示模式
 */
typedef enum {
    SECTIONAL_DISPLAY,   // 剖面显示模式
    PARAMETER_DISPLAY,   // 参数显示模式
    NONE_DISPLAY         // 无附加显示模式
} display_selection;

/**
 * @brief 雷达预警系统数据结构
 *
 * 记录四个象限中检测到的运动物体数量
 */
typedef struct {
    uint8_t part1_count;  // 第一象限运动物体计数
    uint8_t part2_count;  // 第二象限运动物体计数
    uint8_t part3_count;  // 第三象限运动物体计数
    uint8_t part4_count;  // 第四象限运动物体计数
} RWR_data;

/* 外部变量声明 */
extern display_selection display_mode;  // 当前显示模式

/* 函数声明 */

/**
 * @brief 雷达预警显示函数
 */
void rwr_display(void);

/**
 * @brief 极坐标网格初始化函数
 */
void polar_init(void);

/**
 * @brief 三角函数表初始化函数
 */
void init_trig_table(void);

/**
 * @brief 极坐标转直角坐标函数
 */
void polar_to_cartesian(void);

/**
 * @brief X轴扫描显示函数
 *
 * @param x 扫描列位置
 * @param y_start 扫描起始Y坐标
 * @param y_end 扫描结束Y坐标
 */
void x_axis_scan(uint16 x, uint16 y_start, uint16 y_end);

/**
 * @brief 主屏幕显示控制函数
 *
 * @param pre_selection 预设显示模式
 */
void screen_display(display_selection pre_selection);

/**
 * @brief 参数信息显示函数
 */
void parameter_display(void);

/**
 * @brief 激光雷达数据缩放函数
 *
 * @param scaled_data 输出的缩放后数据数组指针
 * @param output_length 输出数组长度
 * @param pixel_height_limit 像素高度限制
 * @param max_distance 最远检测距离
 */
void scale_lidar_data(int *scaled_data, int output_length, int pixel_height_limit, int max_distance);

#endif /* CODE_RADAR_DISPLAY_H_ */
