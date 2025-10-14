/*
 * radar_display.c
 *
 * 雷达显示模块 - 处理激光雷达数据的可视化显示
 * 功能包括：极坐标转换、扫描显示、参数显示、运动检测显示等
 *
 * Created on: 2025年9月27日
 * Author: 阴一平
 */
#include "zf_common_headfile.h"

/* 全局变量定义 */
int scale_length = 1000;                    // 屏幕显示最远距离，单位mm
int movement_only = 0;                      // 运动物体显示模式标志位
RWR_data rwr;                               // 雷达预警系统数据结构

/* 显示数组定义 */
int8 display_array[SCREEN_SIZE][SCREEN_SIZE] = {0};     // 主显示数组
int display_array_sectional[SCREEN_SIZE] = {0};         // 剖面显示数据数组

/* 预计算的三角函数表 */
float sin_table[FRACTION_COUNT];            // 正弦值查找表
float cos_table[FRACTION_COUNT];            // 余弦值查找表

/* 扫描控制变量 */
int scan_direction = 1;                     // 扫描方向: 1-向右扫描, -1-向左扫描
uint16 current_column = 0;                  // 当前扫描的列索引
display_selection display_mode = PARAMETER_DISPLAY;  // 当前显示模式

/**
 * @brief 初始化三角函数查找表
 *
 * 预计算0到2π范围内的正弦和余弦值，用于极坐标转换的快速计算
 */
void init_trig_table() {
    for (int i = 0; i < FRACTION_COUNT; i++) {
        float angle_rad = 2 * 3.14159265f * i / FRACTION_COUNT;
        sin_table[i] = sinf(angle_rad);
        cos_table[i] = cosf(angle_rad);
    }
}

/**
 * @brief 距离标准化函数
 *
 * 将实际距离值转换为屏幕像素距离
 *
 * @param length 原始距离值
 * @return int 标准化后的像素距离
 */
int standardize(int length) {
    int temp = 0;
    if (length > scale_length)
        length = scale_length;
    else if (length <= 0)
        return 1;

    temp = (int)(SCREEN_RADIUS * length / scale_length);
    return temp;
}

/**
 * @brief 极坐标转直角坐标并写入显示数组
 *
 * 将激光雷达的极坐标数据转换为屏幕直角坐标系数据，
 * 同时进行运动物体检测和计数
 */
void polar_to_cartesian() {
    // 初始化显示数组，保留特殊标记值
    for (int i = 0; i < SCREEN_SIZE; i++) {
        for (int j = 0; j < SCREEN_SIZE; j++) {
            if(display_array[i][j] != -1 && display_array[i][j] != -2)
                display_array[i][j] = 0;
            else if(display_array[i][j] == -2)
                display_array[i][j] = -1;
        }
    }

    // 重置各象限运动物体计数器
    rwr.part1_count = 0;
    rwr.part2_count = 0;
    rwr.part3_count = 0;
    rwr.part4_count = 0;

    // 遍历所有角度数据点
    for (int i = 0; i < FRACTION_COUNT; i++) {
        int distance = lidar.point[i].distance;
        int temp = (int)FRACTION_COUNT / 4;

        // 统计各象限运动物体数量
        if(i >= 0 && i < temp && lidar.point[i].movement_flag) rwr.part1_count++;
        else if(i >= temp && i < temp * 2 && lidar.point[i].movement_flag) rwr.part2_count++;
        else if(i >= temp * 2 && i < temp * 3 && lidar.point[i].movement_flag) rwr.part3_count++;
        else if(i >= temp * 3 && i < FRACTION_COUNT && lidar.point[i].movement_flag) rwr.part4_count++;

        // 跳过无效距离数据
        if (distance <= 0) continue;

        // 标准化距离值
        int pixel_distance = standardize(distance);

        // 使用查找表计算直角坐标
        int x = SCREEN_CENTER + (int)(pixel_distance * cos_table[i]);
        int y = SCREEN_CENTER + (int)(pixel_distance * sin_table[i]);

        // 坐标有效性检查并更新显示数组
        if (x >= 0 && x < SCREEN_SIZE && y >= 0 && y < SCREEN_SIZE) {
            if(lidar.point[i].movement_flag == 0 && display_array[y][x] != -1)
                display_array[y][x] = 1;                    // 静态物体标记
            else if(lidar.point[i].movement_flag == 1 && display_array[y][x] != -1){
                display_array[y][x] = 2;                    // 运动物体标记
                lidar.point[i].movement_flag = 0;
            }
            else if(lidar.point[i].movement_flag == 1 && (display_array[y][x] == -1 || display_array[y][x] == -2)){
                display_array[y][x] = -2;                   // 运动物体与网格重叠标记
                lidar.point[i].movement_flag = 0;
            }
        }
    }

    // 更新剖面显示数据
    scale_lidar_data(display_array_sectional, SCREEN_SIZE, SECTIONAL_HEIGHT, 6000);
}

/**
 * @brief 初始化极坐标网格
 *
 * 绘制极坐标系的参考网格线
 */
void polar_init() {
    // 绘制完整距离和半距离的极坐标网格
    for (int i = 0; i < FRACTION_COUNT; i++) {
        int distance = scale_length;
        int pixel_distance = standardize(distance);

        // 绘制完整距离网格点
        int x = SCREEN_CENTER + (int)(pixel_distance * cos_table[i]);
        int y = SCREEN_CENTER + (int)(pixel_distance * sin_table[i]);
        if (x >= 0 && x < SCREEN_SIZE && y >= 0 && y < SCREEN_SIZE) {
            display_array[y][x] = -1;  // 网格点标记
        }

        // 绘制半距离网格点
        x = SCREEN_CENTER + (int)(pixel_distance * cos_table[i] / 2);
        y = SCREEN_CENTER + (int)(pixel_distance * sin_table[i] / 2);
        if (x >= 0 && x < SCREEN_SIZE && y >= 0 && y < SCREEN_SIZE) {
            display_array[y][x] = -1;  // 网格点标记
        }
    }
}

/**
 * @brief 列数据显示函数
 *
 * 在指定列位置绘制显示数组中的数据点
 *
 * @param column 列索引
 * @param y_offset Y轴偏移量
 * @param selection 显示模式选择
 */
void column_display(uint16 column, uint16 y_offset, display_selection selection){
    // 参数有效性检查
    if(column > SCREEN_SIZE || column < 0 || y_offset < 0 || y_offset > 119)
        return;

    // 遍历列中的所有像素点
    for(int i = 0; i < SCREEN_SIZE; i++){
        if((display_array[i][column] == 1 && movement_only == 0) || display_array[i][column] == -1){
            ips200_draw_point(column, i + y_offset, RGB565_GREEN);  // 静态物体或网格点
        }
        else if(display_array[i][column] == 2 || display_array[i][column] == -2){
            ips200_draw_point(column, i + y_offset, RGB565_RED);    // 运动物体
        }
    }

    // 绘制中心参考点
    if(column == SCREEN_CENTER){
        ips200_draw_point(column, SCREEN_CENTER, RGB565_WHITE);
        ips200_draw_point(column, SCREEN_CENTER - 1, RGB565_WHITE);
        ips200_draw_point(column, SCREEN_CENTER + 1, RGB565_WHITE);
    }

    // 绘制底部参考线
    ips200_draw_point(column, SCREEN_SIZE, RGB565_GREEN);

    // 剖面显示模式处理
    if(selection == SECTIONAL_DISPLAY){
        if (display_array_sectional[column] > 0) {
            // 根据距离值计算剖面显示高度
            uint16 y_pos = SCREEN_SIZE + (SECTIONAL_HEIGHT - display_array_sectional[column]);
            if (y_pos >= 0 && y_pos < 320) {
                ips200_draw_point(column, y_pos, RGB565_RED);
            }
        }
    }
}

/**
 * @brief X轴扫描显示函数
 *
 * 实现逐列扫描的视觉效果
 *
 * @param x 当前扫描列
 * @param y_start 扫描起始Y坐标
 * @param y_end 扫描结束Y坐标
 */
void x_axis_scan(uint16 x, uint16 y_start, uint16 y_end) {
    // 参数有效性检查
    if(y_end >= 320 || y_start < 0 || x >= SCREEN_SIZE || x <= 0)
        return;

    // 绘制新扫描线并清除旧扫描线
    ips200_draw_line(x + scan_direction, y_start, x + scan_direction, y_end, RGB565_GREEN);
    system_delay_us(200);
    ips200_draw_line(x, y_start, x, y_end, RGB565_BLACK);
}

/**
 * @brief 主屏幕显示函数
 *
 * 控制整个显示流程，包括扫描显示、模式切换和数据更新
 *
 * @param pre_selection 预设的显示模式
 */
void screen_display(display_selection pre_selection){
    static int count = 0;
    static display_selection selection = PARAMETER_DISPLAY;

    // 根据显示模式选择扫描范围
    if(selection == NONE_DISPLAY || selection == PARAMETER_DISPLAY){
        x_axis_scan(current_column, 0, SCREEN_SIZE);
    }
    else if(selection == SECTIONAL_DISPLAY){
        x_axis_scan(current_column, 0, SCREEN_SIZE + SECTIONAL_HEIGHT);
    }

    // 显示当前列数据
    column_display(current_column, 0, selection);
    current_column += scan_direction;

    // 扫描边界检查和方向切换
    if (current_column >= SCREEN_SIZE) {
        selection = pre_selection;
        current_column = SCREEN_SIZE - 2;  // 回到倒数第二列
        scan_direction = -1;               // 改变方向为向左
        polar_to_cartesian();              // 更新极坐标数据
    }
    else if (current_column < 0) {
        selection = pre_selection;
        current_column = 1;                // 回到第二列
        scan_direction = 1;                // 改变方向为向右
        polar_to_cartesian();              // 更新极坐标数据
    }

    // 定期更新参数显示（每30次扫描更新一次）
    if(count == 30){
        count = 0;
        if(selection == PARAMETER_DISPLAY){
            parameter_display();           // 显示参数信息
            rwr_display();                 // 显示雷达预警信息
        }
    }
    else
        count++;
}

/**
 * @brief 参数显示函数
 *
 * 在屏幕底部显示激光雷达的各项参数信息
 */
void parameter_display(void){
    // 显示激光雷达型号
    ips200_show_string(1, SCREEN_SIZE + 2, "TYP LD06");

    // 显示转速信息
    ips200_show_string(1, SCREEN_SIZE + 2 + 16 * 1, "RPS");
    ips200_show_float(1 + 8 * 5, SCREEN_SIZE + 2 + 16 * 1, lidar.frequency, 2, 1);

    // 显示速度信息
    ips200_show_string(1, SCREEN_SIZE + 2 + 16 * 2, "SPD");
    ips200_show_int(1 + 8 * 5, SCREEN_SIZE + 2 + 16 * 2, lidar.speed, 4);

    // 显示FIFO使用情况
    ips200_show_string(1, SCREEN_SIZE + 2 + 16 * 3, "FIFO");
    ips200_show_int(1 + 8 * 5, SCREEN_SIZE + 2 + 16 * 3, fifo_used_space, 4);

    // 显示CRC校验状态
    if(lidar.crc_condition == 1)
        ips200_show_string(1 + 80, SCREEN_SIZE + 2, "CRC WRONG");
    else
        ips200_show_string(1 + 80, SCREEN_SIZE + 2, "CRC PASS.");

    // 显示角度分辨率
    ips200_show_string(1 + 80, SCREEN_SIZE + 2 + 16 * 1, "FRAC");
    ips200_show_int(80 + 8 * 5, SCREEN_SIZE + 2 + 16 * 1, FRACTION_COUNT, 4);

    // 显示量程设置
    ips200_show_string(1 + 80, SCREEN_SIZE + 2 + 16 * 2, "SCAL");
    ips200_show_int(80 + 8 * 5, SCREEN_SIZE + 2 + 16 * 2, scale_length / 10, 2);

    // 显示检测模式
    if(movement_only == 1)
        ips200_show_string(80 + 1, SCREEN_SIZE + 2 + 16 * 3, "MOVE MODE");
    else
        ips200_show_string(80 + 1, SCREEN_SIZE + 2 + 16 * 3, "BOTH MODE");
}

/**
 * @brief 雷达预警显示函数
 *
 * 在屏幕四个象限显示运动物体预警信息
 */
void rwr_display(void){
    int threshold = (int)(FRACTION_COUNT / 4 * 0.3);  // 预警阈值
    static int list[4] = {0, 0, 0, 0};               // 预警状态记录

    // 东北象限预警处理
    if(rwr.part4_count > threshold && list[0] == 0){
        ips200_show_rgb565_image(165 + 32, SCREEN_SIZE + 1, gImage_northeast_, 32, 32, 32, 32, 0);
        gpio_set_level(BEEP_PIN, 1);  // 触发蜂鸣器
        list[0] = 1;
    }
    else{
        ips200_show_rgb565_image(165 + 32, SCREEN_SIZE + 1, gImage_northeast, 32, 32, 32, 32, 0);
        gpio_set_level(BEEP_PIN, 0);  // 关闭蜂鸣器
        list[0] = 0;
    }

    // 东南象限预警处理
    if(rwr.part1_count > threshold && list[1] == 0){
        ips200_show_rgb565_image(165 + 32, SCREEN_SIZE + 1 + 32, gImage_southeast_, 32, 32, 32, 32, 0);
        gpio_set_level(BEEP_PIN, 1);
        list[1] = 1;
    }
    else{
        ips200_show_rgb565_image(165 + 32, SCREEN_SIZE + 1 + 32, gImage_southeast, 32, 32, 32, 32, 0);
        gpio_set_level(BEEP_PIN, 0);
        list[1] = 0;
    }

    // 西北象限预警处理
    if(rwr.part3_count > threshold && list[2] == 0){
        ips200_show_rgb565_image(165, SCREEN_SIZE + 1, gImage_northwest_, 32, 32, 32, 32, 0);
        gpio_set_level(BEEP_PIN, 1);
        list[2] = 1;
    }
    else{
        ips200_show_rgb565_image(165, SCREEN_SIZE + 1, gImage_northwest, 32, 32, 32, 32, 0);
        gpio_set_level(BEEP_PIN, 0);
        list[2] = 0;
    }

    // 西南象限预警处理
    if(rwr.part2_count > threshold && list[3] == 0){
        ips200_show_rgb565_image(165, SCREEN_SIZE + 1 + 32, gImage_southwest_, 32, 32, 32, 32, 0);
        gpio_set_level(BEEP_PIN, 1);
        list[3] = 1;
    }
    else{
        ips200_show_rgb565_image(165, SCREEN_SIZE + 1 + 32, gImage_southwest, 32, 32, 32, 32, 0);
        gpio_set_level(BEEP_PIN, 0);
        list[3] = 0;
    }
}

/**
 * @brief 重置扫描状态
 *
 * 将扫描方向和当前位置重置为初始状态
 */
void reset_scan() {
    scan_direction = 1;
    current_column = 0;
}

/**
 * @brief 激光雷达数据缩放函数
 *
 * 将激光雷达距离数据等比例缩放到指定长度的数组，并进行像素高度转换
 *
 * @param scaled_data 输出的缩放后数据数组指针（像素值）
 * @param output_length 输出数组的长度
 * @param pixel_height_limit 显示像素高度限制（如80px）
 * @param max_distance 最远检测距离（如4000mm）
 * @note 如果FRACTION_COUNT > output_length，会进行降采样并保持整体趋势
 */
void scale_lidar_data(int *scaled_data, int output_length, int pixel_height_limit, int max_distance) {
    // 参数有效性检查
    if (scaled_data == NULL || output_length <= 0 || pixel_height_limit <= 0 || max_distance <= 0) {
        return;
    }

    // 数据点数小于等于输出长度时的直接映射
    if (FRACTION_COUNT <= output_length) {
        float scale_ratio = (float)FRACTION_COUNT / output_length;

        for (int output_idx = 0; output_idx < output_length; output_idx++) {
            float data_idx_f = output_idx * scale_ratio;
            int data_idx = (int)(data_idx_f + 0.5f); // 四舍五入取整

            if (data_idx >= FRACTION_COUNT) {
                data_idx = FRACTION_COUNT - 1;
            }

            // 距离值转换为像素高度
            int distance = lidar.point[data_idx].distance;
            if (distance > 0) {
                if (distance > max_distance) {
                    distance = max_distance; // 限制最大距离
                }
                scaled_data[output_idx] = (int)((distance * pixel_height_limit) / max_distance);
            } else {
                scaled_data[output_idx] = 0; // 无效数据处理
            }
        }
    } else {
        // 数据点数大于输出长度时的降采样处理
        float scale_ratio = (float)FRACTION_COUNT / output_length;

        for (int output_idx = 0; output_idx < output_length; output_idx++) {
            int start_idx = (int)(output_idx * scale_ratio);
            int end_idx = (int)((output_idx + 1) * scale_ratio);

            // 确保索引不越界
            if (end_idx > FRACTION_COUNT) {
                end_idx = FRACTION_COUNT;
            }

            // 计算当前区间的统计值（取最大值）
            int max_val = 0;
            int valid_count = 0;

            for (int j = start_idx; j < end_idx; j++) {
                if (lidar.point[j].distance > 0) { // 忽略无效数据
                    if (lidar.point[j].distance > max_val) {
                        max_val = lidar.point[j].distance;
                    }
                    valid_count++;
                }
            }

            // 转换为像素高度
            if (valid_count > 0) {
                if (max_val > max_distance) {
                    max_val = max_distance; // 限制最大距离
                }
                scaled_data[output_idx] = (int)((max_val * pixel_height_limit) / max_distance);
            } else {
                scaled_data[output_idx] = 0; // 没有有效数据
            }
        }
    }
}
