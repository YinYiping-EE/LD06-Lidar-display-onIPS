# 雷达显示模块 (Radar Display Module)
![效果展示图](https://github.com/YinYiping-EE/LD06-Lidar-Parse-Library/blob/main/IMG_20251008_180515.jpg)
## 模块概述
本工程由雷达解算和雷达显示两大核心模块组成，本文档仅介绍显示模块，解算的介绍参见https://github.com/YinYiping-EE/LD06-Lidar-Parse-Library
雷达显示模块是一个用于激光雷达数据可视化的嵌入式C语言模块，主要功能是将极坐标雷达数据转换为直角坐标并在屏幕上显示，支持多种显示模式和运动物体检测。

## 连接方式
LD06共有四根线，5v和GND直接连接在开发板上即可，data线连接单片机的rx口上（工程里面用的GPS模块同款rxtx口——UART3），最后一根线为pwm控制速度，可以直接接地（此时默认转速7200d/s）。

## 文件结构

```
├── radar_display.h          # 头文件 - 定义显示相关的常量、数据结构和函数接口
├── radar_display.c          # 源文件 - 实现显示功能核心逻辑
└── 依赖文件
    ├── zf_common_headfile.h # 逐飞通用头文件
    └── 图像资源文件         # 方向指示图标
```

## 核心数据结构

### 显示模式枚举
```c
typedef enum {
    SECTIONAL_DISPLAY,   // 剖面显示模式 - 显示距离剖面图
    PARAMETER_DISPLAY,   // 参数显示模式 - 显示雷达参数信息
    NONE_DISPLAY         // 无附加显示模式 - 仅显示雷达扫描
} display_selection;
```

### 雷达预警数据结构
```c
typedef struct {
    uint8_t part1_count;  // 第一象限运动物体计数
    uint8_t part2_count;  // 第二象限运动物体计数
    uint8_t part3_count;  // 第三象限运动物体计数
    uint8_t part4_count;  // 第四象限运动物体计数
} RWR_data;
```

## 系统架构图

```mermaid
graph TB
    A[激光雷达数据] --> B[极坐标转换]
    B --> C[显示数组更新]
    C --> D[扫描显示控制]
    D --> E[屏幕绘制]
    
    F[用户设置] --> G[显示模式选择]
    G --> D
    
    H[运动检测] --> I[预警计数]
    I --> J[方向预警显示]
    
    K[参数计算] --> L[参数信息显示]
    
    D --> E
    J --> E
    L --> E
```

## 函数调用流程图

### 主显示控制流程
```mermaid
graph TD
    A[主程序循环] --> B[screen_display]
    B --> C{显示模式判断}
    C -->|参数/无显示| D[x_axis_scan 扫描线动画]
    C -->|剖面显示| E[x_axis_scan 扩展扫描范围]
    
    D --> F[column_display 列数据绘制]
    E --> F
    
    F --> G[更新扫描位置]
    G --> H{边界检查}
    H -->|到达边界| I[改变扫描方向]
    I --> J[polar_to_cartesian 数据更新]
    H -->|未达边界| K[继续扫描]
    
    J --> L{更新计数检查}
    L -->|计数满30次| M[parameter_display 参数显示]
    M --> N[rwr_display 预警显示]
    L -->|计数未满| O[计数递增]
```

### 极坐标转换流程
```mermaid
graph TD
    A[polar_to_cartesian] --> B[初始化显示数组]
    B --> C[重置象限计数器]
    C --> D[遍历所有角度点]
    
    D --> E{角度象限判断}
    E -->|0-90°| F[part1_count++]
    E -->|90-180°| G[part2_count++]
    E -->|180-270°| H[part3_count++]
    E -->|270-360°| I[part4_count++]
    
    F --> J[距离标准化]
    G --> J
    H --> J
    I --> J
    
    J --> K[极坐标转直角坐标]
    K --> L{坐标有效性检查}
    L -->|有效| M{运动标志判断}
    L -->|无效| N[跳过该点]
    
    M -->|静态物体| O[标记为绿色]
    M -->|运动物体| P[标记为红色]
    M -->|网格重叠| Q[特殊标记处理]
    
    O --> R[更新显示数组]
    P --> R
    Q --> R
    
    R --> S[更新剖面数据]
    S --> T[完成所有点处理]
```

## 核心函数详解

### 1. 初始化函数

#### `init_trig_table()`
- **功能**: 预计算三角函数查找表
- **原理**: 计算0-2π范围内的sin/cos值，加速极坐标转换
- **优化**: 避免实时计算三角函数，提高显示性能

#### `polar_init()`
- **功能**: 初始化极坐标网格
- **显示**: 绘制距离圆环网格线（全距离和半距离）

### 2. 坐标转换函数

#### `polar_to_cartesian()`
- **输入**: 极坐标雷达数据 (`lidar.point[]`)
- **输出**: 直角坐标显示数组 (`display_array[][]`)
- **处理流程**:
  1. 清空显示数组（保留网格标记）
  2. 统计各象限运动物体数量
  3. 距离标准化和坐标转换
  4. 根据运动标志设置显示颜色

#### `standardize(int length)`
- **功能**: 距离值标准化
- **参数**: 原始距离值(mm)
- **返回**: 屏幕像素距离
- **范围限制**: 0 ~ `scale_length`

### 3. 显示控制函数

#### `screen_display(display_selection pre_selection)`
- **主显示控制函数**
- **扫描机制**: 双向逐列扫描（左右往复）
- **更新策略**: 到达边界时更新雷达数据
- **参数显示**: 每30帧更新一次参数信息

#### `column_display(uint16 column, uint16 y_offset, display_selection selection)`
- **功能**: 单列数据显示
- **颜色编码**:
  - 绿色: 静态物体/网格线
  - 红色: 运动物体
  - 白色: 中心参考点

### 4. 辅助显示函数

#### `parameter_display()`
显示雷达参数信息：
- 型号(TYP)、转速(RPS)、速度(SPD)
- FIFO使用情况、CRC状态
- 角度分辨率(FRAC)、量程(SCAL)
- 检测模式(MOVE/BOTH)

#### `rwr_display()`
- **功能**: 四方向运动预警显示
- **触发条件**: 象限内运动物体超过阈值(30%)
- **效果**: 高亮方向图标 + 蜂鸣器报警

![效果展示图](https://github.com/YinYiping-EE/PocketLidar-Mapper-onIPS-microchip/blob/main/%E5%B1%8F%E5%B9%95%E8%AE%BE%E8%AE%A1%E5%9B%BE.jpg)
## 使用示例

### 基本集成示例

```c
#include "radar_display.h"
#include "radar_cal.h"  // 数据解析模块

int main(void)
{
    // 系统初始化
    system_init();
    
    // 显示模块初始化
    init_trig_table();      // 初始化三角函数表
    polar_init();           // 初始化极坐标网格
    
    // 雷达数据模块初始化
    radar_init();
    
    while(1)
    {
        // 处理雷达数据（数据解析模块）
        radar_data_process();
        
        // 显示雷达数据（显示模块）
        screen_display(PARAMETER_DISPLAY);
        
        // 其他应用逻辑
        application_logic();
        
        delay_ms(10);
    }
}
```

### 显示模式切换示例

```c
// 切换到剖面显示模式
void switch_to_sectional_mode(void)
{
    display_mode = SECTIONAL_DISPLAY;
    reset_scan();  // 重置扫描状态
}

// 切换到参数显示模式  
void switch_to_parameter_mode(void)
{
    display_mode = PARAMETER_DISPLAY;
    reset_scan();
}

// 设置检测模式
void set_detection_mode(int move_only)
{
    movement_only = move_only;
}

// 调整显示量程
void set_display_range(int range_mm)
{
    scale_length = range_mm;
}
```

### 数据访问示例

```c
// 获取特定方向的运动物体数量
int get_movement_count(int direction)
{
    switch(direction) {
        case 0: return rwr.part1_count;  // 东北
        case 1: return rwr.part2_count;  // 东南  
        case 2: return rwr.part3_count;  // 西北
        case 3: return rwr.part4_count;  // 西南
        default: return 0;
    }
}

// 检查特定角度是否有障碍物
int check_obstacle_at_angle(float angle_deg, int threshold_mm)
{
    int index = (int)(angle_deg / 360.0f * FRACTION_COUNT);
    if(index >= 0 && index < FRACTION_COUNT) {
        return lidar.point[index].distance < threshold_mm;
    }
    return 0;
}
```

## 配置参数

### 屏幕参数
```c
#define SCREEN_SIZE      239     // 屏幕尺寸（正方形）
#define SCREEN_RADIUS    118     // 屏幕半径  
#define SCREEN_CENTER    119     // 屏幕中心坐标
#define SECTIONAL_HEIGHT 60      // 剖面显示高度
```

### 性能调优参数
- `scale_length`: 显示量程（默认1000mm）
- `movement_only`: 运动检测模式标志
- `FRACTION_COUNT`: 角度分辨率（依赖数据解析模块）

## 硬件依赖

- **显示设备**: IPS200 LCD屏幕 (240x320)
- **报警输出**: 蜂鸣器 (P33_10)
- **图像资源**: 方向指示图标（32x32像素）

## 移植注意事项

1. **显示驱动**: 修改`ips200_*`函数以适应不同显示设备
2. **GPIO控制**: 调整蜂鸣器引脚定义`BEEP_PIN`
3. **内存优化**: 显示数组占用较大，可根据屏幕尺寸调整
4. **性能优化**: 三角函数表可减小精度以节省内存

## 故障排除

### 常见问题
1. **显示异常**: 检查`SCREEN_SIZE`与实际屏幕匹配
2. **坐标偏移**: 验证`SCREEN_CENTER`设置正确
3. **内存不足**: 减少`FRACTION_COUNT`或使用压缩算法
4. **显示卡顿**: 优化`polar_to_cartesian`计算效率

该模块为激光雷达应用提供了完整的可视化解决方案，支持实时扫描显示、运动检测预警和参数监控等功能。
