#ifndef OLED_H
#define OLED_H

#include "main.h"
#include "i2c.h"
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include "CodeTab.h"

#define OLED_ADDR    (0x3C << 1)
#define MAX_TICKS 32    //限制坐标轴刻度数量的上限

extern uint8_t OLED_GRAM[1024];
extern uint8_t oled_reinit_request;

typedef struct {
    uint8_t origin_x;      // 原点列坐标 (0~127)
    uint8_t origin_y;      // 原点行坐标 (0~63)
    float   x_min;         // 横轴用户最小值
    float   x_max;         // 横轴用户最大值
    float   y_min;         // 纵轴用户最小值
    float   y_max;         // 纵轴用户最大值
    uint8_t x_log;         // 横轴类型：0=线性，1=对数
    uint8_t y_log;         // 纵轴类型：0=线性，1=对数
    uint8_t x_len;         // 横轴最大像素长度（限制值）
    uint8_t y_len;         // 纵轴最大像素长度（限制值）
    float   px_per_unit_x; // 横轴单位长度像素数
    float   px_per_unit_y; // 纵轴单位长度像素数
    //独立轴控制参数
    uint8_t x_max_ticks;   // 横轴最大刻度数（0=自动）
    uint8_t y_max_ticks;   // 纵轴最大刻度数（0=自动）
    uint8_t x_max_labels;  // 横轴最大标签数（0=全部显示）
    uint8_t y_max_labels;  // 纵轴最大标签数（0=全部显示）
    float   x_tick_step;   // 横轴固定步长（0=自动计算）
    float   y_tick_step;   // 纵轴固定步长（0=自动计算）
} OLED_CoordSys;


void OLED_Init(void);
void OLED_Clear(void);
void OLED_ClearArea(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint8_t color);
void OLED_DrawBox(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint8_t color);
void OLED_DrawPixel(uint8_t x, uint8_t y, uint8_t color);
void OLED_ShowBitmap(const uint8_t *bitmap, uint8_t x, uint8_t y, uint8_t w, uint8_t h);
void OLED_ShowString(uint8_t x, uint8_t y, const char *str, uint8_t color);
void OLED_ShowStringCN(uint8_t x, uint8_t y, const char *str, uint8_t color);
void OLED_ShowString_Param(uint8_t x, uint8_t y, uint8_t color, const char *format, ...);
void OLED_ShowStringCN_Param(uint8_t x, uint8_t y, uint8_t color, const char *format, ...);
void OLED_DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, uint8_t color);
void OLED_SetCoord(OLED_CoordSys *cs, uint8_t ox, uint8_t oy,
    float xmin, float xmax, float ymin, float ymax,
    uint8_t xlog, uint8_t ylog,
    uint8_t x_len, uint8_t y_len,
    float px_per_unit_x, float px_per_unit_y,
    uint8_t x_max_ticks, uint8_t y_max_ticks,
    uint8_t x_max_labels, uint8_t y_max_labels,
    float x_tick_step, float y_tick_step);
void OLED_DrawAxis(OLED_CoordSys *cs, uint8_t color);
void OLED_DrawDataPoint(OLED_CoordSys *cs, float x, float y, uint8_t color);
void OLED_DrawDataLine(OLED_CoordSys *cs, const float *x_vals, const float *y_vals, uint16_t num, uint8_t color);
void OLED_SetContrast(uint8_t contrast);
void OLED_Refresh(void);
void OLED_Refresh_DMA(void);
void OLED_ProcessDMA(void);
void OLED_RefreshArea_DMA(uint8_t x, uint8_t y, uint8_t w, uint8_t h);
uint8_t OLED_IsBusy(void);
void I2C_Software_Reset_Bus(void);

#endif /* OLED_H */