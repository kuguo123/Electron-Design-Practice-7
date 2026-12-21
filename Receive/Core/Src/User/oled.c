/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : oled.c
  * @brief          : SSD1315OLED, I2C1 Driver
  ******************************************************************************
  */
/* USER CODE END Header */
#include "oled.h"

uint8_t OLED_GRAM[1024] = {0};
static volatile uint8_t dma_busy = 0;           // DMA 传输是否进行中（0空闲，1忙碌）
static uint8_t dma_page = 0;                    // 当前正在发送的页码（0-7）
// 区域 DMA 刷新状态变量
static volatile uint8_t area_dma_busy = 0;      // 区域DMA是否忙碌
static uint8_t area_dma_cur_page;               // 当前正在发送的页码
static uint8_t area_dma_start_page;             // 起始页
static uint8_t area_dma_end_page;               // 结束页
static uint8_t area_dma_start_col;              // 起始列
static uint8_t area_dma_data_len;               // 每页数据长度（=区域宽度）
// 缓冲区结构: [0x80, Cmd1, 0x80, Cmd2, 0x80, Cmd3, 0x40, Data1...DataN]
static uint8_t page_tx_buf[135];
static uint8_t area_tx_buf[135];
// DMA 单页完成状态
static volatile uint8_t dma_data_sent = 0;      // 当前页数据已由 DMA 发送完成，等待主循环处理下一页
static volatile uint8_t area_dma_data_sent = 0;
uint8_t oled_reinit_request = 0;                //请求重新复位OLED

static void OLED_WriteCmd(uint8_t cmd)
{
  uint8_t buf[2] = {0x00, cmd};   //0x00代表是命令
  if(HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDR, buf, 2, 10) != HAL_OK)
  {
    oled_reinit_request = 1;
  }
}

/**
  * @brief 初始化OLED
  */
void OLED_Init(void)
{
  //HAL_Delay(100);     // 等待上电稳定

  OLED_WriteCmd(0xAE);  // 关闭显示

  OLED_WriteCmd(0xD5);  // 设置显示时钟分频
  OLED_WriteCmd(0x80);  // 建议值
  OLED_WriteCmd(0xA8);  // 多路复用比
  OLED_WriteCmd(0x3F);  // 64行
  OLED_WriteCmd(0xD3);  // 显示偏移
  OLED_WriteCmd(0x00);
  OLED_WriteCmd(0x40);  // 起始行
  OLED_WriteCmd(0x8D);  // 电荷泵
  OLED_WriteCmd(0x14);  // 使能电荷泵
  OLED_WriteCmd(0x20);  // 内存寻址模式
  OLED_WriteCmd(0x00);  // 水平寻址模式
  /* Note1：很多OLED模块在PCB上为了布线方便，会把屏幕的物理原点（通常左上角）放在模块的右下角。
  使用 0xA1 和 0xC8 可以让你的软件坐标（左上角为原点）与屏幕实际显示方向一致。
  0xA0：列地址0映射到SEG0（不镜像）；0xA1：列地址0映射到SEG127（显示内容左右镜像）。
  0xC0：从COM0到COM63（从上到下）；0xC8：从COM63到COM0（从下到上，显示内容上下翻转）*/
  OLED_WriteCmd(0xA1);  // 段重映射（列地址 127->0）
  OLED_WriteCmd(0xC8);  // 行扫描方向（COM 反向）
  /* Note1 Ends */
  OLED_WriteCmd(0xDA);  // COM 引脚配置
  OLED_WriteCmd(0x12);  // 默认值
  OLED_WriteCmd(0x81);  // 对比度设置
  OLED_WriteCmd(0x7F);  // 中等亮度
  OLED_WriteCmd(0xD9);  // 预充电周期
  OLED_WriteCmd(0xF1);
  OLED_WriteCmd(0xDB);  // VCOMH 电压倍率
  OLED_WriteCmd(0x40);
  OLED_WriteCmd(0xA4);  // 全显示开启（正常）
  OLED_WriteCmd(0xA6);  // 正常显示（0为暗，1为亮）

  //OLED_Clear();
  OLED_WriteCmd(0xAF);  // 开启显示
}

/**
  * @brief 设置 OLED 屏幕的对比度/亮度
  * @param contrast: 对比度值 (0-255)
  *        0: 最暗（几乎熄灭）
  *        255: 最亮
  * @note  值越大，屏幕越亮。复位值通常为 0x7F。
  */
void OLED_SetContrast(uint8_t contrast)
{
  OLED_WriteCmd(0x81);   // 对比度控制命令
  OLED_WriteCmd(contrast); // 写入对比度值
}

/**
  * @brief 清屏（仅清空显存，需手动调用OLED_Refresh/OLED_Refresh_DMA同步到屏幕）
  */
void OLED_Clear(void)
{
  memset(OLED_GRAM, 0, 1024);
}

/**
  * @brief 清除（或填充）OLED 指定矩形区域
  * @param x: 起始列 (0-127)
  * @param y: 起始行 (0-63)
  * @param w: 宽度（像素）
  * @param h: 高度（像素）
  * @param color: 0=灭，1=亮
  */
void OLED_ClearArea(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint8_t color)
{
  // 边界裁剪
  if (x >= 128 || y >= 64 || w == 0 || h == 0) return;
  if (x + w > 128) w = 128 - x;
  if (y + h > 64)  h = 64 - y;

  uint8_t start_page = y / 8;
  uint8_t end_page   = (y + h - 1) / 8;
  uint8_t start_bit  = y % 8;
  uint8_t end_bit    = (y + h - 1) % 8;

  for (uint8_t page = start_page; page <= end_page; page++)
  {
    uint16_t base_idx = page * 128 + x;
    uint8_t page_mask;

    if (page == start_page && page == end_page)
    {
      // 单个页内的情况：掩码为 start_bit 到 end_bit
      page_mask = ((1 << (end_bit - start_bit + 1)) - 1) << start_bit;
      for (uint8_t col = 0; col < w; col++)
      {
        if (color)
          OLED_GRAM[base_idx + col] |= page_mask;
        else
          OLED_GRAM[base_idx + col] &= ~page_mask;
      }
    }
    else if (page == start_page)
    {
      // 起始页（非完整页）：掩码从 start_bit 到 7
      page_mask = 0xFF << start_bit;
      for (uint8_t col = 0; col < w; col++)
      {
        if (color)
          OLED_GRAM[base_idx + col] |= page_mask;
        else
          OLED_GRAM[base_idx + col] &= ~page_mask;
      }
    }
    else if (page == end_page)
  {
      // 结束页（非完整页）：掩码从 0 到 end_bit
      page_mask = (1 << (end_bit + 1)) - 1;
      for (uint8_t col = 0; col < w; col++)
      {
        if (color)
          OLED_GRAM[base_idx + col] |= page_mask;
        else
          OLED_GRAM[base_idx + col] &= ~page_mask;
      }
    }
    else
    {
      // 中间完整页：整字节填充
      if (color)
        memset(&OLED_GRAM[base_idx], 0xFF, w);
      else
        memset(&OLED_GRAM[base_idx], 0x00, w);
    }
  }
}

/**
  * @brief 在 OLED 上画一个方块
  * @param x: 列坐标 (0-127)
  * @param y: 行坐标 (0-63)
  * @param w: 向右的宽度
  * @param h: 向下的高度
  * @param color: 0=灭, 1=亮
  * @note  该函数直接操作显存，需要手动调用 OLED_Refresh_DMA() 将显存变化同步到屏幕。
  */
void OLED_DrawBox(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint8_t color)
{
  OLED_ClearArea(x, y, w, h, color);
}


/**
  * @brief 在 OLED 上画一个点
  * @param x: 列坐标 (0-127)
  * @param y: 行坐标 (0-63)
  * @param color: 0=灭, 1=亮
  */
void OLED_DrawPixel(uint8_t x, uint8_t y, uint8_t color)
{
  if (x >= 128 || y >= 64)
    return;  // 边界保护

  uint8_t page = y / 8;      // 所在页 (0~7)
  uint8_t bit = y % 8;       // 页内偏移 (0~7)
  uint16_t index = page * 128 + x;

  if (color)
    OLED_GRAM[index] |= (1 << bit);
  else
    OLED_GRAM[index] &= ~(1 << bit);
}

/**
  * @brief 在 OLED 上显示一张位图（单色，1 为亮），按页批量写入显存，效率大幅提升
  * @param bitmap: 位图数据指针（取模格式：阳码 + 列行式 + 逆向 LSB First）
  * @param x: 左上角列坐标 (0-127)
  * @param y: 左上角行坐标 (0-63)
  * @param w: 位图宽度（像素）
  * @param h: 位图高度（像素）
  */
void OLED_ShowBitmap(const uint8_t *bitmap, uint8_t x, uint8_t y, uint8_t w, uint8_t h)
{
  if (x >= 128 || y >= 64 || w == 0 || h == 0) return;
  if (x + w > 128) w = 128 - x;
  if (y + h > 64) h = 64 - y;

  // 因为位图中的 0 也要显示为灭，先清目标区域
  OLED_ClearArea(x, y, w, h, 0);

  uint8_t pages = (h + 7) / 8;

  for (uint8_t p = 0; p < pages; p++)
  {
    uint8_t page_h = (p == pages - 1) ? (h - p * 8) : 8;

    for (uint8_t col = 0; col < w; col++)
    {
      // 列行式：第 p 页的第 col 列
      // LSB First：bit0 对应该页顶部
      uint8_t data = bitmap[p * w + col];

      if (page_h < 8)
        data &= (1 << page_h) - 1;

      uint8_t screen_y = y + p * 8;
      uint8_t screen_page = screen_y / 8;
      uint8_t bit_shift = screen_y % 8;

      OLED_GRAM[screen_page * 128 + x + col] |= (data << bit_shift);

      if (bit_shift && screen_page + 1 < 8)
      {
        OLED_GRAM[(screen_page + 1) * 128 + x + col] |= (data >> (8 - bit_shift));
      }
    }
  }
}

/**
  * @brief 在OLED上显示一个5x7字符
  */
static void OLED_ShowChar(uint8_t x, uint8_t y, char ch, uint8_t color)
{
  if (x > 128 - 6 || y > 64 - 8)
    return;

  int idx;
  if (ch >= '0' && ch <= '9')
    idx = ch - '0';
  else if (ch >= 'A' && ch <= 'Z')
    idx = ch - 'A' + 13;
  else if (ch >= 'a' && ch <= 'z')
    idx = ch - 'a' + 13;
  else
  {
    switch (ch)
    {
      case '.':  idx = 10; break;
      case ',':  idx = 11; break;
      case ' ':  idx = 12; break;
      case '%':  idx = 39; break;
      case '!':  idx = 40; break;
      case '#':  idx = 41; break;
      case '^':  idx = 42; break;
      case '(':  idx = 43; break;
      case ')':  idx = 44; break;
      case '+':  idx = 45; break;
      case '-':  idx = 46; break;
      case '*':  idx = 47; break;
      case '/':  idx = 48; break;
      case '=':  idx = 49; break;
      case '[':  idx = 50; break;
      case ']':  idx = 51; break;
      case '{':  idx = 52; break;
      case '}':  idx = 53; break;
      case '"':  idx = 54; break;
      case '\'': idx = 55; break;
      case ':':  idx = 56; break;
      case ';':  idx = 57; break;
      case '?':  idx = 58; break;
      case '<':  idx = 59; break;
      case '>':  idx = 60; break;
      case '~':  idx = 61; break;
      default:   return;
    }
  }

  uint8_t start_bit = y & 7;    // y % 8
  uint8_t page      = y >> 3;   // y / 8

  for (uint8_t col = 0; col < 5; col++)
  {
    uint8_t  col_data = font5x7[idx][col];           // bit0 在顶
    uint16_t shifted  = ((uint16_t)col_data) << start_bit;
    uint8_t  b0 = (uint8_t)(shifted & 0xFF);
    uint8_t  b1 = (uint8_t)(shifted >> 8);

    uint16_t base0 = (uint16_t)page * 128 + x + col;
    if (color)
    {
      OLED_GRAM[base0] |= b0;
      if (b1 && page + 1 < 8)
        OLED_GRAM[base0 + 128] |= b1;
    }
    else
    {
      OLED_GRAM[base0] &= ~b0;
      if (b1 && page + 1 < 8)
        OLED_GRAM[base0 + 128] &= ~b1;
    }
  }
}
/**
  * @brief 在OLED上显示一个nx7字符串
  */
void OLED_ShowString(uint8_t x, uint8_t y, const char *str, uint8_t color)
{
  while (*str)
  {
    OLED_ShowChar(x, y, *str++, color);
    x += 6; // 字符宽度5 + 间距1
  }
}

/**
  * @brief 在 OLED 上显示指定索引的 12x12 汉字
  * @note  适用于 PCtoLCD2002 设置：阳码 + 列行式 + 逆向 (LSB First)
  */
static void OLED_ShowCharCN(uint8_t x, uint8_t y, uint16_t idx, uint8_t color)
{
  if (x > 128 - 12 || y > 64 - 12)
    return;

  uint8_t start_bit = y & 7;
  uint8_t page      = y >> 3;

  for (uint8_t col = 0; col < 12; col++)
  {
    // 合成 12 位列数据：bit0~bit7 上半，bit8~bit11 下半
    uint16_t col_data = (uint16_t)font12x12[idx].Msk[col] |
                        (((uint16_t)font12x12[idx].Msk[col + 12]) << 8);

    uint32_t shifted = ((uint32_t)col_data) << start_bit;
    uint8_t  b0 = (uint8_t)( shifted        & 0xFF);
    uint8_t  b1 = (uint8_t)((shifted >>  8) & 0xFF);
    uint8_t  b2 = (uint8_t)((shifted >> 16) & 0xFF);

    uint16_t base = (uint16_t)page * 128 + x + col;

    if (color)
    {
      OLED_GRAM[base] |= b0;
      if (page + 1 < 8) OLED_GRAM[base + 128] |= b1;
      if (page + 2 < 8) OLED_GRAM[base + 256] |= b2;
    }
    else
    {
      OLED_GRAM[base] &= ~b0;
      if (page + 1 < 8) OLED_GRAM[base + 128] &= ~b1;
      if (page + 2 < 8) OLED_GRAM[base + 256] &= ~b2;
    }
  }
}

/**
  * @brief 在 OLED 上显示中英文/数字混合字符串
  * @param x: 起始列坐标 (0 ~ 128)
  * @param y: 起始行坐标 (0 ~ 64)
  * @param str: 混合字符串（例如 "正弦波:100Hz"）
  * @param color: 0=灭, 1=亮
  */
void OLED_ShowStringCN(uint8_t x, uint8_t y, const char *str, uint8_t color)
{
  while (*str)
  {
    uint8_t char_bytes = 0;

    // 判断当前字符是 ASCII 还是多字节汉字
    if ((uint8_t)*str < 0x80)
      char_bytes = 1; // ASCII 字符（英文、数字、标点，占用 1 字节）
    else if (((uint8_t)*str & 0xE0) == 0xE0)
      char_bytes = 3; // UTF-8 编码下的汉字（占用 3 字节）
    else
      char_bytes = 2; // GBK / GB2312 编码下的汉字（占用 2 字节）

    if (char_bytes == 1)
    {
      //分支 1：ASCII 字符 (英文/数字)
      // y + 2 可以让 8 像素高的 ASCII 字符在 12 像素高的汉字行中垂直居中
      OLED_ShowChar(x, y + 2, *str, color);
      x += 6; // ASCII 字符宽 6 像素
    }
    else
    {
      //分支 2：汉字字符
      int32_t found_idx = -1;
      for (uint16_t i = 0; i < font12x12_size; i++)
      {
        if (strncmp(str, font12x12[i].Index, char_bytes) == 0)
        {
          found_idx = i;
          break;
        }
      }

      if (found_idx >= 0)
          // 找到了汉字：绘制 12x12 汉字
          OLED_ShowCharCN(x, y, (uint16_t)found_idx, color);
      else
          // 没找到汉字：显示一个 '?' 占位提示，方便排查缺失的字模
          OLED_ShowChar(x + 3, y + 2, '?', color);
      x += 12; // 汉字宽 12 像素
    }

    str += char_bytes; // 移动指针到下一个字符
  }
}

/**
  * @brief 显示带格式化参数的 ASCII 字符串
  * @param x, y: 屏幕起点坐标
  * @param color: 0=灭, 1=亮
  * @param format: 格式化控制字符串 (类似于 printf)
  * @param ...: 可变参数列表
  */
void OLED_ShowString_Param(uint8_t x, uint8_t y, uint8_t color, const char *format, ...)
{
  char buf[128]; // 临时文本缓冲区
  va_list args;
  
  va_start(args, format);
  // 使用 vsnprintf 安全地将可变参数转换并写入 buf，防止缓冲区溢出
  vsnprintf(buf, sizeof(buf), format, args);
  va_end(args);

  // 调用已有的 ASCII 字符串显示函数
  OLED_ShowString(x, y, buf, color);
}

/**
  * @brief 显示带格式化参数的中英文/数字混合字符串
  * @param x, y: 屏幕起点坐标
  * @param color: 0=灭, 1=亮
  * @param format: 格式化控制字符串 (类似于 printf)
  * @param ...: 可变参数列表
  */
void OLED_ShowStringCN_Param(uint8_t x, uint8_t y, uint8_t color, const char *format, ...)
{
  char buf[128]; // 临时文本缓冲区
  va_list args;

  va_start(args, format);
  vsnprintf(buf, sizeof(buf), format, args);
  va_end(args);

  // 调用已有的中英文混合字符串显示函数
  OLED_ShowStringCN(x, y, buf, color);
}

/**
  * @brief 在 OLED 上画一条线段（Bresenham 算法）
  * @param x1,y1 起点像素坐标 (0~127, 0~63)
  * @param x2,y2 终点像素坐标
  * @param color 0=灭, 1=亮
  */
void OLED_DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, uint8_t color)
{
  //水平线
  if (y1 == y2)
  {
    if (x1 > x2) { uint8_t t = x1; x1 = x2; x2 = t; }

    uint8_t page = y1 >> 3;
    uint8_t mask = (uint8_t)(1u << (y1 & 7));
    uint8_t *p = &OLED_GRAM[page * 128 + x1];
    if (color)
      for (uint8_t x = x1; x <= x2; x++) *p++ |= mask;
    else
      for (uint8_t x = x1; x <= x2; x++) *p++ &= ~mask;
    return;
  }

  //垂直线
  if (x1 == x2)
  {
    if (y1 > y2) { uint8_t t = y1; y1 = y2; y2 = t; }
    uint8_t sp = y1 >> 3, ep = y2 >> 3;
    uint8_t sbit = y1 & 7, ebit = y2 & 7;

    if (sp == ep)
    {
      uint8_t mask = (uint8_t)(((1u << (ebit - sbit + 1)) - 1) << sbit);
      uint8_t *p = &OLED_GRAM[sp * 128 + x1];
      if (color) *p |= mask; else *p &= ~mask;
    }
    else
    {
      uint8_t mask_s = (uint8_t)(0xFFu << sbit);
      uint8_t mask_e = (uint8_t)((1u << (ebit + 1)) - 1);
      uint8_t *p = &OLED_GRAM[sp * 128 + x1];
      if (color)
      {
        *p |= mask_s;
        for (uint8_t pg = sp + 1; pg < ep; pg++) OLED_GRAM[pg * 128 + x1] = 0xFF;
        OLED_GRAM[ep * 128 + x1] |= mask_e;
      }
      else
      {
        *p &= ~mask_s;
        for (uint8_t pg = sp + 1; pg < ep; pg++) OLED_GRAM[pg * 128 + x1] = 0x00;
        OLED_GRAM[ep * 128 + x1] &= ~mask_e;
      }
    }
    return;
  }

  //斜线：Bresenham，但直接操作GRAM，避免函数调用开销
  int16_t dx = abs((int16_t)x2 - x1);
  int16_t dy = -abs((int16_t)y2 - y1);
  int16_t err = dx + dy;
  int16_t e2;
  int16_t sx = (x1 < x2) ? 1 : -1;
  int16_t sy = (y1 < y2) ? 1 : -1;

  while (1)
  {
    uint8_t page = y1 >> 3;
    uint8_t mask = (uint8_t)(1u << (y1 & 7));
    if (color)
      OLED_GRAM[page * 128 + x1] |=  mask;
    else
      OLED_GRAM[page * 128 + x1] &= ~mask;

    if (x1 == x2 && y1 == y2)
      break;
    e2 = 2 * err;
    if (e2 >= dy) { err += dy; x1 += sx; }
    if (e2 <= dx) { err += dx; y1 += sy; }
  }
}

/**
  * @brief 设置用户坐标系（支持线性/对数轴、单位像素长度控制及独立轴配置）
  * @note 1. 原点位置组（把坐标系画在屏幕哪里？）
        cs：坐标系结构体指针，负责保存计算出来的坐标轴配置。
        ox (Origin X)：原点在屏幕上的列像素位置（0-127）。
        oy (Origin Y)：原点在屏幕上的行像素位置（0-63）。
        
        2. 数据范围组（你要在轴上展示什么范围的数据？）
        xmin / xmax：X 轴想要展示的数据最小值和最大值（例如：1.0 100.0）。
        ymin / ymax：Y 轴想要展示的数据最小值和最大值（例如：-40.0 20.0）。
        直观理解：这就是你的物理测量数据（比如频率、增益、电压值）。
        
        3. 坐标轴模式组（数据的间隔怎么分布？）
        xlog：X 轴类型（0 = 普通均匀增加的线性轴，1 = 按指数倍数增加的对数轴）。
        ylog：Y 轴类型（0 = 线性轴，1 = 对数轴）。
        
        4. 坐标轴物理尺寸组（坐标轴在屏幕上画多长？）
        x_len / y_len：X 轴和 Y 轴在屏幕上的最大像素长度（例如：X轴最多画 80 像素长，Y轴画 35 像素长）。
        px_per_unit_x / px_per_unit_y：每个数据单位占用多少像素（仅对线性轴生效）。
        核心逻辑（最容易混淆的地方）：对于线性轴（log=0）：轴的最终像素长度 = 数据范围x单位像素数。
        如果算出来的长度超过 x_len，轴只画到 x_len 那么长，超出范围的数据会被自动截断；如果算出来的长度小于 x_len，轴就按算出的实际长度画。
        对于对数轴（log=1）：由于对数轴的像素是按 log_{10}缩放的，该参数会被代码自动忽略，X 轴会直接画满 x_len 规定的物理长度（如 80 像素）。
        
        5. 刻度线与文字标签组（数字和刻度怎么标？）
        x_max_ticks / y_max_ticks：坐标轴上最多画多少条小刻度线（填 0 表示交由系统自动计算）。
        x_max_labels / y_max_labels：坐标轴上最多显示多少个数字文本。对数轴下自动显示10^k及端点。
        重要逻辑：填 0 表示开启智能防重叠模式。代码会自动测算文字宽度。
        如果两个数字在屏幕上会挤在一起，就会自动隐去中间的数字，只保留清晰可读的标签
        x_tick_step / y_tick_step：强制指定每隔多少数据画一条刻度线（仅对线性轴生效）。
        重要逻辑：例如 Y 轴范围为 -40 20，若填 20.0f，则每隔 20（即 -40, -20, 0, 20）画一个刻度；填 0 表示让系统自动挑选最舒服的步长（如 1、2、5 的倍数）。
        对数轴会自动忽略该参数。
  */
void OLED_SetCoord(OLED_CoordSys *cs, uint8_t ox, uint8_t oy,
                   float xmin, float xmax, float ymin, float ymax,
                   uint8_t xlog, uint8_t ylog,
                   uint8_t x_len, uint8_t y_len,
                   float px_per_unit_x, float px_per_unit_y,
                   uint8_t x_max_ticks, uint8_t y_max_ticks,
                   uint8_t x_max_labels, uint8_t y_max_labels,
                   float x_tick_step, float y_tick_step)
{
  cs->origin_x = ox;
  cs->origin_y = oy;
  cs->x_min = xmin;
  cs->y_min = ymin;
  cs->x_log = xlog;
  cs->y_log = ylog;
  cs->px_per_unit_x = px_per_unit_x;
  cs->px_per_unit_y = px_per_unit_y;

  // 独立轴控制参数
  cs->x_max_ticks = x_max_ticks;
  cs->y_max_ticks = y_max_ticks;
  cs->x_max_labels = x_max_labels;
  cs->y_max_labels = y_max_labels;
  cs->x_tick_step = x_tick_step;
  cs->y_tick_step = y_tick_step;

  // 计算实际像素长度（屏幕边界限制）
  float orig_x_max = xmax;
  float orig_y_max = ymax;
  uint8_t max_x_px = (x_len > 127 - ox) ? (127 - ox) : x_len;
  uint8_t max_y_px = (y_len > oy) ? oy : y_len;

  // 仅线性轴（!xlog）使用 px_per_unit 计算轴长，对数轴使用指定长度 x_len
  if (!xlog && px_per_unit_x > 0.0f && (orig_x_max - xmin) > 0.0f)
  {
    uint16_t len = (uint16_t)((orig_x_max - xmin) * px_per_unit_x);
    cs->x_len = (len > max_x_px) ? max_x_px : (uint8_t)len;
  }
  else
  {
    cs->x_len = max_x_px;
  }

  if (!ylog && px_per_unit_y > 0.0f && (orig_y_max - ymin) > 0.0f)
  {
    uint16_t len = (uint16_t)((orig_y_max - ymin) * px_per_unit_y);
    cs->y_len = (len > max_y_px) ? max_y_px : (uint8_t)len;
  }
  else
  {
    cs->y_len = max_y_px;
  }

  // 根据实际像素长度重新计算线性轴显示上限（对数轴保持 orig_max）
  if (!xlog && px_per_unit_x > 0.0f && cs->x_len > 0)
  {
    float display_range = (float)cs->x_len / px_per_unit_x;
    cs->x_max = xmin + display_range;
    if (cs->x_max > orig_x_max)
      cs->x_max = orig_x_max;
  }
  else
    cs->x_max = orig_x_max;

  if (!ylog && px_per_unit_y > 0.0f && cs->y_len > 0)
  {
    float display_range = (float)cs->y_len / px_per_unit_y;
    cs->y_max = ymin + display_range;
    if (cs->y_max > orig_y_max)
      cs->y_max = orig_y_max;
  }
  else
      cs->y_max = orig_y_max;
}

/**
  * @brief 计算点相对于屏幕矩形框的 Cohen-Sutherland 区域码
  */
static uint8_t ComputeOutCode(float x, float y, float xmin, float xmax, float ymin, float ymax)
{
  uint8_t code = 0;
  if (x < xmin)      code |= 8; // LEFT
  else if (x > xmax) code |= 4; // RIGHT
  if (y < ymin)      code |= 1; // TOP
  else if (y > ymax) code |= 2; // BOTTOM
  return code;
}

/**
  * @brief Cohen-Sutherland 屏幕空间线段裁剪算法
  * @retval 1: 线段在框内/部分在框内并已被裁剪；0: 完全在框外
  */
static uint8_t ClipLine(float *x0, float *y0, float *x1, float *y1,
                            float xmin, float xmax, float ymin, float ymax)
{
  uint8_t code0 = ComputeOutCode(*x0, *y0, xmin, xmax, ymin, ymax);
  uint8_t code1 = ComputeOutCode(*x1, *y1, xmin, xmax, ymin, ymax);
  uint8_t accept = 0;

  while (1)
  {
    if (!(code0 | code1))
    { // 两点都在框内
      accept = 1;
      break;
    }
    else if (code0 & code1)
    { // 两点在同一个框外区域，直接剔除
        break;
    }
    else
    { // 线段跨越边界，求交点并裁剪
      float x = 0.0f, y = 0.0f;
      uint8_t code_out = code0 ? code0 : code1;

      if (code_out & 1)
      { // 裁剪 TOP 边界
          x = *x0 + (*x1 - *x0) * (ymin - *y0) / (*y1 - *y0);
          y = ymin;
      }
      else if (code_out & 2)
      { // 裁剪 BOTTOM 边界
          x = *x0 + (*x1 - *x0) * (ymax - *y0) / (*y1 - *y0);
          y = ymax;
      }
      else if (code_out & 4)
      { // 裁剪 RIGHT 边界
          y = *y0 + (*y1 - *y0) * (xmax - *x0) / (*x1 - *x0);
          x = xmax;
      }
      else if (code_out & 8)
      { // 裁剪 LEFT 边界
          y = *y0 + (*y1 - *y0) * (xmin - *x0) / (*x1 - *x0);
          x = xmin;
      }

      if (code_out == code0)
      {
          *x0 = x;
          *y0 = y;
          code0 = ComputeOutCode(*x0, *y0, xmin, xmax, ymin, ymax);
      }
      else
      {
          *x1 = x;
          *y1 = y;
          code1 = ComputeOutCode(*x1, *y1, xmin, xmax, ymin, ymax);
      }
    }
  }
  return accept;
}

/**
  * @brief 格式化坐标轴数值标签（自动支持 >= 1000 的 k 单位转化）
  */
static void FormatAxisLabel(char *label, float val)
{
  float abs_val = fabsf(val);

  // 数值大于等于 1000 时，转换为 k 单位显示
  if (abs_val >= 1000.0f)
  {
    float k_val = val / 1000.0f;
    // 如果是千的整数倍（如 1000 -> 1k, 10000 -> 10k）
    if (fabsf(k_val - roundf(k_val)) < 0.001f)
    {
      sprintf(label, "%dk", (int)roundf(k_val));
    }
    else if (fabsf(k_val) >= 10.0f)
    {
      sprintf(label, "%.0fk", k_val);
    }
    else
    {
      sprintf(label, "%.1fk", k_val); // 如 1.5k
    }
  }
  else
  {
    // 小于 1000 的显示逻辑
    if (fabsf(val - roundf(val)) < 0.001f)
    {
      sprintf(label, "%d", (int)roundf(val));
    }
    else if (abs_val >= 1.0f)
    {
      if (abs_val >= 100.0f)
        sprintf(label, "%.0f", val);
      else if (abs_val >= 10.0f)
        sprintf(label, "%.1f", val);
      else
        sprintf(label, "%.2f", val);
    }
    else
    {
      if (abs_val >= 0.1f)
        sprintf(label, "%.1f", val);
      else if (abs_val >= 0.01f)
        sprintf(label, "%.2f", val);
      else
        sprintf(label, "%.3f", val);
    }
  }
}

/**
  * @brief 将用户横坐标 x 映射为未裁剪的屏幕浮点列坐标
  */
static float OLED_MapX_Float(OLED_CoordSys *cs, float x)
{
  float ratio;
  if (cs->x_log)
  {
    if (x <= 0.0f) x = 0.00001f;
    float log_min = log10f(cs->x_min);
    float log_max = log10f(cs->x_max);
    float log_x   = log10f(x);
    ratio = (log_x - log_min) / (log_max - log_min);
  }
  else
  {
    ratio = (x - cs->x_min) / (cs->x_max - cs->x_min);
  }
  return (float)cs->origin_x + ratio * cs->x_len;
}

/**
  * @brief 将用户纵坐标 y 映射为未裁剪的屏幕浮点行坐标
  */
static float OLED_MapY_Float(OLED_CoordSys *cs, float y)
{
  float ratio;
  if (cs->y_log)
  {
    if (y <= 0.0f) y = 0.00001f;
    float log_min = log10f(cs->y_min);
    float log_max = log10f(cs->y_max);
    float log_y   = log10f(y);
    ratio = (log_y - log_min) / (log_max - log_min);
  }
  else
  {
    ratio = (y - cs->y_min) / (cs->y_max - cs->y_min);
  }
  return (float)cs->origin_y - ratio * cs->y_len;
}

/**
  * @brief 将用户横坐标 x 映射到屏幕列像素 (0-127)
  * @param cs 坐标系指针
  * @param x  用户横坐标值
  * @retval 屏幕列坐标 (0-127)
  */
static uint8_t OLED_MapX(OLED_CoordSys *cs, float x)
{
  float px = OLED_MapX_Float(cs, x);
  float min_px = (float)cs->origin_x;
  float max_px = (float)(cs->origin_x + cs->x_len);

  if (px < min_px) px = min_px;
  if (px > max_px) px = max_px;

  return (uint8_t)(px + 0.5f);
}

/**
  * @brief 将用户纵坐标 y 映射到屏幕行像素 (0-63)，y 轴方向向上
  * @param cs 坐标系指针
  * @param y  用户纵坐标值
  * @retval 屏幕行坐标 (0-63)
  */
static uint8_t OLED_MapY(OLED_CoordSys *cs, float y)
{
  float py = OLED_MapY_Float(cs, y);
  float min_py = (float)(cs->origin_y - cs->y_len);
  float max_py = (float)cs->origin_y;

  if (py < min_py) py = min_py;
  if (py > max_py) py = max_py;

  return (uint8_t)(py + 0.5f);
}

static void OLED_DrawTicks(OLED_CoordSys *cs, uint8_t is_x, uint8_t color)
{
  float min_val = is_x ? cs->x_min : cs->y_min;
  float max_val = is_x ? cs->x_max : cs->y_max;
  uint8_t is_log = is_x ? cs->x_log : cs->y_log;
  if (max_val <= min_val) return;

  uint8_t max_ticks = is_x ? cs->x_max_ticks : cs->y_max_ticks;
  uint8_t max_labels = is_x ? cs->x_max_labels : cs->y_max_labels;
  float tick_step = is_x ? cs->x_tick_step : cs->y_tick_step;

  float ticks[MAX_TICKS];
  int num_ticks = 0;

  //生成刻度值
  if (!is_log)
  {
    if (tick_step > 0.0f)
    {
      float start = ceilf(min_val / tick_step) * tick_step;
      for (float val = start; val <= max_val + 0.001f * tick_step; val += tick_step)
      {
        if (num_ticks >= MAX_TICKS) break;
        ticks[num_ticks++] = val;
      }
    }
    else
    {
      if (max_ticks == 0) max_ticks = 8;
      float range = max_val - min_val;
      float target_step = range / max_ticks;
      if (target_step == 0.0f) return;
      float scale = powf(10.0f, floorf(log10f(target_step)));
      float normalized = target_step / scale;
      float step;
      if (normalized < 1.5f)
        step = scale;
      else if (normalized < 3.5f)
        step = 2.0f * scale;
      else if (normalized < 7.5f)
        step = 5.0f * scale;
      else
        step = 10.0f * scale;
      float start = ceilf(min_val / step) * step;
      for (float val = start; val <= max_val + 0.001f * step; val += step)
      {
        if (num_ticks >= MAX_TICKS) break;
        ticks[num_ticks++] = val;
      }
    }
  }
  else
  {
    if (min_val <= 0.0f || max_val <= min_val) return;

    float log_min = log10f(min_val);
    float log_max = log10f(max_val);
    int exp_start = (int)floorf(log_min);
    int exp_end   = (int)ceilf(log_max);

    float raw_ticks[MAX_TICKS];
    int raw_count = 0;

    // 1. 添加下端点 min_val
    raw_ticks[raw_count++] = min_val;

    // 2. 添加区间内的 10 的整数幂 (10^k)
    for (int k = exp_start; k <= exp_end; k++)
    {
      float p = powf(10.0f, (float)k);
      if (p > min_val * 1.001f && p < max_val * 0.999f)
      {
        if (raw_count < MAX_TICKS)
          raw_ticks[raw_count++] = p;
      }
    }

    // 3. 添加上端点 max_val
    if (max_val > min_val * 1.001f && raw_count < MAX_TICKS)
        raw_ticks[raw_count++] = max_val;

    // 升序排序
    for (int i = 0; i < raw_count - 1; i++)
    {
      for (int j = 0; j < raw_count - 1 - i; j++)
      {
        if (raw_ticks[j] > raw_ticks[j + 1])
        {
          float tmp = raw_ticks[j];
          raw_ticks[j] = raw_ticks[j + 1];
          raw_ticks[j + 1] = tmp;
        }
      }
    }

    num_ticks = raw_count;
    for (int i = 0; i < num_ticks; i++)
    {
      ticks[i] = raw_ticks[i];
    }
  }

  if (num_ticks == 0) return;

  // ---- 决定哪些刻度显示标签（智能防重叠） ----
  int label_indices[MAX_TICKS];
  int num_labels = 0;

  if (max_labels == 0)
  {
    uint8_t px_positions[MAX_TICKS];
    for (int i = 0; i < num_ticks; i++)
    {
      if (is_x)
        px_positions[i] = OLED_MapX(cs, ticks[i]);
      else
        px_positions[i] = OLED_MapY(cs, ticks[i]);
    }

    // 针对X轴标签字符宽度（通常需要12像素以上防重叠），Y轴设为6像素
    const uint8_t MIN_SPACING = is_x ? 12 : 6;
    int indices[MAX_TICKS];
    int count = 0;
    
    indices[count++] = 0;
    for (int i = 1; i < num_ticks - 1; i++)
    {
      int last_idx = indices[count - 1];
      if (abs((int)px_positions[i] - (int)px_positions[last_idx]) >= MIN_SPACING)
      {
        indices[count++] = i;
      }
    }
    if (count > 1)
    {
      int last_idx = indices[count - 1];
      if (abs((int)px_positions[num_ticks - 1] - (int)px_positions[last_idx]) < MIN_SPACING)
        indices[count - 1] = num_ticks - 1;
      else
        indices[count++] = num_ticks - 1;
    }
    else if (num_ticks > 1)
      indices[count++] = num_ticks - 1;

    num_labels = count;
    for (int i = 0; i < num_labels; i++)
    {
      label_indices[i] = indices[i];
    }
  } 
  else
  {
    if (max_labels >= num_ticks)
    {
      for (int i = 0; i < num_ticks; i++)
        label_indices[i] = i;
      num_labels = num_ticks;
    }
    else
    {
      float step = (float)(num_ticks - 1) / (max_labels - 1);
      for (int i = 0; i < max_labels; i++)
      {
        int idx = (int)(i * step + 0.5f);
        if (idx >= num_ticks) idx = num_ticks - 1;
        label_indices[i] = idx;
      }
      num_labels = max_labels;
    }
  }

  //绘制刻度线和标签
  for (int i = 0; i < num_ticks; i++)
  {
    float val = ticks[i];
    if (val < min_val || val > max_val) continue;

    uint8_t has_label = 0;
    for (int j = 0; j < num_labels; j++)
    {
      if (label_indices[j] == i) { has_label = 1; break; }
    }
    uint8_t tick_len = has_label ? 4 : 2;

    if (is_x)
    {
      uint8_t axis_y = (cs->y_log == 0) ? OLED_MapY(cs, 0.0f) : cs->origin_y;
      uint8_t px = OLED_MapX(cs, val);
      OLED_DrawLine(px, axis_y - tick_len/2, px, axis_y + tick_len/2, color);
      if (has_label)
      {
        char label[16];
        FormatAxisLabel(label, val);

        uint8_t text_len = strlen(label) * 6;
        int16_t text_x = (int16_t)px - text_len / 2;
        int16_t text_y = axis_y + tick_len/2 + 2;

        if (text_x > 128 - (int16_t)text_len) text_x = 128 - text_len;
        if (text_x < 0) text_x = 0;
        if (text_y > 64 - 8) text_y = 64 - 8;
        if (text_y < 0) text_y = 0;

        OLED_ShowString((uint8_t)text_x, (uint8_t)text_y, label, color);
      }
    }
    else
    {
      uint8_t axis_x = (cs->x_log == 0) ? OLED_MapX(cs, 0.0f) : cs->origin_x;
      uint8_t py = OLED_MapY(cs, val);
      OLED_DrawLine(axis_x - tick_len/2, py, axis_x + tick_len/2, py, color);
      if (has_label)
      {
        char label[16];
        FormatAxisLabel(label, val);

        uint8_t text_len = strlen(label) * 6;
        int16_t text_x = (int16_t)axis_x - text_len - tick_len/2 - 2;
        int16_t text_y = py - 3;

        if (text_x > 128 - 6) text_x = 128 - 6;
        if (text_x < 0) text_x = 0;
        if (text_y > 64 - 8) text_y = 64 - 8;
        if (text_y < 0) text_y = 0;

        OLED_ShowString((uint8_t)text_x, (uint8_t)text_y, label, color);
      }
    }
  }
}

/**
  * @brief 绘制坐标轴（含端点箭头和刻度）
  */
void OLED_DrawAxis(OLED_CoordSys *cs, uint8_t color)
{
  // 计算轴在屏幕上的位置（线性轴过零点）
  uint8_t axis_y = (cs->y_log == 0) ? OLED_MapY(cs, 0.0f) : cs->origin_y;
  uint8_t axis_x = (cs->x_log == 0) ? OLED_MapX(cs, 0.0f) : cs->origin_x;

  // 绘图区域边界（用于箭头位置）
  uint8_t right = cs->origin_x + cs->x_len;
  uint8_t top   = cs->origin_y - cs->y_len;

  //绘制横轴（X轴）
  uint8_t x_min_px = OLED_MapX(cs, cs->x_min);
  uint8_t x_max_px = OLED_MapX(cs, cs->x_max);
  OLED_DrawLine(x_min_px, axis_y, x_max_px, axis_y, color);

  //横轴箭头（画在绘图区域右边界）
  if (right <= 127 && axis_y >= 0 && axis_y <= 63)
  {
    OLED_DrawLine(right, axis_y, right + 2, axis_y - 2, color);
    OLED_DrawLine(right, axis_y, right + 2, axis_y + 2, color);
  }

  //绘制纵轴（Y轴）
  uint8_t y_min_py = OLED_MapY(cs, cs->y_min);
  uint8_t y_max_py = OLED_MapY(cs, cs->y_max);
  OLED_DrawLine(axis_x, y_min_py, axis_x, y_max_py, color);

  // 纵轴箭头（画在绘图区域上边界）
  if (top >= 0 && axis_x >= 0 && axis_x <= 127)
  {
    OLED_DrawLine(axis_x, top, axis_x - 2, top - 2, color);
    OLED_DrawLine(axis_x, top, axis_x + 2, top - 2, color);
  }

  // 绘制刻度
  OLED_DrawTicks(cs, 1, color);
  OLED_DrawTicks(cs, 0, color);
}

/**
  * @brief 在坐标系中描点（仅在坐标范围内绘制）
  * @param cs    坐标系指针
  * @param x     用户横坐标
  * @param y     用户纵坐标
  * @param color 像素颜色 (0=灭, 1=亮)
  * @note  若坐标超出范围，则直接返回，不绘制。
  */
void OLED_DrawDataPoint(OLED_CoordSys *cs, float x, float y, uint8_t color)
{
  // 增加浮点比较容差 (0.01%)，防止因为浮点计算微小偏差导致边界点丢弃
  float eps_x = (cs->x_max - cs->x_min) * 1e-4f;
  float eps_y = (cs->y_max - cs->y_min) * 1e-4f;

  if (x < cs->x_min - eps_x || x > cs->x_max + eps_x ||
      y < cs->y_min - eps_y || y > cs->y_max + eps_y)
    return;

  uint8_t px = OLED_MapX(cs, x);
  uint8_t py = OLED_MapY(cs, y);
  OLED_DrawPixel(px, py, color);
}

/**
  * @brief 在坐标系中绘制数据折线（连接相邻点）
  * @param cs      坐标系指针
  * @param x_vals  横坐标数组地址
  * @param y_vals  纵坐标数组地址
  * @param num     点数（至少2）
  * @param color   颜色
  * @note  仅当相邻两点均位于坐标范围内时，才绘制它们之间的线段。
  *        超出范围的点会被忽略，导致线段断开，从而保证图形始终被裁剪在坐标轴框内。
  */
void OLED_DrawDataLine(OLED_CoordSys *cs, const float *x_vals, const float *y_vals, uint16_t num, uint8_t color)
{
    if (num < 2) return;

    // 绘图区域屏幕边界（浮点）
    float box_xmin = (float)cs->origin_x;
    float box_xmax = (float)(cs->origin_x + cs->x_len);
    float box_ymin = (float)(cs->origin_y - cs->y_len);
    float box_ymax = (float)cs->origin_y;

    for (uint16_t i = 0; i < num - 1; i++)
    {
      // 映射为屏幕坐标浮点数（未限幅）
      float p1_x = OLED_MapX_Float(cs, x_vals[i]);
      float p1_y = OLED_MapY_Float(cs, y_vals[i]);
      float p2_x = OLED_MapX_Float(cs, x_vals[i + 1]);
      float p2_y = OLED_MapY_Float(cs, y_vals[i + 1]);

      // 执行线段裁剪，若在框内或部分在框内则绘制交点间的线段
      if (ClipLine(&p1_x, &p1_y, &p2_x, &p2_y, box_xmin, box_xmax, box_ymin, box_ymax)) {
        OLED_DrawLine((uint8_t)(p1_x + 0.5f), (uint8_t)(p1_y + 0.5f),
                      (uint8_t)(p2_x + 0.5f), (uint8_t)(p2_y + 0.5f), color);
      }
    }
}

/**
  * @brief 启动阻塞式刷新屏幕（将显存同步到OLED）
  * @note  传输过程中禁止修改OLED_GRAM以避免画面撕裂。
  */
void OLED_Refresh(void)
{
  uint8_t buf[129];  // 控制字节(0x40) + 128字节数据
  buf[0] = 0x40;

  for (uint8_t page = 0; page < 8; page++)
  {
      // 设置页地址
      OLED_WriteCmd(0xB0 + page);
      // 设置列地址低4位（起始列0）
      OLED_WriteCmd(0x00);
      // 设置列地址高4位
      OLED_WriteCmd(0x10);

      // 拷贝该页数据到发送缓冲区
      memcpy(buf + 1, OLED_GRAM + page * 128, 128);
      HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDR, buf, 129, 100);
  }
}

/**
  * @brief 启动DMA非阻塞式刷新屏幕（将显存同步到OLED）
  * @note  1. 若上一次DMA传输未完成，调用会直接返回；
  *        2. 传输过程中禁止修改OLED_GRAM以避免画面撕裂。
  */
void OLED_Refresh_DMA(void)
{
  if (area_dma_busy || dma_busy) return;

  dma_busy = 1;
  dma_page = 0;
  dma_data_sent = 0;

  // 组合命令和数据到一个缓冲区中
  page_tx_buf[0] = 0x80;                   // Co=1, D/C=0 (命令)
  page_tx_buf[1] = 0xB0 + dma_page;        // 设置页地址
  page_tx_buf[2] = 0x80;                   // Co=1, D/C=0 (命令)
  page_tx_buf[3] = 0x00;                   // 列地址低4位
  page_tx_buf[4] = 0x80;                   // Co=1, D/C=0 (命令)
  page_tx_buf[5] = 0x10;                   // 列地址高4位
  page_tx_buf[6] = 0x40;                   // Co=0, D/C=1 (连续数据流)
  
  // 拷贝 128 字节显存数据
  memcpy(page_tx_buf + 7, OLED_GRAM + dma_page * 128, 128);

  // 一次性启动 DMA 传输 135 字节
  if(HAL_I2C_Master_Transmit_DMA(&hi2c1, OLED_ADDR, page_tx_buf, 135) != HAL_OK)
    dma_busy = 0;
}

/**
  * @brief 启动以DMA方式刷新指定矩形区域
  * @param x  起始列 (0-127)
  * @param y  起始行 (0-63)
  * @param w  宽度（像素）
  * @param h  高度（像素）
  * @note  若上一次区域DMA未完成或全屏DMA正忙，则直接返回。
  */
void OLED_RefreshArea_DMA(uint8_t x, uint8_t y, uint8_t w, uint8_t h)
{
  // 边界裁剪
  if (x >= 128 || y >= 64)
      return;
  if (x + w > 128)
      w = 128 - x;
  if (y + h > 64)
      h = 64 - y;
  if (w == 0 || h == 0)
      return;

  // 如果区域DMA或全屏DMA正在忙，则返回（避免冲突）
  if (area_dma_busy || dma_busy)
      return;

  // 计算页范围
  area_dma_start_page = y / 8;
  area_dma_end_page   = (y + h - 1) / 8;
  area_dma_start_col  = x;
  area_dma_data_len   = w;
  area_dma_cur_page   = area_dma_start_page;
  area_dma_busy       = 1;
  area_dma_data_sent  = 0;

  // 打包区域刷新的地址命令
  area_tx_buf[0] = 0x80;
  area_tx_buf[1] = 0xB0 + area_dma_cur_page;
  area_tx_buf[2] = 0x80;
  area_tx_buf[3] = 0x00 + (area_dma_start_col & 0x0F);
  area_tx_buf[4] = 0x80;
  area_tx_buf[5] = 0x10 + ((area_dma_start_col >> 4) & 0x07);
  area_tx_buf[6] = 0x40;

  // 准备发送缓冲区
  uint16_t base_idx = area_dma_cur_page * 128 + area_dma_start_col;
  memcpy(area_tx_buf + 7, &OLED_GRAM[base_idx], area_dma_data_len);

  // 传输长度为：7字节命令头 + 实际有效数据长度
  if(HAL_I2C_Master_Transmit_DMA(&hi2c1, OLED_ADDR, area_tx_buf, area_dma_data_len + 7) != HAL_OK)
    area_dma_busy = 0;
}

/**
  * @brief 主循环每次循环都要调用，以进行OLED刷新
  * @note 主循环禁止有长时间阻塞
  */
void OLED_ProcessDMA(void)
{
  //处理区域 DMA
  if (area_dma_busy && area_dma_data_sent)
  {
    area_dma_data_sent = 0;
    area_dma_cur_page++;
    
    if (area_dma_cur_page <= area_dma_end_page)
    {
      area_tx_buf[0] = 0x80;
      area_tx_buf[1] = 0xB0 + area_dma_cur_page;
      area_tx_buf[2] = 0x80;
      area_tx_buf[3] = 0x00 + (area_dma_start_col & 0x0F);
      area_tx_buf[4] = 0x80;
      area_tx_buf[5] = 0x10 + ((area_dma_start_col >> 4) & 0x07);
      area_tx_buf[6] = 0x40;
      
      uint16_t base_idx = area_dma_cur_page * 128 + area_dma_start_col;
      memcpy(area_tx_buf + 7, &OLED_GRAM[base_idx], area_dma_data_len);
      
      if (HAL_I2C_Master_Transmit_DMA(&hi2c1, OLED_ADDR, area_tx_buf, area_dma_data_len + 7) != HAL_OK)
        area_dma_busy = 0;
    }
    else
      area_dma_busy = 0;
    return;
  }
  
  //处理全屏 DMA
  if (dma_busy && dma_data_sent)
  {
    dma_data_sent = 0;
    dma_page++;
    
    if (dma_page < 8)
    {
      page_tx_buf[0] = 0x80;
      page_tx_buf[1] = 0xB0 + dma_page;
      page_tx_buf[2] = 0x80;
      page_tx_buf[3] = 0x00;
      page_tx_buf[4] = 0x80;
      page_tx_buf[5] = 0x10;
      page_tx_buf[6] = 0x40;
      
      memcpy(page_tx_buf + 7, OLED_GRAM + dma_page * 128, 128);
      if (HAL_I2C_Master_Transmit_DMA(&hi2c1, OLED_ADDR, page_tx_buf, 135) != HAL_OK)
        dma_busy = 0;
    }
    else
      dma_busy = 0;
    return;
  }
}

/**
  * @brief 查询 OLED 是否正在 DMA 刷新中
  * @retval 1: 忙碌（正在刷新），0: 空闲
  */
uint8_t OLED_IsBusy(void)
{
  return (dma_busy || area_dma_busy);
}

/**
  * @brief 中断回调函数，仅改变标志，不进行阻塞
  */
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1)
  {
    if (area_dma_busy)
      area_dma_data_sent = 1;   // 通知OLED_ProcessDMA()当前页发送完成
    if (dma_busy)
      dma_data_sent = 1;
  }
}

/**
  * @brief I2C 总线软件复位
  * @note 需要在前面调用HAL_I2C_DeInit(&hi2c1)，后面调用HAL_I2C_Init(&hi2c1)
  */
void I2C_Software_Reset_Bus()
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  uint8_t i;

  //配置为开漏输出
  GPIO_InitStruct.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  //初始：两条线都设置为高
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
  HAL_Delay(1);

  //发9个SCL脉冲，把可能卡住的从机释放出来
  for (i = 0; i < 9; i++)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_Delay(1);
  }

  //产生 STOP：SDA低->SCL高->SDA高
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); // SDA low
  HAL_Delay(1);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   // SCL high
  HAL_Delay(1);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);   // SDA high -> STOP
  HAL_Delay(1);

  //清一下 BUSY 标志
  hi2c1.State = HAL_I2C_STATE_READY;
}

/**
  * @brief I2C 传输错误回调函数（防止DMA传输异常导致死锁）
  */
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1)
  {
    // 传输中途发生错误，复位所有 DMA 状态，防止标志位死锁
    dma_busy = 0;
    area_dma_busy = 0;
    dma_data_sent = 0;
    area_dma_data_sent = 0;
    oled_reinit_request = 1;
  }
}
