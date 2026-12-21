#ifndef CODETAB_H
#define CODETAB_H

#include "stdint.h"

// 12x12 汉字字模结构体定义（同时支持 GBK / UTF-8 字符串自动检索）
typedef struct {
  char Index[4];       // 汉字字符（GBK占用2字节，UTF-8占用3字节，预留4字节空间）
  uint8_t Msk[24];     // 12x12 点阵字模数据，共 24 字节
} Font12x12_TypeDef;

extern const uint8_t font5x7[][5];          // 英文字模数组
extern const Font12x12_TypeDef font12x12[]; // 中文字模数组
extern const uint16_t font12x12_size;       // 中文字库中汉字的总数量

extern const uint8_t BitMap_DDS_UI_Base[][16];
extern const uint8_t BitMap_DDS_UI_Middle[][16];
extern const uint8_t BitMap_DDS_Icon_Bottom[][24];
extern const uint8_t BitMap_DDS_Icon_Wave[][40];

#endif /* CODETAB_H */