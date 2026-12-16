#ifndef AXIS_ENCODER_TABLE_H
#define AXIS_ENCODER_TABLE_H

#include <stdint.h>
#include <stdbool.h>

enum { AXIS_ENCODER_POINTS = 64 };

typedef struct {
    uint16_t length;  // 0 沿用二阶公式，64 启用整圈表
    uint16_t origin;  // 第一个节点对应的方向对齐机械角
    int16_t error_q6[AXIS_ENCODER_POINTS]; // 每单位为 1/64 编码器码
} axis_encoder_table_t;

static inline bool axis_encoder_table_valid(const axis_encoder_table_t *table, uint16_t poles)
{
    if (!table->length) return true;
    if (table->length != AXIS_ENCODER_POINTS) return false;
    for (unsigned i = 0; i < AXIS_ENCODER_POINTS; i++) {
        const int v = table->error_q6[i];
        // 与制表上限一致，最大 20 电角度。
        if ((unsigned)(v < 0 ? -v : v) * poles > 233016u) return false;
    }
    return true;
}

static inline uint16_t axis_encoder_table_correct(const axis_encoder_table_t *table, uint16_t raw)
{
    const uint16_t u = (uint16_t)(raw - table->origin);
    const unsigned i = u >> 10;
    const int a = table->error_q6[i];
    const int b = table->error_q6[(i + 1u) & 63u];
    const int q = a * 1024 + (b - a) * (int)(u & 1023u);
    return (uint16_t)(raw - q / 65536);
}

#endif
