#ifndef BRICK_DETECT_H
#define BRICK_DETECT_H
#include <stdint.h>

typedef struct {
    uint8_t level;  /* 0 无，1 候选，2 连续确认 */
    uint8_t left, right, top, bottom;
} brick_mark_t;

brick_mark_t brick_detect(const uint8_t *image, int rows, int cols,
                          const uint8_t *left, const uint8_t *right,
                          const uint8_t *edges, int enabled);
#endif
