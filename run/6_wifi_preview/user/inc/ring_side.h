#ifndef RING_SIDE_H
#define RING_SIDE_H

#include <stdint.h>

/* 环岛方向：+1 = 左侧环岛（内岛在车左，外侧边界在右）
 *           -1 = 右侧环岛（内岛在车右，外侧边界在左）
 * 由 ring_process 每帧判定一次，进环后锁定。
 * 方向只决定"找哪一侧的肩点、用哪条边界补线"，不改动任何图像坐标。 */
extern int8_t g_ring_side;

#endif