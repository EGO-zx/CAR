#include "brick_detect.h"

/* 试车调参，图像为 120×188。 */
#define BRICK_NEAR_FIRST_ROW   65
#define BRICK_ANCHOR_DISTANCE 24
#define BRICK_MIN_WIDTH        5
#define BRICK_MIN_HEIGHT       4
#define BRICK_CONFIRM_FRAMES   3

static int min_int(int a, int b) { return a < b ? a : b; }
static int max_int(int a, int b) { return a > b ? a : b; }
static int abs_int(int a) { return a < 0 ? -a : a; }

/* 从远近两侧找回完整车道。跨过连续变窄的行，避免把障碍
 * 形成的假边界直接拿来估计原路面。 */
static int wide_anchor(int y, int step, int rows, int width,
                       const uint8_t *left, const uint8_t *right,
                       const uint8_t *edges)
{
    for (int d = 1; d <= BRICK_ANCHOR_DISTANCE; ++d)
    {
        int row = y + step * d;
        if (row < BRICK_NEAR_FIRST_ROW || row >= rows) break;
        int reference_width = right[row] - left[row];
        if (edges[row] == 3 && reference_width >= width + BRICK_MIN_WIDTH &&
            reference_width * 8 >= width * 9)
            return row;
    }
    return -1;
}

brick_mark_t brick_detect(const uint8_t *image, int rows, int cols,
                          const uint8_t *left, const uint8_t *right,
                          const uint8_t *edges, int enabled)
{
    (void)image;
    (void)cols;
    static brick_mark_t previous;
    static int hits;
    brick_mark_t best = {0}, run = {0};
    int best_area = 0, last_l = 0, last_r = -1;
    if (enabled)
    {
        for (int y = BRICK_NEAR_FIRST_ROW; y < rows; ++y)
        {
            int l = 0, r = -1;
            if (edges[y] == 3)
            {
                int width = right[y] - left[y];
                if (width >= 12)
                {
                    int far = wide_anchor(y, -1, rows, width, left, right, edges);
                    int near = wide_anchor(y, 1, rows, width, left, right, edges);
                    if (far >= 0 || near >= 0)
                    {
                        int ref = far >= 0 ? far : near;
                        int lo = left[ref], hi = right[ref];
                        if (far >= 0 && near >= 0)
                        {
                            lo += (left[near] - lo) * (y - far) / (near - far);
                            hi += (right[near] - hi) * (y - far) / (near - far);
                        }
                        /* 仅一端可见时，要求近处仍在同一条连续边界上。 */
                        else if (abs_int(left[y] - lo) > 3 && abs_int(right[y] - hi) > 3)
                        {
                            lo = left[y];
                            hi = right[y];
                        }
                        int dl = left[y] - lo, dr = hi - right[y];
                        /* 只接受一侧明显内缩，另一侧仍贴近原边界。 */
                        int tolerance = max_int(4, (hi - lo) / 10);
                        if (dl >= BRICK_MIN_WIDTH && dl * 2 <= hi - lo && abs_int(dr) <= tolerance)
                        { l = lo + 1; r = left[y]; }
                        else if (dr >= BRICK_MIN_WIDTH && dr * 2 <= hi - lo && abs_int(dl) <= tolerance)
                        { l = right[y]; r = hi - 1; }
                    }
                }
            }
            if (r < l) { run.level = 0; continue; }
            if (!run.level || min_int(last_r, r) - max_int(last_l, l) < 2)
                run = (brick_mark_t){1, l, r, y, y};
            else
            {
                run.left = min_int(run.left, l);
                run.right = max_int(run.right, r);
                run.bottom = y;
            }
            last_l = l;
            last_r = r;
            int height = run.bottom - run.top + 1;
            int width = run.right - run.left + 1;
            if (height >= BRICK_MIN_HEIGHT && height * 3 >= width &&
                width * 3 >= height && height * width > best_area)
            {
                best = run;
                best_area = height * width;
            }
        }
    }
    if (!best.level)
        hits = 0;
    else
    {
        int same = previous.level &&
            abs_int(best.left + best.right - previous.left - previous.right) <= 24 &&
            abs_int(best.top + best.bottom - previous.top - previous.bottom) <= 40;
        hits = same ? min_int(hits + 1, BRICK_CONFIRM_FRAMES) : 1;
        if (hits >= BRICK_CONFIRM_FRAMES) best.level = 2;
    }
    previous = best;
    return best;
}
