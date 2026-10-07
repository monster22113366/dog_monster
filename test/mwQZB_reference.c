/* 用 double 计算量化、逐位追加字段；不调用生产封包和量化函数。 */
#include "mwQZB_reference.h"
#include <string.h>
static unsigned quant(double value, double min, double max, unsigned bits)
{
    double fraction = (value - min) / (max - min);
    if (fraction < 0) fraction = 0;
    if (fraction > 1) fraction = 1;
    return (unsigned)(fraction * ((1u << bits) - 1u));
}
static void append(uint8_t d[8], unsigned *offset, unsigned raw, unsigned bits)
{
    while (bits--) {
        d[*offset / 8] |= (uint8_t)(((raw >> bits) & 1u) << (7 - *offset % 8));
        ++*offset;
    }
}
void reference_mit(uint8_t d[8], float p, float v, float kp, float kd, float tq)
{
    unsigned offset = 0;
    memset(d, 0, 8);
    append(d, &offset, quant(p, -12.5, 12.5, 16), 16);
    append(d, &offset, quant(v, -65, 65, 12), 12);
    append(d, &offset, quant(kp, 0, 500, 12), 12);
    append(d, &offset, quant(kd, 0, 5, 12), 12);
    append(d, &offset, quant(tq, -18, 18, 12), 12);
}
void reference_vel(uint8_t d[8], float v, float kp, float kd, float ki)
{
    unsigned offset = 0;
    memset(d, 0, 8);
    append(d, &offset, quant(v, -65, 65, 16), 16);
    append(d, &offset, quant(kp, 0, 500, 12), 12);
    append(d, &offset, quant(kd, 0, 5, 12), 12);
    append(d, &offset, quant(ki, 0, (double)0.05f, 12), 12);
    append(d, &offset, 0, 4);
    append(d, &offset, 0xAC, 8);
}
