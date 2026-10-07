/* 测试专用独立参考，不包含生产协议头。 */
#ifndef MWQZB_REFERENCE_H
#define MWQZB_REFERENCE_H
#include <stdint.h>
void reference_mit(uint8_t d[8], float p, float v, float kp, float kd, float tq);
void reference_vel(uint8_t d[8], float v, float kp, float kd, float ki);
#endif
