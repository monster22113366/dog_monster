/* 固定新量程的独立参考回归，不再从 git 提取旧协议实现。 */
#include "mw_canQZB.h"
#include "mwQZB_reference.h"
#include <stdio.h>
#include <string.h>
int main(void)
{
    unsigned failed = 0, cases = 0;
    const float v[][6] = {
        {0,0,0,0,0,0}, {-100,-100,-1,-1,-100,-1},
        {100,100,1000,10,100,1}, {3.25f,-12,123,1.2f,-2.7f,0.017f},
        {-4.75f,21,345,3.1f,7.3f,0.031f}, {12.5f,65,500,5,18,0.05f}
    };
    for (unsigned i = 0; i < sizeof(v)/sizeof(v[0]); ++i) {
        uint8_t actual[8], expected[8];
        mwQZB_pack_mit(actual,v[i][0],v[i][1],v[i][2],v[i][3],v[i][4]);
        reference_mit(expected,v[i][0],v[i][1],v[i][2],v[i][3],v[i][4]);
        ++cases; if (memcmp(actual,expected,8)) { ++failed; printf("MIT vector %u failed\n", i); }
        mwQZB_pack_vel(actual,v[i][1],v[i][2],v[i][3],v[i][5]);
        reference_vel(expected,v[i][1],v[i][2],v[i][3],v[i][5]);
        ++cases; if (memcmp(actual,expected,8)) { ++failed; printf("Velocity vector %u failed\n", i); }
    }
    printf("Independent codec reference: %u cases; FAIL %u\n", cases, failed);
    return failed != 0;
}
