#include "vision.h"
#include <stdio.h>
int main(void) {
    uint8_t buf[56];
    vision_header(buf,6,1,42,6,7,8,((uint64_t)1<<33)+44,100,3,"{}",2);
    if (fwrite(buf,1,56,stdout)!=56) return 1;
    if (fwrite("{}",1,2,stdout)!=2) return 1;
    static uint8_t zones[VISION_L9_BYTES];
    zones[sizeof zones - 1] = 5;
    vision_header(buf,VISION_RANGE_L9,3,42,6,8,8,1234,500,3,zones,sizeof zones);
    if (fwrite(buf,1,56,stdout)!=56) return 1;
    return fwrite(zones,1,sizeof zones,stdout)!=sizeof zones;
}
