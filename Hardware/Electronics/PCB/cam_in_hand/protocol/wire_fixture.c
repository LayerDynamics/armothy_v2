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
    if (fwrite(zones,1,sizeof zones,stdout)!=sizeof zones) return 1;
    static uint8_t hand[640*480];
    hand[sizeof hand - 1] = 99;
    vision_header(buf,VISION_HAND_IMAGE,3,43,7,1,0,6000,50,8,hand,sizeof hand);
    if (fwrite(buf,1,56,stdout)!=56) return 1;
    if (fwrite(hand,1,sizeof hand,stdout)!=sizeof hand) return 1;
    static uint8_t rgb[VISION_RGB_BYTES] = {224,56,51};
    rgb[sizeof rgb - 1] = 99;
    vision_header(buf,VISION_OH4_RGB,3,42,6,9,0,7000,500,5,rgb,sizeof rgb);
    if (fwrite(buf,1,56,stdout)!=56) return 1;
    return fwrite(rgb,1,sizeof rgb,stdout)!=sizeof rgb;
}
