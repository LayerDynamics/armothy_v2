#include "vision.h"
#include <stdio.h>
int main(void) {
    uint8_t buf[56];
    vision_header(buf,6,1,42,6,7,8,((uint64_t)1<<33)+44,100,3,"{}",2);
    if (fwrite(buf,1,56,stdout)!=56) return 1;
    return fwrite("{}",1,2,stdout)!=2;
}
