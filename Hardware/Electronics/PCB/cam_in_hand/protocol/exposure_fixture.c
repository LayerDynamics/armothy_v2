/* Synthetic GPIO timestamps. Exercise firmware window matching and wire headers. */
#include "../firmware/main/exposure.h"
#include <assert.h>
#include <stdio.h>

int main(void) {
    static uint8_t image[1280*800];
    uint8_t header[56];
    timing_t cal = {42,3,{{-1000,500,4000,4500,4},{-970,500,6000,6500,5}}};
    trigger_t edges[] = {{11000,1,7},{11010,2,7}};
    exposure_t stamp = {0};
    assert(!resolve_window(&cal,42,7,0,15200,edges,2,&stamp));
    assert(!resolve_window(&cal,42,7,0,15501,edges,1,&stamp));
    assert(!resolve_window(&cal,42,8,0,15200,edges,1,&stamp));
    assert(!resolve_window(&cal,43,7,0,15200,edges,1,&stamp));
    for (int precision=0; precision<=1; ++precision) {
        unsigned bytes = precision ? 1280*800 : 640*480;
        for (int eye=0;eye<2;++eye) {
            assert(resolve_window(&cal,42,7,eye,15200+precision*50000+eye*2000,edges,1,&stamp));
            unsigned seq = precision*2+eye+1;
            int64_t eof = 15200+precision*50000+eye*2000;
            image_header(header,eye,precision,42,7,seq,false,eof,stamp,image,bytes);
            assert(!(header[6]&2));
            assert(header[20]==stamp.id);
            for (int j=32;j<40;++j) assert(!header[j]);
            image_header(header,eye,precision,42,7,seq,true,eof,stamp,image,bytes);
            fwrite(header,1,56,stdout);
            fwrite(image,1,bytes,stdout);
        }
        edges[0].us += 50000;
        edges[0].id++;
    }
    return 0;
}
