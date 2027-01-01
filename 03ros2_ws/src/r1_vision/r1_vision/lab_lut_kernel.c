/* Quantise B,G,R and apply the calibrated decision table in the same pass.
 * No pixel-sized intermediate array and no alignment/pitch assumptions. */
#include <stdint.h>
#include <stddef.h>
#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#endif
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif

API int r1_lab565(const uint8_t *src,int width,int height,int stride,
                  const uint16_t *index,const uint8_t *lut,uint8_t *dst){
    if(!src || !index || !lut || !dst || width<1 || width>32768 || height<1 ||
       height>32768 || stride<3*width)return -1;
    for(int y=0;y<height;y++) {
        const uint8_t *s=src+(ptrdiff_t)stride*y;
        uint8_t *d=dst+(ptrdiff_t)width*y;
        int i=0;
#if defined(__aarch64__) && defined(__ARM_NEON)
        for(;i+16<=width;i+=16){
            uint8x16x3_t px=vld3q_u8(s+3*i);
            uint8_t b[16],g[16],r[16];
            vst1q_u8(b,px.val[0]);vst1q_u8(g,px.val[1]);vst1q_u8(r,px.val[2]);
            for(int j=0;j<16;j++)
                d[i+j]=lut[index[b[j]]|index[256+g[j]]|index[512+r[j]]];
        }
#endif
        for(;i<width;i++){
            d[i]=lut[index[s[3*i]] | index[256+s[3*i+1]] | index[512+s[3*i+2]]];
        }
    }
    return 0;
}
