/* Additional integer operations for V2 FRST. No FAST_MATH, SIMD-specific ABI
 * or coordinate cache. Read exactly one bounded gray mask. The threshold,
 * stride, signed radii and every peak decision remain in ring_frst.py. */
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#ifdef _WIN32
#define RING_EXPORT __declspec(dllexport)
#else
#define RING_EXPORT __attribute__((visibility("default")))
#endif

/* Same scan order as cv::findNonZero(mask)[::stride]. Avoid materialising
 * the complete list of all nonzero pixels only to discard most of it. */
RING_EXPORT int r1_edge_samples(const uint8_t *mask,int h,int w,int stride,
                                 int32_t *out,int slots) {
    if (!mask || !out || w<1 || h<1 || h>16384 || w>16384 || stride<1 ||
        slots<1 || slots>3600) return -1;
    int n=0, remaining=0;
    for(int y=0;y<h;y++){
        const uint8_t *row=mask+(size_t)y*w;
        int x=0;
        for(;x+8<=w;x+=8){
            uint64_t bits;
            memcpy(&bits,row+x,sizeof bits);
            if(!bits) continue;
            for(int j=0;j<8;j++){
                if(!row[x+j]) continue;
                if(remaining-- > 0) continue;
                remaining=stride-1;
                if(n>=slots) return -1;
                out[2*n]=x+j;
                out[2*n+1]=y;
                n++;
            }
        }
        for(;x<w;x++){
            if(!row[x] || remaining-- > 0) continue;
            remaining=stride-1;
            if(n>=slots) return -1;
            out[2*n]=x;
            out[2*n+1]=y;
            n++;
        }
    }
    return n;
}

/* Same float32 multiply, add and truncate as the NumPy reference. The
 * destination starts at zero. Reject any vote outside its padded cell map. */
RING_EXPORT int r1_edge_votes(const float *x,const float *y,const float *dx,
                               const float *dy,int n,const float *radii,int m,
                               int32_t *bins,int w,int h) {
    if(!x || !y || !dx || !dy || !radii || !bins || n<1 || n>3600 ||
       m<1 || m>4096 || w<1 || h<1 || w>16384 || h>16384) return -1;
    for(int k=0;k<m;k++) {
        float r=radii[k];
        for(int j=0;j<n;j++) {
            float a=x[j]+r*dx[j], b=y[j]+r*dy[j];
            if(!(a>=0 && a<w && b>=0 && b<h)) return -1;
            bins[(int)b*w+(int)a]++;
        }
    }
    return n*m;
}
