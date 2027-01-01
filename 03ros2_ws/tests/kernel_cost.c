/* Time the exact entry points used by the Python binding. Includes wall-clock
 * pre-emption and timer costs. No iteration or outlier is discarded here. */
#ifndef _WIN32
#define _GNU_SOURCE
#endif
#include <stdint.h>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#define API __declspec(dllexport)
static uint64_t ticks(void) {
    LARGE_INTEGER x;
    QueryPerformanceCounter(&x);
    return (uint64_t)x.QuadPart;
}
API uint64_t cost_frequency(void) {
    LARGE_INTEGER x;
    return QueryPerformanceFrequency(&x)?(uint64_t)x.QuadPart:0;
}
#else
#define API __attribute__((visibility("default")))
#include <time.h>
static uint64_t ticks(void) {
    struct timespec t;
    if(clock_gettime(CLOCK_MONOTONIC_RAW,&t))return 0;
    return (uint64_t)t.tv_sec*1000000000ULL+(uint64_t)t.tv_nsec;
}
API uint64_t cost_frequency(void) {return 1000000000ULL;}
#endif

typedef void (*sdf_fn)(const double *,int,double,double,double,double,double *);
typedef int (*narrow_fn)(const uint8_t *,int,int,int,const double *,const double *,const double *,double *);

API int cost_sdf(sdf_fn fn, const double *obstacles, int count, double size,
                 const double *poses, int n, double *out, uint64_t *elapsed) {
    if(!fn || !obstacles || !poses || !out || !elapsed || n!=8000 || count<1)return -1;
    for(int j=0;j<n;++j) {
        const double *p=poses+j*3;
        uint64_t a=ticks();
        fn(obstacles,count,size,p[0],p[1],p[2],out+5*j);
        uint64_t b=ticks();
        if(!a || b<a)return -2;
        elapsed[j]=b-a;
    }
    return 0;
}

API int cost_narrow(narrow_fn fn, const uint8_t *bgr, const double *normals,
                    const double *model, const double *states, int n,
                    double *out, int *support, uint64_t *elapsed) {
    if(!fn || !bgr || !normals || !model || !states || !out || !support || !elapsed || n!=500)return -1;
    for(int j=0;j<n;++j) {
        uint64_t a=ticks();
        int k=fn(bgr,1280,720,3840,normals,model,states+j*8,out+j*3);
        uint64_t b=ticks();
        if(!a || b<a || k<=0)return -2;
        support[j]=k;
        elapsed[j]=b-a;
    }
    return 0;
}
