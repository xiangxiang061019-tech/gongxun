#include "rk/rk_protocol.h"
#include "config/config_app.h"
#include <string.h>

uint16_t r1_crc(uint16_t crc,const void *payload,size_t n)
{
    const uint8_t *p=payload;
    while(n--) {
        uint16_t x=(uint16_t)((crc>>8)^*p++);
        x^=x>>4;
        crc=(uint16_t)((crc<<8)^(x<<12)^(x<<5)^x);
    }
    return crc;
}

static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0]+256U*p[1]); }
static void put16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }

uint16_t r1_encode(uint8_t *dst,uint8_t type,uint16_t seq,const void *payload,uint16_t n)
{
    if(n>R1_MAX || (!payload && n)) return 0;
    dst[0]=0xa5; dst[1]=0x5a; dst[2]=R1_VERSION; dst[3]=type;
    put16(dst+4,seq); put16(dst+6,n);
    if(n) memcpy(dst+8,payload,n);
    put16(dst+8+n,r1_crc(0xffff,dst+2,n+6));
    return n+10;
}

void r1_feed(parser_t *s,unsigned port,uint8_t b,uint32_t ms,r1_handler_t receive)
{
    uint8_t *p=s->bytes;
    if(ms-s->last_ms>RK_FRAME_TIMEOUT_MS) s->used=0;
    s->last_ms=ms;
    p[s->used++]=b;
    while(s->used) {
        unsigned skip=1;
        if(p[0]==0xa5 && (s->used<2 || p[1]==0x5a) && (s->used<3 || p[2]==R1_VERSION)) {
            if(s->used<8) return;
            uint16_t n=get16(p+6);
            if(n<=R1_MAX) {
                if(s->used<n+10) return;
                uint8_t good=get16(p+8+n)==r1_crc(0xffff,p+2,n+6);
                if(!good) ++s->bad_crc;
                receive(port,p[3],get16(p+4),p+8,n,ms,good);
                if(good) skip=n+10;
            } else ++s->bad_len;
        }
        s->used=(uint8_t)(s->used-skip);
        if(s->used) memmove(p,p+skip,s->used);
    }
}
