#include "rk/rk_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
extern uint8_t Ops_pack(uint8_t*,uint8_t,uint16_t,const void*);
extern int peer_cmd(const uint8_t*,unsigned,void*);
static unsigned decoded,errors,mutations;
static uint8_t want[R1_WIRE];

static void consume(unsigned port,uint8_t type,uint16_t seq,const uint8_t *p,
                    uint16_t n,uint32_t ms,uint8_t good)
{
    (void)ms;
    assert(port==1 && n<=96);
    if(!good) { errors++; return; }
    uint8_t frame[R1_WIRE];
    assert(r1_encode(frame,type,seq,p,n)==n+10);
    assert(!memcmp(frame,want,n+10));
    decoded++;
}

static void feed(parser_t *q,const uint8_t *p,unsigned n,uint32_t ms)
{
    while(n--) {
        r1_feed(q,1,*p++,ms,consume);
        assert(q->used<R1_WIRE);
    }
}

static void golden(const char *name,const char *hex,unsigned type,unsigned seq,const void *p,unsigned n)
{
    uint8_t raw[R1_WIRE],peer[R1_WIRE];
    unsigned len=r1_encode(raw,type,seq,p,n);
    assert(strlen(hex)==len*2 && len==n+10);
    for(unsigned i=0;i<len;i++) {
        char pair[]={hex[i*2],hex[i*2+1],0};
        want[i]=(uint8_t)strtoul(pair,NULL,16);
    }
    assert(!memcmp(raw,want,len));
    if(type==OPS_POSE || type==OPS_ACK) {
        assert(Ops_pack(peer,type,seq,p)==len && !memcmp(peer,want,len));
    }
    parser_t q={0};
    unsigned before=decoded;
    feed(&q,(uint8_t[]){0x5a,0xa5,0xa5},3,0xffffffff);
    feed(&q,want,len,0);
    assert(decoded==before+1);
    for(unsigned i=0;i<8*len;i++) {
        /* Incomplete headers, CRC and size errors all recover after silence. */
        raw[i/8]^=1U<<(i%8);
        feed(&q,raw,len,(i+1)*200);
        raw[i/8]^=1U<<(i%8);
        assert(decoded==before+1);
        feed(&q,want,len,(i+1)*200+100);
        assert(decoded==before+2);
        before++; mutations++;
    }
    printf("PASS %s bytes=%u %s\n",name,len,hex);
}

int main(void)
{
    assert(r1_crc(0xffff,"123456789",9)==0x29b1);
    const ops_pose_t o={12345,2,0xbb,12345,-6789,90000,-125,15,-20,8};
    const ops_cmd_t zero={.cmd=1};
    const cmd_ack_t answer={7,OPS_CTRL,0,3};
    const arm_cmd_t a={2,0,15,0,10000,13800,1800,1200,3000,{600,7200,12000},
                       {{4000,1500},{3000,800},{4500,1000}},2059,500,0};
    const traj_seg_t s={1,0,8,0,124,.15f,.15f,1.57079633f,0,.5f,.15f,.65f,1.57079633f,0,.5f,
                       0,.5f,0,.6f,0,1.2f,.125f,-.125f,15000,25000,400,1800};
    golden("OPS_POSE","a55a020164001c00393000000200bb00393000007be5ffff905f010083ff0f00ecff0800cb0e",OPS_POSE,100,&o,sizeof o);
    const ops_ack_t ok={7,1,0,3,187,{1.f,1.f,.7853981634f,2.35619449f,0,0}};
    golden("OPS_CMD","a55a021007001c0001000000000000000000000000000000000000000000000000000000089a",OPS_CMD,7,&zero,sizeof zero);
    golden("OPS_ACK","a55a020265002000070001000300bb000000803f0000803fdb0f493fe4cb164000000000000000004e76",OPS_ACK,101,&ok,sizeof ok);
    golden("OPS_CTRL","a55a023007001c00010000000000000000000000000000000000000000000000000000009823",OPS_CTRL,7,&zero,sizeof zero);
    golden("CMD_ACK","a55a02800100080007003000030000007ed0",CMD_ACK,1,&answer,sizeof answer);
    golden("ARCH_TRANSFER","a55a0220ffff2c0002000f001027e8350807b004b80b58020000201c0000e02e0000a00fdc05b80b20039411e8030b08f4010000e07e",ARM_CMD,65535,&a,sizeof a);
    golden("TRAJ_SEG","a55a021102005800010008007c0000009a99193e9a99193edb0fc93f000000000000003f9a99193e6666263fdb0fc93f000000000000003f000000000000003f000000009a99193f000000009a99993f0000003e000000be983aa86190010807e0b4",TRAJ_UPLOAD,2,&s,sizeof s);
    for(int cmd=1;cmd<=5;cmd++) {
        ops_cmd_t req={.cmd=(uint8_t)cmd},copy;
        uint8_t packet[R1_WIRE];
        unsigned n=r1_encode(packet,OPS_CMD,65535,&req,sizeof req);
        assert(n==38 && peer_cmd(packet,n,&copy)==65535 && !memcmp(&req,&copy,sizeof copy));
        ops_ack_t ack={65535,(uint8_t)cmd,0,27,0xbb,{1.03f,.94f,.123f,.8f,.20f,.2f}};
        assert(Ops_pack(packet,OPS_ACK,0,&ack)==42);
        assert(r1_encode(want,OPS_ACK,0,&ack,sizeof ack)==42 && !memcmp(packet,want,42));
    }
    uint8_t bytes[R1_MAX];
    memset(bytes,0xa5,sizeof bytes);
    assert(!r1_encode(want,ARM_CMD,0,0,1) && !r1_encode(want,ROBOT_STATE,0,bytes,R1_MAX+1));
    parser_t q={0};
    unsigned n=r1_encode(want,ROBOT_STATE,0,bytes,R1_MAX);
    feed(&q,(uint8_t[]){0xa5,0x5a,2,0x11,0,0,0xff,0xff},8,0);
    unsigned before=decoded;
    feed(&q,want,n,1);
    assert(decoded==before+1 && q.bad_len==1);
    printf("PASS vectors=7 corrupted=%u reported_crc=%u decoded=%u peer_cmd_ack=5\n",mutations,errors,decoded);
    return 0;
}
