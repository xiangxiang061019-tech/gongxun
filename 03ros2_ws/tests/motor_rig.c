/* Drive V6 through the peer's DMA, status and motor plant. The fixture's
 * canned scenario assertions are replaced by checks for the submitted packet.
 * Its 10 us integration steps, mock transport latency and load remain intact.
 */
#include <stdlib.h>
#define TEST_BUS_DMA 1
#define main original_arch_test
#include "fixtures/F429-V6.2/tests/arch_test.c"
#undef main

/* Negative control only. Reading the peer's permission may trigger a new
 * encoder request. Do not take the extra samples in scored matches. */
static _Thread_local int study_handoff;
void observe_handoff(int enabled) { study_handoff=enabled; }

static int audit_handoff(int *out,const robot_state_t *s,int gate,int ms,int sampled) {
    if(!study_handoff)return 0;
    if(!out[21] && sampled && s->pos[1]<=400 && s->pos[0]>=gate)
        out[21]=ms;
    if(out[21]) {
        if(plant[1].p>5. || plant[0].p<.01*gate)return 37;
        if(!arm_chassis_permitted()){
            if(!out[22])out[22]=ms;
            out[23]=ms;
            if(out[13])return 38;
        }
    }
    return 0;
}

int motor_replay(const char *wire,int z,int x,int r,int loaded,int gate,int phase,int tray_ms,int *out)
{
    arm_cmd_t p;
    memcpy(&p,wire,sizeof(p));
    if(p.cmd!=ARM_SINGLE && p.cmd!=ARM_ARCH)return -2;
    setup(z*.01f,x*.01f,r*.01f);
    mock_loaded=(uint8_t)loaded;
    arm_cmd_t set={.cmd=ARM_CONFIG,.axis=3,.target={gate,0,0}};
    if(arm_dispatch(&set))return -3;
    log_a.fault=1; /* Turn off assumptions about the built-in canned endpoint. */
    cmd.flags=p.flags;
    cmd.z_gate_cmm=p.gate;
    cmd.z_cruise_cmm=p.cruise;
    cmd.z_drop_r_window_cdeg=p.r_win;
    cmd.z_drop_x_window_cmm=p.x_win;
    cmd.z_vertical_margin_cmm=p.margin;
    memcpy(cmd.target,p.target,sizeof(cmd.target));
    const int wait=(p.flags&ARM_ARCH_WAIT_TRAY)!=0;
    mock_tray_ok=wait && tray_ms==0;
    int rc=arm_dispatch(&p);
    if(rc)return 10+rc;
    for(unsigned ms=1;ms<=7500;ms++) {
        if(wait && tray_trigger && out[14] && (int)ms>=out[14]+tray_ms)
            mock_tray_ok=1;
        run_for(1);
        if(wait && (lift.arch_phase==ARCH_GUARDED || lift.arch_phase==ARCH_LAND)
                && !mock_tray_ok) return 39;
        if(wait && !mock_tray_ok && plant[0].p<p.cruise*.01-.5 && plant[0].v<-.05)
            return 40;
        robot_state_t state={0};
        arm_snapshot(&state,NULL);
        out[0]=(int)ms;
        for(int k=0;k<3;k++) {
            out[1+k]=state.pos[k];
            out[4+k]=state.stat[k];
            out[7+k]=state.fault[k];
            if(state.fault[k])return 20+k;
        }
        if(plant[0].p < -.25 || plant[0].p>144.95 ||
           plant[1].p < -.25 || plant[1].p>77.65)return 30;
        if(p.cmd==ARM_ARCH && (lift.launched&4U) && !out[10])out[10]=ms;
        if(p.cmd==ARM_ARCH && lift.arch_phase==ARCH_GUARDED && !out[11])out[11]=ms;
        if(p.cmd==ARM_ARCH && lift.arch_phase==ARCH_LAND && !out[12]){
            if(!arch_ready(1)||!arch_ready(2))return 36;
            log_a.release=ms;
            out[12]=ms;
        }
        if(plant[2].f6 && !arch_ready(2) && plant[0].p<.01*gate-.025)return 31;
        rc=audit_handoff(out,&state,gate,(int)ms,
           ms>5 && ms%20==(unsigned)phase && (state.sys_flags&R1_ARCH) &&
           p.cmd==ARM_ARCH && p.target[0]>=gate && p.target[1]<=500);
        if(rc)return rc;
        if(!out[13] && ms>5 && (ms%20)==(unsigned)phase && (state.sys_flags&R1_ARCH)
           && arm_chassis_permitted() && plant[0].p>=.01*gate && plant[1].p<=5.
           && state.pos[0]>=gate && state.pos[1]<=475 && arch_ready(1) && p.cmd==ARM_ARCH
           && p.target[0]>=gate && p.target[1]<=500) {
            out[13]=ms;
            for(int k=0;k<3;k++){
                out[15+k]=state.pos[k];
                out[18+k]=state.stat[k];
            }
        }
        /* First 50 Hz report when an independent next-slot command is
           safe in the fixed comparison fixture. Preserve the final event. */
        if(!out[24] && ms%20==(unsigned)phase && (state.sys_flags&R1_ARCH) &&
           p.cmd==ARM_ARCH && !(p.flags&ARM_TRANSFER_TRAY) && z==10900 &&
           p.target[0]<z && state.pos[0]>=z+1000 && arch_ready(0) &&
           abs(state.pos[2]-r)>1800) {
            if(plant[0].p<.01*z+9.95 || fabs(plant[2].p-.01*r)<17.9)return 42;
            out[24]=(int)ms;
            for(int k=0;k<3;k++){
                out[25+k]=state.pos[k];
                out[28+k]=state.stat[k];
            }
        }
        if(tray_trigger && !out[14])out[14]=ms;
        if(ms>5 && !arm_is_busy()){
            if(wait && (!mock_tray_ok || mock_claimed)) return 41;
            if(((p.flags&1)!=0)!=(tray_trigger>0 || (wait && tray_ms==0)))return 32;
            for(int k=0;k<3;k++) if((state.stat[k]&191U)!=18U)return 33+k;
            return 0;
        }
    }
    return -1;
}

/* Three independently acknowledged SINGLE_MOVE commands while departing the
 * tray. Keep one physical plant between requests, including bus arbitration. */
int fold_replay(const char *wire,int z,int x,int r,int gate,int phase,int gap,int *out)
{
    arm_cmd_t chain[3];
    memcpy(chain,wire,sizeof chain);
    setup(z*.01f,x*.01f,r*.01f);
    mock_loaded=0;
    arm_cmd_t set={.cmd=ARM_CONFIG,.axis=3,.target={gate,0,0}};
    if(arm_dispatch(&set))return -3;
    log_a.fault=1;
    for(int ms=0;ms<=4500;ms++){
        if(ms%gap==0 && ms/gap<3){
            int axis=ms/gap;
            arm_cmd_t *c=chain+axis;
            if(c->cmd!=ARM_SINGLE || c->axis!=axis)return -4;
            int rc=arm_dispatch(c);
            if(rc)return 10+rc;
        }
        run_for(1);
        robot_state_t s={0};
        arm_snapshot(&s,NULL);
        out[0]=ms+1;
        for(int k=0;k<3;k++) {
            out[1+k]=s.pos[k];
            out[4+k]=s.stat[k];
            out[7+k]=s.fault[k];
            if(s.fault[k])return 20+k;
        }
        if(plant[0].p<gate*.01-.025 || plant[0].p>144.95 ||
            plant[1].p<-.25 || plant[1].p>77.65)return 30;
        int rc=audit_handoff(out,&s,gate,ms+1,(ms+1)%20==phase && ms>2*gap);
        if(rc)return rc;
        if(!out[13] && (ms+1)%20==phase && ms>2*gap && arm_chassis_permitted()
           && plant[1].p<=5. && s.pos[1]<=475 && s.pos[0]>=gate && arch_ready(1)) {
            out[13]=ms+1;
            for(int k=0;k<3;k++){
                out[15+k]=s.pos[k];
                out[18+k]=s.stat[k];
            }
        }
        if(out[13] && !arm_chassis_permitted())return 31;
        if(ms>2*gap+5 && !arm_is_busy()) {
            for(int k=0;k<3;k++) if((s.stat[k]&191U)!=18U)return 33+k;
            return 0;
        }
    }
    return -1;
}

/* Expose the exact shaper and stream planner for isolated timing budgets.
 * No driver state is mutated, no motor or synthetic clock advances. */
#include "arm_stream.h"
int rotation_budget(double start,double end,double x,int held,double *out){
    axis_stream_t s={0};
    if(!arm_plan_axis(&s,ARM_AXIS_R,(float)start,(float)end,520.f,1200.f,
                      ARM_R_DEG_PER_REV,(float)x,(uint8_t)held,(uint8_t)held))return 0;
    out[0]=s.curve.total;out[1]=s.shaper.total;out[2]=s.shaper.taps;
    out[3]=s.a_max;out[4]=s.v_max;out[5]=s.shaper.fn;
    return 1;
}
