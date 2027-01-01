/* HAL-free board-in-the-loop fixture. Only timer/serial/flash devices and
 * the mechanical plant are models. Use the same byte ingress as link_test. */
#define main legacy_link_test_main
#include "link_test.c"
#undef main
extern void peer_pulses(unsigned wheel,int steps);
extern void peer_imu(int16_t gyro,int16_t angle);
extern unsigned peer_cal_writes,peer_primask;
static const double pi=3.14159265358979323846;
static uint32_t tick;
static unsigned invalid,busy_frames,valid_frames;
static uint16_t flags_seen,seq_host;
static unsigned loop_received;
static ops_pose_t wire_pose;
static void sensor(double angle,double rate)
{
    long a=lround(remainder(angle,2*pi)*32768/pi);
    if(a>=32768) a-=65536;
    peer_imu((int16_t)lround(rate*180/pi*32768/2000),(int16_t)a);
}
static void reset_boards(void)
{
    reset_links(); peer_start();
    tick=invalid=busy_frames=valid_frames=flags_seen=0;
    seq_host=10; loop_received=io[2].starts;
    wire_pose=(ops_pose_t){0};
}
/* One F103 millisecond. Split DMA events inside the header and between
 * ACK and POSE so a one-release unlock gap cannot escape the test. */
static void dispatch_peer(unsigned cmd)
{
    uint8_t bytes[128];
    const uint8_t *input=NULL; unsigned size=0;
    if(cmd) {
        assert(io[2].starts==loop_received+1 && io[2].wire[8]==cmd);
        input=io[2].wire; size=io[2].n; ++loop_received;
    }
    ++now; ++tick;
    unsigned n=peer_step(tick,input,size,bytes);
    assert(!peer_primask);
    for(unsigned i=0;i<n;) {
        const uint8_t *p=bytes+i;
        unsigned length=10+p[6];
        assert(i+length<=n && (length==38 || length==42));
        assert(r1_crc(0xffff,p+2,length-4)==p[length-2]+256*p[length-1]);
        inject(2,p,5); inject(2,p+5,length-5); ops_link_poll();
        if(p[3]==OPS_ACK) {
            ops_ack_t a; memcpy(&a,p+8,sizeof a);
            if(a.status) fprintf(stderr,"bad ACK cmd=%u status=%u flags=%x\n",cmd,a.status,a.flags);
            assert(a.cmd==cmd && !a.status && ops_referencing());
            if(cmd==4) assert(a.flags&64);
        } else {
            assert(p[3]==OPS_POSE);
            memcpy(&wire_pose,p+8,sizeof wire_pose);
            assert(wire_pose.tick_ms==tick);
            flags_seen=wire_pose.flags;
            if(flags_seen&1) ++valid_frames; else ++invalid;
            if(flags_seen&64) { ++busy_frames; assert(ops_referencing()); }
        }
        i+=length;
    }
    ops_link_poll();
}
static void idle_step(int sensor_on)
{
    if(sensor_on && !(tick%10)) sensor(0,0);
    dispatch_peer(0);
    if(tick%10==1) { motor_ready(); chassis_poll(now); }
}
static void command(ops_cmd_t c)
{
    motor_ready();
    uint16_t epoch=drive.ekf.epoch;
    issue(4,OPS_CTRL,++seq_host,&c,sizeof c);
    assert(ops_referencing());
    ops_link_poll();
    sensor(0,0);
    dispatch_peer(c.cmd);
    assert(ops_referencing() && drive.ekf.epoch==epoch);
    if(c.cmd!=4) {
        assert(wire_pose.epoch_id==epoch+1 && flags_seen&1);
        chassis_poll(now);
        assert(drive.ekf.epoch==epoch+1 && !ops_referencing() && drive.ekf.reset);
    }
    expect(4,seq_host,OPS_CTRL,ACK_OK);
}
static void recovery(void)
{
    reset_boards();
    for(unsigned i=0;i<800;i++) idle_step(1);
    assert(drive.ekf.valid && drive.ekf.epoch==1);
    for(unsigned cmd=1;cmd<=2;cmd++) {
        unsigned before=invalid;
        for(unsigned i=0;i<930;i++) idle_step(0);
        uint32_t last=drive.ekf.tick,accepted=drive.ekf.accepted;
        for(unsigned i=0;i<100;i++) idle_step(1);
        assert(invalid-before>=51 && !(flags_seen&1) && drive.ekf.tick==last &&
               drive.ekf.accepted==accepted && !ops_referencing());
        ops_cmd_t c={.cmd=cmd};
        if(cmd==2) memcpy(c.arg,(int32_t[]){302,-714,0},12);
        /* Reproduce a final moving estimate frozen across the outage.
         * Exercise admission through the real UART4 dispatch boundary. */
        assert(now-drive.ekf.stamp>120);
        drive.ekf.x[3]=.22f; drive.ekf.w=-.18f;
        assert(!chassis_stationary() && !chassis_ops_stationary(3) && !chassis_ops_stationary(4));
        for(unsigned i=0;i<8;i++) {
            motor_ready();
            switch(i) {
            case 0: settling=1; break;
            case 1: stopped=0; break;
            case 2: faulted=1; break;
            case 3: axis_cache[1].rpm_valid=0; break;
            case 4: axis_cache[2].rpm_ms=now-61; break;
            case 5: axis_cache[3].rpm_x10=-11; break;
            case 6: axis_cache[4].rpm_x10=11; break;
            case 7: stop_pending=1; break;
            }
            issue(4,OPS_CTRL,++seq_host,&c,sizeof c); expect(4,seq_host,OPS_CTRL,BUSY);
            assert(!ops_referencing());
        }
        motor_ready();
        axis_cache[1].rpm_x10=-10; axis_cache[4].rpm_ms=now-60;
        assert(chassis_ops_stationary(cmd) && !chassis_stationary());
        command(c);
        assert(!drive.ekf.x[3] && !drive.ekf.w);
        assert(drive.last.pose.x_cmm==(cmd==1?0:302));
        printf("PASS V3.1 real Control_tick POSE_VALID=0 frames=%u cmd=%u restored epoch=%u\n",
               invalid-before,cmd,drive.ekf.epoch);
        for(unsigned i=0;i<800;i++) idle_step(1);
    }
    puts("PASS stale moving EKF 16/16 unsafe recoveries BUSY, four stopped wheels enable ZERO/SET_POSE only");
    ops_cmd_t save={.cmd=3,.subflags=1};
    memcpy(save.arg,(float[]){1,1,PI_F/4,3*PI_F/4,0,0},24);
    command(save);
    assert(wire_pose.flags&32);
    printf("PASS SAVE epoch=%u flash page verified, ACK held until EKF commit\n",drive.ekf.epoch);
    for(unsigned i=0;i<830;i++) idle_step(1);
    command((ops_cmd_t){.cmd=4});
    unsigned held=0; uint32_t begin=now;
    while(ops_referencing() && now-begin<21000) {
        motor_ready();
        assert(chassis_manual(&(manual_t){.flags=1,.vx_mms=80,.ttl_ms=120},now)==BUSY);
        assert(chassis_debug(&(sys_cmd_t){.arg=0,.val0=50},now)==BUSY);
        assert(chassis_action(&(traj_ctrl_t){.action=4,.token=12,.timeout_ms=800,.dx=20,.vmax=40},0,now)==BUSY);
        assert(ops_request(&(ops_cmd_t){.cmd=1},0,1,1)==OPS_FAULT);
        assert(!chassis_has_command() && !drive.active);
        idle_step(1); ++held;
    }
    assert(held>=20000 && held<21000 && busy_frames>=2000 && !ops_referencing() && peer_cal_writes>=4);
    for(unsigned i=0;i<80;i++) idle_step(1);
    assert(flags_seen&1);
    printf("PASS IMUCAL_BUSY held_ms=%u busy_POSE=%u manual/debug/nudge denied each ms, IMU writes=%u\n",
           held,busy_frames,peer_cal_writes);
    /* Incorrect length and bad CRC cannot refresh the recovery window. */
    for(unsigned gap=250;gap<=251;gap++) {
        ops_link_init();
        ops_pose_t bad={.tick_ms=tick,.epoch_id=2};
        ops_receive(0,OPS_POSE,7,(uint8_t*)&bad,sizeof bad,now,1);
        now+=gap;
        ops_receive(0,OPS_POSE,8,(uint8_t*)&bad,sizeof bad-1,now,1);
        ops_receive(0,OPS_POSE,9,(uint8_t*)&bad,sizeof bad,now,0);
        ops_sample_t s;
        assert(!ops_take(&s));
        assert(ops_request(&(ops_cmd_t){.cmd=2},0,10,1)==(gap==250?ACK_PENDING:OPS_FAULT));
    }
    puts("PASS recovery boundary 250/251ms, bad CRC/length ignored, invalid poses never enqueued");
}

typedef struct {
    double x,y,yaw,rate,wheel[4],queued[96][4],count[2],offset;
    long sent[2];
    unsigned lag,ms,pulses;
    double max_ops,max_est,max_route,max_end,max_heading,peak_gain,total;
    unsigned slip,turns,completions;
} floor_sim_t;
static void actuate(floor_sim_t *p)
{
    /* Independent four-wheel kinematics in double precision. A 15 ms
     * wheel pole follows actual delayed, sign-corrected X42S setpoints. */
    unsigned dst=p->ms%96U,src=(p->ms+96U-p->lag)%96U;
    for(unsigned j=0;j<4;j++) {
        p->queued[dst][j]=applied[j]*(j==1?-1:1)*2*pi*.0375/600.;
        p->wheel[j]+=(1-exp(-.001/.015))*(p->queued[src][j]-p->wheel[j]);
    }
    const double *v=p->wheel;
    double vx=(v[0]+v[1]+v[2]+v[3])/4,vy=(-v[0]+v[1]-v[2]+v[3])/(4*1.45);
    p->rate=(-v[0]+v[1]+v[2]-v[3])/(4*.2246);
    double mid=p->yaw+.0005*p->rate;
    p->x+=.001*(vx*cos(mid)-vy*sin(mid));
    p->y+=.001*(vx*sin(mid)+vy*cos(mid));
    p->yaw+=.001*p->rate;
    p->total+=.001*hypot(vx,vy);
    /* Board mounted at +mount relative to body. The stock OPS9 solver
     * converts its encoder X to forward with a sign flip. Drive actual
     * direction edges and modular counters, preserving fractional pulses. */
    double sx=cos(p->offset)*vx-sin(p->offset)*vy;
    double sy=sin(p->offset)*vx+cos(p->offset)*vy;
    for(unsigned j=0;j<2;j++) {
        double alpha=(1+2*j)*pi/4;
        p->count[j]+=.001*(-cos(alpha)*sx+sin(alpha)*sy)*1024/(2*pi*.029);
        long pulses=lround(p->count[j]),delta=pulses-p->sent[j];
        peer_pulses(j,(int)delta); p->sent[j]=pulses;
        p->pulses+=(unsigned)labs(delta);
    }
    ++p->ms;
}
static void check_path(floor_sim_t *p,const traj_seg_t *s)
{
    double x=p->x-s->ax,y=p->y-s->ay;
    double dx=s->bx-s->ax,dy=s->by-s->ay,rr=dx*dx+dy*dy;
    double u=rr>0?fmin(1.,fmax(0.,(x*dx+y*dy)/rr)):0;
    p->max_route=fmax(p->max_route,1000*hypot(x-dx*u,y-dy*u));
}
static void check_estimate(floor_sim_t *p)
{
    const pose_ekf_t *e=&drive.ekf;
    const wheel_rls_t *r=&drive.rls;
    assert(e->tick==tick && tick==wire_pose.tick_ms && e->valid && e->gyro);
    assert(fabs(e->yaw_offset_rad-p->offset)<1.e-6);
    p->slip+=e->slip;
    assert(isfinite(e->x[0]+e->x[1]+e->x[2]+e->x[3]+e->x[4]+e->x[5]));
    assert(isfinite(r->kx+r->ky+r->kw+r->cwx) && r->px>0 && r->py>0 && r->pxx>0 && r->pww>0);
    p->max_est=fmax(p->max_est,1000*hypot(e->x[0]-p->x,e->x[1]-p->y));
    p->max_heading=fmax(p->max_heading,180/pi*fabs(remainder(e->x[2]+p->offset-p->yaw,2*pi)));
    p->peak_gain=fmax(p->peak_gain,fmax(fmax(fabs(r->kx-1),fabs(r->ky-1)),
                                      fmax(fabs(r->kw-1),fabs(r->cwx-1))));
}
static void upload_square(double mount,int direction,float accel)
{
    traj_begin_t b={.count=8,.token=318,.timeout_ms=45000,.x_sign=1,.y_sign=1,.yaw_sign=1,
                    .yaw_offset=-mount*RAD,.max_v=.46f,.max_w=2.2f};
    issue(4,TRAJ_UPLOAD,++seq_host,&b,sizeof b); expect(4,seq_host,TRAJ_UPLOAD,0);
    uint16_t crc=r1_crc(0xffff,&b,sizeof b);
    float x=0,y=0;
    for(unsigned i=0;i<8;i++) {
        float a=wrap((i/2)*(.5f*PI_F*direction));
        traj_seg_t s={.sub=1,.idx=i,.token=b.token,.ax=x,.ay=y,.a_yaw=a,.b_yaw=a};
        if(!(i&1)) {
            vec3 d=rotate((vec3){.5f,.14f,0},a);
            x+=d.x; y+=d.y;
            s.tax=s.tbx=d.x; s.tay=s.tby=d.y; s.length=norm(d.x,d.y);
            s.v_peak=.36f; s.a_max=accel;
        } else {
            s.flags=PURE_TURN; s.sweep=direction*PI_F/2; s.b_yaw=wrap(a+s.sweep);
            s.v_peak=1.35f; s.a_max=2.25f;
        }
        s.bx=x; s.by=y;
        issue(4,TRAJ_UPLOAD,++seq_host,&s,sizeof s); expect(4,seq_host,TRAJ_UPLOAD,0);
        crc=r1_crc(crc,&s,sizeof s);
    }
    traj_commit_t commit={2,0,crc,b.token};
    issue(4,TRAJ_UPLOAD,++seq_host,&commit,sizeof commit); expect(4,seq_host,TRAJ_UPLOAD,0);
}
static void square(double mount,int direction,unsigned lag,float accel)
{
    floor_sim_t p={.offset=-mount*pi/180.,.lag=lag};
    reset_boards();
    for(unsigned i=0;i<40;i++) idle_step(1);
    /* Start the physical chassis at 0 degrees, encoder board at mount.
     * Raw magnetic heading is relative to the initial IMU reference. */
    ops_cmd_t pose_cmd={.cmd=2};
    memcpy(pose_cmd.arg,(int32_t[]){0,0,(int32_t)lround(mount*1000)},12);
    command(pose_cmd);
    upload_square(mount,direction,accel);
    for(unsigned i=0;i<60;i++) idle_step(1);
    assert(wire_pose.yaw_mdeg==mount*1000 && drive.ekf.valid);
    parked_z(134.f);
    traj_ctrl_t action={.action=1,.token=318};
    issue(4,TRAJ_CTRL,++seq_host,&action,sizeof action); expect(4,seq_host,TRAJ_CTRL,0);
    action.action=2;
    trajectory_t *t=&drive.path;
    unsigned start=now;
    while(t->state==T_RUNNING && now-start<45500) {
        unsigned idx=t->index;
        const traj_seg_t *s=&t->seg[idx];
        actuate(&p);
        check_path(&p,s);
        if(!(p.ms%10)) sensor(p.yaw,p.rate);
        dispatch_peer(0);
        if(!(p.ms%10)) {
            assert(wire_pose.tick_ms==tick && (wire_pose.flags&9)==9);
            p.max_ops=fmax(p.max_ops,1000*hypot(wire_pose.x_cmm*1.e-5-p.x,wire_pose.y_cmm*1.e-5-p.y));
        }
        if(!(p.ms%100)) issue(4,TRAJ_CTRL,++seq_host,&action,sizeof action);
        if(p.ms%10) continue;
        axis_cache[5].position_ms=axis_cache[6].position_ms=now;
        for(unsigned j=0;j<4;j++) {
#if defined(TEST_STAGGER_RPM)
            if(j!=(p.ms/10-1)%4) continue;
            axis_cache[addresses[j]].rpm_ms=now-2;
#else
            axis_cache[addresses[j]].rpm_ms=now;
#endif
            axis_cache[addresses[j]].rpm_x10=(int16_t)lround((j==1 || j==2?-1:1)*p.wheel[j]*600/(2*pi*.0375));
        }
        chassis_poll(now); /* drive_inputs -> drive_sample x1 -> drive_fuse -> drive_step */
        if(drive.ekf.tick!=tick || drive.ekf.hard)
            fprintf(stderr,"tick=%u accepted at %u hard=%u idx=%u\n",tick,drive.ekf.tick,drive.ekf.hard,idx);
        check_estimate(&p);
        for(unsigned j=0;j<4;j++) applied[j]=requested[j];
        if(idx!=t->index || t->state==T_DONE) {
            double xy=1000*hypot(s->bx-p.x,s->by-p.y);
            p.max_end=fmax(p.max_end,xy);
            if(idx&1) ++p.turns;
            ++p.completions;
            printf("  leg=%u yaw=%7.2f deg actual=%7.2f end_mm=%.4f ms=%u\n",
                 idx,remainder(360+s->b_yaw*180/pi,360),remainder(p.yaw*180/pi,360),xy,p.ms);
        }
    }
    printf("V3.1 real Control_tick mount=%+g lag=%u turn=%+d accel=%.2f headings=0/90/180/270 state=%u err=%u legs=%u "
           "pulses=%u travel_m=%.3f valid=%u invalid=%u RLS=%u gains=%.6f/%.6f/%.6f/%.6f peak_dev=%.5f "
           "false_slip=%u hard=%u ops_mm=%.5f ekf_mm=%.5f xy_mm=%.5f end_mm=%.5f heading_deg=%.5f\n",
           mount,lag,direction,accel,t->state,t->err,p.completions,p.pulses,p.total,valid_frames,invalid,
           drive.rls.updates,drive.rls.kx,drive.rls.ky,drive.rls.kw,drive.rls.cwx,p.peak_gain,p.slip,
           drive.ekf.hard,p.max_ops,p.max_est,p.max_route,p.max_end,p.max_heading);
    assert(t->state==T_DONE && !t->err && p.completions==8 && p.turns==4 && p.total>=2.0);
    assert(!p.slip && !drive.ekf.hard && !invalid && drive.rls.updates>150 && p.peak_gain<.08);
    assert(p.max_ops<3. && p.max_est<3. && p.max_route<3. && p.max_end<1.25 && p.max_heading<.25);
}
int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    recovery();
#if defined(TEST_STAGGER_RPM)
    puts("RPM staggered 1/10 ms, full refresh 40 ms");
#endif
    const double mounts[]={-5,5,-2.5,2.5,-7,7,-8,8,0};
    const unsigned delays[]={40,25,55,65,10};
    for(unsigned m=0;m<sizeof mounts/sizeof *mounts;m++)
        for(unsigned l=0;l<sizeof delays/sizeof *delays;l++)
            for(int dir=-1;dir<=1;dir+=2) {
                square(mounts[m],dir,delays[l],.60f);
                square(mounts[m],dir,delays[l],.72f);
            }
    assert(!mask && !critical_depth);
    puts("PASS full closed loop V3.1 real Control_tick / F429 drive_sample + drive_fuse + drive_step");
    return 0;
}
