/* Independent acceptance of schema 514. No firmware-private join helper
 * is called: BEGIN/SEG/COMMIT and RUN are the admission boundary. */
static traj_begin_t header62(unsigned n)
{
    return (traj_begin_t){.count=n,.token=62,.timeout_ms=600000,.x_sign=1,.y_sign=1,
                          .yaw_sign=1,.max_v=1.f,.max_w=3.4f};
}
static float measured_length(const traj_seg_t *s)
{
    /* Composite Simpson independent of the firmware's Gauss table. */
    double total=0;
    for(unsigned i=0;i<=2048;i++) {
        double u=i/2048.;
        double x=6*u*(1-u)*(s->bx-s->ax)+(3*u*u-4*u+1)*s->tax+(3*u*u-2*u)*s->tbx;
        double y=6*u*(1-u)*(s->by-s->ay)+(3*u*u-4*u+1)*s->tay+(3*u*u-2*u)*s->tby;
        total+=hypot(x,y)*(i==0 || i==2048?1:(i&1)?4:2);
    }
    return (float)(total/6144.);
}
static traj_seg_t parabola(unsigned idx,float x,float y)
{
    float l=y-x;
    /* XY(t)=(t,t^2/2); yaw=2.9+t+t^2/2+t^3/4. The tangent parameter
     * has a different scale on each side and yaw crosses pi. */
    float az=x+.5f*x*x+.25f*x*x*x,bz=y+.5f*y*y+.25f*y*y*y;
    traj_seg_t s={.sub=1,.idx=idx,.flags=idx?0:ROLLING_EXIT,.token=62,
        .ax=x,.ay=.5f*x*x,.a_yaw=wrap(2.9f+az),.tax=l,.tay=l*x,
        .bx=y,.by=.5f*y*y,.b_yaw=wrap(2.9f+bz),.tbx=l,.tby=l*y,.sweep=bz-az,
        .ta_yaw=l*(1+x+.75f*x*x),.tb_yaw=l*(1+y+.75f*y*y),
        .v_init=idx?.17f:0,.v_final=idx?0:.17f,.v_peak=.35f,.a_max=.85f};
    s.length=measured_length(&s);
    return s;
}
static void rolling62(void)
{
    trajectory_t t={0};
    traj_begin_t b=header62(2);
    for(unsigned i=1;i<16;i++) {
        b.flags=1U<<i;
        assert(UP(b)==BAD_PARAM);
    }
    b.flags=TRAJ_FLAG_FAST_DOCK;
    traj_seg_t a=parabola(0,0,.25f),last=parabola(1,.25f,.75f);
    assert(!UP(b));
    uint16_t crc=t.crc;
    assert(traj_upload(&t,(uint8_t*)&a,80,0)==BAD_PARAM && t.crc==crc);
    for(unsigned i=0;i<8;i++) {
        traj_seg_t test=a;
        float z=(float[]){NAN,INFINITY,nextafterf(4*PI_F,INFINITY),-13.f}[i%4];
        if(i<4) test.ta_yaw=z; else test.tb_yaw=z;
        assert(UP(test)==BAD_PARAM && !t.loaded && t.crc==crc);
    }
    assert(!UP(a));
    crc=t.crc;
    traj_seg_t mismatch=last;
    mismatch.sweep+=.001f; mismatch.b_yaw+=.001f;
    assert(UP(mismatch)==BAD_PARAM && t.loaded==1 && t.crc==crc); /* unchanged h, bad dh/ds */
    mismatch=last;
    mismatch.ta_yaw+=.0002f;
    assert(UP(mismatch)==BAD_PARAM && t.loaded==1 && t.crc==crc);
    mismatch=last; mismatch.tay+=.001f;
    assert(UP(mismatch)==BAD_PARAM && t.loaded==1 && t.crc==crc);
    assert(!UP(last));
    traj_commit_t c={2,0,r1_crc(crc,&last,sizeof last),62};
    assert(!UP(c));
    assert(!traj_action(&t,&(traj_ctrl_t){.action=1,.token=62},(vec3){0,0,a.a_yaw},0,0));
    unsigned crossed=0;
    float low=100,peak=0,err=0;
    for(unsigned k=1;k<5000 && t.state==T_RUNNING;k++) {
        t.pulse_ms=k*10;
        vec3 q={last.bx,last.by,last.b_yaw};
        unsigned old=t.index;
        if(!traj_tick(&t,q,(vec3){0},.01f,k*10)) break;
        float x=t.ref.pos.x,v;
        scurve_eval(&t.law,t.elapsed,&v);
        float h=(1+x+.75f*x*x)/sqrtf(1+x*x);
        float w=h*v;
        vec3 xy=rotate(t.ref.vel,t.ref.pos.w);
        assert(fabsf(t.ref.pos.y-.5f*x*x)<2.e-6f);
        assert(fabsf(wrap(t.ref.pos.w-2.9f-x-.5f*x*x-.25f*x*x*x))<4.e-6f);
        assert(fabsf(xy.y-x*xy.x)<1.e-6f && fabsf(norm(xy.x,xy.y)-v)<2.e-6f);
        err=fmaxf(err,fabsf(t.ref.vel.w-w));
        peak=fmaxf(peak,fabsf(t.ref.vel.w));
        if(fabsf(x-.25f)<.015f) low=fminf(low,v);
        if(t.index!=old) { ++crossed; assert(!t.settle && v>.16f && t.ref.vel.w>.18f); }
    }
    assert(t.state==T_DONE && crossed==1 && low>.16f && low<1 && peak>.35f && err<2.e-6f);
    traj_begin_t one=header62(1);
    traj_seg_t p={.sub=1,.flags=PURE_TURN,.token=62,.a_max=1,.v_peak=.5f,.sweep=.25f,.b_yaw=.25f};
    assert(!UP(one));
    p.ta_yaw=.0001f; assert(UP(p)==BAD_PARAM);
    p.ta_yaw=0; p.tb_yaw=-.0001f; assert(UP(p)==BAD_PARAM);
    p.tb_yaw=0;assert(!UP(p));
    /* Explicitly exercise both inclusive 4*pi endpoints. */
    a.flags=0; a.v_final=0; a.ta_yaw=4*PI_F; a.tb_yaw=-4*PI_F;
    assert(!UP(one) && !UP(a));
    a.ta_yaw=a.tb_yaw=0;
    for(int k=0;k<=2000;k++) {
        float u=k*.0005f;
        vec3 q,d,dd;
        hermite(&a,u,&q,&d,&dd);
        assert(fabsf(q.w-(a.a_yaw+a.sweep*u*u*(3-2*u)))<1.e-6f);
        assert(fabsf(d.w-a.sweep*6*u*(1-u))<1.e-6f);
        assert(fabsf(dd.w-a.sweep*(6-12*u))<1.e-6f);
    }
    printf("PASS SE2 C2 rolling v_min=%.7f w_peak=%.7f omega_delta=%.9f h/dh/slope/legacy/turn/flags rejected zero_slope=2001\n",low,peak,err);
}
static float accel62(const s_curve_t *law,float t)
{
    float a=0;
    for(unsigned i=0;i<7 && t>0;i++) {
        float dt=fminf(t,law->dt[i]);
        a+=law->jerk[i]*dt;
        t-=dt;
    }
    return a;
}
static void envelope62(void)
{
    float wheel_peak=0,wheel_rate=0,yaw_peak=0,yaw_rate=0,uniform_error=0;
    unsigned stretched=0;
    for(unsigned i=0;i<512;i++) {
        trajectory_t t={0};
        traj_begin_t b=header62(1);
        b.max_w=i&1 ? 2.4f:4.2f;
        float len=.12f+.5f*(1.f+uniform());
        traj_seg_t s={.sub=1,.token=62,.bx=len,.by=uniform()*.14f,
            .tax=len*(1+.5f*uniform()),.tbx=len*(1+.5f*uniform()),
            .tay=.18f*uniform(),.tby=.18f*uniform(),.a_yaw=PI_F*uniform(),
            .sweep=3.1f*uniform(),.v_peak=.8f,.a_max=1.6f,
            .ta_yaw=uniform()*(i%9?2.5f:4*PI_F),.tb_yaw=uniform()*(i%7?3.5f:4*PI_F)};
        if(i==0) {
            /* Small sweep with a large interior yaw reversal. */
            s.tax=s.tbx=s.bx=.4f;s.tay=s.tby=s.by=0;
            s.ta_yaw=s.tb_yaw=2.2f;s.sweep=0;
        }
        s.b_yaw=wrap(s.a_yaw+s.sweep);s.length=measured_length(&s);
        assert(!UP(b) && !UP(s));
        traj_commit_t c={2,0,t.crc,62};
        assert(!UP(c));
        assert(!traj_action(&t,&(traj_ctrl_t){.action=1,.token=62},(vec3){0,0,s.a_yaw},0,0));
        stretched+=t.plan[0].stretch>1.f;
        for(unsigned j=0;j<=1024;j++) {
            t.elapsed=t.law.total*j/1024.f;
            assert(traj_tick(&t,(vec3){0},(vec3){0},0,1));
            float vf;
            scurve_eval(&t.law,t.elapsed,&vf);
            double v=vf,acc=accel62(&t.law,t.elapsed);
            vec3 q,d,dd;
            hermite(&s,t.ref.u,&q,&d,&dd);
            const double g=hypot(d.x,d.y),h=d.w/g;
            double hs=(dd.w-h*(d.x*dd.x+d.y*dd.y)/g)/(g*g);
            double curvature=(d.x*dd.y-d.y*dd.x)/(g*g*g);
            double omega=h*v,alpha=h*acc+hs*v*v;
            double tx=(d.x*cos(q.w)+d.y*sin(q.w))/g,ty=(-d.x*sin(q.w)+d.y*cos(q.w))/g;
            double ax=acc*tx-v*v*(curvature-h)*ty,ay=acc*ty+v*v*(curvature-h)*tx;
            double wabs=fabs(tx*v)+1.45*fabs(ty*v)+.2246*fabs(omega);
            double rate=fabs(ax)+1.45*fabs(ay)+.2246*fabs(alpha);
            uniform_error=fmaxf(uniform_error,(float)fabs(omega-t.ref.vel.w));
            wheel_peak=fmaxf(wheel_peak,(float)wabs);
            wheel_rate=fmaxf(wheel_rate,(float)rate);
            yaw_peak=fmaxf(yaw_peak,(float)fabs(omega));
            yaw_rate=fmaxf(yaw_rate,(float)fabs(alpha));
            assert(isfinite(wabs+rate) && wabs<=.87*WHEEL_MAX+1.e-4 && rate<=.9*WHEEL_ACC+1.e-3);
            assert(fabs(omega)<=b.max_w+.0001 && fabs(alpha)<=7.401);
        }
    }
    assert(stretched>0 && uniform_error<2.e-6f);
    printf("PASS SE2 envelope n=524800 stretched=%u wheel=%.6f accel=%.6f omega=%.6f alpha=%.6f omega_err=%.9f\n",
           stretched,wheel_peak,wheel_rate,yaw_peak,yaw_rate,uniform_error);
}
static void dock62(void)
{
    for(int fast=0;fast<=1;fast++) {
        const float band=fast?.0035f:.00125f,rad=fast?.0061f:.095f*RAD;
        const float speed=fast?.022f:.009f,spin=fast?.04f:.018f;
        const int need=fast?3:6;
        for(int test=0;test<7;test++) {
            trajectory_t t={0};
            t.head=header62(1);
            t.head.flags=fast;
            t.state=T_RUNNING;
            t.law.total=t.elapsed=.5f;
            t.law.length=t.seg[0].length=.1f;
            t.seg[0].ax=-.1f;t.seg[0].tax=t.seg[0].tbx=.1f;t.plan[0].linear=1;
            for(int i=1;i<=need+2;i++) {
                vec3 q={band,0,rad};
                vec3 v={nextafterf(speed,0),0,nextafterf(spin,0)};
                if(test==1) q.x=nextafterf(band,1.f);
                if(test==2) q.w=nextafterf(rad,1.f);
                if(test==3) v.x=speed;
                if(test==4) v.w=spin;
                if(test==5) t.stale=1;
                if(test==6) { t.slow_wheels=1; v.x=(i&1?1:-1)*speed*1.1f; }
                int complete=!test?need:test==6?(fast?4:6):0;
                uint8_t running=traj_tick(&t,q,v,.01f,10*i);
                if(i==complete) { assert(!running && t.state==T_DONE); break; }
                assert(running && t.state==T_RUNNING);
            }
        }
        drive_t d;
        drive_reset(&d);
        d.path.head=header62(1);
        d.path.head.flags=fast;
        d.path.state=T_RUNNING;
        d.path.law.total=d.path.elapsed=.5f;
        d.path.law.length=d.path.seg[0].length=.1f;
        d.path.seg[0].tax=d.path.seg[0].tbx=.1f;
        d.path.seg[0].ax=-.1f;d.path.seg[0].a_max=1;d.path.plan[0].linear=1;
        d.ekf.valid=1;d.ekf.stamp=10;
        for(int k=1;k<=4;k++) drive_step(&d,(vec3){0},1,k*10,.01f);
        assert(d.path.state==T_RUNNING && !d.path.quiet && !d.path.settle);
        for(int k=1;k<=need;k++) {
            d.ekf.stamp=(k+4)*10;
            drive_step(&d,(vec3){0},1,(k+4)*10,.01f);
            assert(d.path.state==(k==need?T_DONE:T_RUNNING));
        }
        /* An isolated 0.8 mm jump with stationary wheels must not
         * authorize a strict stop during the next six fresh fixes. */
        assert(!d.dock.count && !d.dock.hold);
        d.path.state=T_RUNNING; d.path.quiet=d.path.settle=0;
        int n=0;
        for(int k=1;k<=32;k++) {
            d.ekf.stamp=d.path.pulse_ms=(k+12)*10;
            d.ekf.x[0]=k>1?.0008f:0;
            drive_step(&d,(vec3){0},1,d.ekf.stamp,.01f);
            if(d.path.state==T_DONE) { n=k; break; }
            assert(d.path.state==T_RUNNING);
        }
        assert(n==(fast?3:21) && !d.dock.count && !d.dock.hold);
        if(!fast) {
            /* The filtered history lags a retreat. A non-noisy, slow
             * departure beyond the strict band must reset the counter. */
            d.path.state=T_RUNNING; d.path.quiet=d.path.settle=0;
            for(int k=0;k<6;k++) {
                d.ekf.stamp=d.path.pulse_ms=(k+40)*10;
                d.ekf.x[0]=.00105f+k*.00005f;
                drive_step(&d,(vec3){0},1,d.ekf.stamp,.01f);
                assert(d.path.state==T_RUNNING && !d.dock.hold);
            }
            assert(!d.path.quiet && !d.path.settle);
            d.ekf.x[0]=.00125f;
            for(int k=0;k<6;k++) {
                d.ekf.stamp=d.path.pulse_ms=(k+46)*10;
                drive_step(&d,(vec3){0},1,d.ekf.stamp,.01f);
                assert(d.path.state==(k==5?T_DONE:T_RUNNING));
            }
        }
        traj_begin_t saved=d.path.head;
        traj_ctrl_t nudge={.action=4,.mode=2,.token=110,.dx=20,.vmax=40,.timeout_ms=1000};
        assert(!traj_action(&d.path,&nudge,(vec3){0},10,0));
        assert(!traj_frame(&d.path)->flags && !memcmp(&saved,&d.path.head,sizeof saved));
    }
    for(unsigned i=5;i<=60;i++) {
        ladrc_t l={.ready=1};
        float dt=i==10?.010f:i*.001f;
        if(i==60) dt=.060f;
        l.eso[0]=(leso_t){.23f,.4f};
        double a=exp(-32.*dt),b=exp(-40.*dt),h=(1-a)/32.;
        double prior=a*.23+(1-a)*.30+h*.4,delta=.26-prior;
        ladrc(&l,(vec3){.32f,0,0},(vec3){.26f,0,0},(vec3){.30f,0,0},dt,1);
        assert(l.ready && fabs(l.eso[0].y-prior-(1-b*b/a)*delta)<1.e-6);
        assert(fabs(l.eso[0].d-clip(.4+(1-b)*(1-b)*delta/h,-1.8f,1.8f))<5.e-6);
    }
    puts("PASS 100Hz strict=6 fast=3 quiet=6/4 stale=0 NUDGE=strict slip_check=21/3 speed/yaw/distance edges ZOH 5..60ms");
}

static void phase_edge62(void)
{
    /* A 3 mm/s outward wheel witness only advances 0.03 mm per
     * release. This is well below the 0.25 mm single-frame gate,
     * but a 1.20 mm OPS reading alone must not end the run. */
    unsigned cases=0;
    for(int dir=-1;dir<=1;dir+=2) for(int axis=0;axis<2;axis++)
    for(unsigned age=0;age<10;age++) {
        drive_t d;
        drive_reset(&d);
        d.path.head=header62(1);
        d.path.state=T_RUNNING;
        d.path.law.total=d.path.elapsed=.5f;
        d.path.law.length=d.path.seg[0].length=.1f;
        d.path.seg[0].tax=d.path.seg[0].tbx=.1f;
        d.path.seg[0].ax=-.1f;d.path.seg[0].a_max=1;d.path.plan[0].linear=1;
        d.ekf.valid=1; d.ekf.x[axis]=dir*.00120f; d.age=32;
        d.observed=axis ? (vec3){0,dir*.003f,0}:(vec3){dir*.003f,0,0};
        for(unsigned i=1;i<=6;++i) {
            unsigned now=10U*i+30U;
            d.ekf.stamp=now-age;
            drive_step(&d,(vec3){0},1,now,.01f);
            assert(d.path.state==T_RUNNING && !d.dock.hold);
            if(i<6) assert(d.path.settle==i);
        }
        assert(!d.path.settle && !d.path.quiet && d.dock.count==6);
        assert(norm(d.dock.mean.x,d.dock.mean.y)>.00125f);
        d.observed=(vec3){0};
        unsigned n=0;
        for(unsigned i=1;i<=16;++i) {
            unsigned now=10U*i+90U;
            d.ekf.stamp=now-age;d.path.pulse_ms=now;
            drive_step(&d,(vec3){0},1,now,.01f);
            if(d.path.state==T_DONE) { n=i; break; }
            assert(d.path.state==T_RUNNING);
        }
        assert(n>=6 && n<=16 && !d.dock.count);
        ++cases;
    }
    printf("PASS near-edge wheel witness %u/40, 0..9ms, strict reacquired\n",cases);
}

static void polled62(void)
{
    phase_edge62();
    int16_t cmd[4]={255,-255,255,255},rpm[4]={255,-255,-255,255};
    for(unsigned path=0;path<3;path++) {
        drive_t d;
        drive_reset(&d);
        unsigned previous=0;
        uint32_t t=UINT32_MAX-35;
        for(unsigned k=0;k<19;k++,t+=10) {
            if(k==8 && path==0) t+=10;
            ops_sample_t s={.sx=1,.sy=1,.rx_ms=t,.scale_id=1,.seq=k};
            s.pose=(ops_pose_t){t,(uint16_t)(1+(k>=8 && path==1)),0x39,
                (int32_t)k*100+(k&1?6:-6),0,0,0,0,0,0};
            drive_inputs(&d,cmd,rpm,path==2 && k==8?61:32);
            assert(drive_sample(&d,&s));
            if(k==3 || k==10) {
                fit_window_t saved=d.fit;
                assert(!drive_sample(&d,&s) && !memcmp(&saved,&d.fit,sizeof saved));
            }
            if(k<5 || (k>=8 && k<12))assert(!d.learn);
            if((k>=5 && k<8) || k>=13) {
                assert(d.learn && fabsf(d.measurement.x-.1f)<.00001f);
                assert(!d.measurement.y && fabsf(d.measurement.w)<.001f);
            }
            drive_fuse(&d,t);
            assert(d.rls.updates==previous+d.learn);
            previous=d.rls.updates;
        }
        assert(previous>8 && fabsf(d.rls.kx-1)<.01f);
        drive_idle(&d);
        assert(!d.fit.count && !d.fit.head && !d.fit.gyros);
    }
    puts("PASS polled RLS 4x10ms, gap/epoch/61ms/duplicate/wrap 3/3");
}
