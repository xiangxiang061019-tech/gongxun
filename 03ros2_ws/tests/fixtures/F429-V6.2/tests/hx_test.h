/* A servo has no request sequence field. One valid reply per request, plus
 * a spurious 0xff before each reply. Timings are independent of HAL ticks. */
static struct {
    uint16_t pos[3],effort,ma;
    uint8_t torque[3],drop,moving;
    unsigned on[3],moves[3],reads[3],previous;
    uint32_t moved,tray_stamp;
} hx;

static void servo_step(void)
{
    servo_poll(++now);
    if(io[6].starts==hx.previous) return;
    hx.previous=io[6].starts;
    uint8_t *p=io[6].wire;
    unsigned id=p[2],reg=p[5];
    assert((id==1 || id==2) && io[6].n==p[3]+4);
    unsigned sum=0;
    for(unsigned i=2;i<io[6].n;i++) sum+=p[i];
    assert((sum&255)==255);
    uint8_t data[20]={255,255,255,(uint8_t)id,2,0},*r=data+1;
    if(p[4]==3) {
        if(reg==40) {
            hx.torque[id]=p[6];
            hx.on[id]+=p[6]!=0;
        } else {
            assert(reg==42 && hx.torque[id]);
            hx.pos[id]=p[6]+256U*p[7];
            if(id==1 && hx.pos[1]==1200 && hx.effort) hx.pos[1]=1312;
            ++hx.moves[id];
            hx.moved=now;
        }
    } else {
        assert(p[4]==2);
        r[3]+=p[6];
        if(reg==56) {
            ++hx.reads[id];
            if(id==2 && !hx.drop) hx.tray_stamp=now;
            r[5]=hx.pos[id]&255; r[6]=hx.pos[id]>>8;
            r[9]=hx.effort&255; r[10]=hx.effort>>8; r[15]=hx.moving;
        } else if(reg==40) r[5]=hx.torque[id];
        else { assert(reg==69); r[5]=hx.ma&255; r[6]=hx.ma>>8; }
    }
    uint8_t ck=255;
    for(unsigned i=2;i<r[3]+3U;i++) ck-=r[i];
    r[r[3]+3]=ck;
    if(!hx.drop) inject(6,data,r[3]+5);
}
static void advance_hx(int n) { while(n--) servo_step(); }
static void servo_test(void)
{
    servo_init();
    hx.previous=io[6].starts;
    servo_cmd_t c={.cmd=3,.id=1,.pos=1200,.spd=3000};
    assert(servo_dispatch(&c)==0);
    c=(servo_cmd_t){.cmd=1,.id=1,.pos=1200,.spd=600};
    hx.effort=85;
    unsigned lo=1000,hi=0;
    for(int k=0;k<8;k++) {
        assert(!servo_dispatch(&c) && servo_dispatch(&c)==BUSY);
        unsigned start=now;
        while(!servo_grasp_ok() && now-start<32) servo_step();
        assert(servo_grasp_ok() && now>=hx.moved+10);
        assert(!servo_empty_confirmed());
        assert(!servo_dispatch(&(servo_cmd_t){.cmd=2,.id=1,.torque=1}) && servo_grasp_ok());
        unsigned delay=now-hx.moved;
        if(delay<lo) lo=delay;
        if(delay>hi) hi=delay;
        assert(delay>=10 && delay<=20);
        assert(servo_set_aux_position(2,2150,500,0));
        advance_hx(9+k);
        servo_cmd_t open={.cmd=1,.id=1,.pos=3000,.spd=600};
        assert(servo_dispatch(&open)==0 && !servo_grasp_ok());
        advance_hx(20);
        assert(!servo_grasp_ok());
    }
    assert(hx.on[1]==1 && hx.on[2]==1 && hx.moves[1]==16 && hx.moves[2]==8);
    hx.effort=0;
    assert(servo_dispatch(&c)==0);
    advance_hx(24);
    assert(!servo_grasp_ok() && servo_empty_confirmed()); /* empty close */
    hx.pos[1]=1280; hx.ma=130; hx.moving=1;
    advance_hx(23);
    assert(!servo_grasp_ok());
    hx.moving=0; advance_hx(20);
    assert(servo_grasp_ok());
    robot_state_t state={0};
    diag_t diag={0};
    servo_snapshot(&state,&diag);
    assert(state.grip_pos==1280 && (state.grip_flags&32) && state.tray_pos==2150 &&
           diag.grip_closed_raw==1200 && diag.grip_open_raw==3000);
    hx.drop=1;
    advance_hx(50);
    assert(!servo_grasp_ok() && !servo_online() && !servo_empty_confirmed());
    hx.drop=0;
    assert(!servo_dispatch(&c));
    advance_hx(20);
    assert(hx.on[1]==2 && !servo_grasp_ok());
    unsigned before=hx.reads[1],save=now;
    now=UINT32_MAX-9U;
    servo_init();
    advance_hx(28);
    assert(hx.reads[1]>before+3 && servo_online() && !servo_empty_confirmed());
    now=save;
    printf("HX FF FF FF parsed, 16 grip / 8 tray writes with one enable each. Grasp %u..%u ms after position write, current-only, empty, moving, timeout/rearm PASS\n",lo,hi);
}
