#include "../APP/chassis/chassis_control.c"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t now_ms;
static uint8_t ready_state, stopped_state, fault_state, estop_state;
static int16_t actual_rpm_x10[CHASSIS_MOTOR_COUNT];
static uint32_t rpm_stamp[CHASSIS_MOTOR_COUNT];
static uint8_t rpm_valid[CHASSIS_MOTOR_COUNT];
static int16_t last_velocity[CHASSIS_MOTOR_COUNT];
static uint32_t set_velocity_calls, stop_calls, reinit_calls;

uint32_t HAL_GetTick(void) { return now_ms; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) { }
void __set_PRIMASK(uint32_t mask) { (void)mask; }

uint8_t safety_is_estop(void) { return estop_state; }
uint8_t safety_get_flags(void) { return 0U; }
void safety_beat(uint8_t id) { (void)id; }
uint8_t arm_is_busy(void) { return 0U; }

void motor_bus_chassis_init(void)
{
    ready_state = stopped_state = fault_state = 0U;
    memset(last_velocity, 0, sizeof(last_velocity));
}
void motor_bus_chassis_set_velocity(const int16_t rpm_x10[CHASSIS_MOTOR_COUNT])
{
    ++set_velocity_calls;
    memcpy(last_velocity, rpm_x10, sizeof(last_velocity));
    stopped_state = 0U;
}
void motor_bus_chassis_set_travel(const int16_t rpm_x10[CHASSIS_MOTOR_COUNT])
{
    motor_bus_chassis_set_velocity(rpm_x10);
}
void motor_bus_chassis_sent(int16_t rpm_x10[CHASSIS_MOTOR_COUNT])
{
    memcpy(rpm_x10, last_velocity, sizeof(last_velocity));
}
void motor_bus_chassis_stop(void)
{
    ++stop_calls;
    stopped_state = 1U;
}
void motor_bus_chassis_request_reinit(void)
{
    ++reinit_calls;
    ready_state = stopped_state = 0U;
}
uint8_t motor_bus_chassis_ready(void) { return ready_state; }
uint8_t motor_bus_chassis_stopped(void) { return stopped_state; }
uint8_t motor_bus_chassis_fault(void) { return fault_state; }
void motor_bus_cancel_move(void) { }

HAL_StatusTypeDef motor_bus_x42s_request_status(uint8_t address)
{
    (void)address;
    return HAL_OK;
}
uint8_t motor_bus_x42s_get_status_flags(uint8_t address, uint8_t *flags, uint32_t *age_ms)
{
    (void)address;
    (void)flags;
    (void)age_ms;
    return 0U;
}
uint8_t motor_bus_x42s_get_rpm(uint8_t address, int16_t *rpm_x10, uint32_t *stamp_ms)
{
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        if (motor_addresses[i] != address) continue;
        if (!rpm_valid[i]) return 0U;
        *rpm_x10 = actual_rpm_x10[i];
        *stamp_ms = rpm_stamp[i];
        return 1U;
    }
    return 0U;
}
void motor_bus_x42s_get_actual_rpm_x10(int16_t rpm_x10[4], uint16_t *valid_mask)
{
    memcpy(rpm_x10, actual_rpm_x10, sizeof(actual_rpm_x10));
    *valid_mask = 0x0FU;
}

void ops_link_get_pose(ops_pose_t *pose, uint32_t now)
{
    memset(pose, 0, sizeof(*pose));
    pose->valid = pose->ready = 1U;
    pose->last_pose_ms = now;
}
void ops_link_request_reset(void) { }

void rk_link_set_chassis_motion_allowed(uint8_t allowed) { (void)allowed; }
uint8_t rk_link_get_command(rk_velocity_command_t *command, uint32_t now)
{
    (void)command;
    (void)now;
    return 0U;
}

static void reset_controller(void)
{
    now_ms = 1000U;
    ready_state = stopped_state = 1U;
    fault_state = 0U;
    estop_state = 0U;
    set_velocity_calls = stop_calls = reinit_calls = 0U;
    memset(actual_rpm_x10, 0, sizeof(actual_rpm_x10));
    memset(rpm_stamp, 0, sizeof(rpm_stamp));
    memset(rpm_valid, 0, sizeof(rpm_valid));
    memset(last_velocity, 0, sizeof(last_velocity));
    chassis_init();
    ready_state = stopped_state = 1U;
    stop_calls = 0U;
}

static void test_target_ramp_and_pid(void)
{
    reset_controller();
    set_body_velocity(200.0f, 0.0f, 0.0f);
    int16_t first = target_rpm_x10[0];
    assert(first > 0 && first < 300);
    for (unsigned i = 0U; i < 20U; ++i)
        set_body_velocity(200.0f, 0.0f, 0.0f);
    int16_t final_target = target_rpm_x10[0];
    assert(final_target > first);

    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        actual_rpm_x10[i] = (int16_t)(target_rpm_x10[i] / 3);
        if (feedback_sign[i] < 0) actual_rpm_x10[i] = (int16_t)-actual_rpm_x10[i];
        rpm_stamp[i] = now_ms;
        rpm_valid[i] = 1U;
    }
    update_wheel_commands(now_ms, 1U);
    assert(command_rpm_x10[0] > target_rpm_x10[0]);

    now_ms += CHASSIS_PID_FEEDBACK_FRESH_MS + 1U;
    update_wheel_commands(now_ms, 1U);
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i)
        assert(command_rpm_x10[i] == target_rpm_x10[i]);
    assert(stop_calls == 0U);
}

static void test_zero_target_ramps_down(void)
{
    reset_controller();
    set_body_velocity(200.0f, 0.0f, 0.0f);
    for (unsigned i = 0U; i < 10U; ++i)
        set_body_velocity(200.0f, 0.0f, 0.0f);
    assert(!all_zero(target_rpm_x10));
    set_body_velocity(0.0f, 0.0f, 0.0f);
    assert(!all_zero(target_rpm_x10));
    for (unsigned i = 0U; i < 20U; ++i)
        set_body_velocity(0.0f, 0.0f, 0.0f);
    assert(all_zero(target_rpm_x10));
}

static void test_explicit_stop(void)
{
    reset_controller();
    uint32_t before = stop_calls;
    chassis_post_stop(0U);
    assert(stop_calls == before + 1U);
    assert(stop_posted);
}

static void test_wheel_zero_and_reversal(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        reset_controller();
        for (unsigned i = 0; i < CHASSIS_MOTOR_COUNT; ++i) {
            target_rpm_x10[i] = (int16_t)(sign * 10);
            actual_rpm_x10[i] = (int16_t)(feedback_sign[i] * sign * 600);
            rpm_valid[i] = 1U;
            rpm_stamp[i] = now_ms;
        }
        update_wheel_commands(now_ms, 1U);
        assert(all_zero(command_rpm_x10));
        for (unsigned i = 0; i < CHASSIS_MOTOR_COUNT; ++i) {
            /* All other wheels can be active. The feedback is repeated. */
            target_rpm_x10[i] = 0;
            update_wheel_commands(now_ms + 20U, 1U);
            assert(command_rpm_x10[i] == 0 && correction_rpm[i] == 0.0f);
            assert(!wheel_pid[i].have_previous);
            target_rpm_x10[i] = (int16_t)(-sign * 10);
            update_wheel_commands(now_ms + 40U, 1U);
            assert(command_rpm_x10[i] == target_rpm_x10[i]);
        }
        reset_controller();
        set_body_velocity(sign * 15.0f, 0.0f, 0.0f);
        int16_t previous[CHASSIS_MOTOR_COUNT];
        memcpy(previous, target_rpm_x10, sizeof(previous));
        set_body_velocity(-sign * 15.0f, 0.0f, 0.0f);
        assert(all_zero(target_rpm_x10));
        set_body_velocity(-sign * 15.0f, 0.0f, 0.0f);
        for (unsigned i = 0; i < CHASSIS_MOTOR_COUNT; ++i)
            assert(target_rpm_x10[i] == -previous[i] && previous[i] != 0);
    }
}

static void test_filtered_trim(void)
{
    wheel_pid_t p;
    wheel_pid_init(&p,.20f,.06f,.002f,20.f,12.f);
    assert(fabsf(wheel_pid_update(&p,12.f,12.f,100U)-12.f)<1e-5f);
    float u=wheel_pid_update(&p,12.f,8.f,150U);
    assert(fabsf(u-12.406f)<1e-4f);
    assert(p.previous_measurement==8.f);
    wheel_pid_reset(&p);
    assert(!p.have_previous && p.filtered_error==0.f);
    wheel_pid_update(&p,60.f,60.f,200U);
    assert(fabsf(wheel_pid_update(&p,60.f,56.f,250U)-60.972f)<1e-4f);
}

static void test_segment_synchronization(void)
{
    const int sign[4]={1,-1,1,1};
    for (int dir=-1;dir<=1;dir+=2) {
        reset_controller();
        uint32_t start=UINT32_MAX-45U;
        int16_t group[4][4];
        /* Identical physical ramps sampled at four different times, including
         * a wrap of the MCU clock. A perfect follower needs zero trim. */
        for (unsigned j=0;j<4;j++) {
            set_segment_velocity(dir*400.f,0.f,0.f,0.f,0.f);
            memcpy(group[j],target_rpm_x10,sizeof(group[j]));
            if (j==3) {
                for (unsigned i=0;i<4;i++) {
                    rpm_valid[i]=1U;
                    rpm_stamp[i]=start+20U*i;
                    actual_rpm_x10[i]=group[i][i]*feedback_sign[i];
                }
            }
            update_wheel_commands(start+20U*j,1U);
        }
        assert(memcmp(command_rpm_x10,target_rpm_x10,sizeof(command_rpm_x10))==0);
        assert(sample_target(0,start+13U,0.f)==group[0][0]*.1f);
        assert(sample_target(0,start-1U,5.f)==5.f);
        /* Independent trim still acts on a loaded wheel. Equal common
         * corrections must not erase an intentional kinematic difference. */
        reset_controller();
        for (int j=0;j<14;j++) set_segment_velocity(dir*400.f,12.f,3.f,0.f,0.f);
        for (unsigned i=0;i<4;i++) {
            rpm_valid[i]=1U;
            rpm_stamp[i]=now_ms;
            actual_rpm_x10[i]=(target_rpm_x10[i]-(i==1?dir*sign[i]*200:0))*feedback_sign[i];
        }
        update_wheel_commands(now_ms,1U);
        int trim[4];
        for (unsigned i=0;i<4;i++) trim[i]=dir*sign[i]*(command_rpm_x10[i]-target_rpm_x10[i]);
        assert(trim[0]>0 && trim[0]==trim[2] && trim[2]==trim[3]);
        assert(trim[1]>trim[0] && trim[1]-trim[0]<=11);
        assert(target_rpm_x10[0]!=target_rpm_x10[2]);
        rpm_valid[1]=0U;
        set_segment_velocity(dir*400.f,12.f,3.f,0.f,0.f);
        update_wheel_commands(now_ms+20U,1U);
        assert(memcmp(command_rpm_x10,target_rpm_x10,sizeof(command_rpm_x10))==0);
        stop_all();
        assert(history_count==0U && all_zero(command_rpm_x10));
    }
}

static void test_release_braking_trim(void)
{
    const int sign[]={1,-1,1,1};
    for (int d=-1;d<=1;d+=2) {
        reset_controller();
        for (unsigned i=0;i<4;i++) {
            rpm_valid[i]=1;
            rpm_stamp[i]=1000U;
            target_rpm_x10[i]=(int16_t)(sign[i]*d*1000);
            actual_rpm_x10[i]=target_rpm_x10[i]*feedback_sign[i];
        }
        update_wheel_commands(1000U,1U);
        for (unsigned i=0;i<4;i++) {
            int s=d*sign[i];
            wheel_pid[i].integral=s*(i==3?-4.f:8.f);
            correction_rpm[i]=s*(i==3?-4.f:6.f);
            target_rpm_x10[i]=(int16_t)(s*800);
        }
        /* No new feedback: both the stored integral and the cached trim matter. */
        update_wheel_commands(1020U,1U);
        for (unsigned i=0;i<4;i++) {
            int s=d*sign[i];
            assert(wheel_pid[i].integral*s==(i==3?-4.f:0.f));
            assert(command_rpm_x10[i]*s<=800 && command_rpm_x10[i]*s>=736);
            rpm_stamp[i]=1040U;
            target_rpm_x10[i]=(int16_t)(s*700);
        }
        update_wheel_commands(1040U,1U);
        for (unsigned i=0;i<4;i++)
            assert(command_rpm_x10[i]*d*sign[i]<=700);
    }
}

int main(void)
{
    test_release_braking_trim();
    test_segment_synchronization();
    for (int sign=-1;sign<=1;sign+=2) {
        reset_controller();
        for (int i=0;i<12;i++) set_segment_velocity(0.f,0.f,sign*60.f,0.f,0.f);
        int16_t yaw[4];
        memcpy(yaw,target_rpm_x10,sizeof(yaw));
        set_body_velocity(0.f,0.f,sign*60.f);
        for (int i=0;i<4;i++) {
            float ratio=(float)yaw[i]/target_rpm_x10[i];
            assert(ratio>=.928f && ratio<=1.072f);
            assert(i<2 ? ratio<1.f : ratio>1.f);
        }
        for (int i=0;i<12;i++) set_segment_velocity(0.f,0.f,sign*60.f,.075f,-.075f);
        for (int i=0;i<2;i++) {
            float before=fabsf((float)yaw[i])+fabsf((float)yaw[i+2]);
            float after=fabsf((float)target_rpm_x10[i])+fabsf((float)target_rpm_x10[i+2]);
            assert(fabsf(before-after)<=2.f);
            assert((fabsf((float)target_rpm_x10[i])>fabsf((float)yaw[i]))==(i==0));
        }
        for (int i=0;i<12;i++) set_segment_velocity(80.f,0.f,sign*20.f,.075f,-.075f);
        memcpy(yaw,target_rpm_x10,sizeof(yaw));
        set_body_velocity(80.f,0.f,sign*20.f);
        assert(!memcmp(yaw,target_rpm_x10,sizeof(yaw)));
    }
    test_filtered_trim();
    test_wheel_zero_and_reversal();
    test_target_ramp_and_pid();
    test_zero_target_ramps_down();
    test_explicit_stop();
    puts("PASS chassis ramp, PID, zero crossing, repeated feedback and explicit stop");
    return 0;
}
