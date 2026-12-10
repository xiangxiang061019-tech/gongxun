#include "chassis/chassis_odometry.h"
#include "config/config_app.h"
#include "motor_bus/motor_bus_x42s.h"

#include <math.h>
#include <string.h>

static const uint8_t motor_addresses[CHASSIS_MOTOR_COUNT] = {
    CHASSIS_MOTOR_ADDR_0, CHASSIS_MOTOR_ADDR_1,
    CHASSIS_MOTOR_ADDR_2, CHASSIS_MOTOR_ADDR_3
};

/* ── 轮式里程计（OPS 为主、四轮 0x36 位置辅助） ─────────────────────────
 * 每周期：四轮累计位置增量 → 麦轮逆解 → 机体系位移 → OPS 显示系积分；
 * 融合：先按轮式增量预测，再用 OPS 位姿按权重校正（校正量限幅）。
 * OPS 无效时只维护轮式积分，不把融合位姿喂给导航（保持 OPS 主导语义）。 */
typedef struct {
    int32_t last_tenths[CHASSIS_MOTOR_COUNT];
    uint8_t have_last;
    float wheel_x_mm, wheel_y_mm, wheel_yaw_deg;   /* 纯轮式积分（OPS 显示系） */
    float fused_x_mm, fused_y_mm, fused_yaw_deg;   /* 融合位姿 */
    uint8_t fused_valid;
    uint16_t flags;                                /* bit0 已初始化 bit1 本周期OPS校正 bit2 轮式数据缺失 */
    float last_corr_mm;
    uint32_t pos_last_ms[CHASSIS_MOTOR_COUNT];
    uint32_t last_apply_ms;
} chassis_odom_state_t;

static chassis_odom_state_t odom;
/* 里程计调试：最近一周期四轮增量(mm)与逆解结果 */
static int16_t odom_dbg_wheel_mm[4];
static int16_t odom_dbg_vx_mm;
static int16_t odom_dbg_vy_mm;
static int16_t odom_dbg_dyaw_cdeg;
static const int8_t odom_dir_sign[CHASSIS_MOTOR_COUNT] = {
    CHASSIS_DIR_SIGN_0, CHASSIS_DIR_SIGN_1,
    CHASSIS_DIR_SIGN_2, CHASSIS_DIR_SIGN_3
};

static void odom_request_positions(void)
{
    uint32_t i;
    for (i = 0U; i < CHASSIS_MOTOR_COUNT; ++i)
        (void)motor_bus_x42s_request_position(motor_addresses[i]);
}

void chassis_odom_apply(ops_pose_t *pose, uint32_t now)
{
    uint32_t stamps[4];
    float wheel_mm[CHASSIS_MOTOR_COUNT];
    float vx_mm = 0.0f;
    float vy_mm = 0.0f;
    float dyaw_mm = 0.0f;
    float dyaw_deg = 0.0f;
    /* Wheel positions are absolute signed tenths of a degree. */
    uint32_t i;

    /* Integrate observed 0x36 encoder positions, never the RPM ceiling of a
     * position profile. Wait for one new sample from all four drives. */
    int32_t current[4]; uint8_t valid=1U;
    if (now-odom.last_apply_ms>=100U) {
        odom_request_positions(); odom.last_apply_ms=now;
    }
    for(i=0;i<4;i++) {
        uint32_t age;
        if(!motor_bus_x42s_get_position(motor_addresses[i],&current[i],&age) || age>300U) { valid=0; break; }
        stamps[i]=HAL_GetTick()-age;
        if(stamps[i]==odom.pos_last_ms[i]) valid=0;
    }
    memset(wheel_mm,0,sizeof(wheel_mm));
    if(valid) {
        for(i=0;i<4;i++) {
            odom.pos_last_ms[i]=stamps[i];
            if(odom.have_last) {
                wheel_mm[i]=(float)((int64_t)current[i]-odom.last_tenths[i])*odom_dir_sign[i]*
                    (3.14159265359f*ODOM_WHEEL_DIAMETER_MM/ODOM_POS_UNITS_PER_REV);
            }
            odom.last_tenths[i]=current[i];
        }
        odom.have_last=valid;
    }
    for(i=0;i<4;i++) odom_dbg_wheel_mm[i]=(int16_t)fmaxf(-32768.0f,fminf(32767.0f,wheel_mm[i]));
    {
        vx_mm = (wheel_mm[0] + wheel_mm[1] + wheel_mm[2] + wheel_mm[3]) * 0.25f;
        vy_mm = (-wheel_mm[0] + wheel_mm[1] - wheel_mm[2] + wheel_mm[3]) * 0.25f;
        dyaw_mm = (-wheel_mm[0] + wheel_mm[1] + wheel_mm[2] - wheel_mm[3]) * 0.25f;
        dyaw_deg = dyaw_mm / ODOM_HALF_LW_MM * 57.2957795f * ODOM_YAW_SIGN;
        odom_dbg_vx_mm = (int16_t)vx_mm;
        odom_dbg_vy_mm = (int16_t)vy_mm;
        odom_dbg_dyaw_cdeg = (int16_t)(dyaw_deg * 100.0f);

        {
            float base_yaw = (odom.fused_valid != 0U) ? odom.fused_yaw_deg : pose->yaw_deg;
            float mid = (base_yaw + 0.5f * dyaw_deg) * 0.01745329252f;
            float s = sinf(mid);
            float co = cosf(mid);
            float dx = vx_mm * s + vy_mm * co;
            float dy = -vx_mm * co + vy_mm * s;

            odom.wheel_x_mm += dx;
            odom.wheel_y_mm += dy;
            odom.wheel_yaw_deg += dyaw_deg;

            /* 纯 OPS 定位：导航位姿直接取 OPS（含 SET_POSE 偏移补偿），
             * 轮式积分只保留为调试观测，不参与导航。 */
            if (pose->valid != 0U)
            {
                odom.fused_x_mm = pose->x_mm;
                odom.fused_y_mm = pose->y_mm;
                odom.fused_yaw_deg = pose->yaw_deg;
                odom.fused_valid = 1U;
                odom.last_corr_mm = 0.0f;
                odom.flags |= 0x0010U;   /* bit4: 纯 OPS 模式 */
            }
            else
            {
                odom.fused_valid = 0U;
            }
        }
        if(valid) odom.flags &= (uint16_t)~0x0004U; else odom.flags |= 0x0004U;
    }
    if (odom.fused_valid != 0U)
        odom.flags |= 0x0001U;
    else
        odom.flags &= (uint16_t)~0x0001U;
}

void chassis_odom_status(rk_chassis_status_t *s)
{
    s->wheel_x_mm = (int32_t)odom.wheel_x_mm;
    s->wheel_y_mm = (int32_t)odom.wheel_y_mm;
    s->wheel_yaw_mdeg = (int32_t)(odom.wheel_yaw_deg * 1000.0f);
    s->odom_flags = odom.flags;
    s->odom_corr_mm_x10 = (int16_t)lroundf(odom.last_corr_mm * 10.0f);
    s->odom_dbg_wheel0_mm = odom_dbg_wheel_mm[0];
    s->odom_dbg_wheel1_mm = odom_dbg_wheel_mm[1];
    s->odom_dbg_wheel2_mm = odom_dbg_wheel_mm[2];
    s->odom_dbg_wheel3_mm = odom_dbg_wheel_mm[3];
    s->odom_dbg_vx_mm = odom_dbg_vx_mm;
    s->odom_dbg_vy_mm = odom_dbg_vy_mm;
    s->odom_dbg_dyaw_cdeg = odom_dbg_dyaw_cdeg;
}
