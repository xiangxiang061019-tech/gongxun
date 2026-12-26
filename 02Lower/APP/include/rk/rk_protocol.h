#ifndef RK_PROTOCOL_H
#define RK_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

/* ==================== RK 私有协议（与 RK3588S 上位机约定） ====================
 * 帧结构（多字节字段一律小端）：
 *   偏移    0     1     2      3      4..5     6..7     8..       末尾2字节
 *   内容   0xA5  0x5A  ver    type   seq(L)   len(L)  payload(L)  crc16(L)
 * 说明：
 *   - ver  : 协议版本，收帧时必须等于 RK_PROTOCOL_VERSION，否则判坏帧
 *   - type : 消息类型，下行速度指令=0x01，上行底盘状态=0x81
 *   - seq  : 帧序号，用于去重（相同丢弃）与丢帧统计
 *   - len  : payload 字节数，超过 MAX_PAYLOAD 判错
 *   - crc16: 校验范围 = byte2(ver) 到 payload 最后一字节
 * ========================================================================== */

#define RK_PROTOCOL_SOF_0              0xA5U  /* 帧头第 1 字节 */
#define RK_PROTOCOL_SOF_1              0x5AU  /* 帧头第 2 字节 */
#define RK_PROTOCOL_VERSION            0x01U  /* 协议版本 */
#define RK_PROTOCOL_HEADER_SIZE           8U  /* 帧头长度：SOF(2)+ver+type+seq(2)+len(2) */
#define RK_PROTOCOL_CRC_SIZE              2U  /* 帧尾 CRC16 长度 */
#define RK_PROTOCOL_MAX_PAYLOAD           96U  /* 单帧 payload 上限（0x81 固定 49B，0x03 转发 OPS 行最长 94B） */
#define RK_PROTOCOL_MAX_FRAME_SIZE \
    (RK_PROTOCOL_HEADER_SIZE + RK_PROTOCOL_MAX_PAYLOAD + RK_PROTOCOL_CRC_SIZE)

#define RK_MSG_CMD_VELOCITY            0x01U  /* (下行) 速度指令帧 */
#define RK_MSG_OPS_TEXT                0x03U  /* (上行) OPS 定位板原始 ASCII 一行（不含 CR/LF） */
#define RK_MSG_OPS_CMD                 0x04U  /* (下行) 透传给 OPS 的 ASCII 命令（不含 CR/LF） */
#define RK_MSG_ARM_MULTI               0x06U  /* (下行) 机械臂多轴同步动作命令 */
#define RK_MSG_ARM_CMD                 0x05U  /* (下行) 机械臂动作命令 */
#define RK_MSG_SERVICE_RESET           0x07U  /* (下行) 安全停机后复位电机与 OPS 会话，payload=5A A5 */
#define RK_MSG_NAV_STATUS              0x8BU  /* route session, map pose, status; 26 bytes */
#define RK_MSG_CHASSIS_STATUS          0x81U  /* (上行) 底盘状态帧 */
#define RK_MSG_ARM_STATUS              0x86U  /* (上行) 机械臂状态帧 */
#define RK_MSG_DIAG_STATUS              0x88U  /* (上行) 诊断帧：栈/堆/队列/总线延迟 */
#define RK_MSG_GRIPPER_STATUS          0x87U  /* (上行) 夹爪(总线舵机)状态帧 */  /* (上行) 机械臂状态帧 */
#define RK_MSG_GRIPPER_CAL_STATUS      0x89U  /* (上行) 夹爪三点校准状态帧 */

/* OPS 透传净荷上限：OPS_LINE_SIZE(192) 远大于单帧容量，转发时整行截断到 94B；
 * 上位机只需展示/记录，截断不影响定位数据本身的解析（X/Y/A 在前部）。 */
#define RK_OPS_TEXT_MAX                  94U
#define RK_OPS_CMD_MAX                   32U

#define RK_CMD_VELOCITY_PAYLOAD_SIZE     16U  /* 速度指令 payload 固定 16 字节 */
#define RK_STATUS_PAYLOAD_SIZE            95U  /* +[87]路线状态 [88]当前点 [89]总点数 [90]错误码 [91..92]路线号 [93..94]导航goal_id低16位 */  /* +[49..52]yaw [53..54]目标航向 [55..56]航向误差(0.01°) */
#define RK_ARM_OP_GRIPPER_ZERO          14U  /* 0x05 夹爪：把当前位置记为 0° */
#define RK_ARM_OP_GRIPPER_BAUD          11U  /* 0x05 快速切舵机波特率：[4..7]=baud */
#define RK_ARM_OP_GRIPPER_SET           10U  /* 0x05 设置舵机 ID/波特率：[4]=id [5..8]=baud */
#define RK_ARM_OP_GRIPPER                 9U  /* 0x05 夹爪：payload[4..7]=位置0~4095 [8..9]=速度 */
#define RK_ARM_OP_GRIPPER_APPLY          20U  /* [1]=点(0夹紧/1中位/2打开) [8..9]=速度 */
#define RK_ARM_OP_GRIPPER_CAL_ENTER      21U
#define RK_ARM_OP_GRIPPER_CAL_EXIT       22U
#define RK_ARM_OP_GRIPPER_CAL_CAPTURE    23U  /* [1]=点(0夹紧/1中位/2打开) */
#define RK_ARM_OP_GRIPPER_CAL_SET_POINTS 24U  /* [1]=mask [4..5]夹紧 [6..7]中位 [8..9]打开 */
#define RK_ARM_OP_GRIPPER_CAL_CLEAR      25U
#define RK_ARM_OP_GRIPPER_TORQUE         26U  /* [1]=0释放力矩/1保持力矩 */
#define RK_ARM_OP_TRAY_SERVO             28U  /* [1]=舵机ID(0用默认SERVO_TRAY_ID) [4..7]=位置0~4095 [8..9]=速度 */
#define RK_ARM_MULTI_PAYLOAD_SIZE         34U  /* 4 + 3*10（最多 3 轴） */
#define RK_ARM_MULTI_ENTRY_SIZE           10U
#define RK_ARM_CMD_PAYLOAD_SIZE           16U  /* 臂动作命令 payload */
#define RK_DIAG_STATUS_PAYLOAD_SIZE      64U  /* [56..63] motor fault/status diagnostics */
#define RK_GRIPPER_STATUS_PAYLOAD_SIZE    40U  /* +[36..37]相对角度(0.1°) [38..39]零点 raw */  /* +速度/负载/电压/温度/电流/错误/移动 */  /* pos/err/flags/age/tx/rx/baud/raw */
#define RK_GRIPPER_CAL_STATUS_PAYLOAD_SIZE 16U
#define RK_ARM_STATUS_PAYLOAD_SIZE        36U  /* +[28..29] mm/rev*100 */  /* 臂状态 payload */

#define RK_CMD_FLAG_ENABLE             0x01U  /* 指令 flags bit0：允许底盘运动 */
#define RK_CMD_FLAG_EMERGENCY_STOP     0x02U

/* 底盘状态 flags 位（回报给上位机，供显示/联锁判断） */
#define RK_STATUS_FLAG_LINK_ALIVE      0x0001U  /* 150ms 内收到过有效指令 */
#define RK_STATUS_FLAG_ENABLED         0x0002U  /* 上位机使能位为 1 */
#define RK_STATUS_FLAG_EMERGENCY_STOP  0x0004U  /* 收到急停指令 */
#define RK_STATUS_FLAG_SAFE_STOPPED    0x0008U  /* 已执行安全停机 */
#define RK_STATUS_FLAG_MOTOR_READY     0x0010U  /* 电机初始化成功 */
#define RK_STATUS_FLAG_OPS_VALID       0x0020U
#define RK_STATUS_FLAG_NAV_ACTIVE      0x0040U
#define RK_STATUS_FLAG_NAV_ARRIVED     0x0080U
#define RK_STATUS_FLAG_NAV_FAULT       0x0100U

/* CRC16：多项式 0x1021、初值 0xFFFF（CRC-16/CCITT-FALSE，不反转、无末尾异或） */
uint16_t rk_protocol_crc16(const uint8_t *data, size_t length);
uint16_t rk_protocol_crc16_update(uint16_t crc, const uint8_t *data, size_t length);

/* 以下读写函数均按“小端”解释/输出多字节字段 */
uint16_t rk_protocol_read_u16(const uint8_t *data);
int16_t rk_protocol_read_i16(const uint8_t *data);
uint32_t rk_protocol_read_u32(const uint8_t *data);
int32_t rk_protocol_read_i32(const uint8_t *data);
void rk_protocol_write_u16(uint8_t *data, uint16_t value);
void rk_protocol_write_i16(uint8_t *data, int16_t value);
void rk_protocol_write_u32(uint8_t *data, uint32_t value);
void rk_protocol_write_i32(uint8_t *data, int32_t value);

#endif /* RK_PROTOCOL_H */
