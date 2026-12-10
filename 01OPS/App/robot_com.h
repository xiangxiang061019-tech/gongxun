#ifndef _ROBOT_COM_H
#define _ROBOT_COM_H
#include "ops9_control.h"

#define ROBOT_TX_DATA_LEN 14U /* Legacy binary frame size. */
#define ROBOT_TX_BUFFER_LEN 192U /* Pose <=65 bytes; control/status replies. */
#define ROBOT_RX_DATA_LEN 2U
#define ROBOT_CMD_HEADER 0xC5U
#define ROBOT_CMD_START 0x01U
#define ROBOT_CMD_STOP 0x02U
#define ROBOT_CMD_STATUS 0x03U
#define ROBOT_CMD_IMU_CAL 0x04U
#define ROBOT_CMD_IMU_CAL_CANCEL 0x05U

typedef struct
{
    uint8_t header;
    float x;
    float y;
    float z;
    uint8_t check_sum;
} Robot_TX_data_t;
typedef struct
{
    uint8_t header;
    uint8_t data;
} Robot_RX_data_t;
typedef struct
{
    const control_para_t *robot_com_control_point;
    Robot_TX_data_t Robot_TX_data;
    volatile Robot_RX_data_t Robot_RX_data;
    volatile uint32_t last_command_tick;
    volatile uint32_t rx_error_count;
    volatile uint32_t rx_overflow_count;
    uint32_t tx_drop_count;
    uint32_t tx_format_error_count;
    uint32_t tx_sample_count;
    uint32_t tx_completed_count;
    uint32_t tx_pose_completed_count;
    uint32_t tx_cancel_count;
    uint32_t tx_control_drop_count;
    uint32_t tx_busy_count;
    volatile uint32_t tx_error_count;
    uint32_t tx_timeout_count;
    uint8_t tx_queue_depth;
    uint8_t tx_queue_peak;
} robot_com_para_t;

void Robot_com_init(void);
void Robot_com_set_streaming(uint8_t enabled);
void Robot_com_tx_complete_callback(void);
void Robot_com_reply(const char *message);
void Robot_com_report_status(const char *state);
void Robot_com_call_back(void);
void Robot_com_check_task(void);
/* Returns 1 when a pose was enqueued in an available reporting slot. */
uint8_t Robot_com_send_data(void);
void Robot_com_send_imu_diagnostic(void);
void Robot_com_uart_error_recover(void);
uint8_t Robot_com_take_command(uint8_t *command);
uint8_t get_ops_cmd_data(void);
const robot_com_para_t *get_robot_com_para_point(void);
#endif
