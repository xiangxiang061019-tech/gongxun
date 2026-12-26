#include "ops/ops_link.h"
#include "system/uart_abort.h"
#include "config/config_app.h"
#include "usart.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#ifndef OPS_DMA_BUFFER_SIZE
#define OPS_DMA_BUFFER_SIZE 256U
#endif
#ifndef OPS_RX_RING_SIZE
#define OPS_RX_RING_SIZE 1024U
#endif
#ifndef OPS_LINE_SIZE
#define OPS_LINE_SIZE 192U
#endif
#ifndef OPS_POSE_TIMEOUT_MS
#define OPS_POSE_TIMEOUT_MS 200U
#endif
#ifndef OPS_STATUS_TIMEOUT_MS
#define OPS_STATUS_TIMEOUT_MS 300U
#endif
#ifndef OPS_STATUS_PERIOD_MS
#define OPS_STATUS_PERIOD_MS 100U
#endif
#ifndef OPS_GYRO_TIMEOUT_MS
#define OPS_GYRO_TIMEOUT_MS 300U
#endif
#ifndef OPS_TX_TIMEOUT_MS
#define OPS_TX_TIMEOUT_MS 100U
#endif
#ifndef OPS_COORD_LIMIT_MM
#define OPS_COORD_LIMIT_MM 1000000.0f
#endif
#ifndef OPS_COORD_USE_DISPLAY
#define OPS_COORD_USE_DISPLAY 0U
#endif
#ifndef OPS_BOOT_RETRY_MS
#define OPS_BOOT_RETRY_MS 1000U
#endif
#ifndef OPS_BOOT_TIMEOUT_MS
#define OPS_BOOT_TIMEOUT_MS 15000U
#endif
/* The OPS formatter bounds continuous yaw to signed fixed-point int32 / 10. */
#define OPS_YAW_LIMIT_DEG 214748364.7
#if OPS_DMA_BUFFER_SIZE < 2 || OPS_DMA_BUFFER_SIZE > 65535
#error Invalid OPS_DMA_BUFFER_SIZE
#endif
#if OPS_RX_RING_SIZE < 2 || OPS_RX_RING_SIZE > 65535
#error Invalid OPS_RX_RING_SIZE
#endif
#if OPS_LINE_SIZE < 80 || OPS_LINE_SIZE > 65535
#error Invalid OPS_LINE_SIZE
#endif

/* ---- OPS 原文 <-> 上位机 透传队列 ----
 * 上位机不再直连 OPS 串口：OPS 任务把收到的一整行交给 RK 发送任务经 UART4 发出，
 * PC 下发的 0x04 帧正文在这里排队，由 service_tx 空闲时补 \r\n 后发给 OPS。 */
#ifndef OPS_FWD_DEPTH
#define OPS_FWD_DEPTH 12U
#endif
#ifndef OPS_FWD_SIZE
#define OPS_FWD_SIZE 96U
#endif
#ifndef OPS_CMD_DEPTH
#define OPS_CMD_DEPTH 4U
#endif
#ifndef OPS_CMD_SIZE
#define OPS_CMD_SIZE 32U
#endif

enum { BOOT_STOP, BOOT_START, BOOT_WAIT, BOOT_DONE, BOOT_FAILED, BOOT_POSE_FAULT };
enum { TX_NONE, TX_STOP, TX_START, TX_STATUS, TX_USER };
enum { REMOTE_UNKNOWN, REMOTE_RUNNING, REMOTE_WAIT, REMOTE_CALIBRATING, REMOTE_ERROR };

static uint8_t dma_buffer[OPS_DMA_BUFFER_SIZE];
static uint8_t rx_ring[OPS_RX_RING_SIZE];
/* Receipt timestamps prevent old queued bytes becoming fresh after starvation. */
static uint32_t rx_time[OPS_RX_RING_SIZE];
static volatile uint16_t rx_head, rx_tail, dma_position;
static volatile uint8_t rx_recover_pending, fault_pending;
static volatile uint32_t rx_overflows, uart_errors;
static char line[OPS_LINE_SIZE];
static uint16_t line_used;
static uint8_t line_discard;
static ops_pose_t latest;
static uint8_t have_pose, have_sequence, have_status, status_good;
static uint32_t last_status_ms;
static uint8_t remote_state, boot_phase, start_sent;
static uint32_t boot_started_ms, status_attempt_ms;
static uint32_t boot_retry_ms;
static volatile uint8_t reset_request;
static volatile float ops_pos_scale = 1.0f;  /* OPS 距离比例（实测标定：真实/OPS），运行时可调 */   /* 握手失败后的重试时刻（自动恢复用） */
static uint32_t recover_attempt_ms;
static uint8_t recover_attempted;
static uart_abort_t ops_rx_abort, ops_tx_abort;
static uint8_t tx_buffer[48];
static volatile uint8_t tx_active, tx_done, tx_recover_pending;
static uint8_t tx_kind, tx_waiting;
static uint32_t tx_started_ms;

/* 待发给上位机的 OPS 原文行（已去掉 \r\n） */
static char fwd_queue[OPS_FWD_DEPTH][OPS_FWD_SIZE];
static volatile uint8_t fwd_head, fwd_tail;
/* 待发给 OPS 的透传命令（正文，不含换行） */
static char cmd_queue[OPS_CMD_DEPTH][OPS_CMD_SIZE];
static uint8_t cmd_length[OPS_CMD_DEPTH];
static uint32_t cmd_generation[OPS_CMD_DEPTH];
static volatile uint8_t cmd_head, cmd_tail;

static uint16_t ring_next(uint16_t p)
{
    return (uint16_t)((p + 1U) % OPS_RX_RING_SIZE);
}

static void request_fault(uint8_t receive_fault)
{
    fault_pending = 1U;
    if (receive_fault != 0U) rx_recover_pending = 1U;
}

/* Caller owns the parser and keeps this small shared snapshot update atomic. */
static void reset_session(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    latest.generation++;
    latest.valid = latest.ready = 0U;
    latest.yaw_rate_valid = 0U;
    have_pose = have_sequence = have_status = status_good = 0U;
    __set_PRIMASK(irq);
}

static void process_fault(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    if (fault_pending != 0U)
    {
        reset_session();
        if (boot_phase == BOOT_POSE_FAULT) start_sent = 0U;
        else boot_phase = BOOT_FAILED;
        remote_state = REMOTE_UNKNOWN;
        line_used = line_discard = 0U;
        fault_pending = 0U;
    }
    __set_PRIMASK(irq);
}

static uint8_t take_literal(const char **p, const char *s)
{
    size_t n = strlen(s);
    if (strncmp(*p, s, n) != 0) return 0U;
    *p += n;
    return 1U;
}

static uint8_t parse_u32(const char **p, uint32_t *out)
{
    uint32_t value = 0U;
    if (**p < '0' || **p > '9') return 0U;
    while (**p >= '0' && **p <= '9')
    {
        uint32_t digit = (uint32_t)(*(*p)++ - '0');
        if (value > (UINT32_MAX - digit) / 10U) return 0U;
        value = value * 10U + digit;
    }
    *out = value;
    return 1U;
}

static uint8_t parse_number(const char **p, double limit, float *out)
{
    uint32_t integer;
    uint8_t negative = 0U, decimals = 0U;
    double value, fraction = 0.0, divisor = 1.0;
    if (**p == '-') { negative = 1U; (*p)++; }
    if (parse_u32(p, &integer) == 0U || *(*p)++ != '.') return 0U;
    while (**p >= '0' && **p <= '9')
    {
        if (++decimals > 3U) return 0U;
        fraction = fraction * 10.0 + (double)(*(*p)++ - '0');
        divisor *= 10.0;
    }
    if (decimals != 1U && decimals != 3U) return 0U;
    value = (double)integer + fraction / divisor;
    if (value > limit) return 0U;
    if (negative != 0U) value = -value;
    *out = (float)value;
    return isfinite(*out) ? 1U : 0U;
}

static uint8_t crc8(const char *bytes, size_t n)
{
    uint8_t crc = 0xFFU;
    size_t i;
    uint8_t b;
    for (i = 0U; i < n; ++i)
    {
        crc ^= (uint8_t)bytes[i];
        for (b = 0U; b < 8U; ++b)
            crc = (uint8_t)((crc >> 1U) ^ ((crc & 1U) != 0U ? 0x8CU : 0U));
    }
    return crc;
}

static void parse_pose(uint32_t received_ms)
{
    const char *p = line, *checksum;
    float x, y, yaw;
    float scaled_x, scaled_y;
    uint32_t sequence, check, delta;
    uint32_t irq;
    if (boot_phase == BOOT_POSE_FAULT) return;
    if (take_literal(&p, "X=") == 0U || parse_number(&p, OPS_COORD_LIMIT_MM, &x) == 0U ||
        take_literal(&p, ",Y=") == 0U || parse_number(&p, OPS_COORD_LIMIT_MM, &y) == 0U ||
        take_literal(&p, ",A=") == 0U || parse_number(&p, OPS_YAW_LIMIT_DEG, &yaw) == 0U ||
        take_literal(&p, ",N=") == 0U || parse_u32(&p, &sequence) == 0U) return;
    checksum = p;
    if (take_literal(&p, ",C=") == 0U || strlen(p) != 3U ||
        parse_u32(&p, &check) == 0U || *p != '\0' || check > 255U ||
        crc8(line, (size_t)(checksum - line)) != (uint8_t)check) return;
    if (have_sequence != 0U)
    {
        delta = sequence - latest.sequence;
        if (delta == 0U) return; /* Duplicates do not refresh pose time. */
        if (delta >= 0x80000000U)
        {
            reset_session(); /* OPS restart/old frame: cancel any previous target. */
            remote_state = REMOTE_UNKNOWN;
            return;
        }
    }
    /* A fresh packet cannot hide a timeout between two controller ticks. */
    if (have_pose != 0U && (uint32_t)(received_ms - latest.last_pose_ms) > OPS_POSE_TIMEOUT_MS)
        reset_session();
    irq = __get_PRIMASK();
    __disable_irq();
    /* 距离比例：把 OPS 读数换算成真实 mm */
    scaled_x = x * ops_pos_scale;
    scaled_y = y * ops_pos_scale;
    latest.raw_x_mm = x;
    latest.raw_y_mm = y;
#if OPS_COORD_USE_DISPLAY
    latest.x_mm = scaled_y;
    latest.y_mm = scaled_x;
#else
    latest.x_mm = scaled_x;
    latest.y_mm = scaled_y;
#endif
    latest.yaw_deg = yaw;
    latest.sequence = sequence;
    latest.last_pose_ms = received_ms;
    have_pose = have_sequence = 1U;
    __set_PRIMASK(irq);
}

static void parse_imu(uint32_t received_ms)
{
    const char *p = line, *checksum, *next;
    float yaw_rate;
    uint32_t sequence, check;
    uint32_t irq;
    if (take_literal(&p, "IMU,GZ=") == 0U ||
        parse_number(&p, 5000.0, &yaw_rate) == 0U) return;
    next = strstr(p, ",N=");
    if (next == NULL) return;
    p = next;
    if (take_literal(&p, ",N=") == 0U || parse_u32(&p, &sequence) == 0U) return;
    checksum = p;
    if (take_literal(&p, ",C=") == 0U || strlen(p) != 3U ||
        parse_u32(&p, &check) == 0U || *p != '\0' || check > 255U ||
        crc8(line, (size_t)(checksum - line)) != (uint8_t)check) return;
    irq = __get_PRIMASK();
    __disable_irq();
    latest.yaw_rate_dps = yaw_rate;
    latest.yaw_rate_ms = received_ms;
    latest.yaw_rate_valid = 1U;
    __set_PRIMASK(irq);
}

static uint8_t parse_status(uint32_t received_ms)
{
    const char *p = line;
    uint32_t imu = 0U, value, irq;
    uint8_t state, imu_seen = 0U, discontinuity = 0U;
    if (take_literal(&p, "STATE=") == 0U) return 0U;
    if (take_literal(&p, "RUNNING") != 0U) state = REMOTE_RUNNING;
    else if (take_literal(&p, "WAIT") != 0U) state = REMOTE_WAIT;
    else if (take_literal(&p, "CALIBRATING") != 0U) state = REMOTE_CALIBRATING;
    else if (take_literal(&p, "ERROR") != 0U) state = REMOTE_ERROR;
    else return 0U;
    while (*p != '\0')
    {
        const char *key;
        size_t length;
        if (*p++ != ',') return 0U;
        key = p;
        while ((*p >= 'A' && *p <= 'Z') || *p == '_') p++;
        length = (size_t)(p - key);
        if (length == 0U || *p++ != '=' || parse_u32(&p, &value) == 0U) return 0U;
        if (length == 3U && strncmp(key, "IMU", 3U) == 0)
        {
            if (imu_seen != 0U || value > 1U) return 0U;
            imu = value;
            imu_seen = 1U;
        }
        /* A second STATE or a malformed/trailing field is never accepted. */
        else if (length == 5U && strncmp(key, "STATE", 5U) == 0) return 0U;
    }
    if (imu_seen == 0U) return 0U;
    irq = __get_PRIMASK();
    __disable_irq();
    if ((have_status != 0U && (uint32_t)(received_ms - last_status_ms) > OPS_STATUS_TIMEOUT_MS) ||
        (status_good != 0U && state == REMOTE_RUNNING && imu == 0U))
    {
        reset_session();
        discontinuity = 1U;
    }
    if (state != REMOTE_RUNNING)
    {
        if (discontinuity == 0U &&
            (remote_state != state || latest.ready != 0U || have_pose != 0U)) reset_session();
        remote_state = state;
        if (state == REMOTE_ERROR &&
            (boot_phase == BOOT_DONE || boot_phase == BOOT_FAILED))
        {
            /* The OPS integration history is gone; another START would move the origin. */
            boot_phase = BOOT_POSE_FAULT;
            start_sent = 0U;
        }
        else if (boot_phase == BOOT_DONE) boot_phase = BOOT_FAILED;
    }
    else
    {
        remote_state = state;
        /* A leftover STATUS must not bypass the initial STOP/START sequence. */
        if (start_sent != 0U && boot_phase != BOOT_POSE_FAULT)
        {
            latest.ready = 1U; /* RUNNING STATUS also recovers a lost READY reply. */
            boot_phase = BOOT_DONE;
        }
    }
    last_status_ms = received_ms;
    have_status = 1U;
    status_good = (uint8_t)(latest.ready != 0U && state == REMOTE_RUNNING && imu == 1U);
    __set_PRIMASK(irq);
    return 1U;
}

static void process_line(uint32_t received_ms)
{
    uint32_t irq;
    if (strncmp(line, "X=", 2U) == 0) parse_pose(received_ms);
    else if (strncmp(line, "IMU,GZ=", 7U) == 0) parse_imu(received_ms);
    else if (strncmp(line, "STATE=", 6U) == 0) (void)parse_status(received_ms);
    else if (strcmp(line, "OK,READY") == 0)
    {
        if (start_sent == 0U || (boot_phase == BOOT_POSE_FAULT &&
            (int32_t)(received_ms - boot_started_ms) <= 0)) return;
        irq = __get_PRIMASK();
        __disable_irq();
        reset_session();
        latest.ready = 1U;
        remote_state = REMOTE_UNKNOWN;
        boot_phase = BOOT_DONE;
        __set_PRIMASK(irq);
    }
    else if (strcmp(line, "OK,STOP") == 0)
    {
        irq = __get_PRIMASK();
        __disable_irq();
        if (latest.ready != 0U || have_pose != 0U) reset_session();
        if (boot_phase == BOOT_POSE_FAULT) start_sent = 0U;
        remote_state = REMOTE_WAIT;
        __set_PRIMASK(irq);
    }
    else if (strncmp(line, "ERR,IMU_ZERO_", 13U) == 0 ||
             strcmp(line, "ERR,IMUCAL_ACTIVE") == 0)
    {
        irq = __get_PRIMASK();
        __disable_irq();
        if (remote_state != REMOTE_ERROR) reset_session();
        remote_state = REMOTE_ERROR;
        if (boot_phase == BOOT_POSE_FAULT) start_sent = 0U;
        else boot_phase = BOOT_FAILED;
        __set_PRIMASK(irq);
    }
    /* IMU diagnostic and ordinary command replies never refresh health. */
}

/* Forward OPS text in arrival order, including consecutive pose sequences. */
static void forward_line(void)
{
    uint32_t irq;
    size_t length;
    uint8_t next;
    if (line_used == 0U) return;
    irq = __get_PRIMASK();
    __disable_irq();
    next = (uint8_t)((fwd_head + 1U) % OPS_FWD_DEPTH);
    if (next != fwd_tail)
    {
        length = strlen(line);
        if (length > OPS_FWD_SIZE - 1U) length = OPS_FWD_SIZE - 1U;
        memcpy(fwd_queue[fwd_head], line, length);
        fwd_queue[fwd_head][length] = '\0';
        fwd_head = next;
    }
    __set_PRIMASK(irq);
}

static void feed_byte(uint8_t byte, uint32_t received_ms)
{
    if (byte == '\n')
    {
        if (line_discard == 0U && line_used != 0U && line[line_used - 1U] == '\r')
        {
            line[--line_used] = '\0';
            process_line(received_ms);
            forward_line();
        }
        line_used = line_discard = 0U;
    }
    else if (line_discard == 0U)
    {
        if ((byte < 32U && byte != '\r') || byte > 126U || line_used >= OPS_LINE_SIZE - 1U)
        {
            line_used = 0U;
            line_discard = 1U;
        }
        else line[line_used++] = (char)byte;
    }
}

static void recover_rx(uint32_t now)
{
    uint32_t irq;
    HAL_StatusTypeDef result;
    if (rx_recover_pending == 0U) return;
    if (!ops_rx_abort.pending) {
        if (recover_attempted != 0U &&
            (uint32_t)(now - recover_attempt_ms) < OPS_BOOT_RETRY_MS) return;
        recover_attempted = 1U;
        recover_attempt_ms = now;
    }
    if (uart_abort_step(&ops_rx_abort, &huart2, HAL_UART_AbortReceive_IT,
                        now, OPS_TX_TIMEOUT_MS) != HAL_OK) return;
    irq = __get_PRIMASK();
    __disable_irq();
    rx_head = rx_tail = dma_position = 0U;
    line_used = line_discard = 0U;
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    result = HAL_UARTEx_ReceiveToIdle_DMA(&huart2, dma_buffer, OPS_DMA_BUFFER_SIZE);
    if (result == HAL_OK)
    {
        rx_recover_pending = 0U;
        recover_attempted = 0U;
    }
    __set_PRIMASK(irq);
}

static uint8_t is_start_command(const char *text, uint16_t length)
{
    static const char start[] = "START";
    if (length != sizeof(start) - 1U) return 0U;
    for (uint16_t i = 0U; i < length; ++i)
    {
        char c = text[i];
        if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
        if (c != start[i]) return 0U;
    }
    return 1U;
}

static void service_tx(uint32_t now)
{
    HAL_StatusTypeDef result;
    const char *command;
    uint8_t kind;
    uint16_t length;
    uint8_t from_queue = 0U;
    uint8_t recover_start = 0U;
    if (tx_recover_pending != 0U)
    {
        if (uart_abort_step(&ops_tx_abort, &huart2, HAL_UART_AbortTransmit_IT,
                            now, OPS_TX_TIMEOUT_MS) != HAL_OK) return;
        tx_active = tx_done = tx_waiting = tx_recover_pending = 0U;
        tx_kind = TX_NONE;
    }
    if (tx_active != 0U)
    {
        if (tx_done != 0U)
        {
            tx_active = tx_done = 0U;
            if (tx_kind == TX_STOP && boot_phase == BOOT_STOP) boot_phase = BOOT_START;
            else if (tx_kind == TX_START && boot_phase == BOOT_START) boot_phase = BOOT_WAIT;
            else if (tx_kind == TX_USER) cmd_tail = (uint8_t)((cmd_tail + 1U) % OPS_CMD_DEPTH);
            tx_kind = TX_NONE;
        }
        else if ((uint32_t)(now - tx_started_ms) >= OPS_TX_TIMEOUT_MS)
        {
            request_fault(0U);
            tx_recover_pending = 1U;
            return; /* Abort before the DMA-owned buffer can be reused. */
        }
        else return;
    }
    if (boot_phase == BOOT_STOP) { command = "STOP\r\n"; kind = TX_STOP; length = 6U; }
    else if (boot_phase == BOOT_START) { command = "START\r\n"; kind = TX_START; length = 7U; }
    else if (cmd_tail != cmd_head)
    {
        /* PC 透传命令优先于周期 STATUS；正文存队列，换行在这里补。 */
        length = cmd_length[cmd_tail];
        if (boot_phase == BOOT_POSE_FAULT && is_start_command(cmd_queue[cmd_tail], length))
        {
            if (cmd_generation[cmd_tail] != latest.generation)
            {
                cmd_tail = (uint8_t)((cmd_tail + 1U) % OPS_CMD_DEPTH);
                tx_waiting = 0U;
                return;
            }
            recover_start = 1U;
        }
        memcpy(tx_buffer, cmd_queue[cmd_tail], length);
        tx_buffer[length++] = '\r';
        tx_buffer[length++] = '\n';
        command = NULL;
        kind = TX_USER;
        from_queue = 1U;
    }
    else
    {
        if (tx_waiting == 0U && (uint32_t)(now - status_attempt_ms) < OPS_STATUS_PERIOD_MS) return;
        command = "STATUS\r\n";
        kind = TX_STATUS;
        length = 8U;
    }
    if (tx_waiting == 0U)
    {
        tx_waiting = 1U;
        tx_started_ms = now;
        /* Even a failed STATUS attempt is paced; BUSY keeps this same attempt. */
        if (kind == TX_STATUS) status_attempt_ms = now;
    }
    if (from_queue == 0U) memcpy(tx_buffer, command, length);
    tx_done = 0U;
    tx_kind = kind;
    tx_active = 1U;
    result = HAL_UART_Transmit_DMA(&huart2, tx_buffer, length);
    if (result == HAL_OK)
    {
        tx_waiting = 0U;
        tx_started_ms = now;
        if (kind == TX_START || recover_start) start_sent = 1U;
        if (recover_start) boot_started_ms = now;
    }
    else
    {
        tx_active = 0U;
        if (result != HAL_BUSY || (uint32_t)(now - tx_started_ms) >= OPS_TX_TIMEOUT_MS)
        {
            request_fault(0U);
            tx_recover_pending = 1U;
        }
    }
}

void ops_link_init(void)
{
    uint32_t irq = __get_PRIMASK();
    uint32_t now = HAL_GetTick();
    __disable_irq();
    memset(&latest, 0, sizeof(latest));
    latest.generation = 1U;
    rx_head = rx_tail = dma_position = 0U;
    rx_recover_pending = fault_pending = 0U;
    rx_overflows = uart_errors = 0U;
    line_used = line_discard = 0U;
    have_pose = have_sequence = have_status = status_good = 0U;
    remote_state = REMOTE_UNKNOWN;
    boot_phase = BOOT_STOP;
    start_sent = 0U;
    boot_started_ms = status_attempt_ms = now;
    recover_attempted = 0U;
    ops_rx_abort = ops_tx_abort = (uart_abort_t){0};
    reset_request = 0U;
    tx_active = tx_done = tx_recover_pending = tx_waiting = 0U;
    tx_kind = TX_NONE;
    fwd_head = fwd_tail = 0U;
    cmd_head = cmd_tail = 0U;
    memset(cmd_length, 0, sizeof(cmd_length));
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, dma_buffer, OPS_DMA_BUFFER_SIZE) != HAL_OK)
        request_fault(1U);
    __set_PRIMASK(irq);
}

void ops_link_rx_event(uint16_t size)
{
    uint16_t position;
    uint32_t now = HAL_GetTick();
    if (rx_recover_pending != 0U) return;
    if (size > OPS_DMA_BUFFER_SIZE) { request_fault(1U); return; }
    if (size == 0U || size == dma_position) return;
    position = dma_position;
    while (position != size)
    {
        uint16_t next;
        if (position == OPS_DMA_BUFFER_SIZE) position = 0U;
        next = ring_next(rx_head);
        if (next == rx_tail)
        {
            rx_overflows++;
            request_fault(1U);
            return;
        }
        rx_ring[rx_head] = dma_buffer[position++];
        rx_time[rx_head] = now;
        rx_head = next;
    }
    dma_position = size;
}

void ops_link_uart_error(void)
{
    uart_errors++;
    request_fault(1U);
    if ((huart2.ErrorCode & HAL_UART_ERROR_DMA) != 0U && tx_active != 0U)
        tx_recover_pending = 1U;
}

void ops_link_tx_complete(void)
{
    if (tx_active != 0U) tx_done = 1U;
}

void ops_link_tx_aborted(void) { ops_tx_abort.completed = 1U; }
void ops_link_rx_aborted(void) { ops_rx_abort.completed = 1U; }

void ops_link_poll(void)
{
    uint32_t now = HAL_GetTick();
    if (reset_request != 0U)
    {
        reset_request = 0U;
        reset_session();
        boot_phase = BOOT_STOP;
        start_sent = 0U;
        boot_started_ms = status_attempt_ms = now;
        boot_retry_ms = now;
        remote_state = REMOTE_UNKNOWN;
        line_used = line_discard = 0U;
        fwd_head = fwd_tail = 0U;
        cmd_head = cmd_tail = 0U;
        tx_waiting = 0U;
        recover_attempted = 0U;
    }
    process_fault();
    recover_rx(now);
    while (rx_recover_pending == 0U)
    {
        uint8_t byte;
        uint32_t time, irq = __get_PRIMASK();
        __disable_irq();
        if (rx_tail == rx_head || fault_pending != 0U)
        {
            __set_PRIMASK(irq);
            break;
        }
        byte = rx_ring[rx_tail];
        time = rx_time[rx_tail];
        rx_tail = ring_next(rx_tail);
        __set_PRIMASK(irq);
        feed_byte(byte, time);
    }
    process_fault();
    if ((boot_phase == BOOT_STOP || boot_phase == BOOT_START || boot_phase == BOOT_WAIT) &&
        (uint32_t)(now - boot_started_ms) >= OPS_BOOT_TIMEOUT_MS)
    {
        reset_session();
        boot_phase = BOOT_FAILED;
        remote_state = REMOTE_ERROR;
        boot_retry_ms = now;
    }
    /* OPS handshake retry：模块晚上电/重启后自动重新握手，不再永久失效 */
    if (boot_phase == BOOT_FAILED &&
        (uint32_t)(now - boot_retry_ms) >= OPS_BOOT_RETRY_MS * 2U)
    {
        reset_session();
        boot_phase = BOOT_STOP;
        boot_started_ms = now;
        boot_retry_ms = now;
        start_sent = 0U;
        remote_state = REMOTE_UNKNOWN;
    }
    service_tx(now);
    process_fault();
}

void ops_link_request_reset(void)
{
    reset_request = 1U;
}

void ops_link_set_position_scale(float scale)
{
    if (scale < 0.5f) scale = 0.5f;
    if (scale > 2.0f) scale = 2.0f;
    ops_pos_scale = scale;
}

void ops_link_get_pose(ops_pose_t *pose, uint32_t now)
{
    uint32_t irq;
    if (pose == NULL) return;
    irq = __get_PRIMASK();
    __disable_irq();
    /* A higher-priority poll may have accepted data after the caller sampled
     * its tick. Sample inside the same critical section as the snapshot. */
    now = HAL_GetTick();
    *pose = latest;
    if (rx_recover_pending != 0U || fault_pending != 0U || tx_recover_pending != 0U)
        pose->ready = 0U;
    pose->valid = (uint8_t)(pose->ready != 0U && have_pose != 0U && status_good != 0U &&
        (uint32_t)(now - pose->last_pose_ms) <= OPS_POSE_TIMEOUT_MS &&
        (uint32_t)(now - last_status_ms) <= OPS_STATUS_TIMEOUT_MS);
    pose->yaw_rate_valid = (uint8_t)(pose->yaw_rate_valid != 0U &&
        (uint32_t)(now - pose->yaw_rate_ms) <= OPS_GYRO_TIMEOUT_MS);
    __set_PRIMASK(irq);
}

uint8_t ops_link_take_line(char *out, uint8_t capacity)
{
    uint32_t irq;
    uint8_t got = 0U;
    size_t length;
    if (out == NULL || capacity < 2U) return 0U;
    irq = __get_PRIMASK();
    __disable_irq();
    if (fwd_tail != fwd_head)
    {
        length = strlen(fwd_queue[fwd_tail]);
        if (length > (size_t)(capacity - 1U)) length = (size_t)(capacity - 1U);
        memcpy(out, fwd_queue[fwd_tail], length);
        out[length] = '\0';
        fwd_tail = (uint8_t)((fwd_tail + 1U) % OPS_FWD_DEPTH);
        got = 1U;
    }
    __set_PRIMASK(irq);
    return got;
}

uint8_t ops_link_queue_command(const char *text, uint8_t length)
{
    uint32_t irq;
    uint8_t next;
    uint8_t i;
    if (text == NULL || length == 0U || length > (uint8_t)(OPS_CMD_SIZE - 2U)) return 0U;
    /* OPS 只接受 ASCII 正文，非可打印字节直接拒收，避免把总线搞脏。 */
    for (i = 0U; i < length; ++i)
    {
        if ((uint8_t)text[i] < 32U || (uint8_t)text[i] > 126U) return 0U;
    }
    irq = __get_PRIMASK();
    __disable_irq();
    next = (uint8_t)((cmd_head + 1U) % OPS_CMD_DEPTH);
    if (next == cmd_tail)
    {
        __set_PRIMASK(irq);
        return 0U;
    }
    memcpy(cmd_queue[cmd_head], text, length);
    cmd_length[cmd_head] = length;
    cmd_generation[cmd_head] = latest.generation;
    cmd_head = next;
    __set_PRIMASK(irq);
    return 1U;
}
