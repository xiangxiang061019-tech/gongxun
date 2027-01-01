#include "calibration.h"
#include "app_config.h"
#include "imu.h"
#include "ops_link.h"
#include "usart.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define CAL_MAGIC 0x33434F50UL
#define COMMIT 0xA55AU
typedef struct {
    uint32_t magic, seq_no;
    ops9_cal_t cal;
    uint16_t crc, commit;
} record_t;
_Static_assert(sizeof(record_t) == 36U && offsetof(record_t, crc) == 32U &&
               offsetof(record_t, commit) == 34U, "flash layout");
_Static_assert(FLASH_PAGE_SIZE == CAL_PAGE_SIZE && CAL_PAGE_A + CAL_PAGE_SIZE == CAL_PAGE_B &&
               CAL_PAGE_B + CAL_PAGE_SIZE == 0x08010000UL, "F103C8 page layout");
static const ops9_cal_t defaults = {
    {1.0f, 1.0f}, {OPS9_ENCODER0_ALPHA_RAD, OPS9_ENCODER1_ALPHA_RAD}, 0.0f, 0.0f
};

uint8_t Cal_valid(const ops9_cal_t *g)
{
    uint32_t bits[6], i;
    /* Reject NaNs and infinities by representation, even under fast math. */
    memcpy(bits, g, sizeof(bits));
    for (i = 0; i < 6U; ++i)
        if ((bits[i] & 0x7F800000U) == 0x7F800000U) return 0U;
    return (uint8_t)(g->scale[0] >= 0.1f && g->scale[0] <= 10.0f &&
        g->scale[1] >= 0.1f && g->scale[1] <= 10.0f &&
        fabsf(g->alpha[0]) <= 2.0f * OPS9_PI && fabsf(g->alpha[1]) <= 2.0f * OPS9_PI &&
        fabsf(g->lx) <= 10.0f && fabsf(g->ly) <= 10.0f &&
        fabsf(sinf(g->alpha[1] - g->alpha[0])) >= OPS9_POSE_DET_MIN);
}

#ifdef OPS_HOST
#define PAGE(addr) host_flash_page(addr)
static uint8_t reserved(void) { return 1U; }
#else
#define PAGE(addr) ((const uint8_t *)(uintptr_t)(addr))
static uint8_t reserved(void)
{
    extern const uint8_t limit[] __asm("Load$$LR$$LR_IROM1$$Limit");
    return (uint8_t)((uintptr_t)limit <= CAL_PAGE_A);
}
#endif

static void flash_read(uint32_t addr, record_t *r)
{
    volatile const uint8_t *src = PAGE(addr);
    uint8_t *dst = (uint8_t *)r;
    for (uint32_t i = 0; i < sizeof(*r); ++i) dst[i] = src[i];
}

static uint8_t read_record(uint32_t addr, record_t *r)
{
    flash_read(addr, r);
    return (uint8_t)(r->magic == CAL_MAGIC && r->commit == COMMIT &&
        r->crc == Ops_crc16(r, offsetof(record_t, crc)) && Cal_valid(&r->cal));
}

/* Only two adjacent generations are live. Serial-number comparison
 * remains ordered for FFFFFFFF -> 00000000. */
static uint32_t latest(record_t *chosen)
{
    record_t other;
    uint8_t a = read_record(CAL_PAGE_A, chosen);
    if (read_record(CAL_PAGE_B, &other) &&
        (!a || (uint32_t)(other.seq_no - chosen->seq_no - 1U) < 0x7FFFFFFFU))
    {
        *chosen = other;
        return CAL_PAGE_B;
    }
    return a ? CAL_PAGE_A : 0U;
}

uint8_t Cal_load(ops9_cal_t *cal)
{
    record_t r;
    uint8_t found = (uint8_t)(reserved() && latest(&r));
    *cal = found ? r.cal : defaults;
    return found;
}

uint8_t Cal_store(const ops9_cal_t *cal)
{
    record_t old, record, check;
    FLASH_EraseInitTypeDef page = {0};
    uint32_t active, target, error, i, mask;
    uint8_t ok;
    if (!reserved() || !Cal_valid(cal)) return 0U;
    active = latest(&old);
    if (active && !memcmp(cal, &old.cal, sizeof(*cal))) return 1U;
    target = active == CAL_PAGE_A ? CAL_PAGE_B : CAL_PAGE_A;
    record.magic = CAL_MAGIC;
    record.seq_no = active ? old.seq_no + 1U : 1U;
    record.cal = *cal;
    record.crc = Ops_crc16(&record, offsetof(record_t, crc));
    record.commit = COMMIT;
    page.TypeErase = FLASH_TYPEERASE_PAGES;
    page.PageAddress = target;
    page.NbPages = 1U;
    if (HAL_FLASH_Unlock() != HAL_OK) return 0U;
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPERR);
    ok = (uint8_t)(HAL_FLASHEx_Erase(&page, &error) == HAL_OK);
    /* A partly erased old commit must not make the new body visible. */
    if (ok) flash_read(target, &check);
    for (i = 0; ok && i < sizeof(record); ++i)
        if (((const uint8_t *)&check)[i] != 0xFFU) ok = 0U;
    for (i = 0; ok && i < offsetof(record_t, commit); i += 2U)
    {
        uint16_t half;
        memcpy(&half, (const uint8_t *)&record + i, sizeof(half));
        ok = (uint8_t)(HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, target + i, half) == HAL_OK);
    }
    if (ok) flash_read(target, &check);
    if (ok && !memcmp(&check, &record, offsetof(record_t, commit)))
        ok = (uint8_t)(HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,
              target + offsetof(record_t, commit), COMMIT) == HAL_OK);
    else ok = 0U;
    if (HAL_FLASH_Lock() != HAL_OK) ok = 0U;
    /* A single-bank erase may stall Flash fetches for multiple ring
     * revolutions. Drop the unknown interval on both ports, never TX. */
    mask = Serial_lock();
    IMU_discard_rx();
    Link_discard_rx();
    Serial_unlock(mask);
    return (uint8_t)(ok && read_record(target, &check) &&
                     !memcmp(&record, &check, sizeof(record)));
}
