/**
  ******************************************************************************
  * @file    bsp_encoder.c
  * @brief   AS5600 旋转量统计（展开 + 累计 + 与电机步数比对）
  ******************************************************************************
  */
#include "bsp_encoder.h"
#include <string.h>

static ENC_Stats_t st;
static uint16_t    prev_raw;
static uint8_t     has_prev;
static uint16_t    rail_cnt;      /* 贴边样本数，结束时按占比判 */

void ENC_CaptureBegin(void)
{
    memset(&st, 0, sizeof(st));
    prev_raw = 0u;
    has_prev = 0u;
    rail_cnt = 0u;
}

void ENC_CaptureSample(uint16_t raw)
{
    if (raw > 4095u) {
        raw = 4095u;
    }

    if (has_prev == 0u) {
        prev_raw     = raw;
        st.min_raw   = raw;
        st.max_raw   = raw;
        st.samples   = 1u;
        has_prev     = 1u;
    } else {
        /* 展开：把 0↔4095 的回绕变成连续的角度增量 */
        int32_t d = (int32_t)raw - (int32_t)prev_raw;

        if (d > (int32_t)ENC_WRAP_HALF) {
            d -= (int32_t)ENC_COUNTS_PER_REV;
            st.wraps++;
        } else if (d < -(int32_t)ENC_WRAP_HALF) {
            d += (int32_t)ENC_COUNTS_PER_REV;
            st.wraps++;
        }

        st.total += d;

        {
            uint16_t mag = (uint16_t)((d < 0) ? -d : d);
            if (mag > st.max_step) {
                st.max_step = mag;
            }
        }

        if (raw < st.min_raw) { st.min_raw = raw; }
        if (raw > st.max_raw) { st.max_raw = raw; }

        st.samples++;
        prev_raw = raw;
    }

    if ((raw <= 4u) || (raw >= 4091u)) {
        rail_cnt++;
    }
}

void ENC_CaptureEnd(uint32_t net_steps)
{
    uint32_t expect;
    uint32_t t;
    uint32_t lo;
    uint32_t hi;

    if (st.samples < 2u) {
        return;
    }

    st.flags |= ENC_FLAG_VALID;
    if (st.wraps > 0u) {
        st.flags |= ENC_FLAG_WRAP;
    }
    /* 只记录不判：本板运放削顶是常态，贴边不能当故障 */
    if ((uint32_t)rail_cnt * 2u > st.samples) {
        st.flags |= ENC_FLAG_RAIL;
    }

    /* 期望转角 = 净步数 / 每圈步数 × 每圈码值（拆两步算，避免 32 位溢出） */
    {
        uint32_t revs      = net_steps / ENC_MOTOR_STEPS_REV;
        uint32_t rem_steps = net_steps % ENC_MOTOR_STEPS_REV;
        expect = revs * ENC_COUNTS_PER_REV
               + (rem_steps * ENC_COUNTS_PER_REV) / ENC_MOTOR_STEPS_REV;
    }

    if (expect == 0u) {
        st.ratio = 0u;
        return;
    }

    t = (st.total < 0) ? (uint32_t)(-st.total) : (uint32_t)st.total;

    if (t > 4000000u) {                 /* 防溢出：远超合理范围 */
        st.ratio = 65535u;
    } else {
        uint32_t r = (t * 1000u) / expect;
        st.ratio = (uint16_t)((r > 65535u) ? 65535u : r);
    }

    lo = 1000u - (uint32_t)ENC_TOL_PCT * 10u;
    hi = 1000u + (uint32_t)ENC_TOL_PCT * 10u;
    if ((st.ratio >= lo) && (st.ratio <= hi)) {
        st.flags |= ENC_FLAG_ROT_OK;
    }
}

const ENC_Stats_t *ENC_GetStats(void)
{
    return &st;
}
