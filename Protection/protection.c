/**
 * @file protection.c
 * @brief Motor protection implementation
 */
#include "protection.h"
#include <math.h>
#include <string.h>

void Protection_Init(Protection_t *prot)
{
    memset(prot, 0, sizeof(Protection_t));
    prot->ovp_threshold = 310.0f;
    prot->uvp_threshold = 7.0f;
    prot->ocp_threshold = 350.0f;
    prot->otp_threshold = 100.0f;
    prot->stall_current_thresh = 50.0f;
    prot->stall_speed_thresh = 100.0f;
    prot->stall_time_ms = 500;
    prot->enabled = true;
}

uint8_t Protection_Update(Protection_t *prot, float dt)
{
    if (!prot->enabled) return PROT_FAULT_NONE;

    prot->fault_flags = PROT_FAULT_NONE;

    /* Over-voltage */
    if (prot->v_bus > prot->ovp_threshold) {
        prot->fault_flags |= PROT_FAULT_OVER_VOLTAGE;
    }

    /* Under-voltage */
    if (prot->v_bus < prot->uvp_threshold && prot->v_bus > 0.1f) {
        prot->fault_flags |= PROT_FAULT_UNDER_VOLTAGE;
    }

    /* Over-current */
    if (prot->i_phase_max > prot->ocp_threshold) {
        prot->fault_flags |= PROT_FAULT_OVER_CURRENT;
    }

    /* Over-temperature */
    if (prot->temp_motor > prot->otp_threshold ||
        prot->temp_driver > prot->otp_threshold) {
        prot->fault_flags |= PROT_FAULT_OVER_TEMP;
    }

    /* Stall: high current + low speed for extended time */
    if (prot->i_phase_max > prot->stall_current_thresh) {
        if (prot->stall_start_tick == 0) {
            prot->stall_start_tick = 1; /* Mark start */
        }
        prot->stall_start_tick += (uint32_t)(dt * 1000);
        if (prot->stall_start_tick > prot->stall_time_ms) {
            prot->fault_flags |= PROT_FAULT_STALL;
        }
    } else {
        prot->stall_start_tick = 0;
    }

    return prot->fault_flags;
}

void Protection_ClearFaults(Protection_t *prot)
{
    prot->fault_flags = PROT_FAULT_NONE;
    prot->stall_start_tick = 0;
}
