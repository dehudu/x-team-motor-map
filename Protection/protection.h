/**
 * @file protection.h
 * @brief Motor protection system
 *
 * Handles over-voltage, under-voltage, over-current, over-temperature,
 * and stall detection.
 */
#ifndef __PROTECTION_H
#define __PROTECTION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* Fault flags - matches motor.h */
#define PROT_FAULT_NONE          0x00
#define PROT_FAULT_OVER_VOLTAGE  0x01
#define PROT_FAULT_UNDER_VOLTAGE 0x02
#define PROT_FAULT_OVER_CURRENT  0x04
#define PROT_FAULT_OVER_TEMP     0x08
#define PROT_FAULT_STALL         0x10

typedef struct {
    /* Voltage monitoring */
    float v_bus;                 /**< Current bus voltage */
    float v_bus_filtered;        /**< Filtered bus voltage */
    float ovp_threshold;         /**< Over-voltage threshold */
    float uvp_threshold;         /**< Under-voltage threshold */

    /* Current monitoring */
    float i_phase_max;           /**< Maximum phase current magnitude */
    float ocp_threshold;         /**< Over-current threshold */

    /* Temperature monitoring */
    float temp_motor;            /**< Motor temperature */
    float temp_driver;           /**< Driver temperature */
    float otp_threshold;         /**< Over-temperature threshold */

    /* Stall detection */
    float stall_current_thresh;  /**< Current threshold for stall */
    float stall_speed_thresh;    /**< RPM below this = stall */
    uint32_t stall_time_ms;      /**< Stall must persist this long */
    uint32_t stall_start_tick;   /**< When stall condition started */

    /* State */
    uint8_t fault_flags;
    bool enabled;
} Protection_t;

/**
 * @brief Initialize protection system
 */
void Protection_Init(Protection_t *prot);

/**
 * @brief Update protection checks (call every FOC cycle)
 * @return fault flags (0 = no fault)
 */
uint8_t Protection_Update(Protection_t *prot, float dt);

/**
 * @brief Clear all faults
 */
void Protection_ClearFaults(Protection_t *prot);

/**
 * @brief Check if critical fault (must stop immediately)
 */
static inline bool Protection_IsCritical(const Protection_t *prot)
{
    return (prot->fault_flags & (PROT_FAULT_OVER_CURRENT |
                                  PROT_FAULT_OVER_VOLTAGE |
                                  PROT_FAULT_HARDWARE)) != 0;
}

#ifdef __cplusplus
}
#endif

#endif /* __PROTECTION_H */
