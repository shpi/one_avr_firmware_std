#ifndef SHPI_FAN_CONTROL_H
#define SHPI_FAN_CONTROL_H

#include <stdint.h>

/* Timer0 overflow ticks: independent of the time spent in the main loop. */
#define FAN_STALL_TICKS (F_CPU / 256UL * 2UL)
#define FAN_BOOST_TICKS (F_CPU / 256UL)
#define FAN_RECOVERY_TICKS (F_CPU / 256UL * 2UL)
#define FAN_MAX_ATTEMPTS 3
#define FAN_AUTO_INITIAL_DUTY 210

struct fan_control {
    uint32_t silent_ticks, boost_ticks, healthy_ticks;
    uint8_t duty, attempts, boosting, fault;
};

/* Saturate at the deadline, including a delayed/saturated timer snapshot. */
static inline uint32_t fan_elapsed(uint32_t elapsed, uint32_t ticks, uint32_t limit)
{
    return elapsed >= limit || ticks >= limit - elapsed ? limit : elapsed + ticks;
}

static inline void fan_control_reset(volatile struct fan_control *state, uint8_t duty)
{
    state->silent_ticks = state->boost_ticks = state->healthy_ticks = 0;
    state->attempts = state->boosting = state->fault = 0;
    state->duty = duty;
}

static inline uint8_t fan_control_request(volatile struct fan_control *state,
                                          uint8_t previous, uint8_t requested)
{
    if (requested == 255) {
        fan_control_reset(state, 255);
        return 255;
    }
    if (previous == 255) {
        fan_control_reset(state, requested == 254 ? FAN_AUTO_INITIAL_DUTY : requested);
        state->attempts = 1;
        state->boosting = 1;
    } else if (requested != 254) {
        state->duty = requested;
    }
    /* Repeated writes and changes between running modes keep the retry budget. */
    return state->boosting ? 0 : state->duty;
}

static inline uint8_t fan_control_tick(volatile struct fan_control *state,
                                     uint8_t requested, uint16_t pulses,
                                     uint16_t rpm_value, uint32_t ticks)
{
    if (requested == 255) {
        fan_control_reset(state, 255);
        return 255;
    }
    if (pulses) {
        state->silent_ticks = 0;
        state->healthy_ticks = fan_elapsed(state->healthy_ticks, ticks, FAN_RECOVERY_TICKS);
        if (state->healthy_ticks == FAN_RECOVERY_TICKS) {
            state->fault = 0;
            state->attempts = 0;
        }
    } else {
        state->healthy_ticks = 0;
        state->silent_ticks = fan_elapsed(state->silent_ticks, ticks, FAN_STALL_TICKS);
        if (state->silent_ticks == FAN_STALL_TICKS) state->fault = 1;
    }

    if (state->boosting) {
        state->boost_ticks = fan_elapsed(state->boost_ticks, ticks, FAN_BOOST_TICKS);
        if (state->boost_ticks < FAN_BOOST_TICKS) return 0;
        state->boosting = 0;
        state->boost_ticks = 0;
        state->silent_ticks = 0;
        return state->duty;
    }
    if (state->silent_ticks == FAN_STALL_TICKS && state->attempts < FAN_MAX_ATTEMPTS) {
        state->attempts++;
        state->boosting = 1;
        state->boost_ticks = 0;
        state->silent_ticks = 0;
        return 0;
    }
    if (requested == 254) {
        /* Without tach feedback auto cannot regulate: preserve cooling airflow. */
        if (state->fault && state->attempts == FAN_MAX_ATTEMPTS) state->duty = 0;
        else {
            if (rpm_value > 1950 && state->duty < 255) state->duty++;
            if (rpm_value < 1800 && state->duty > 0) state->duty--;
        }
    }
    return state->duty;
}

#endif
