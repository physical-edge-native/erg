/*
 * The leg's own guard on its goals (Issue #242): the joint-range clamp and the stall rule of erg/leg_guard.py, with
 * the same numbers (tests/test_leg_guard.py, bit for bit). The numbers come from the MuJoCo model and are to be
 * checked on the bench. Written with an AI assistant; not yet run on a board.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define GUARD_STALL_LOAD 900   /* of 1000 */
#define GUARD_STALL_SPEED 65   /* steps per second */
#define GUARD_STALL_PERIODS 25 /* 0.5 s */
#define GUARD_SERVO_STALLED 12 /* leg_state reason code */

/* The goal clamped to the leg's range for the joint (0 abduction, 1 hip flexion, 2 knee). */
double guard_clamp(int leg, int joint, double q);

/* For the ramp to the standing posture: the range widened to include `start`, the joint's angle when "stand" was
 * commanded, so a joint outside the range does not jump but comes in slowly. */
double guard_clamp_from(int leg, int joint, double q, double start);

typedef struct {
    int count;
} guard_stall_t;

void guard_stall_init(guard_stall_t *g);
/* The three servos' raw load and speed readings; true once a joint has been stalled for GUARD_STALL_PERIODS. */
bool guard_stall_step(guard_stall_t *g, const int16_t load[3], const int16_t speed[3]);
