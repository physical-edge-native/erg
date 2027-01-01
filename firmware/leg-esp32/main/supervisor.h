/*
 * One leg board's supervisor: the command messages' receiver rules and the safety state machine (Issue #233), with
 * the stop logic of erg/stop_logic.py (LegStop). The same operations as erg/supervisor.py (tests/test_supervisor.py,
 * bit for bit). No dynamic memory. Written with an AI assistant.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ergm.h"

#define SV_MAX_NEIGHBOURS 3

/* erg/stop_logic.py's constants */
#define SV_ALIVE_PERIODS 15
#define SV_NEIGHBOUR_TIMEOUT 5
#define SV_BUTTON_PERIODS 2
#define SV_LOW_VOLTAGE_V 10.5
#define SV_LOW_VOLTAGE_PERIODS 10

/* leg_state.state */
enum { SV_OFF, SV_LYING, SV_STANDING_UP, SV_STANDING, SV_WALKING, SV_LYING_DOWN, SV_DAMPING, SV_FAULT };
/* mode values */
enum { SV_READY = 1, SV_STAND, SV_WALK, SV_STOP_WALKING, SV_LIE_DOWN, SV_SHUTDOWN, SV_RESET };
/* leg_state.reason */
enum {
    SV_NONE, SV_OPERATOR, SV_BUTTON, SV_ALIVE_TIMEOUT, SV_NEIGHBOUR_MISSING, SV_NEIGHBOUR_INVALID, SV_POLICY_INVALID,
    SV_SERVO_NOT_ANSWERING, SV_BUS_ERRORS, SV_TEMPERATURE, SV_LOW_VOLTAGE, SV_NEIGHBOUR_STOP_FLAG, SV_SERVO_STALLED
};

/* One neighbour's message in one period. */
typedef struct {
    bool present;      /* a message arrived in this period */
    bool stop_flag;
    bool values_finite; /* every value in it is finite */
} sv_neighbour_in_t;

/* erg/stop_logic.py's Received, without the operator's inputs (the supervisor adds them). */
typedef struct {
    bool operator_stop, alive, button_open;
    bool has_voltage;
    double voltage;
    sv_neighbour_in_t nb[SV_MAX_NEIGHBOURS]; /* in the order of the leg's neighbours */
} sv_received_t;

/* erg/stop_logic.py's LegStop */
typedef struct {
    int n_neighbours;
    bool damping;
    int reason; /* a reason code */
    int since_alive, button_count, low_count;
    int missing[SV_MAX_NEIGHBOURS];
} sv_stop_t;

void sv_stop_init(sv_stop_t *s, int n_neighbours);
bool sv_stop_step(sv_stop_t *s, const sv_received_t *r);
bool sv_stop_reset(sv_stop_t *s, const sv_received_t *r);

typedef struct {
    const uint8_t *packets[16];
    size_t lengths[16];
    int n_packets; /* the packets received from the radio in this period, in arrival order */
    bool button_open;
    bool has_voltage;
    double voltage;
    sv_neighbour_in_t nb[SV_MAX_NEIGHBOURS];
    bool motion_done;
    int damp, fault; /* a condition the firmware found (a reason code), or SV_NONE */
} sv_inputs_t;

typedef struct {
    int state, reason;
    bool stop_flag;
    double velocity[3];
    uint32_t last_seq;
    uint8_t last_mode;
    bool mode_ignored;
    bool torque; /* the servos' torque enabled: false in SV_OFF, whatever arrives */
} sv_outputs_t;

typedef struct {
    int n_neighbours;
    int own_sender; /* this leg's sender number in leg_state (1-4) */
    uint8_t peers;   /* bit s: leg sender s is a peer whose reports "stand" waits for (#246) */
    uint8_t peer_ok; /* bit s: heard since the last reset or ready, reporting neither damping nor fault */
    bool has_reset_seq;
    uint32_t reset_seq; /* seq of the last reset acted on (#246) */
    int state, reason;
    sv_stop_t stop;
    bool has_seq;
    uint32_t last_seq;
    uint8_t last_mode;
    bool mode_ignored, shutdown;
    double velocity[3];
    uint32_t discards;
} sv_t;

void sv_init(sv_t *sv, int n_neighbours, int own_sender, uint8_t peers);
void sv_step(sv_t *sv, const sv_inputs_t *x, sv_outputs_t *out);
