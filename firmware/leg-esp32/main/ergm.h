/*
 * Command and telemetry messages, version 1 (Issue #229; docs/design/2026-12-23-command-and-telemetry-messages.md).
 * The same bytes as erg/messages.py (tests/test_messages.py). No dynamic memory; at most ERGM_MAX bytes a message.
 * Written with an AI assistant.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#define ERGM_VERSION 1
#define ERGM_HEADER 16
#define ERGM_CRC 4
#define ERGM_MAX 250 /* one ESP-NOW packet */

enum {
    ERGM_ALIVE = 0x01,
    ERGM_STOP = 0x02,
    ERGM_MODE = 0x03,
    ERGM_VELOCITY = 0x04,
    ERGM_LEG_STATE = 0x10,
    ERGM_PAYLOAD_VALUES = 0x20,
    ERGM_TOKENS = 0x21, /* #232 */
};

#define ERGM_SENDER_PC 0
#define ERGM_FLAG_REPEAT 0x01
#define ERGM_MAX_PAYLOAD_VALUES 32
#define ERGM_MAX_TOKENS 32
#define ERGM_ROOM_FIRST 32 /* room devices are senders 32-63 */
#define ERGM_ROOM_LAST 63
#define ERGM_AGE_UNKNOWN 65535

/* ergm_decode's results: 0 ok, negative = refused (receiver rule 1), ERGM_UNKNOWN_TYPE = ignore (rule 6) */
enum {
    ERGM_OK = 0,
    ERGM_E_SHORT = -1,
    ERGM_E_MAGIC = -2,
    ERGM_E_VERSION = -3,
    ERGM_E_LENGTH = -4,
    ERGM_E_CRC = -5,
    ERGM_E_FIELD = -6,
    ERGM_UNKNOWN_TYPE = 1,
};

typedef struct {
    uint8_t state, reason, flags;
    float joints[3];
    int16_t load[3];
    uint8_t temperature[3];
    uint16_t voltage_mv, loop_max_us, bus_errors;
    uint32_t last_seq;
    uint8_t last_mode;
    /* #250: means over the 0.1 s since the previous leg_state; 0 when the flag bit is clear ("not estimated") */
    int16_t forward_mm_s, sideways_mm_s; /* ERGM_FLAG_VELOCITY_VALID */
    int16_t yaw_mrad_s;                  /* ERGM_FLAG_YAW_VALID */
} ergm_leg_state_t;

#define ERGM_FLAG_FOOT_CONTACT 0x01
#define ERGM_FLAG_MODE_IGNORED 0x02
#define ERGM_FLAG_VELOCITY_VALID 0x04
#define ERGM_FLAG_YAW_VALID 0x08

/* A mean rate (m/s or rad/s) as the i16 field (mm/s or mrad/s): rounded half away from zero, saturated. */
int16_t ergm_rate_field(double mean, double scale);

typedef struct {
    uint8_t count, payload_id;
    float values[ERGM_MAX_PAYLOAD_VALUES]; /* values[count..] are sent as 0 */
} ergm_payload_values_t;

/* tokens (#232): a value is byte / 255.0 */
typedef struct {
    uint8_t count, first;
    uint16_t table, age_ms;
    uint8_t tokens[ERGM_MAX_TOKENS][4]; /* c0, c1, c2, seen; tokens[count..] are sent as 0 */
} ergm_tokens_t;

typedef struct {
    uint8_t type, sender, flags;
    uint32_t seq, t_ms;
    uint8_t mode;         /* ERGM_MODE */
    float velocity[3];    /* ERGM_VELOCITY: forward, sideways (m/s), turning (rad/s) */
    ergm_leg_state_t leg; /* ERGM_LEG_STATE */
    ergm_payload_values_t payload; /* ERGM_PAYLOAD_VALUES */
    ergm_tokens_t room; /* ERGM_TOKENS */
} ergm_msg_t;

/* Payload bytes of a type, or -1 for an unknown type. */
int ergm_payload_len(uint8_t type);
/* IEEE CRC-32 (zlib's). */
uint32_t ergm_crc32(const uint8_t *data, size_t n);
/* Writes the message; returns its length, or 0 for an unknown type or a bad payload_values count. */
size_t ergm_encode(const ergm_msg_t *m, uint8_t out[ERGM_MAX]);
/* Reads one packet into *m; returns ERGM_OK, a negative refusal or ERGM_UNKNOWN_TYPE. */
int ergm_decode(const uint8_t *data, size_t n, ergm_msg_t *m);

/* SLIP (RFC 1055) on the USB serial link. */
#define SLIP_END 0xC0
#define SLIP_ESC 0xDB
#define SLIP_ESC_END 0xDC
#define SLIP_ESC_ESC 0xDD
/* END, the escaped packet, END; returns the length, or 0 if `cap` is too small (2 * n + 2 always suffices). */
size_t slip_encode(const uint8_t *packet, size_t n, uint8_t *out, size_t cap);

typedef struct {
    uint8_t buf[ERGM_MAX];
    size_t len;
    uint8_t esc, bad;
    uint32_t dropped; /* frames dropped: too long, or a bad escape */
} slip_decoder_t;

void slip_init(slip_decoder_t *d);
/* Feeds one byte; returns the length of a complete packet now in d->buf (valid until the next call), or 0. */
size_t slip_feed(slip_decoder_t *d, uint8_t b);
