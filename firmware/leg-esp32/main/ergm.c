/*
 * Command and telemetry messages, version 1 (Issue #229): see ergm.h. Little-endian byte by byte, so the bytes do
 * not depend on the machine's byte order. Written with an AI assistant.
 */
#include "ergm.h"

#include <math.h>
#include <string.h>

static const uint8_t MAGIC[4] = {'E', 'R', 'G', 'M'};

int ergm_payload_len(uint8_t type)
{
    switch (type) {
    case ERGM_ALIVE:
    case ERGM_STOP: return 0;
    case ERGM_MODE: return 4;
    case ERGM_VELOCITY: return 12;
    case ERGM_LEG_STATE: return 46;
    case ERGM_PAYLOAD_VALUES: return 132;
    case ERGM_TOKENS: return 136;
    default: return -1;
    }
}

uint32_t ergm_crc32(const uint8_t *data, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= data[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return c ^ 0xFFFFFFFFu;
}

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, (uint16_t)v); put16(p + 2, (uint16_t)(v >> 16)); }
static void putf(uint8_t *p, float f) { uint32_t u; memcpy(&u, &f, 4); put32(p, u); }
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t *p) { return (uint32_t)get16(p) | ((uint32_t)get16(p + 2) << 16); }
static float getf(const uint8_t *p) { uint32_t u = get32(p); float f; memcpy(&f, &u, 4); return f; }

size_t ergm_encode(const ergm_msg_t *m, uint8_t out[ERGM_MAX])
{
    int n = ergm_payload_len(m->type);
    if (n < 0) return 0;
    memset(out, 0, (size_t)(ERGM_HEADER + n + ERGM_CRC));
    memcpy(out, MAGIC, 4);
    out[4] = ERGM_VERSION;
    out[5] = m->type;
    out[6] = m->sender;
    out[7] = m->flags;
    put32(out + 8, m->seq);
    put32(out + 12, m->t_ms);
    uint8_t *p = out + ERGM_HEADER;
    if (m->type == ERGM_MODE) {
        p[0] = m->mode;
    } else if (m->type == ERGM_VELOCITY) {
        for (int i = 0; i < 3; i++) putf(p + 4 * i, m->velocity[i]);
    } else if (m->type == ERGM_LEG_STATE) {
        const ergm_leg_state_t *s = &m->leg;
        p[0] = s->state;
        p[1] = s->reason;
        p[2] = s->flags;
        for (int i = 0; i < 3; i++) putf(p + 4 + 4 * i, s->joints[i]);
        for (int i = 0; i < 3; i++) put16(p + 16 + 2 * i, (uint16_t)s->load[i]);
        for (int i = 0; i < 3; i++) p[22 + i] = s->temperature[i];
        put16(p + 26, s->voltage_mv);
        put16(p + 28, s->loop_max_us);
        put16(p + 30, s->bus_errors);
        put32(p + 32, s->last_seq);
        p[36] = s->last_mode;
        put16(p + 40, (uint16_t)s->forward_mm_s);
        put16(p + 42, (uint16_t)s->sideways_mm_s);
        put16(p + 44, (uint16_t)s->yaw_mrad_s);
    } else if (m->type == ERGM_PAYLOAD_VALUES) {
        const ergm_payload_values_t *v = &m->payload;
        if (v->count < 1 || v->count > ERGM_MAX_PAYLOAD_VALUES) return 0;
        p[0] = v->count;
        p[1] = v->payload_id;
        for (int i = 0; i < v->count; i++) putf(p + 4 + 4 * i, v->values[i]);
    } else if (m->type == ERGM_TOKENS) {
        const ergm_tokens_t *t = &m->room;
        if (t->count < 1 || t->count > ERGM_MAX_TOKENS || m->sender < ERGM_ROOM_FIRST || m->sender > ERGM_ROOM_LAST)
            return 0;
        p[0] = t->count;
        p[1] = t->first;
        put16(p + 2, t->table);
        put16(p + 4, t->age_ms);
        memcpy(p + 8, t->tokens, (size_t)t->count * 4);
    }
    size_t len = (size_t)(ERGM_HEADER + n);
    put32(out + len, ergm_crc32(out, len));
    return len + ERGM_CRC;
}

int ergm_decode(const uint8_t *d, size_t n, ergm_msg_t *m)
{
    if (n < ERGM_HEADER + ERGM_CRC) return ERGM_E_SHORT;
    if (memcmp(d, MAGIC, 4) != 0) return ERGM_E_MAGIC;
    if (d[4] != ERGM_VERSION) return ERGM_E_VERSION;
    int len = ergm_payload_len(d[5]);
    if (len >= 0 && n != (size_t)(ERGM_HEADER + len + ERGM_CRC)) return ERGM_E_LENGTH;
    if (get32(d + n - ERGM_CRC) != ergm_crc32(d, n - ERGM_CRC)) return ERGM_E_CRC;
    if (len < 0) return ERGM_UNKNOWN_TYPE;
    memset(m, 0, sizeof *m);
    m->type = d[5];
    m->sender = d[6];
    m->flags = d[7];
    m->seq = get32(d + 8);
    m->t_ms = get32(d + 12);
    const uint8_t *p = d + ERGM_HEADER;
    if (m->type == ERGM_MODE) {
        m->mode = p[0];
    } else if (m->type == ERGM_VELOCITY) {
        for (int i = 0; i < 3; i++) {
            m->velocity[i] = getf(p + 4 * i);
            if (!isfinite(m->velocity[i])) return ERGM_E_FIELD;
        }
    } else if (m->type == ERGM_LEG_STATE) {
        ergm_leg_state_t *s = &m->leg;
        s->state = p[0];
        s->reason = p[1];
        s->flags = p[2];
        for (int i = 0; i < 3; i++) s->joints[i] = getf(p + 4 + 4 * i);
        for (int i = 0; i < 3; i++) s->load[i] = (int16_t)get16(p + 16 + 2 * i);
        for (int i = 0; i < 3; i++) s->temperature[i] = p[22 + i];
        s->voltage_mv = get16(p + 26);
        s->loop_max_us = get16(p + 28);
        s->bus_errors = get16(p + 30);
        s->last_seq = get32(p + 32);
        s->last_mode = p[36];
        s->forward_mm_s = (int16_t)get16(p + 40);
        s->sideways_mm_s = (int16_t)get16(p + 42);
        s->yaw_mrad_s = (int16_t)get16(p + 44);
    } else if (m->type == ERGM_PAYLOAD_VALUES) {
        ergm_payload_values_t *v = &m->payload;
        v->count = p[0];
        v->payload_id = p[1];
        if (v->count < 1 || v->count > ERGM_MAX_PAYLOAD_VALUES) return ERGM_E_FIELD;
        for (int i = 0; i < v->count; i++) v->values[i] = getf(p + 4 + 4 * i);
    } else if (m->type == ERGM_TOKENS) {
        ergm_tokens_t *t = &m->room;
        t->count = p[0];
        t->first = p[1];
        t->table = get16(p + 2);
        t->age_ms = get16(p + 4);
        if (t->count < 1 || t->count > ERGM_MAX_TOKENS || m->sender < ERGM_ROOM_FIRST || m->sender > ERGM_ROOM_LAST)
            return ERGM_E_FIELD;
        memcpy(t->tokens, p + 8, (size_t)t->count * 4);
    }
    return ERGM_OK;
}

size_t slip_encode(const uint8_t *packet, size_t n, uint8_t *out, size_t cap)
{
    size_t k = 0;
    if (cap < 2) return 0;
    out[k++] = SLIP_END;
    for (size_t i = 0; i < n; i++) {
        uint8_t b = packet[i];
        if (b == SLIP_END || b == SLIP_ESC) {
            if (k + 2 > cap - 1) return 0;
            out[k++] = SLIP_ESC;
            out[k++] = b == SLIP_END ? SLIP_ESC_END : SLIP_ESC_ESC;
        } else {
            if (k + 1 > cap - 1) return 0;
            out[k++] = b;
        }
    }
    out[k++] = SLIP_END;
    return k;
}

void slip_init(slip_decoder_t *d) { memset(d, 0, sizeof *d); }

size_t slip_feed(slip_decoder_t *d, uint8_t b)
{
    if (b == SLIP_END) {
        size_t n = d->len;
        uint8_t bad = d->bad;
        d->len = 0;
        d->esc = d->bad = 0;
        if (bad) {
            d->dropped++;
            return 0;
        }
        return n;
    }
    if (d->bad) return 0;
    if (d->esc) {
        d->esc = 0;
        if (b != SLIP_ESC_END && b != SLIP_ESC_ESC) {
            d->bad = 1;
            return 0;
        }
        b = b == SLIP_ESC_END ? SLIP_END : SLIP_ESC;
    } else if (b == SLIP_ESC) {
        d->esc = 1;
        return 0;
    }
    if (d->len >= ERGM_MAX) {
        d->bad = 1;
        return 0;
    }
    d->buf[d->len++] = b;
    return 0;
}

int16_t ergm_rate_field(double mean, double scale)
{
    double v = mean * scale;
    double r = v >= 0 ? (double)(long)(v + 0.5) : -(double)(long)(-v + 0.5);
    if (r > 32767) r = 32767;
    if (r < -32767) r = -32767;
    return (int16_t)r;
}
