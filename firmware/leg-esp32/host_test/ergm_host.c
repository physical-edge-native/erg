/*
 * host_check's commands for the message codec (Issue #229, ergm.c); tests/test_messages.py. Floats are passed and
 * printed as the 8 hex digits of their IEEE 754 single-precision bits, bytes as hex strings.
 *
 *   ergm_enc TYPE SENDER FLAGS SEQ TMS FIELDS...   -> packet bytes in hex (or "none")
 *       mode: MODE | velocity: F F F | leg_state: STATE REASON FLAGS J J J L L L T T T MV LOOP BUS LASTSEQ LASTMODE
 *       FWD SIDE YAW
 *       payload_values: COUNT ID F... (COUNT values) | tokens: COUNT FIRST TABLE AGE B... (4 x COUNT bytes)
 *   ergm_dec HEX  -> rc, then for rc 0: TYPE SENDER FLAGS SEQ TMS FIELDS... (as ergm_enc's)
 *   ratefield MEAN SCALE (doubles in hex) -> the i16 (#250)
 *   slip_enc HEX  -> framed bytes in hex
 *   slip_dec HEX  -> each packet completed, in hex, then "dropped N"
 *   gclamp LEG JOINT Q(double hex) -> double hex; gclampfrom LEG JOINT Q START -> double hex; gstall_init;
 *   gstall L0 L1 L2 S0 S1 S2 -> 0 or 1 (Issue #242)
 *   sv_init NNB OWN PEERS -> (an empty line) a new supervisor: NNB neighbours, own sender, peers' bit mask (#233, #246)
 *   sv_step NPK HEX... BUTTON HASV VOLTAGE (PRESENT FLAG FINITE) x NNB MOTION DAMP FAULT
 *                 -> state reason stop_flag v0 v1 v2 (doubles in hex) last_seq last_mode mode_ignored discards torque
 * Written with an AI assistant.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../main/ergm.h"
#include "../main/guard.h"
#include "../main/supervisor.h"

static long long rl(void)
{
    long long v; /* long is 32 bits on Windows; seq needs 32 unsigned bits */
    if (scanf("%lld", &v) != 1) exit(2);
    return v;
}

static float rf(void)
{
    char s[16];
    if (scanf("%15s", s) != 1) exit(2);
    uint32_t u = (uint32_t)strtoul(s, NULL, 16);
    float f;
    memcpy(&f, &u, 4);
    return f;
}

static void pf(float f)
{
    uint32_t u;
    memcpy(&u, &f, 4);
    printf(" %08x", (unsigned)u);
}

static size_t rhex(uint8_t *out, size_t cap)
{
    static char s[2 * 1024 + 2];
    if (scanf("%2049s", s) != 1) exit(2);
    size_t n = strlen(s) / 2;
    if (n > cap) exit(4);
    for (size_t i = 0; i < n; i++) {
        unsigned v;
        sscanf(s + 2 * i, "%2x", &v);
        out[i] = (uint8_t)v;
    }
    return n;
}

static void phex(const uint8_t *b, size_t n)
{
    for (size_t i = 0; i < n; i++) printf("%02x", b[i]);
}

static void pmsg(const ergm_msg_t *m)
{
    printf(" %u %u %u %lu %lu", m->type, m->sender, m->flags, (unsigned long)m->seq, (unsigned long)m->t_ms);
    if (m->type == ERGM_MODE) {
        printf(" %u", m->mode);
    } else if (m->type == ERGM_VELOCITY) {
        for (int i = 0; i < 3; i++) pf(m->velocity[i]);
    } else if (m->type == ERGM_LEG_STATE) {
        const ergm_leg_state_t *s = &m->leg;
        printf(" %u %u %u", s->state, s->reason, s->flags);
        for (int i = 0; i < 3; i++) pf(s->joints[i]);
        for (int i = 0; i < 3; i++) printf(" %d", s->load[i]);
        for (int i = 0; i < 3; i++) printf(" %u", s->temperature[i]);
        printf(" %u %u %u %lu %u %d %d %d", s->voltage_mv, s->loop_max_us, s->bus_errors, (unsigned long)s->last_seq,
               s->last_mode, s->forward_mm_s, s->sideways_mm_s, s->yaw_mrad_s);
    } else if (m->type == ERGM_PAYLOAD_VALUES) {
        printf(" %u %u", m->payload.count, m->payload.payload_id);
        for (int i = 0; i < m->payload.count; i++) pf(m->payload.values[i]);
    } else if (m->type == ERGM_TOKENS) {
        const ergm_tokens_t *t = &m->room;
        printf(" %u %u %u %u", t->count, t->first, t->table, t->age_ms);
        for (int i = 0; i < t->count; i++)
            for (int k = 0; k < 4; k++) printf(" %u", t->tokens[i][k]);
    }
}

static double rdbl(void)
{
    char s[32];
    if (scanf("%31s", s) != 1) exit(2);
    unsigned long long u = strtoull(s, NULL, 16);
    double d;
    memcpy(&d, &u, 8);
    return d;
}

static void pdbl(double d)
{
    unsigned long long u;
    memcpy(&u, &d, 8);
    printf(" %016llx", u);
}

int ergm_host_command(const char *cmd)
{
    static uint8_t buf[1024], out[2 * 1024 + 2];
    static sv_t sv;
    static guard_stall_t gs;
    static uint8_t pk[16][ERGM_MAX + 8];
    if (!strcmp(cmd, "ergm_enc")) {
        ergm_msg_t m;
        memset(&m, 0, sizeof m);
        m.type = (uint8_t)rl();
        m.sender = (uint8_t)rl();
        m.flags = (uint8_t)rl();
        m.seq = (uint32_t)rl();
        m.t_ms = (uint32_t)rl();
        if (m.type == ERGM_MODE) {
            m.mode = (uint8_t)rl();
        } else if (m.type == ERGM_VELOCITY) {
            for (int i = 0; i < 3; i++) m.velocity[i] = rf();
        } else if (m.type == ERGM_LEG_STATE) {
            ergm_leg_state_t *s = &m.leg;
            s->state = (uint8_t)rl();
            s->reason = (uint8_t)rl();
            s->flags = (uint8_t)rl();
            for (int i = 0; i < 3; i++) s->joints[i] = rf();
            for (int i = 0; i < 3; i++) s->load[i] = (int16_t)rl();
            for (int i = 0; i < 3; i++) s->temperature[i] = (uint8_t)rl();
            s->voltage_mv = (uint16_t)rl();
            s->loop_max_us = (uint16_t)rl();
            s->bus_errors = (uint16_t)rl();
            s->last_seq = (uint32_t)rl();
            s->last_mode = (uint8_t)rl();
            s->forward_mm_s = (int16_t)rl();
            s->sideways_mm_s = (int16_t)rl();
            s->yaw_mrad_s = (int16_t)rl();
        } else if (m.type == ERGM_PAYLOAD_VALUES) {
            long long count = rl();
            m.payload.count = (uint8_t)count;
            m.payload.payload_id = (uint8_t)rl();
            for (long long i = 0; i < count && i < ERGM_MAX_PAYLOAD_VALUES; i++) m.payload.values[i] = rf();
        } else if (m.type == ERGM_TOKENS) {
            long long count = rl();
            m.room.count = (uint8_t)count;
            m.room.first = (uint8_t)rl();
            m.room.table = (uint16_t)rl();
            m.room.age_ms = (uint16_t)rl();
            for (long long i = 0; i < count && i < ERGM_MAX_TOKENS; i++)
                for (int k = 0; k < 4; k++) m.room.tokens[i][k] = (uint8_t)rl();
        }
        size_t n = ergm_encode(&m, buf);
        if (n == 0) printf("none");
        else phex(buf, n);
    } else if (!strcmp(cmd, "ergm_dec")) {
        size_t n = rhex(buf, sizeof buf);
        ergm_msg_t m;
        int rc = ergm_decode(buf, n, &m);
        printf("%d", rc);
        if (rc == ERGM_OK) pmsg(&m);
    } else if (!strcmp(cmd, "ratefield")) {
        double mean = rdbl();
        printf("%d", ergm_rate_field(mean, rdbl()));
    } else if (!strcmp(cmd, "slip_enc")) {
        size_t n = rhex(buf, sizeof buf);
        size_t k = slip_encode(buf, n, out, sizeof out);
        phex(out, k);
    } else if (!strcmp(cmd, "slip_dec")) {
        size_t n = rhex(buf, sizeof buf);
        slip_decoder_t d;
        slip_init(&d);
        for (size_t i = 0; i < n; i++) {
            size_t k = slip_feed(&d, buf[i]);
            if (k) {
                phex(d.buf, k);
                printf(" ");
            }
        }
        printf("dropped %lu", (unsigned long)d.dropped);
    } else if (!strcmp(cmd, "gclamp")) {
        int leg = (int)rl(), joint = (int)rl();
        pdbl(guard_clamp(leg, joint, rdbl()));
    } else if (!strcmp(cmd, "gclampfrom")) {
        int leg = (int)rl(), joint = (int)rl();
        double q = rdbl();
        pdbl(guard_clamp_from(leg, joint, q, rdbl()));
    } else if (!strcmp(cmd, "gstall_init")) {
        guard_stall_init(&gs);
    } else if (!strcmp(cmd, "gstall")) {
        int16_t l[3], sp[3];
        for (int j = 0; j < 3; j++) l[j] = (int16_t)rl();
        for (int j = 0; j < 3; j++) sp[j] = (int16_t)rl();
        printf("%d", guard_stall_step(&gs, l, sp));
    } else if (!strcmp(cmd, "sv_init")) {
        int nnb = (int)rl(), own = (int)rl();
        sv_init(&sv, nnb, own, (uint8_t)rl());
    } else if (!strcmp(cmd, "sv_step")) {
        sv_inputs_t x;
        memset(&x, 0, sizeof x);
        x.n_packets = (int)rl();
        for (int i = 0; i < x.n_packets; i++) {
            x.lengths[i] = rhex(pk[i], sizeof pk[i]);
            x.packets[i] = pk[i];
        }
        x.button_open = rl() != 0;
        x.has_voltage = rl() != 0;
        x.voltage = rdbl();
        for (int i = 0; i < sv.n_neighbours; i++) {
            x.nb[i].present = rl() != 0;
            x.nb[i].stop_flag = rl() != 0;
            x.nb[i].values_finite = rl() != 0;
        }
        x.motion_done = rl() != 0;
        x.damp = (int)rl();
        x.fault = (int)rl();
        sv_outputs_t o;
        sv_step(&sv, &x, &o);
        printf("%d %d %d", o.state, o.reason, o.stop_flag);
        for (int k = 0; k < 3; k++) pdbl(o.velocity[k]);
        printf(" %lu %u %d %lu %d", (unsigned long)o.last_seq, o.last_mode, o.mode_ignored, (unsigned long)sv.discards,
               o.torque);
    } else {
        return 0;
    }
    return 1;
}
