/*
 * The leg's supervisor (Issue #233): see supervisor.h and erg/supervisor.py, whose order of operations this follows.
 * Written with an AI assistant.
 */
#include "supervisor.h"

#include <string.h>

static const double COMMAND_MAX[3] = {0.23, 0.12, 0.8}; /* erg/env.py, COMMAND_MAX */

/* --- erg/stop_logic.py, LegStop --- */

void sv_stop_init(sv_stop_t *s, int n_neighbours)
{
    memset(s, 0, sizeof *s);
    s->n_neighbours = n_neighbours;
}

static void stop_set(sv_stop_t *s, int reason)
{
    if (!s->damping) {
        s->damping = true;
        s->reason = reason;
    }
}

bool sv_stop_step(sv_stop_t *s, const sv_received_t *r)
{
    if (r->operator_stop) stop_set(s, SV_OPERATOR);
    s->button_count = r->button_open ? s->button_count + 1 : 0;
    if (s->button_count >= SV_BUTTON_PERIODS) stop_set(s, SV_BUTTON);
    bool low = r->has_voltage && r->voltage < SV_LOW_VOLTAGE_V;
    s->low_count = low ? s->low_count + 1 : 0;
    if (s->low_count >= SV_LOW_VOLTAGE_PERIODS) stop_set(s, SV_LOW_VOLTAGE);
    s->since_alive = r->alive ? 0 : s->since_alive + 1;
    if (s->since_alive >= SV_ALIVE_PERIODS) stop_set(s, SV_ALIVE_TIMEOUT);
    for (int i = 0; i < s->n_neighbours; i++) {
        if (r->nb[i].present) {
            s->missing[i] = 0;
            if (r->nb[i].stop_flag) stop_set(s, SV_NEIGHBOUR_STOP_FLAG);
            if (!r->nb[i].values_finite) stop_set(s, SV_NEIGHBOUR_INVALID);
        } else {
            s->missing[i]++;
            if (s->missing[i] >= SV_NEIGHBOUR_TIMEOUT) stop_set(s, SV_NEIGHBOUR_MISSING);
        }
    }
    return s->damping;
}

bool sv_stop_reset(sv_stop_t *s, const sv_received_t *r)
{
    bool ok = !r->button_open && r->alive && !r->operator_stop && (!r->has_voltage || r->voltage >= SV_LOW_VOLTAGE_V);
    for (int i = 0; i < s->n_neighbours; i++) ok = ok && r->nb[i].present && !r->nb[i].stop_flag;
    if (ok) {
        int n = s->n_neighbours;
        sv_stop_init(s, n);
    }
    return ok;
}

/* --- the supervisor --- */

void sv_init(sv_t *sv, int n_neighbours, int own_sender, uint8_t peers)
{
    memset(sv, 0, sizeof *sv);
    sv->n_neighbours = n_neighbours;
    sv->own_sender = own_sender;
    sv->peers = peers;
    sv->state = SV_OFF;
    sv_stop_init(&sv->stop, n_neighbours);
}

/* seq comes after last by less than 2^31 (the counter wraps) */
static bool newer(const sv_t *sv, uint32_t seq)
{
    uint32_t d = seq - sv->last_seq;
    return !sv->has_seq || (d != 0 && d < 0x80000000u);
}

static void accept_seq(sv_t *sv, uint32_t seq)
{
    sv->has_seq = true;
    sv->last_seq = seq;
}

static void damp(sv_t *sv, int reason)
{
    if (sv->state != SV_DAMPING && sv->state != SV_FAULT) {
        sv->state = SV_DAMPING;
        sv->reason = reason;
    }
}

static double clip(double v, double m) { return v < -m ? -m : v > m ? m : v; }

static void mode(sv_t *sv, uint8_t m, uint32_t seq, const sv_received_t *r, const sv_inputs_t *x)
{
    int s = sv->state;
    bool ok = true;
    if (s == SV_FAULT) {
        ok = false;
    } else if (s == SV_DAMPING) {
        ok = m == SV_RESET && x->damp == SV_NONE && sv_stop_reset(&sv->stop, r);
        if (ok) {
            sv->state = SV_LYING;
            sv->reason = SV_NONE;
            sv->has_reset_seq = true;
            sv->reset_seq = seq;
            sv->peer_ok = 0;
        }
    } else if (m == SV_READY && s == SV_OFF) {
        sv_stop_init(&sv->stop, sv->n_neighbours);
        if (sv_stop_reset(&sv->stop, r) && x->damp == SV_NONE) {
            sv->state = SV_LYING;
            sv->shutdown = false;
            sv->peer_ok = 0;
        } else {
            ok = false;
        }
    } else if (m == SV_STAND && s == SV_LYING && (sv->peer_ok & sv->peers) == sv->peers) {
        sv->state = SV_STANDING_UP;
    } else if (m == SV_WALK && s == SV_STANDING) {
        sv->state = SV_WALKING;
        sv->velocity[0] = sv->velocity[1] = sv->velocity[2] = 0.0;
    } else if (m == SV_STOP_WALKING && s == SV_WALKING) {
        sv->state = SV_STANDING;
    } else if ((m == SV_LIE_DOWN || m == SV_SHUTDOWN) && (s == SV_STANDING || s == SV_WALKING)) {
        sv->state = SV_LYING_DOWN;
        sv->shutdown = m == SV_SHUTDOWN;
    } else {
        ok = false;
    }
    sv->mode_ignored = !ok;
    if (ok) sv->last_mode = m;
}

void sv_step(sv_t *sv, const sv_inputs_t *x, sv_outputs_t *out)
{
    bool stop = false, alive = false, peer_stop = false;
    int moving = sv->state; /* a motion's end applies to the motion under way at the period's start */
    ergm_msg_t actions[16];
    int n_actions = 0;
    for (int i = 0; i < x->n_packets && i < 16; i++) {
        ergm_msg_t m;
        int rc = ergm_decode(x->packets[i], x->lengths[i], &m);
        if (rc != ERGM_OK) {
            if (rc != ERGM_UNKNOWN_TYPE) sv->discards++;
            continue;
        }
        if (m.type == ERGM_LEG_STATE && m.sender >= 1 && m.sender <= 4 && m.sender != sv->own_sender) {
            /* another leg reports damping or fault: pass the stop on (#246), unless older than our last reset */
            uint32_t d = m.leg.last_seq - sv->reset_seq;
            bool fresh = !sv->has_reset_seq || d == 0 || d < 0x80000000u;
            if ((m.leg.state == SV_DAMPING || m.leg.state == SV_FAULT) && fresh) {
                peer_stop = true;
                sv->peer_ok &= (uint8_t)~(1u << m.sender);
            } else if (fresh) {
                sv->peer_ok |= (uint8_t)(1u << m.sender);
            }
            continue;
        }
        if (m.sender != ERGM_SENDER_PC) continue;
        alive = true;
        if (m.type == ERGM_STOP) { /* rule 3: acted on whatever its seq */
            stop = true;
            if (newer(sv, m.seq)) accept_seq(sv, m.seq);
            continue;
        }
        if (!newer(sv, m.seq)) continue; /* rule 2: a repeat or an older message */
        accept_seq(sv, m.seq);
        if (m.type == ERGM_MODE || m.type == ERGM_VELOCITY) actions[n_actions++] = m;
    }
    sv_received_t r;
    memset(&r, 0, sizeof r);
    r.operator_stop = stop;
    r.alive = alive;
    r.button_open = x->button_open;
    r.has_voltage = x->has_voltage;
    r.voltage = x->voltage;
    memcpy(r.nb, x->nb, sizeof r.nb);
    if (sv->state != SV_OFF) {
        if (x->fault != SV_NONE && sv->state != SV_FAULT) {
            sv->state = SV_FAULT;
            sv->reason = x->fault;
        }
        if (sv_stop_step(&sv->stop, &r)) damp(sv, sv->stop.reason);
        if (x->damp != SV_NONE) damp(sv, x->damp);
        if (peer_stop) damp(sv, SV_NEIGHBOUR_STOP_FLAG);
    }
    for (int i = 0; i < n_actions; i++) { /* after the stop, in arrival order */
        if (actions[i].type == ERGM_MODE) {
            mode(sv, actions[i].mode, actions[i].seq, &r, x);
        } else if (sv->state == SV_WALKING) { /* rule 5: used only while walking */
            for (int k = 0; k < 3; k++) sv->velocity[k] = clip((double)actions[i].velocity[k], COMMAND_MAX[k]);
        }
    }
    if (sv->state == SV_STANDING_UP && moving == SV_STANDING_UP && x->motion_done) {
        sv->state = SV_STANDING;
    } else if (sv->state == SV_LYING_DOWN && moving == SV_LYING_DOWN && x->motion_done) {
        sv->state = sv->shutdown ? SV_OFF : SV_LYING;
    }
    out->state = sv->state;
    out->reason = sv->reason;
    out->stop_flag = sv->state == SV_DAMPING || sv->state == SV_FAULT;
    for (int k = 0; k < 3; k++) out->velocity[k] = sv->state == SV_WALKING ? sv->velocity[k] : 0.0;
    out->last_seq = sv->last_seq;
    out->last_mode = sv->last_mode;
    out->mode_ignored = sv->mode_ignored;
    out->torque = sv->state != SV_OFF;
}
