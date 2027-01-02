/*
 * The leg's own guard (Issue #242): see guard.h and erg/leg_guard.py. Written with an AI assistant.
 */
#include "guard.h"

/* [leg][joint][low, high] in rad: legs FL, FR, HL, HR; joints abduction, hip flexion, knee (erg/leg_guard.py) */
static const double RANGE[4][3][2] = {
    {{-0.15, 0.30}, {0.23, 1.40}, {-2.60, -1.05}},
    {{-0.30, 0.15}, {0.23, 1.40}, {-2.60, -1.05}},
    {{-0.35, 0.30}, {0.23, 1.40}, {-2.60, -1.05}},
    {{-0.30, 0.35}, {0.23, 1.40}, {-2.60, -1.05}},
};

double guard_clamp(int leg, int joint, double q)
{
    double lo = RANGE[leg][joint][0], hi = RANGE[leg][joint][1];
    return q < lo ? lo : (q > hi ? hi : q);
}

double guard_clamp_from(int leg, int joint, double q, double start)
{
    double lo = RANGE[leg][joint][0], hi = RANGE[leg][joint][1];
    if (start < lo) lo = start;
    if (start > hi) hi = start;
    return q < lo ? lo : (q > hi ? hi : q);
}

void guard_stall_init(guard_stall_t *g) { g->count = 0; }

static int iabs(int v) { return v < 0 ? -v : v; }

bool guard_stall_step(guard_stall_t *g, const int16_t load[3], const int16_t speed[3])
{
    bool stalled = false;
    for (int j = 0; j < 3; j++)
        if (iabs(load[j]) >= GUARD_STALL_LOAD && iabs(speed[j]) < GUARD_STALL_SPEED) stalled = true;
    g->count = stalled ? g->count + 1 : 0;
    return g->count >= GUARD_STALL_PERIODS;
}
