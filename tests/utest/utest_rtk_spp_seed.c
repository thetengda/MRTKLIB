/* Regression tests for rover SPP seeding of relative RTK. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define pntpos seed_test_pntpos
#include "../../src/pos/mrtk_rtkpos.c"
#undef pntpos

static int accepted_seed;
static const double last_x = 3875000.0;
static const double rejected_x = 3875123.0;

int seed_test_pntpos(mrtk_ctx_t* ctx, const obsd_t* obs, int n, const nav_t* nav, const prcopt_t* opt,
                    sol_t* sol, double* azel, ssat_t* ssat, char* msg) {
    (void)ctx; (void)n; (void)nav; (void)opt; (void)azel; (void)ssat;
    if (accepted_seed) {
        sol->rr[0] = last_x;
        sol->rr[1] = 1000000.0;
        sol->rr[2] = 5000000.0;
        sol->rr[3] = accepted_seed == 2 ? -3.0 : 0.0;
        sol->rr[4] = 0.0;
        sol->rr[5] = accepted_seed == 2 ? 4.0 : 0.0;
        sol->stat = SOLQ_SINGLE;
        sol->time = obs[0].time;
        return 1;
    }
    sol->rr[0] = rejected_x;
    sol->rr[3] = 123.0;
    sol->stat = SOLQ_NONE;
    sol->time = timeadd(obs[0].time, 0.25); /* rejected candidate clock */
    strcpy(msg, "synthetic SPP validation failure");
    return 0;
}

static void check(int condition, const char* reason) {
    if (!condition) {
        fprintf(stderr, "%s\n", reason);
        exit(1);
    }
}

static void scenario(int have_state, int loose_state, int dynamics) {
    static nav_t nav;
    obsd_t obs[1] = {{0}};
    rtk_t rtk;
    prcopt_t opt = prcopt_default;
    opt.mode = PMODE_KINEMA;
    opt.dynamics = dynamics;
    opt.correction = CORR_NONE;
    rtkinit(&rtk, &opt);
    obs[0].rcv = 1;
    obs[0].time = gpst2time(2300, 100.0);
    rtk.sol.rr[0] = last_x;
    rtk.sol.rr[3] = 2.0;
    rtk.sol.time = timeadd(obs[0].time, -1.0);
    if (have_state) {
        rtk.x[0] = last_x;
        rtk.x[1] = 1000000.0;
        rtk.x[2] = 5000000.0;
        for (int i = 0; i < 3; i++) {
            rtk.P[i + i * rtk.nx] = loose_state ? 1000000.0 : 1.0;
        }
    }
    /* No base observations: an established state can proceed past seed admission
       and discover that separately. The other cases must stop at seed admission. */
    int ret = rtkpos(NULL, &rtk, obs, 1, &nav);
    check(rtk.sol.rr[0] == last_x && rtk.sol.rr[3] == 2.0, "Rejected SPP overwrote accepted position/velocity");
    check(rtk.sol.stat == SOLQ_NONE, "Rejected SPP was marked available");
    check(fabs(timediff(rtk.sol.time, obs[0].time)) < 1E-9, "Rejected SPP clock affected epoch time");
    check(fabs(rtk.tt - 1.0) < 1E-9, "Wrong elapsed epoch time");
    check(ret == (have_state && !loose_state && dynamics), "Wrong seed admission decision");
    check(rtk.x[0] == (have_state ? last_x : 0.0), "Rejected seed altered the RTK state");
    rtkfree(&rtk);
}

/* Observe the dynamic velocity seed through the same public epoch entry
 * point. A common satellite reaches prediction; no ephemerides means no
 * measurement update can obscure the initialized state. */
static void velocity_scenario(int warm, int have_velocity) {
    static nav_t nav;
    obsd_t obs[2] = {0};
    rtk_t rtk;
    prcopt_t opt = prcopt_default;
    opt.mode = PMODE_KINEMA;
    opt.dynamics = 1;
    opt.refpos = POSOPT_POS;
    opt.correction = CORR_NONE;
    opt.elmin = 0.0;
    opt.rb[0] = last_x;
    opt.rb[1] = 1000000.0;
    opt.rb[2] = 5000000.0;
    rtkinit(&rtk, &opt);
    obs[0].sat = obs[1].sat = 1;
    obs[0].rcv = 1;
    obs[1].rcv = 2;
    obs[0].time = obs[1].time = gpst2time(2300, 100.0);
    if (warm) {
        for (int i = 0; i < 3; i++) {
            rtk.x[i] = opt.rb[i];
            rtk.P[i + i * rtk.nx] = 1000.0;
        }
    }
    accepted_seed = have_velocity ? 2 : 1;
    int ret = rtkpos(NULL, &rtk, obs, 2, &nav);
    accepted_seed = 0;
    check(ret == 1 && rtk.sol.stat == SOLQ_NONE, "Velocity fixture did not reach prediction without a DD update");
    check(rtk.sol.rr[3] == (have_velocity ? -3.0 : 1E-6) &&
          rtk.sol.rr[4] == 1E-6 &&
          rtk.sol.rr[5] == (have_velocity ? 4.0 : 1E-6),
          "RTK did not preserve nonzero seeds and initialize zero velocity components");
    for (int i = 0; i < 3; i++) {
        check(rtk.sol.qv[i] == 100.0f, "RTK velocity seed variance changed");
    }
    rtkfree(&rtk);
}

int main(void) {
    scenario(0, 0, 1);
    scenario(1, 1, 1);
    scenario(1, 0, 1);
    scenario(1, 0, 0);
    velocity_scenario(0, 0);
    velocity_scenario(1, 0);
    velocity_scenario(0, 1);
    velocity_scenario(1, 1);
    return 0;
}
