/* Regression: a rejected rover SPP is not a usable relative RTK seed. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define pntpos seed_test_pntpos
#include "../../src/pos/mrtk_rtkpos.c"
#undef pntpos

static const double last_x = 3875000.0;
static const double rejected_x = 3875123.0;

int seed_test_pntpos(mrtk_ctx_t* ctx, const obsd_t* obs, int n, const nav_t* nav, const prcopt_t* opt,
                    sol_t* sol, double* azel, ssat_t* ssat, char* msg) {
    (void)ctx; (void)n; (void)nav; (void)opt; (void)azel; (void)ssat;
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

int main(void) {
    scenario(0, 0, 1);
    scenario(1, 1, 1);
    scenario(1, 0, 1);
    scenario(1, 0, 0);
    return 0;
}
