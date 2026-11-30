// PC tests for the simulation parts of the firmware (the plain C++ headers). No ESP32 needed.
// Build: see firmware/README.md.
//   host_test checks   body slope from the IMUs, crest detection, gait tables, wave direction
//   host_test gait     joint angles of every gait in the table   } compare_with_sim.py runs the same
//   host_test choose   gait choice over a grid of slope and bend } on the simulation and compares
//   host_test slope    body slope from random joint angles and tilts }  (snakeapp/robot_sensing.py
//   host_test terrain  filtered slope and bend over a slope sequence }   runs these in the simulation)
//   host_test halves   front/rear-halves bend, and its average over a wave cycle }
//   host_test recovery the offset protocol (stuck search) over a scripted 160 s     }
//   host_test irsteer  IR auto-steer over the level readings of a wave cycle, 60 s  }
//   host_test foldback the IR steering's fold-back check, 30 s                     }
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../snake_motor/sim_gait.h"
#include "../snake_sensors/sim_gaits.h"
#include "../snake_sensors/sim_terrain.h"

namespace {

const double kPi = 3.14159265358979323846;
float rad(double deg) { return (float)(deg * kPi / 180.0); }

int failures = 0;

void check(bool ok, const char* what) {
    printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) ++failures;
}

void near(double got, double want, double tolerance, const char* what) {
    const bool ok = fabs(got - want) <= tolerance;
    printf("%s  %s  (got %.3f, want %.3f)\n", ok ? "ok  " : "FAIL", what, got, want);
    if (!ok) ++failures;
}

// up vector as the sensor sketch builds it from an IMU's pitch (+ = nose up) and roll, degrees
void upFrom(double pitch, double roll, float up[3]) {
    up[0] = (float)sin(rad(pitch));
    up[1] = (float)(cos(rad(pitch)) * sin(rad(roll)));
    up[2] = (float)(cos(rad(pitch)) * cos(rad(roll)));
}

void slopeChecks() {
    const char* types = "PYPYP";
    const float straight[5] = {0, 0, 0, 0, 0};
    float up[3], slope = 0;

    upFrom(14, 0, up);
    simterrain::bodySlopeDeg(types, straight, 5, up, 0, 1, slope);
    near(slope, 14.0, 1e-3, "slope: straight snake, head IMU tilted up 14 deg");
    simterrain::bodySlopeDeg(types, straight, 5, up, 5, 1, slope);
    near(slope, 14.0, 1e-3, "slope: straight snake, tail IMU tilted up 14 deg");
    simterrain::bodySlopeDeg(types, straight, 5, up, 0, -1, slope);
    near(slope, -14.0, 1e-3, "slope: same, crawling tail first -> the leading end is lower");

    upFrom(0, 25, up);
    simterrain::bodySlopeDeg(types, straight, 5, up, 0, 1, slope);
    near(slope, 0.0, 1e-3, "slope: straight snake rolled 25 deg stays level");

    // middle pitch joint bent like a valley by 23 deg, head level: the tail half rises
    const float valley[5] = {0, 0, 23, 0, 0};
    upFrom(0, 0, up);
    simterrain::bodySlopeDeg(types, valley, 5, up, 0, 1, slope);
    near(slope, -11.5, 1e-3, "slope: middle pitch joint +23 (valley shape), head level -> tail end higher");
    const float hilltop[5] = {0, 0, -23, 0, 0};
    simterrain::bodySlopeDeg(types, hilltop, 5, up, 0, 1, slope);
    near(slope, 11.5, 1e-3, "slope: middle pitch joint -23 (hilltop shape), head level -> tail end lower");

    // a bent snake: the head IMU and the tail IMU must give the same slope
    const float bent[5] = {-17, 10, 12, -8, -14};
    float fromHead = 0, fromTail = 0;
    upFrom(6, 3, up);
    simterrain::bodySlopeDeg(types, bent, 5, up, 0, 1, fromHead);
    // what the tail IMU reads then: the same "up", seen from the tail
    simterrain::M3 tail = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    for (int i = 0; i < 5; ++i) tail = simterrain::mul(tail, simterrain::jointRotation(types[i] == 'P', bent[i]));
    const simterrain::V3 upTail = simterrain::apply(simterrain::transpose(tail), {up[0], up[1], up[2]});
    const float upT[3] = {upTail.x, upTail.y, upTail.z};
    simterrain::bodySlopeDeg(types, bent, 5, upT, 5, 1, fromTail);
    near(fromTail, fromHead, 1e-3, "slope: bent snake, head IMU and tail IMU agree");

    const float zero[3] = {0, 0, 0};
    check(!simterrain::bodySlopeDeg(types, straight, 5, zero, 0, 1, slope), "slope: no IMU reading -> no slope");
    check(!simterrain::bodySlopeDeg(types, straight, 0, up, 0, 1, slope), "slope: no joints reported -> no slope");
}

void terrainChecks() {
    // climb a 14 deg ramp, then come over the top onto flat ground in 15 s
    simterrain::Terrain t;
    const float dt = 0.25f, tau = 20.0f;
    int now = SIT_FLAT;
    bool sawUphill = false, sawCrest = false;
    float crestSeconds = 0;
    for (float time = 0; time < 120; time += dt) {
        float slope = 14.0f;
        if (time > 60) slope = 14.0f * (1.0f - (time - 60) / 15.0f);
        if (time > 75) slope = 0.0f;
        t.update(slope, dt, tau);
        now = t.choose(now, true);
        if (time < 60 && now == SIT_UPHILL) sawUphill = true;
        if (time > 60 && now == SIT_CREST) {
            sawCrest = true;
            crestSeconds += dt;
        }
    }
    check(sawUphill, "terrain: steady 14 deg slope -> uphill gait");
    char what[96];
    snprintf(what, sizeof what, "terrain: slope falling 14 -> 0 deg in 15 s -> crest gait (for %.0f s)", crestSeconds);
    check(sawCrest, what);
    check(now == SIT_FLAT, "terrain: back to the flat gait afterwards");
}

void tableChecks() {
    const SimGaitTable* t = simterrain::tableFor("PYPYP");
    check(t != nullptr && strcmp(t->config, "PYPYP") == 0, "tables: PYPYP has its own table");
    t = simterrain::tableFor("PYP");
    check(t != nullptr && strcmp(t->config, "PPYPP") == 0, "tables: an unknown pitch layout uses PPYPP");
    t = simterrain::tableFor("YYY");
    check(t != nullptr && strcmp(t->config, "YYPYY") == 0, "tables: an unknown yaw layout uses YYPYY");
    check(simterrain::tableFor("") == nullptr, "tables: no layout yet -> no table");
}

void waveChecks() {
    // caterpillar, CATERPILLAR_WAVE = +1: the hump must reach the tail pitch joint first, then the
    // middle one, then the head one (the simulation: tail -> head moves the snake head first)
    const float lag = 120.0f;
    float peak[5] = {0, 0, 0, 0, 0};   // phase (deg, 0..360) at which each joint is at its top
    for (int j = 0; j < 5; j += 2) {
        float best = -1e9f;
        for (int p = 0; p < 360; ++p) {
            const float a = simGaitAngle(SIM_MODE_VERTICAL, true, j, 30.0f, lag, rad(p), 0.0f, 1);
            if (a > best) {
                best = a;
                peak[j] = (float)p;
            }
        }
    }
    const float tailToMiddle = fmodf(peak[2] - peak[4] + 360.0f, 360.0f);
    const float middleToHead = fmodf(peak[0] - peak[2] + 360.0f, 360.0f);
    check(fabsf(tailToMiddle - 120.0f) < 1.5f && fabsf(middleToHead - 120.0f) < 1.5f,
          "wave: caterpillar hump goes tail -> middle -> head, 120 deg apart");
    check(simGaitAngle(SIM_MODE_VERTICAL, false, 1, 30.0f, lag, 1.0f, -10.0f, 1) == 0.0f,
          "wave: caterpillar leaves the yaw joints straight (steering is added by the motor sketch)");
    near(simGaitAngle(SIM_MODE_VERTICAL, true, 0, 0.0f, lag, 1.0f, -10.0f, 1), -10.0, 1e-5,
         "wave: the pitch offset is added to the pitch joints");
    // serpentine: head -> tail
    float y1 = 0, y3 = 0, bestY1 = -1e9f, bestY3 = -1e9f;
    for (int p = 0; p < 360; ++p) {
        const float a1 = simGaitAngle(SIM_MODE_LATERAL, false, 1, 30.0f, lag, rad(p), 0.0f, 1);
        const float a3 = simGaitAngle(SIM_MODE_LATERAL, false, 3, 30.0f, lag, rad(p), 0.0f, 1);
        if (a1 > bestY1) { bestY1 = a1; y1 = (float)p; }
        if (a3 > bestY3) { bestY3 = a3; y3 = (float)p; }
    }
    check(fabsf(fmodf(y3 - y1 + 360.0f, 360.0f) - 120.0f) < 1.5f, "wave: serpentine bend goes head -> tail");
}

// What the robot does with one gait of the table: the sensor sketch sends |amplitude|, |lag| and the
// pitch offset, the motor sketch makes the wave with CATERPILLAR_WAVE = +1.
// keep in step with python_gait() in compare_with_sim.py
void gait() {
    for (int t = 0; t < SIM_GAIT_TABLE_COUNT; ++t) {
        const SimGaitTable& table = SIM_GAIT_TABLES[t];
        const int n = (int)strlen(table.config);
        for (int s = 0; s < SIT_COUNT; ++s) {
            const SimGait& g = table.gaits[s];
            if (!g.valid) continue;
            const bool pitchWave = table.gaits[SIT_FLAT].amP != 0.0f;   // simMode() in the sensor sketch
            const int mode = pitchWave ? SIM_MODE_VERTICAL : SIM_MODE_LATERAL;
            const float amp = fabsf(pitchWave ? g.amP : g.amY);
            const float lag = fabsf(pitchWave ? g.phiP : g.phiY);
            // a negative amplitude in the table is the same wave half a cycle later
            const double shift = (pitchWave ? g.amP : g.amY) < 0 ? kPi : 0.0;
            for (int k = 0; k < 12; ++k) {
                printf("%s %s %d", table.config, SIM_SITUATION_NAMES[s], k);
                for (int j = 0; j < n; ++j)
                    printf(" %.4f", simGaitAngle(mode, table.config[j] == 'P', j, amp, lag,
                                                 (float)(2 * kPi * k / 12 + shift), g.offsetP, 1));
                printf("\n");
            }
        }
    }
}

// keep in step with python_choose() in compare_with_sim.py
void choose() {
    const char* configs[] = {"PPYPP", "YYPYY"};
    for (const char* config : configs) {
        const SimGaitTable* table = simterrain::tableFor(config);
        const bool crestValley = table->gaits[SIT_CREST].valid && table->gaits[SIT_VALLEY].valid;
        simterrain::Terrain t;
        for (int now = 0; now < SIT_COUNT; ++now) {
            if (!table->gaits[now].valid) continue;
            for (int i = 0; i < 42; ++i) {
                for (int j = 0; j < 30; ++j) {
                    t.slope = -20.5f + i;
                    t.bend = -14.5f + j;
                    printf("%s %s %.1f %.1f %s\n", config, SIM_SITUATION_NAMES[now], t.slope, t.bend,
                           SIM_SITUATION_NAMES[t.choose(now, crestValley)]);
                }
            }
        }
    }
}

// Same pseudo-random numbers as _Lcg in compare_with_sim.py
unsigned long long lcgState = 12345;
double rnd() {
    lcgState = (lcgState * 1103515245ULL + 12345ULL) % 2147483648ULL;
    return (double)lcgState / 2147483648.0;
}

// keep in step with python_slope() in compare_with_sim.py
void slope() {
    const char* configs[] = {"PYPYP", "PPYPP", "YYPYY"};
    lcgState = 12345;
    for (const char* config : configs) {
        const int n = (int)strlen(config);
        for (int k = 0; k < 200; ++k) {
            float joints[simterrain::MAX_JOINTS];
            for (int j = 0; j < n; ++j) joints[j] = (float)(-60.0 + 120.0 * rnd());
            const double p = (-40.0 + 80.0 * rnd()) * kPi / 180.0, r = (-30.0 + 60.0 * rnd()) * kPi / 180.0;
            const float up[3] = {(float)sin(p), (float)(cos(p) * sin(r)), (float)(cos(p) * cos(r))};
            const int part = k % 2 ? n : 0, dir = (k / 2) % 2 ? -1 : 1;
            float out = 0;
            simterrain::bodySlopeDeg(config, joints, n, up, part, dir, out);
            printf("%s %d %.4f\n", config, k, out);
        }
    }
}

// keep in step with python_terrain() in compare_with_sim.py
void terrain() {
    simterrain::Terrain t;
    for (int k = 0; k < 400; ++k) {
        const float s = (float)(12.0 * sin(k * 0.05) + (k > 200 ? 8.0 : 0.0));
        t.update(s, 0.25f, 20.0f);
        printf("%d %.4f %.4f\n", k, t.slope, t.bend);
    }
}

// keep in step with python_halves() in compare_with_sim.py
void halves() {
    const char* configs[] = {"PYPYP", "PPYPP", "YYPYY"};
    lcgState = 54321;
    for (const char* config : configs) {
        const int n = (int)strlen(config);
        for (int k = 0; k < 200; ++k) {
            float joints[simterrain::MAX_JOINTS];
            for (int j = 0; j < n; ++j) joints[j] = (float)(-50.0 + 100.0 * rnd());
            float up[2][3];
            for (int i = 0; i < 2; ++i) {
                const double p = (-30.0 + 60.0 * rnd()) * kPi / 180.0, r = (-20.0 + 40.0 * rnd()) * kPi / 180.0;
                up[i][0] = (float)sin(p);
                up[i][1] = (float)(cos(p) * sin(r));
                up[i][2] = (float)(cos(p) * cos(r));
            }
            float out = 0;
            simterrain::halvesBendDeg(config, joints, n, up[0], up[1], out);
            printf("%s %d %.4f\n", config, k, out);
        }
    }
    // the cycle average: a bend that steps and a wave rate that changes
    simterrain::CycleAverage c;
    for (int k = 0; k < 300; ++k) {
        const float hz = k < 100 ? 0.45f : (k < 200 ? 0.8f : 0.1f);
        const float x = (float)(20.0 * sin(k * 0.7) + (k > 150 ? 12.0 : 0.0));
        c.add(x, simterrain::cycleSamples(hz, 0.25f));
        printf("c %d %.4f\n", k, c.mean());
    }
}

// keep in step with python_recovery() in compare_with_sim.py: 640 samples of 0.25 s, gait amplitude
// 45 deg and lag 120 deg in both gaits
//   0-299   valley at 0.45 Hz, the body's shape only wobbling (stuck: tries change after change)
//   300-359 valley, the front half tilting up (progress: the change in use works and is kept)
//   360-559 hilltop at 0.8 Hz, stuck, the IR seeing nothing (the whole list, then bigger changes)
//   560-639 flat ground
// Prints: sample, state, head lift, wave share of the first/middle/last pitch joint, lag, direction.
void recovery() {
    simterrain::Recovery r;
    int sit = SIT_VALLEY;
    for (int k = 0; k < 640; ++k) {
        int want = k < 360 ? SIT_VALLEY : (k < 560 ? SIT_CREST : SIT_FLAT);
        if (want != sit) { r.stop(); sit = want; }
        const float hz = sit == SIT_VALLEY ? 0.45f : 0.8f;
        float front, rear, ir;
        if (sit == SIT_VALLEY) {
            front = (float)(10.0 + 0.5 * sin(k * 0.7) + (k >= 300 ? 0.3 * (k - 300) : 0.0));
            rear = (float)(-3.0 + 0.3 * sin(k * 1.3));
            ir = (float)(30.0 + 0.5 * sin(k * 0.9));
        } else {
            front = (float)(-10.0 + 0.4 * sin(k * 0.7));
            rear = (float)(8.0 + 0.4 * sin(k * 1.1));
            ir = NAN;
        }
        r.update(k * 0.25f, sit, hz, front, rear, ir);
        printf("%d %d %.2f %.3f %.3f %.3f %.2f %d\n", k, (int)r.state, r.headLiftDeg(), r.ampScale(0, 45.0f),
               r.ampScale(1, 45.0f), r.ampScale(2, 45.0f), r.lagDeg(120.0f), r.dir());
    }
}

// keep in step with python_irsteer() in compare_with_sim.py: 60 s of IR readings at 25 Hz. The head
// nods +-18 deg with the wave (0.45 Hz, then 0.8 Hz from 30 s, the motor board's phase running on), on flat
// ground and onto a 10 deg ramp over 20-25 s; no head IMU from 48 to 52 s. Level head: the walls give a
// difference of +8 cm (from 40 s: -12 cm); head down: the floor (both sides the same, 0); head up: over
// the walls (one side open, +-70 cm).
double irScriptTilt(int k) {
    const double t = k * 0.04;
    return t < 20 ? 0.0 : (t < 25 ? 2.0 * (t - 20) : 10.0);
}
double irScriptPitch(int k) {
    const double t = k * 0.04, cycles = t < 30 ? 0.45 * t : 0.45 * 30 + 0.8 * (t - 30);
    return irScriptTilt(k) + 18.0 * sin(2 * kPi * cycles);
}
double irScriptDiff(int k) {
    const double dev = irScriptPitch(k) - irScriptTilt(k);
    if (dev < -8.0) return 0.0;
    if (dev > 12.0) return (k / 7) % 2 ? 70.0 : -70.0;
    return k * 0.04 < 40 ? 8.0 : -12.0;
}
void irsteer() {
    simterrain::IrCycleSteer s;
    for (int k = 0; k < 1500; ++k) {
        const double t = k * 0.04;
        const float pitch = (t >= 48 && t < 52) ? NAN : (float)(round(irScriptPitch(k) * 100.0) / 100.0);
        s.add((float)t, t < 30 ? 0.45f : 0.8f, (float)irScriptDiff(k), pitch);
        printf("%d %.4f %d %d\n", k, s.diffCm(), (int)s.valid(), (int)s.level());
    }
}

// keep in step with python_foldback() in compare_with_sim.py: 30 s of one IR sensor at 25 Hz. The wall
// comes from 20 cm to 0.5 cm in 10 s, stays 4 s, goes back to 20 cm by 24 s; every wave cycle (2.2 s) the
// beam looks over the wall for 0.4 s (150 cm). The reading: the Sharp's curve with its fold-back below
// 6.5 cm (nothing above 300 cm).
double foldDistance(int k) {
    const double t = k * 0.04;
    if (fmod(t, 2.2) < 0.4) return 150.0;
    if (t < 10) return 20.0 - 1.95 * t;
    if (t < 14) return 0.5;
    if (t < 24) return 0.5 + 1.95 * (t - 14);
    return 20.0;
}
float foldReading(int k) {
    const double x = foldDistance(k);
    const double r = x >= 6.5 ? x : 6.5 * pow(6.5 / x, 1.2045);
    return r > 300.0 ? NAN : (float)(round(r * 100.0) / 100.0);
}
void foldback() {
    simterrain::IrFoldBack f;
    for (int k = 0; k < 750; ++k) {
        const float cm = f.cm(foldReading(k), 0.04f);
        printf("%d %.2f %d\n", k, isnan(cm) ? -1.0f : cm, (int)f.latched());
    }
}

void irsteerChecks() {
    {
        simterrain::IrFoldBack f;
        bool touchOk = true, awayOk = true;
        for (int k = 0; k < 750; ++k) {
            const float cm = f.cm(foldReading(k), 0.04f);
            const double x = foldDistance(k);
            // touching (< 1.5 cm): "very close". Between 1.5 and 2.5 cm the folded reading is 20-40 cm, the
            // same as a real wall 20-40 cm away: right after a look over the wall it is believed for ~0.3 s.
            if (x < 1.5 && cm != simterrain::irfold::CLOSE_CM) touchOk = false;
            if (k * 0.04 > 27 && x < 100 && fabsf(cm - (float)x) > 0.01f) awayOk = false;
        }
        check(touchOk, "IR fold-back: a wall touching the sensor (< 1.5 cm) reads far -> taken as very close (10 cm)");
        check(awayOk, "IR fold-back: back away from the wall -> the real reading again");
    }
    simterrain::IrCycleSteer s;
    check(!s.valid() && s.diffCm() == 0.0f, "IR steering: nothing read yet -> straight on");
    float worst = 0.0f;
    for (int k = 0; k < 1000; ++k) {   // flat, then ramp: the floor and over-the-wall readings must not count
        s.add(k * 0.04f, k * 0.04f < 30 ? 0.45f : 0.8f, (float)irScriptDiff(k), (float)irScriptPitch(k));
        // skipped: the first cycle, and one cycle (32 readings) after the wave rate changes at 30 s (the
        // window then holds half a cycle of the old wave: off by up to 26 cm for 0.3 s; only when the
        // operator moves the wave-rate slider)
        if (k > 60 && !(k >= 750 && k < 782)) worst = fmaxf(worst, fabsf(s.diffCm() - 8.0f));
    }
    near(worst, 0.0, 1.5, "IR steering: head nodding over floor and walls, flat and onto a ramp -> steers by the walls (+8 cm)");
    simterrain::IrCycleSteer every;
    float lo = 1e9f, hi = -1e9f;
    for (int k = 0; k < 1000; ++k) {   // the same readings, but steering by every one of them (no head IMU)
        every.add(k * 0.04f, 0.45f, (float)irScriptDiff(k), NAN);
        if (k > 60) { lo = fminf(lo, every.diffCm()); hi = fmaxf(hi, every.diffCm()); }
    }
    check(hi - lo > 5.0f, "IR steering: without the head IMU it averages every reading over a wave cycle");
}

void recoveryChecks() {
    using R = simterrain::Recovery;
    const auto stuckValley = [](R& r, int& k, int until) {   // nothing changes in the valley
        for (; k < until; ++k) r.update(k * 0.25f, SIT_VALLEY, 0.45f, 10.0f, -3.0f, 30.0f);
    };
    R r;
    int k = 0;
    for (; k < 80 && r.state == R::NONE; ++k) r.update(k * 0.25f, SIT_VALLEY, 0.45f, 10.0f, -3.0f, 30.0f);
    check(r.state == R::TRYING && r.candidate() == 0, "offset protocol: stuck in the valley -> tries the head lift");
    near(k, 36, 0.5, "offset protocol: after 4 wave cycles of samples (3 compared), 9 s at 0.45 Hz");
    check(r.headLiftDeg() == 20.0f && r.ampScale(0, 45) == 0.5f && r.ampScale(2, 45) == 1.0f && r.dir() == 1 &&
              r.frozen() && r.lagDeg(90) == 90,
          "offset protocol: head lift = first pitch joint +20 deg, half its wave, still forward, gait choice waits");
    const int started = k;
    for (; k < 200 && r.candidate() == 0; ++k) r.update(k * 0.25f, SIT_VALLEY, 0.45f, 10.0f, -3.0f, 30.0f);
    near(k - started, 36, 1.0, "offset protocol: each change tried for 4 wave cycles (36 samples at 0.45 Hz)");
    check(r.candidate() == 1 && r.lagDeg(90) == 70 && r.headLiftDeg() == 0 && r.ampScale(0, 45) == 1.0f,
          "offset protocol: no progress -> next change, lag 70 deg");
    for (; k < 400 && r.candidate() != 5; ++k) r.update(k * 0.25f, SIT_VALLEY, 0.45f, 10.0f, -3.0f, 30.0f);
    check(r.dir() == -1 && r.frozen(), "offset protocol: the sixth valley change backs off");
    for (; k < 800 && r.round() == 0; ++k) r.update(k * 0.25f, SIT_VALLEY, 0.45f, 10.0f, -3.0f, 30.0f);
    check(r.round() == 1 && r.candidate() == 0 && r.headLiftDeg() == 30.0f && fabsf(r.ampScale(0, 45) - 0.25f) < 1e-6f,
          "offset protocol: list done -> again from the start, every change 1.5x bigger");
    for (; k < 2000 && r.round() < 2; ++k) r.update(k * 0.25f, SIT_VALLEY, 0.45f, 10.0f, -3.0f, 30.0f);
    stuckValley(r, k, k + 2000);
    check(r.round() == 2, "offset protocol: at most 3 rounds");
    r.stop();
    check(r.state == R::NONE && r.headLiftDeg() == 0 && r.dir() == 1 && r.ampScale(1, 45) == 1.0f && r.lagDeg(120) == 120,
          "offset protocol: stop() -> normal gait");

    // progress during a change: kept, and tried first the next time
    R learn;
    k = 0;
    for (; k < 400 && learn.candidate() != 1; ++k) learn.update(k * 0.25f, SIT_VALLEY, 0.45f, 10.0f, -3.0f, 30.0f);
    float front = 10.0f;
    for (int i = 0; i < 60; ++i, ++k) learn.update(k * 0.25f, SIT_VALLEY, 0.45f, front += 0.3f, -3.0f, 30.0f);
    check(learn.state == R::KEEPING && learn.candidate() == 1 && !learn.frozen() && learn.lagDeg(90) == 70,
          "offset protocol: the shape moves -> the change is kept (and the gait choice may switch again)");
    learn.stop();
    for (int i = 0; i < 80 && learn.state == R::NONE; ++i, ++k) learn.update(k * 0.25f, SIT_VALLEY, 0.45f, front, -3.0f, 30.0f);
    check(learn.state == R::TRYING && learn.candidate() == 1, "offset protocol: stuck there again -> tries what worked first");

    R moving;
    for (int i = 0; i < 400; ++i) moving.update(i * 0.25f, SIT_VALLEY, 0.45f, 10.0f + 0.2f * i, -3.0f, 30.0f);
    check(moving.state == R::NONE, "offset protocol: shape changing -> not stuck");
    R crest;
    int j = 0;
    for (; j < 100 && crest.state == R::NONE; ++j) crest.update(j * 0.25f, SIT_CREST, 0.8f, -10.0f, 8.0f, NAN);
    check(crest.state == R::TRYING && crest.lagDeg(120) == 90 && crest.headLiftDeg() == 0,
          "offset protocol: stuck on a hilltop -> lag 90 first, no head lift");
    for (; j < 2000 && !(crest.round() == 2 && crest.candidate() == 3); ++j)
        crest.update(j * 0.25f, SIT_CREST, 0.8f, -10.0f, 8.0f, NAN);
    near(crest.ampScale(0, 45.0f), 50.0 / 45.0, 1e-5,
         "offset protocol: 'reach down in front' x2.25 would be 75 deg -> capped at 50 deg");
    R flat;
    for (int i = 0; i < 400; ++i) flat.update(i * 0.25f, SIT_FLAT, 0.45f, 0.0f, 0.0f, 50.0f);
    check(flat.state == R::NONE, "offset protocol: never on flat ground");
}

void halvesChecks() {
    // a straight snake lying on flat ground: no bend
    const float straight[5] = {0, 0, 0, 0, 0};
    const float level[3] = {0, 0, 1};
    float bend = 99;
    check(simterrain::halvesBendDeg("PYPYP", straight, 5, level, level, bend) && fabs(bend) < 1e-3,
          "halves: straight and level -> no bend");
    // the same snake bent up at the middle joint (U shape, both ends up 10 deg): a valley, bend 20 deg.
    // Head part tilted 10 deg nose up, tail part 10 deg tail up (that is nose down, seen from the tail).
    const float vee[5] = {0, 0, 20, 0, 0};
    const float headUp[3] = {sinf(rad(10)), 0, cosf(rad(10))};
    const float tailUp[3] = {sinf(rad(-10)), 0, cosf(rad(-10))};
    check(simterrain::halvesBendDeg("PYPYP", vee, 5, headUp, tailUp, bend) && bend > 15 && bend < 25,
          "halves: body bent up at the middle -> valley (bend > 0)");
    near(bend, 20.0, 1.0, "halves: valley of 2 x 10 deg");
    simterrain::CycleAverage c;
    for (int k = 0; k < 9; ++k) c.add(k % 2 ? 10.0f : -10.0f, 2);
    near(c.mean(), 0.0, 1e-4, "cycle average: keeps only the last cycle");
    check(simterrain::cycleSamples(0.45f, 0.25f) == 9, "cycle average: 0.45 Hz = 9 samples of 0.25 s");
}

}  // namespace

int main(int argc, char** argv) {
    const char* mode = argc > 1 ? argv[1] : "checks";
    if (strcmp(mode, "gait") == 0) {
        gait();
        return 0;
    }
    if (strcmp(mode, "choose") == 0) {
        choose();
        return 0;
    }
    if (strcmp(mode, "slope") == 0) {
        slope();
        return 0;
    }
    if (strcmp(mode, "terrain") == 0) {
        terrain();
        return 0;
    }
    if (strcmp(mode, "halves") == 0) {
        halves();
        return 0;
    }
    if (strcmp(mode, "recovery") == 0) {
        recovery();
        return 0;
    }
    if (strcmp(mode, "irsteer") == 0) {
        irsteer();
        return 0;
    }
    if (strcmp(mode, "foldback") == 0) {
        foldback();
        return 0;
    }
    slopeChecks();
    terrainChecks();
    halvesChecks();
    recoveryChecks();
    irsteerChecks();
    tableChecks();
    waveChecks();
    printf("%s\n", failures == 0 ? "all checks passed" : "SOME CHECKS FAILED");
    return failures == 0 ? 0 : 1;
}
