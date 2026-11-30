// SIM: what the simulation reads straight from the world (GaitController.measure_terrain and
// choose_situation in snakeapp/gait_controller.py), worked out on the robot from the IMUs and the
// joint angles. Plain C++ with no Arduino calls, so firmware/test can check it on a PC.
#pragma once
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "sim_gaits.h"

namespace simterrain {

const int MAX_JOINTS = 8;

struct V3 { float x, y, z; };
struct M3 { float m[3][3]; };

inline M3 mul(const M3& a, const M3& b) {
  M3 r;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      r.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j];
  return r;
}

inline M3 transpose(const M3& a) {
  M3 r;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) r.m[i][j] = a.m[j][i];
  return r;
}

inline V3 apply(const M3& a, V3 v) {
  return {a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z,
          a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
          a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z};
}

// How the body part behind a joint is turned relative to the part in front of it.
// Pitch + lifts the far end of the rear part (concave, U shape); - makes a hilltop shape.
inline M3 jointRotation(bool pitch, float angleDeg) {
  const float a = angleDeg * 0.0174532925f, c = cosf(a), s = sinf(a);
  if (pitch) return {{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}};
  return {{{c, -s, 0}, {s, c, 0}, {0, 0, 1}}};
}

// Slope (degrees) of the line from the trailing joint to the leading joint: + = leading end higher.
// This is the simulation's "slope", which it measures from the positions of the first and last module.
//   types      one letter per joint from the head: 'P' pitch, 'Y' yaw (as the motor board reports)
//   jointDeg   joint angles in degrees, as the motor board reports them
//   up         which way is up, in the frame of the body part that carries the IMU
//              (x toward the head, y to the left, z up); any length
//   imuPart    that body part: 0 = the head (in front of joint 0), k = between joint k-1 and joint k,
//              n = the tail
//   travelDir  +1 = crawling head first, -1 = tail first (the tail is then the leading end)
// Returns false if the input cannot be used.
//   first, last  chainSlopeDeg only: the line from joint `last` to joint `first` instead of the whole
//                body (bodySlopeDeg = joints 0 .. n-1)
inline bool chainSlopeDeg(const char* types, const float* jointDeg, int n, const float up[3], int imuPart,
                          int travelDir, int first, int last, float& slopeDeg) {
  if (n < 1 || n > MAX_JOINTS || imuPart < 0 || imuPart > n) return false;
  if (first < 0 || last > n - 1 || (n > 1 && first >= last)) return false;
  const float un = sqrtf(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
  if (un < 1e-3f) return false;
  const V3 u = {up[0] / un, up[1] / un, up[2] / un};

  // how every body part is turned, seen from the IMU's part
  M3 part[MAX_JOINTS + 1];
  part[imuPart] = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
  for (int k = imuPart + 1; k <= n; ++k)
    part[k] = mul(part[k - 1], jointRotation(types[k - 1] == 'P', jointDeg[k - 1]));
  for (int k = imuPart - 1; k >= 0; --k)
    part[k] = mul(part[k + 1], transpose(jointRotation(types[k] == 'P', jointDeg[k])));

  // joint positions: part k (1..n-1) runs from joint k-1 back to joint k. The modules are equally
  // long, so the length does not matter for the angle.
  V3 line = {0, 0, 0};   // from joint `last` to joint `first`
  for (int k = first + 1; k <= last; ++k) {
    const V3 back = apply(part[k], {-1, 0, 0});
    line = {line.x - back.x, line.y - back.y, line.z - back.z};
  }
  if (n == 1) line = apply(part[0], {1, 0, 0});   // one joint: use the head's direction
  if (travelDir < 0) line = {-line.x, -line.y, -line.z};

  const float rise = line.x * u.x + line.y * u.y + line.z * u.z;
  const V3 flat = {line.x - rise * u.x, line.y - rise * u.y, line.z - rise * u.z};
  slopeDeg = atan2f(rise, sqrtf(flat.x * flat.x + flat.y * flat.y + flat.z * flat.z)) * 57.2957795f;
  return true;
}

inline bool bodySlopeDeg(const char* types, const float* jointDeg, int n, const float up[3], int imuPart,
                         int travelDir, float& slopeDeg) {
  return chainSlopeDeg(types, jointDeg, n, up, imuPart, travelDir, 0, n - 1, slopeDeg);
}

// The crest/valley "bend" from the two halves of the body (the default, SIM_BEND_FROM_HALVES):
// the slope of the front half (head IMU through joints 0 .. middle) minus the slope of the rear half
// (tail IMU through joints middle .. last). Front higher than the rear line = the ground bends up under
// the snake = a valley (> 0); lower = a hilltop (< 0). The bend of the ground does not depend on the
// way the snake crawls, so both halves are measured toward the head whatever travelDir is.
// Returns false if either IMU's answer cannot be used.
inline bool halvesBendDeg(const char* types, const float* jointDeg, int n, const float upHead[3],
                          const float upTail[3], float& bendDeg) {
  if (n < 2) return false;
  const int mid = n / 2;
  float front, rear;
  if (!chainSlopeDeg(types, jointDeg, n, upHead, 0, 1, 0, mid, front)) return false;
  if (!chainSlopeDeg(types, jointDeg, n, upTail, n, 1, mid, n - 1, rear)) return false;
  bendDeg = front - rear;
  return true;
}

// The wave bends the body up and down as it runs, which adds to the halves' bend. Averaged over
// exactly one wave cycle that bending cancels and the ground's bend is left. This keeps the last
// cycle of 0.25 s averages (simulation: robot_sensing.CycleAverage).
struct CycleAverage {
  static const int MAX = 64;   // 16 s of 0.25 s samples: a wave cycle at 0.0625 Hz
  float v[MAX];
  int n = 0, head = 0;

  void reset() { n = head = 0; }

  // add one sample and keep the last `keep` of them
  void add(float x, int keep) {
    if (keep < 1) keep = 1;
    if (keep > MAX) keep = MAX;
    v[head] = x;
    head = (head + 1) % MAX;
    if (n < MAX) ++n;
    if (n > keep) n = keep;
  }

  bool valid() const { return n > 0; }

  float mean() const {
    float sum = 0.0f;
    for (int i = 1; i <= n; ++i) sum += v[(head - i + MAX) % MAX];
    return n ? sum / n : 0.0f;
  }
};

// How many samples, dt seconds apart, make one wave cycle at waveHz
inline int cycleSamples(float waveHz, float dt) {
  if (waveHz <= 0.0f || dt <= 0.0f) return 1;
  const int k = (int)(1.0f / waveHz / dt + 0.5f);
  return k < 1 ? 1 : k;
}

// Filtered slope and ground bend, and the gait choice.
struct Terrain {
  float slope = 0.0f;   // degrees, + = uphill
  float bend = 0.0f;    // degrees: < 0 the ground falls away (hilltop), > 0 it rises (valley)
  bool valid = false;

  void reset() {
    valid = false;
    slope = bend = slow_ = 0.0f;
  }

  // Call every 0.25 s with the slope measured since the last call.
  // This also gives the older bend (SIM_BEND_FROM_HALVES = false): how much the slope has changed,
  // the slope minus its own slow average (time constant bendTau seconds). Tested in the simulation it
  // missed most valleys: the snake climbs onto a ramp so slowly that the average keeps up, and while
  // it is stuck the bend fades to zero. With the halves rule the caller overwrites `bend`.
  void update(float measuredSlopeDeg, float dt, float bendTau) {
    if (!valid) {
      slope = slow_ = measuredSlopeDeg;
      bend = 0.0f;
      valid = true;
      return;
    }
    slope = 0.8f * slope + 0.2f * measuredSlopeDeg;   // as measure_terrain
    float k = dt / bendTau;
    if (k > 1.0f) k = 1.0f;
    slow_ += (slope - slow_) * k;
    bend = slope - slow_;
  }

  // GaitController.choose_situation
  int choose(int now, bool crestAndValley) const {
    const float s = slope, b = bend;
    if (crestAndValley) {
      if (b < -SIM_BEND_ON_DEG || (now == SIT_CREST && b < -SIM_BEND_OFF_DEG)) return SIT_CREST;
      if (b > SIM_BEND_ON_DEG || (now == SIT_VALLEY && b > SIM_BEND_OFF_DEG)) return SIT_VALLEY;
    }
    if (s > SIM_SLOPE_ON_DEG) return SIT_UPHILL;
    if (s < -SIM_SLOPE_ON_DEG) return SIT_DOWNHILL;
    if (fabsf(s) < SIM_SLOPE_OFF_DEG) return SIT_FLAT;
    if (now == SIT_FLAT || now == SIT_UPHILL || now == SIT_DOWNHILL) return now;
    return s > 0 ? SIT_UPHILL : SIT_DOWNHILL;
  }

 private:
  float slow_ = 0.0f;
};

// The offset protocol: an adaptive search over the gait of each module (snakeapp/recovery.py, the same
// numbers, changes and order; compare_with_sim.py checks it step by step).
//   Stuck: in a crest or valley gait, the front-half slope, the rear-half slope and the IR distance
//   (each averaged over one wave cycle) have not changed for STUCK_CYCLES cycles.
//   Then it tries one change after the other (VALLEY / CREST below), each for TRY_CYCLES cycles, while
//   the gait choice waits (frozen()). A change after which the shape moved enough is kept while it keeps
//   working, and remembered for that terrain (tried first next time). When the whole list has been tried,
//   the next round makes every change ESCALATE times bigger (up to MAX_ROUNDS), not the same again.
//   A new gait ends the search (stop()); what worked stays remembered.
// Call update() every 0.25 s after the gait choice, with the slopes of the front and rear half of the body
// (degrees, averaged since the last call) and the nearer IR reading (cm, NAN if none). Read the actions with
// lagDeg(), headLiftDeg(), ampScale(), dir() and frozen().
namespace rec {
const float CHECK_S       = 0.25f;   // s between calls
const int   STUCK_CYCLES  = 3;       // wave cycles between the two shapes compared (about 7 s at 0.45 Hz)
const float FRONT_DEG     = 2.0f;    // change in the front half's slope that counts as progress
const float REAR_DEG      = 2.0f;
const float IR_CM         = 3.0f;
const float IR_SEES_CM    = 75.0f;   // nearer = the IR sees something
const int   TRY_CYCLES    = 4;       // wave cycles each change is tried for
const int   BACK_CYCLES   = 2;       // wave cycles of backing off
const float ESCALATE      = 1.5f;    // each new round makes every change this much bigger
const int   MAX_ROUNDS    = 3;
const float MAX_JOINT_DEG = 50.0f;   // no pitch joint's amplitude + bend beyond this (bigger tips the snake)
const float MIN_LAG_DEG   = 30.0f;
const float MAX_LAG_DEG   = 170.0f;
const int   MAX = 320;               // samples kept: (STUCK_CYCLES + 1) cycles at 0.18 Hz and up

// One change of the gait. front/middle/rear: share of the wave of the first, the middle and the last
// pitch joint (1 = as the gait). lift: extra bend of the first pitch joint, deg (+ lifts the head).
// lag: the phase lag instead of the gait's, deg (0 = the gait's). back: run the wave backwards for
// BACK_CYCLES, then go on with the next change.
struct Change {
  const char* name;
  float front, middle, rear, lift, lag;
  bool back;
};
const Change VALLEY[] = {
  {"head lift",                   0.5f, 1.0f, 1.0f, 20.0f,  0.0f, false},
  {"lag 70",                      1.0f, 1.0f, 1.0f,  0.0f, 70.0f, false},
  {"push from the rear",          0.8f, 1.0f, 1.3f,  0.0f,  0.0f, false},
  {"head lift + lag 70",          0.5f, 1.0f, 1.0f, 20.0f, 70.0f, false},
  {"bigger middle",               1.0f, 1.3f, 1.0f,  0.0f,  0.0f, false},
  {"back off",                    1.0f, 1.0f, 1.0f,  0.0f,  0.0f, true},
  {"push from the rear + lag 70", 0.8f, 1.0f, 1.3f,  0.0f, 70.0f, false},
};
const Change CREST[] = {
  {"lag 90",                      1.0f, 1.0f, 1.0f,  0.0f, 90.0f, false},
  {"push from the rear",          0.8f, 1.0f, 1.3f,  0.0f,  0.0f, false},
  {"smaller middle",              1.0f, 0.7f, 1.0f,  0.0f,  0.0f, false},
  {"reach down in front",         1.3f, 1.0f, 1.0f,  0.0f,  0.0f, false},
  {"back off",                    1.0f, 1.0f, 1.0f,  0.0f,  0.0f, true},
  {"push from the rear + lag 90", 0.8f, 1.0f, 1.3f,  0.0f, 90.0f, false},
};
const int VALLEY_N = sizeof(VALLEY) / sizeof(VALLEY[0]);
const int CREST_N = sizeof(CREST) / sizeof(CREST[0]);

// value moved `factor` times as far from `neutral`
inline float grow(float value, float neutral, float factor) { return neutral + (value - neutral) * factor; }
}  // namespace rec

struct Recovery {
  enum State { NONE = 0, TRYING, KEEPING };   // KEEPING = a change that works
  State state = NONE;
  int situation = -1;
  int events = 0;            // counts what happened (stuck, trying, works, ...), for the serial log
  char what[96] = "";        // what happened in the last update() that changed `events`

  Recovery() {
    for (int i = 0; i < SIT_COUNT; ++i) learned_[i] = -1;
  }

  void update(float nowS, int sit, float waveHz, float frontDeg, float rearDeg, float irCm) {
    hz_ = waveHz > 0.01f ? waveHz : 0.01f;
    noted_ = false;
    if (sit != situation) { situation = sit; n_ = 0; }
    if (isnan(frontDeg) || isnan(rearDeg)) return;
    const float ir = (!isnan(irCm) && irCm < rec::IR_SEES_CM) ? irCm : NAN;
    push(frontDeg, rearDeg, ir);
    const int k = cycleK();
    while (n_ > (rec::STUCK_CYCLES + 1) * k) n_--;   // keep the newest (the ring overwrites the oldest)

    if (state == NONE) {
      if (changeCount() > 0 && n_ >= (rec::STUCK_CYCLES + 1) * k) {
        float now[3], then[3];
        if (cycleMean(0, now) && cycleMean(rec::STUCK_CYCLES * k, then) && !moved(now, then)) {
          note("stuck");
          round_ = 0;
          tried_ = 0;
          const int learned = (sit >= 0 && sit < SIT_COUNT) ? learned_[sit] : -1;
          tryChange(nowS, learned >= 0 ? learned : 0);
        }
      }
      return;
    }
    const rec::Change& c = change();
    const float cycles = (float)(c.back ? rec::BACK_CYCLES : rec::TRY_CYCLES);
    const float elapsed = (nowS - stepS_) * hz_;   // wave cycles
    if (!c.back && !haveBase_ && elapsed >= 1.0f) haveBase_ = cycleMean(0, base_);   // its own effect settled
    if (elapsed < cycles) return;
    float now[3];
    if (!c.back && haveBase_ && (!cycleMean(0, now) || moved(now, base_))) {
      if (state == TRYING) {
        note("works: ");
        appendName();
        learned_[situation] = candidate_;
      }
      state = KEEPING;                 // keep it while it works, check again
      stepS_ = nowS;
      haveBase_ = false;
      return;
    }
    if (state == KEEPING) note("stopped working");
    next(nowS);
  }

  // End the search (the gait is about to change, or it is switched off). What worked stays remembered.
  void stop() {
    state = NONE;
    haveBase_ = false;
    n_ = 0;
  }

  // the actions (normal values when not searching)
  bool active() const { return state != NONE; }
  int dir() const { return active() && change().back ? -1 : 1; }
  // while a change is on test the gait choice waits: a head lift tilts the head IMU and backing off reads
  // the slope backwards, so the change would switch the gait by itself
  bool frozen() const { return state == TRYING; }
  // the phase lag to send; normal = the gait's |lag|
  float lagDeg(float normal) const {
    if (!active() || change().back || change().lag <= 0.0f) return normal;
    const float lag = rec::grow(change().lag, normal, factor_);
    return lag < rec::MIN_LAG_DEG ? rec::MIN_LAG_DEG : (lag > rec::MAX_LAG_DEG ? rec::MAX_LAG_DEG : lag);
  }
  // extra bend of the first pitch joint, deg (+ lifts the head)
  float headLiftDeg() const {
    if (!active() || change().back) return 0.0f;
    return change().lift * factor_;
  }
  // share of the wave of the first (part 0), middle (1) or last (2) pitch joint. baseAmpDeg = the gait's
  // amplitude: no joint gets more than MAX_JOINT_DEG of amplitude + bend.
  float ampScale(int part, float baseAmpDeg) const {
    if (!active() || change().back) return 1.0f;
    const rec::Change& c = change();
    float s = rec::grow(part == 0 ? c.front : (part == 1 ? c.middle : c.rear), 1.0f, factor_);
    if (s < 0.0f) s = 0.0f;
    const float room = rec::MAX_JOINT_DEG - (part == 0 ? fabsf(headLiftDeg()) : 0.0f);
    const float base = fabsf(baseAmpDeg);
    if (base > 0.0f && base * s > room) s = room / base > 0.0f ? room / base : 0.0f;
    return s;
  }

  int candidate() const { return candidate_; }
  int round() const { return round_; }
  // "trying head lift", "keeping lag 70 (x1.5)", or "" when not searching
  void label(char* out, int size) const {
    if (!active()) {
      if (size > 0) out[0] = 0;
      return;
    }
    char x[16] = "";
    if (round_ > 0) snprintf(x, sizeof x, " (x%.2g)", factor_);
    snprintf(out, size, "%s %s%s", state == TRYING ? "trying" : "keeping", change().name, x);
  }

 private:
  float f_[rec::MAX], r_[rec::MAX], i_[rec::MAX];
  int head_ = 0, n_ = 0;
  int candidate_ = 0, round_ = 0, tried_ = 0;
  int learned_[SIT_COUNT];   // terrain -> the change that worked last time (-1 = none yet)
  float hz_ = 0.5f, stepS_ = 0.0f, factor_ = 1.0f, base_[3];
  bool haveBase_ = false, noted_ = false;

  const rec::Change* changes() const { return situation == SIT_VALLEY ? rec::VALLEY : rec::CREST; }
  int changeCount() const {
    return situation == SIT_VALLEY ? rec::VALLEY_N : (situation == SIT_CREST ? rec::CREST_N : 0);
  }
  const rec::Change& change() const { return changes()[candidate_]; }

  // the next change in the list; a new, bigger round after the last one
  void next(float nowS) {
    const int count = changeCount();
    if (++tried_ >= count) {
      tried_ = 0;
      round_ = round_ + 1 < rec::MAX_ROUNDS ? round_ + 1 : rec::MAX_ROUNDS - 1;
      note("bigger changes");
    }
    tryChange(nowS, (candidate_ + 1) % count);
  }
  void tryChange(float nowS, int index) {
    candidate_ = index;
    state = TRYING;
    stepS_ = nowS;
    haveBase_ = false;
    factor_ = powf(rec::ESCALATE, (float)round_);
    char l[64];
    label(l, sizeof l);
    note(l);
  }
  void note(const char* text) {
    const size_t used = noted_ ? strlen(what) : 0;
    snprintf(what + used, sizeof(what) - used, "%s%s", noted_ ? ", " : "", text);
    noted_ = true;
    events++;
  }
  void appendName() {
    char l[64];
    label(l, sizeof l);
    const char* name = strchr(l, ' ');   // without "trying "
    const size_t used = strlen(what);
    snprintf(what + used, sizeof(what) - used, "%s", name ? name + 1 : l);
  }

  int cycleK() const {
    int k = (int)(1.0f / (hz_ * rec::CHECK_S) + 0.5f);
    if (k < 1) k = 1;
    if ((rec::STUCK_CYCLES + 1) * k > rec::MAX) k = rec::MAX / (rec::STUCK_CYCLES + 1);
    return k;
  }
  void push(float f, float r, float i) {
    f_[head_] = f; r_[head_] = r; i_[head_] = i;
    head_ = (head_ + 1) % rec::MAX;
    if (n_ < rec::MAX) n_++;
  }
  // mean (front, rear, ir) over one wave cycle that ended `back` samples ago; ir NAN unless seen
  // most of that cycle
  bool cycleMean(int back, float out[3]) const {
    const int k = cycleK();
    if (n_ < back + k) return false;
    float f = 0, r = 0, i = 0;
    int seen = 0;
    for (int j = 0; j < k; j++) {
      const int idx = ((head_ - 1 - back - j) % rec::MAX + rec::MAX) % rec::MAX;
      f += f_[idx]; r += r_[idx];
      if (!isnan(i_[idx])) { i += i_[idx]; seen++; }
    }
    out[0] = f / k; out[1] = r / k; out[2] = (seen * 2 > k) ? i / seen : NAN;
    return true;
  }
  static bool moved(const float now[3], const float then[3]) {
    if (fabsf(now[0] - then[0]) >= rec::FRONT_DEG || fabsf(now[1] - then[1]) >= rec::REAR_DEG) return true;
    if (!isnan(now[2]) && !isnan(then[2]) && fabsf(now[2] - then[2]) >= rec::IR_CM) return true;
    return false;
  }
};

// IR auto-steer that ignores the wave (2026-11-28; snakeapp/head_sensors.py IrCycleSteer, the same).
// The IR sensors sit on the head, and the head nods with the caterpillar wave (about +-18 deg): head down,
// the beams hit the floor ~25 cm ahead; level, they see the walls; head up, they look over the walls. So
// each reading jumps every wave cycle, the left/right difference jumps with it and the steering twitched
// from side to side (seen in the simulation, 0.2-0.3 s swings of 5-10 deg). This keeps only the readings
// taken while the head is within LEVEL_DEG of its own average pitch over the last wave cycle (the head
// IMU; relative to the average, so it works on a ramp and with an IMU offset), and steers by their mean
// over the last wave cycle. No level reading in the last cycle: the last value is held.
// Call add() at every IR reading; steer with AUTO_KP * diffCm().
namespace irsteer {
const float LEVEL_DEG = 6.0f;   // the beams (about 7 cm up) reach the walls ~50 cm away: they hit the floor
                                // below about -8 deg and pass over the 20 cm walls above about +15 deg
const int   MAX = 256;          // readings kept: 10 s at 25 Hz, one wave cycle down to 0.1 Hz
}

struct IrCycleSteer {
  // diffCm: right minus left, as auto-steer clamps them (cm); headPitchDeg: the head IMU's pitch (NAN if none)
  void add(float nowS, float waveHz, float diffCm, float headPitchDeg) {
    t_[head_] = nowS; d_[head_] = diffCm; p_[head_] = headPitchDeg;
    head_ = (head_ + 1) % irsteer::MAX;
    if (n_ < irsteer::MAX) n_++;
    const float window = 1.0f / (waveHz > 0.1f ? waveHz : 0.1f);
    float pitchSum = 0.0f;
    int pitchN = 0, m = 0;
    for (; m < n_; ++m) {                                  // the last wave cycle, newest first
      const int i = idx(m);
      if (nowS - t_[i] >= window) break;
      if (!isnan(p_[i])) { pitchSum += p_[i]; pitchN++; }
    }
    const float mean = pitchN ? pitchSum / pitchN : NAN;
    float sum = 0.0f;
    int n = 0;
    for (int j = 0; j < m; ++j) {
      const int i = idx(j);
      if (isnan(mean) || isnan(p_[i]) || fabsf(p_[i] - mean) <= irsteer::LEVEL_DEG) { sum += d_[i]; n++; }
    }
    if (n) { diff_ = sum / n; valid_ = true; }             // else: hold the last
    level_ = isnan(mean) || isnan(headPitchDeg) || fabsf(headPitchDeg - mean) <= irsteer::LEVEL_DEG;
  }
  bool valid() const { return valid_; }
  float diffCm() const { return valid_ ? diff_ : 0.0f; }   // right minus left, cm
  bool level() const { return level_; }                    // the newest reading was used
  void reset() { n_ = 0; valid_ = false; diff_ = 0.0f; level_ = true; }

 private:
  float t_[irsteer::MAX], d_[irsteer::MAX], p_[irsteer::MAX];
  int head_ = 0, n_ = 0;
  float diff_ = 0.0f;
  bool valid_ = false, level_ = true;
  int idx(int back) const { return ((head_ - 1 - back) % irsteer::MAX + irsteer::MAX) % irsteer::MAX; }
};

// The Sharp sensor's fold-back, for the IR steering (2026-11-28; head_sensors.py IrFoldBack, the same).
// Closer than about 6.5 cm its reading rises again: touching a wall it reads 60-250 cm or nothing, and
// the steering turned INTO that wall ("the right side is open"). A reading cannot tell, but the history
// can: a sensor that read under NEAR_CM a moment ago and now suddenly reads far (over FAR_CM, or
// nothing) is taken to be very close (CLOSE_CM) until a believable reading (under EXIT_CM) comes back.
// "A moment ago": the lowest recent reading, allowed to rise RISE_CMPS per second.
namespace irfold {
const float NEAR_CM   = 20.0f;
const float FAR_CM    = 40.0f;
const float EXIT_CM   = 30.0f;
const float RISE_CMPS = 5.0f;
const float CLOSE_CM  = 10.0f;   // IR_MIN_CM: the closest the steering uses
}

struct IrFoldBack {
  // rawCm: one sensor's reading (NAN = nothing seen); dtS: time since the last reading
  float cm(float rawCm, float dtS) {
    const float far = isnan(rawCm) ? 1e9f : rawCm;
    if (latched_) {
      if (!isnan(rawCm) && rawCm < irfold::EXIT_CM) latched_ = false;
    } else if (recentMin_ < irfold::NEAR_CM && far > irfold::FAR_CM) {
      latched_ = true;
    }
    const float risen = recentMin_ + irfold::RISE_CMPS * dtS;
    recentMin_ = far < risen ? far : risen;
    return latched_ ? irfold::CLOSE_CM : rawCm;
  }
  bool latched() const { return latched_; }

 private:
  float recentMin_ = 1e9f;
  bool latched_ = false;
};

// gaits_for(): the table for a joint layout such as "PYPYP", else the closest one
inline const SimGaitTable* tableFor(const char* types) {
  if (types == nullptr || types[0] == 0) return nullptr;
  for (int i = 0; i < SIM_GAIT_TABLE_COUNT; ++i)
    if (strcmp(SIM_GAIT_TABLES[i].config, types) == 0) return &SIM_GAIT_TABLES[i];
  int pitch = 0, yaw = 0;
  for (const char* c = types; *c; ++c) {
    if (*c == 'P') ++pitch;
    if (*c == 'Y') ++yaw;
  }
  const char* closest = yaw > pitch ? "YYPYY" : "PPYPP";
  for (int i = 0; i < SIM_GAIT_TABLE_COUNT; ++i)
    if (strcmp(SIM_GAIT_TABLES[i].config, closest) == 0) return &SIM_GAIT_TABLES[i];
  return nullptr;
}

}  // namespace simterrain
