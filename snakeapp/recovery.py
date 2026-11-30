"""Getting unstuck: the offset protocol, an adaptive search over the gait of each module.

The gait choice (GaitController.choose_situation) reacts to the terrain only: on a hilltop it uses
the crest gait, in a valley the valley gait, and keeps it for as long as the terrain stays the same.
If that gait does not get the snake out, nothing changes: on the real robot in the demo the head dug
into the slope and kept digging, and an operator had to change the gait by hand.

This lets the robot do what the operator did: notice it is stuck, change the gait, see whether that
helped, and try something else if not, using only what the robot can sense.

  Progress. Moving over a hilltop or through a valley changes the body's shape against gravity: the
  slope of the front half and of the rear half of the body (from the two IMUs through the joint
  angles, as for the bend), and the distance the IR sensors see ahead. Each is averaged over whole
  wave cycles, so the wave's own motion cancels. No change in any of them over STUCK_CYCLES cycles
  in a crest or valley gait = stuck. (Only there: on a straight ramp the shape does not change even
  when the snake moves, and the robot has no distance sensor.)

  Search. Then it tries one change of the gait after the other (CANDIDATES), each for TRY_CYCLES wave
  cycles: the share of the wave of the front, middle and rear pitch joints separately, a bend of the
  head joint (head lift), the phase lag, or backing off. While a change is tried, the gait choice
  waits, so the change cannot switch the gait by itself. Then it measures how much the shape changed:
    - enough (MOVED): the change is kept while it keeps working, and remembered for this terrain, so
      the next time the snake is stuck there it is tried first;
    - not enough: the next change. When every change has been tried, the round starts again with the
      changes ESCALATE times bigger (up to MAX_ROUNDS), not the same ones again.
  A new gait (the terrain changed) ends the search; what worked is remembered.

Written to be ported to the sensor ESP32: the inputs are what its firmware has (the front/rear half
slopes from sampleSlope(), the IR readings), and the actions are orders it can send (amplitude,
lag, direction), plus per-joint amplitude shares and bends, which need more numbers in the order to the
motor board.
"""
import math
from collections import deque

D = math.radians

CHECK_PERIOD = 0.25            # s, with the gait choice (TERRAIN_MS)
STUCK_SITUATIONS = ('crest', 'valley')
STUCK_CYCLES = 3               # wave cycles between the two shapes compared (about 7 s at 0.45 Hz; 6 reacted
                               # 9-21 s after the snake stalled, 3 in 2-14 s with no runs lost, 2026-11-28)
FRONT_DEG = 2.0                # change in the front half's slope that counts as progress
REAR_DEG = 2.0                 # ... in the rear half's slope
IR_CM = 3.0                    # ... in the IR distance (only when the IR sees something)
IR_SEES_CM = 75.0              # nearer than this = the IR sees something
TRY_CYCLES = 4                 # wave cycles each change is tried for
BACK_CYCLES = 2                # wave cycles of backing off
ESCALATE = 1.5                 # each new round makes every change this much bigger
MAX_ROUNDS = 3
MAX_JOINT_DEG = 50.0           # no pitch joint's amplitude + bend beyond this (bigger tips the snake)

# The changes tried, in order, per terrain. Each: name, and any of
#   scale  (front, middle, rear): share of the wave of the first, the middle and the last pitch joint
#          (the changes grow by ESCALATE each round: a share of 1.3 becomes 1.45, ...)
#   lift   deg, extra bend of the first pitch joint (+ lifts the head)
#   lag    deg, the phase lag instead of the gait's
#   back   True: run the wave backwards for BACK_CYCLES, then go on with the next change
CANDIDATES = {
    'valley': [
        dict(name='head lift', lift=20.0, scale=(0.5, 1.0, 1.0)),
        dict(name='lag 70', lag=70.0),
        dict(name='push from the rear', scale=(0.8, 1.0, 1.3)),
        dict(name='head lift + lag 70', lift=20.0, scale=(0.5, 1.0, 1.0), lag=70.0),
        dict(name='bigger middle', scale=(1.0, 1.3, 1.0)),
        dict(name='back off', back=True),
        dict(name='push from the rear + lag 70', scale=(0.8, 1.0, 1.3), lag=70.0),
    ],
    'crest': [
        dict(name='lag 90', lag=90.0),
        dict(name='push from the rear', scale=(0.8, 1.0, 1.3)),
        dict(name='smaller middle', scale=(1.0, 0.7, 1.0)),
        dict(name='reach down in front', scale=(1.3, 1.0, 1.0)),
        dict(name='back off', back=True),
        dict(name='push from the rear + lag 90', scale=(0.8, 1.0, 1.3), lag=90.0),
    ],
}


def _grow(value, neutral, factor):
    """value moved `factor` times as far from `neutral`."""
    return neutral + (value - neutral) * factor


class Recovery:
    """The offset protocol for one GaitController (sensing='robot')."""

    def __init__(self, controller):
        self.c = controller
        self.samples = deque()     # (front, rear, ir) every CHECK_PERIOD; ir None = sees nothing
        self.situation = None
        self.state = None          # None, 'trying' (a change on test) or 'keeping' (a change that works)
        self.candidate = None      # index of the change in use
        self.round = 0
        self.tried = 0             # changes tried in this round
        self.step_started = None
        self.base = None           # shape one cycle into the change
        self.learned = {}          # terrain -> the change that worked last time
        self.events = []           # (time, situation, what) for the logs and the summary

    # -- what the robot measures -----------------------------------------------------------------
    def _k(self):
        """0.25 s samples in one wave cycle (cycleSamples)."""
        return max(1, int(round(1.0 / (self.c.hz * CHECK_PERIOD))))

    def _cycle_mean(self, back=0):
        """Mean (front, rear, ir) over one wave cycle that ended `back` samples ago."""
        k = self._k()
        n = len(self.samples)
        if n < back + k:
            return None
        window = [self.samples[i] for i in range(n - back - k, n - back)]
        front = sum(s[0] for s in window) / k
        rear = sum(s[1] for s in window) / k
        irs = [s[2] for s in window if s[2] is not None]
        ir = sum(irs) / len(irs) if len(irs) * 2 > k else None   # sees something most of the cycle
        return front, rear, ir

    @staticmethod
    def moved(now, then):
        if now is None or then is None:
            return True
        if abs(now[0] - then[0]) >= FRONT_DEG or abs(now[1] - then[1]) >= REAR_DEG:
            return True
        if now[2] is not None and then[2] is not None and abs(now[2] - then[2]) >= IR_CM:
            return True
        return False

    @property
    def frozen(self):
        """True while a change is on test: the gait choice waits, so the change (a head lift tilts the
        head IMU, backing off reads the slope backwards) cannot switch the gait by itself."""
        return self.state == 'trying'

    @property
    def label(self):
        """What it is doing now, for the logs."""
        if self.state is None:
            return ''
        name = CANDIDATES[self.situation][self.candidate]['name']
        return '{} {}{}'.format('trying' if self.state == 'trying' else 'keeping', name,
                                ' (x{:.2g})'.format(ESCALATE ** self.round) if self.round else '')

    # -- the protocol ------------------------------------------------------------------------------
    def update(self, time, front, rear, ir_cm):
        """Every CHECK_PERIOD, after the gait choice. front, rear: the half slopes in degrees (None if
        an IMU is missing); ir_cm: the nearer IR reading (None without IR sensors)."""
        situation = self.c.situation
        if situation != self.situation:
            self.situation = situation
            self.samples.clear()
        if front is None or rear is None:
            return
        ir = ir_cm if ir_cm is not None and ir_cm < IR_SEES_CM else None
        self.samples.append((front, rear, ir))
        k = self._k()
        while len(self.samples) > (STUCK_CYCLES + 1) * k:
            self.samples.popleft()

        if self.state is None:
            if situation in STUCK_SITUATIONS and len(self.samples) >= (STUCK_CYCLES + 1) * k:
                if not self.moved(self._cycle_mean(0), self._cycle_mean(STUCK_CYCLES * k)):
                    self.events.append((time, situation, 'stuck'))
                    self.round, self.tried = 0, 0
                    self._try(time, self.learned.get(situation, 0))
            return

        change = CANDIDATES[situation][self.candidate]
        back = change.get('back', False)
        cycles = BACK_CYCLES if back else TRY_CYCLES
        elapsed = (time - self.step_started) * self.c.hz   # wave cycles
        if not back and self.base is None and elapsed >= 1.0:
            self.base = self._cycle_mean(0)   # one cycle in: the change's own effect has settled
        if elapsed < cycles:
            return
        if not back and self.base is not None and self.moved(self._cycle_mean(0), self.base):
            if self.state == 'trying':
                self.events.append((time, situation, 'works: ' + self.label.split(' ', 1)[1]))
                self.learned[situation] = self.candidate
            self.state = 'keeping'
            self.step_started, self.base = time, None    # keep it while it works, check again
            return
        if self.state == 'keeping':                       # it stopped working: search on
            self.events.append((time, situation, 'stopped working'))
        self._next(time)

    def _next(self, time):
        """The next change in the list; a new, bigger round after the last one."""
        changes = CANDIDATES[self.situation]
        self.tried += 1
        if self.tried >= len(changes):
            self.tried = 0
            self.round = min(self.round + 1, MAX_ROUNDS - 1)
            self.events.append((time, self.situation, 'round {}: bigger changes'.format(self.round + 1)))
        self._try(time, (self.candidate + 1) % len(changes))

    def _try(self, time, index):
        self._undo()
        changes = CANDIDATES.get(self.situation)
        if not changes:
            return
        self.candidate = index
        self.state = 'trying'
        self.step_started = time
        self.base = None
        change = changes[index]
        factor = ESCALATE ** self.round
        if change.get('back'):
            self.c.reverse()
        else:
            self._apply(change, factor)
        self.events.append((time, self.situation, self.label))

    def _apply(self, change, factor):
        """Set the change, `factor` times as big, on the controller."""
        c = self.c
        n = len(c.snake.modules)
        pitch = [i for i in range(n) if c.is_pitch(i)]
        if c.head != 0:
            pitch = pitch[::-1]   # from the leading end
        scales, offsets = [1.0] * n, [0.0] * n
        front, middle, rear = change.get('scale', (1.0, 1.0, 1.0))
        for rank, i in enumerate(pitch):
            share = front if rank == 0 else (rear if rank == len(pitch) - 1 else middle)
            scales[i] = max(0.0, _grow(share, 1.0, factor))
        if change.get('lift') and pitch:
            offsets[pitch[0]] = D(change['lift'] * factor)
        # keep every pitch joint within MAX_JOINT_DEG (amplitude + bend)
        base_am = abs(c.gaits[c.situation].get('am_p', 0.0))
        for i in pitch:
            room = D(MAX_JOINT_DEG) - abs(offsets[i])
            if base_am * scales[i] > room and base_am > 0:
                scales[i] = max(0.0, room / base_am)
        c.set_joint_mods(scales, offsets)
        if change.get('lag'):
            base_lag = abs(c.gaits[c.situation].get('phi_p', 0.0))
            lag = _grow(D(change['lag']), base_lag, factor)
            c.set_override(dict(phi_p=max(D(30), min(D(170), lag))))

    def _undo(self):
        if self.state is not None and self.candidate is not None:
            if CANDIDATES[self.situation][self.candidate].get('back'):
                self.c.reverse()
        self.c.set_joint_mods(None, None)
        self.c.set_override(None)

    def stop(self, time, why):
        """End the search (the gait is about to change, or it is switched off). What worked stays
        remembered."""
        if self.state is not None:
            self._undo()
            self.events.append((time, self.situation, 'end: ' + why))
        self.state = None
        self.candidate = None
        self.base = None
        self.samples.clear()
