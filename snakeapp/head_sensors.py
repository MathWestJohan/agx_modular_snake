"""The robot's head sensors in the simulation: the two Sharp IR distance sensors and the line camera.

The real robot's head carries:
  - two Sharp GP2Y0A21 IR distance sensors, front left and front right (10-80 cm). The sensor ESP32
    reads them every 40 ms and smooths them (snake_sensors.ino: readAnalogSensors). With
    "Auto-steer (IR)" on it steers by their difference (steerTarget).
  - an M5Stack Timer Camera X looking ahead and down at the floor. It finds the coloured tape line
    in two bands of its picture and sends the line position 20 times a second
    (old_esp32_code/snake_camera_line.ino: detectLine, sendLine). With "Follow line" on, the sensor
    ESP32 turns that into steering (snake_sensors.ino: handleCamera).
Both are simulated here: what they see by ray casting against the course (the boxes the scene is
built from, and the tape line on the floor), the Sharp's voltage curve, the camera's picture bands.
The ESP32 code that processes the readings is copied line by line, so the simulated robot steers
the way the real one does. RobotSteering adds the motor board's steering ramp (snake_motor.ino).

Where the sensors sit on the head and which way they point is not measured: the mounting constants
below are estimates, and the steering results depend on them.

AGX Sensor (agxSensor) is used where it has the robot's kind of sensor:
  - the IMUs: agxSensor.Accelerometer (snakeapp/robot_sensing.py, IMU_MODEL = 'agx');
  - the camera: agxSensor.Camera renders the picture and the camera's own code finds the tape in it
    (AgxLineCamera). It renders through the graphics backend, so it runs in the viewer and in
    record_clip.py --camera agx, not in the windowless runs; those use LineCamera, which works out where
    the tape falls in the picture from the camera's pose. On a 40 s maze run the two agreed on whether
    the line is in view in 688 of 714 pictures (the other 26: only the rendered picture showed the
    tape's edge), and on its position to 0.08 rms (picture -1 .. +1).
  - AGX Sensor has no IR distance sensor (its only ray sensor is a lidar, which the robot does not
    have), so each Sharp sensor is one ray cast against the course here (CourseGeometry.ray).
"""
import math
import os

import agx

# -- Sharp GP2Y0A21 and the sensor ESP32 (snake_sensors.ino) ------------------------------------------
SENSOR_PERIOD = 0.040       # s, SENSOR_MS: the IR sensors are read 25 times a second
IR_MIN_CM, IR_MAX_CM = 10.0, 80.0
IR_ALPHA = 0.3              # smoothing per reading
AUTO_KP = 1.0               # IR auto-steer: deg of steering per cm of left/right difference
MAX_STEER_DEG = 60.0        # steering limit of the sensor board (dashboard and IR)
SIM_BIG_WAVE_STEER_DEG = 10.0   # steering limit in the crest and valley gaits
# The sensor: its output voltage rises as the distance falls, down to about 6.5 cm, and below that
# falls again, so something very close reads as further away (the firmware cannot tell).
IR_PEAK_CM = 6.5
IR_NO_HIT_CM = 150.0        # nothing within this: the reading of a far wall
IR_NOISE_CM = 0.0           # electrical noise, cm rms (not known; off)
# Mounting (estimates, not measured): ahead of the first joint along the head, out from the centre
# line, above the module axis, m; each beam turned IR_YAW_DEG outward from straight ahead and
# IR_PITCH_DEG up (both relative to the head). The head's nose is 0.147 m ahead of the first joint.
IR_FORWARD = 0.125
IR_SIDE = 0.022
IR_UP = 0.015
IR_YAW_DEG = 30.0
IR_PITCH_DEG = 0.0

# -- the line camera (snake_camera_line.ino) -----------------------------------------------------------
CAMERA_PERIOD = 0.050       # s, SEND_MS: line data 20 times a second
GRID_W, GRID_H = 80, 60     # the picture is searched on an 80 x 60 grid
FAR_ROW0, NEAR_ROW0 = 15, 35   # rows 0-14 ignored, 15-34 the "far" band, 35-59 the "near" band
NEAR_WEIGHT = 0.6           # steer = 0.6 * near + 0.4 * far
ROW_STEP = 2                # simulate every 2nd grid row (enough for a line)
MIN_BAND_ROWS = 2           # rows with tape needed for a band to count as seen (MIN_BAND_PIXELS = 6)
# The tape is only found where it is wide enough in the 80-pixel grid: a line about one pixel wide does not
# survive the camera's speck filter and 6-pixel minimum. Without this the simulated camera saw the maze's
# tape from the top of the first hill, 2-3 m away over the second hill, and switched on the maze gait.
TAPE_WIDTH = 0.025          # m (estimate)
MIN_TAPE_PIXELS = 1.5       # grid pixels wide: about 1.4 m at most
# The camera (estimates): the Timer Camera X's OV3660 has a 66.5 deg diagonal field of view, about
# 54 x 42 deg in the 4:3 picture. Mounted on top of the head; tilted down so that, with the head
# level, the centre of the picture meets the floor CAMERA_VIEW_AHEAD ahead of the camera.
CAMERA_HFOV_DEG = 54.0
CAMERA_VFOV_DEG = 42.0
CAMERA_FORWARD = 0.150   # at the front of the head (its nose is 0.147 ahead of the first joint); further back the head itself fills the picture
CAMERA_UP = 0.030
CAMERA_VIEW_AHEAD = 0.15
CAMERA_MAX_VIEW = 2.0       # m; floor further away than this is not searched
# The sensor ESP32's line steering (handleCamera)
LINE_KP = 50.0              # deg of steering when the line is at the picture edge
LINE_MAX_STEER_DEG = 30.0
LINE_SIGN = 1.0
LINE_SMOOTH = 0.3
LINE_HOLD = 0.300           # s: line lost, keep the last steering this long ...
LINE_RETURN = 0.1           # ... then ease back to straight
SIM_MAZE_LINE_S = 5.0       # line seen in the last 5 s = in the maze (the maze gait)

# -- the motor board (snake_motor.ino) -----------------------------------------------------------------
STEER_RATE_DPS = 30.0       # the steering moves at most this fast
MOTOR_MAX_STEER_DEG = 60.0


def volts_to_cm(v):
    """voltsToCm: the firmware's GP2Y0A21 curve. NaN if the voltage is too low to mean anything."""
    if v < 0.15:
        return math.nan
    return 27.728 * v ** -1.2045


def sharp_volts(cm):
    """The sensor's output voltage for something `cm` away: the firmware's curve turned around, and
    below IR_PEAK_CM falling linearly to 0 V (the fold-back of the real sensor)."""
    if cm >= IR_PEAK_CM:
        return (27.728 / cm) ** (1.0 / 1.2045)
    peak = (27.728 / IR_PEAK_CM) ** (1.0 / 1.2045)
    return peak * max(cm, 0.0) / IR_PEAK_CM


def smooth_nan(prev, now, alpha):
    """smoothNan"""
    if math.isnan(now):
        return math.nan
    if math.isnan(prev):
        return now
    return prev + alpha * (now - prev)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def ir_diff_cm(left_cm, right_cm):
    """Right minus left, as auto-steer clamps the readings (10-80 cm, nothing seen = 80)."""
    l = IR_MAX_CM if math.isnan(left_cm) else clamp(left_cm, IR_MIN_CM, IR_MAX_CM)
    r = IR_MAX_CM if math.isnan(right_cm) else clamp(right_cm, IR_MIN_CM, IR_MAX_CM)
    return r - l


def ir_steer_deg(left_cm, right_cm):
    """steerTarget() with auto-steer on and SIM_IR_CYCLE_STEER off: + = turn right, toward the more
    open side, from the latest readings."""
    return clamp(AUTO_KP * ir_diff_cm(left_cm, right_cm), -MAX_STEER_DEG, MAX_STEER_DEG)


# IR auto-steer that ignores the wave (SIM_IR_CYCLE_STEER in snake_sensors.ino, IrCycleSteer in
# sim_terrain.h; compare_with_sim.py checks they agree). The head nods with the wave (about +-18 deg), so
# the IR beams hit the floor, the walls and nothing (over the walls) in turn every wave cycle, and steering
# by every reading twitched the snake from side to side. Only the readings taken while the head is within
# IR_LEVEL_DEG of its own average pitch over the last wave cycle (head IMU) count, averaged over the last
# wave cycle; with none, the last value is held. False = steer by every reading (as before 2026-11-28).
IR_CYCLE_STEER = True
IR_LEVEL_DEG = 6.0   # the beams (~7 cm up) reach the walls ~50 cm away: floor below ~-8 deg, over the walls above ~+15
IR_CYCLE_MAX = 256   # readings kept (10 s at 25 Hz)
# AUTO_KP_CYCLE: its gain. Every reading it uses is a real wall reading, and the cycle average reacts
# ~1 s later: at AUTO_KP (1 deg/cm) the snake weaved from wall to wall every 4 s (2026-11-28).
IR_CYCLE_KP = 0.35

# The Sharp's fold-back for the IR steering (IrFoldBack in sim_terrain.h): touching a wall a sensor reads
# far (60-250 cm or nothing), and the steering turned into the wall. A sensor that read under
# FOLD_NEAR_CM a moment ago (its lowest recent reading, allowed to rise FOLD_RISE_CMPS) and now reads
# over FOLD_FAR_CM or nothing counts as FOLD_CLOSE_CM until a reading under FOLD_EXIT_CM comes back.
FOLD_NEAR_CM, FOLD_FAR_CM, FOLD_EXIT_CM = 20.0, 40.0, 30.0
FOLD_RISE_CMPS = 5.0
FOLD_CLOSE_CM = 10.0


class IrFoldBack:
    """IrFoldBack of sim_terrain.h, for one sensor."""

    def __init__(self):
        self.recent_min = 1e9
        self.latched = False

    def cm(self, raw_cm, dt):
        far = 1e9 if math.isnan(raw_cm) else raw_cm
        if self.latched:
            if not math.isnan(raw_cm) and raw_cm < FOLD_EXIT_CM:
                self.latched = False
        elif self.recent_min < FOLD_NEAR_CM and far > FOLD_FAR_CM:
            self.latched = True
        self.recent_min = min(far, self.recent_min + FOLD_RISE_CMPS * dt)
        return FOLD_CLOSE_CM if self.latched else raw_cm


class IrCycleSteer:
    """IrCycleSteer of sim_terrain.h: the left/right IR difference over the level readings of the last
    wave cycle."""

    def __init__(self):
        self.samples = []   # (time, diff cm, head pitch deg or nan), newest last
        self.diff = 0.0
        self.valid = False
        self.level = True

    def add(self, now, wave_hz, diff_cm, head_pitch_deg):
        self.samples.append((now, diff_cm, head_pitch_deg))
        if len(self.samples) > IR_CYCLE_MAX:
            del self.samples[0]
        window = 1.0 / max(wave_hz, 0.1)
        recent = []
        for s in reversed(self.samples):
            if now - s[0] >= window:
                break
            recent.append(s)
        pitches = [p for _, _, p in recent if not math.isnan(p)]
        mean = sum(pitches) / len(pitches) if pitches else math.nan
        used = [d for _, d, p in recent
                if math.isnan(mean) or math.isnan(p) or abs(p - mean) <= IR_LEVEL_DEG]
        if used:
            self.diff = sum(used) / len(used)
            self.valid = True
        self.level = math.isnan(mean) or math.isnan(head_pitch_deg) or abs(head_pitch_deg - mean) <= IR_LEVEL_DEG

    def diff_cm(self):
        return self.diff if self.valid else 0.0

    def steer_deg(self):
        return clamp(IR_CYCLE_KP * self.diff_cm(), -MAX_STEER_DEG, MAX_STEER_DEG)


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _unit(a):
    n = math.sqrt(_dot(a, a))
    return (a[0] / n, a[1] / n, a[2] / n)


def _vec(v):
    return (v.x(), v.y(), v.z())


class CourseGeometry:
    """What the head sensors can see: the course's boxes (floor, ramps, maze walls) and the tape
    lines on the floor. `boxes` is a list of (agxCollide.Geometry, half extents) that the scene fills
    as it builds; `tapes` a list of polylines [(x, y), ...] on the floor (z = 0). Read on first use,
    after the scene is built (the course does not move)."""

    def __init__(self, boxes, tapes):
        self._boxes_in = boxes
        self.tapes = tapes
        self._boxes = None

    def boxes(self):
        if self._boxes is None:
            self._boxes = []
            for geometry, half in self._boxes_in:
                frame = geometry.getFrame()
                axes = [_vec(frame.transformVectorToWorld(agx.Vec3(*a))) for a in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
                centre = _vec(geometry.getPosition())
                radius = math.sqrt(sum(h * h for h in half))
                self._boxes.append((centre, axes, tuple(half), radius))
        return self._boxes

    def ray(self, origin, direction, max_range):
        """Distance (m) along the unit vector `direction` from `origin` to the first box it meets, or
        None within max_range. 0 if the origin is inside a box."""
        best = None
        for centre, axes, half, radius in self.boxes():
            rel = _sub(origin, centre)
            if math.sqrt(_dot(rel, rel)) - radius > (max_range if best is None else best):
                continue
            t0, t1 = 0.0, max_range if best is None else best
            hit = True
            for axis, h in zip(axes, half):
                o = _dot(rel, axis)
                d = _dot(direction, axis)
                if abs(d) < 1e-12:
                    if abs(o) > h:
                        hit = False
                        break
                    continue
                a, b = (-h - o) / d, (h - o) / d
                if a > b:
                    a, b = b, a
                t0, t1 = max(t0, a), min(t1, b)
                if t0 > t1:
                    hit = False
                    break
            if hit:
                best = t0
        return best


class HeadFrame:
    """Points and directions on the head, in (forward, left, up) metres from the first joint. Calibrated
    once, with the snake straight and level and facing +x, like the robot's IMU calibration."""

    def __init__(self, body):
        self.body = body
        frame = body.getFrame()
        self.f = _vec(frame.transformVectorToLocal(agx.Vec3(1, 0, 0)))
        self.l = _vec(frame.transformVectorToLocal(agx.Vec3(0, 1, 0)))
        self.u = _vec(frame.transformVectorToLocal(agx.Vec3(0, 0, 1)))

    def _local(self, forward, left, up):
        return agx.Vec3(*(self.f[i] * forward + self.l[i] * left + self.u[i] * up for i in range(3)))

    def point(self, forward, left, up):
        return _vec(self.body.getFrame().transformPointToWorld(self._local(forward, left, up)))

    def vector(self, forward, left, up):
        return _vec(self.body.getFrame().transformVectorToWorld(self._local(forward, left, up)))


class SharpIr:
    """One Sharp GP2Y0A21 on the head, as read and smoothed by the sensor ESP32. side +1 = left."""

    def __init__(self, head, course, side, rng=None):
        self.head = head
        self.course = course
        self.rng = rng
        yaw, pitch = math.radians(IR_YAW_DEG) * side, math.radians(IR_PITCH_DEG)
        self.mount = (IR_FORWARD, side * IR_SIDE, IR_UP)
        self.direction = (math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), math.sin(pitch))
        self.cm = math.nan        # irLeftCm / irRightCm: what the firmware works with
        self.raw_cm = math.nan    # the latest single reading
        self.true_cm = math.nan   # the real distance along the beam (for the logs)

    def read(self):
        origin = self.head.point(*self.mount)
        direction = _unit(self.head.vector(*self.direction))
        hit = self.course.ray(origin, direction, IR_NO_HIT_CM / 100.0)
        self.true_cm = IR_NO_HIT_CM if hit is None else 100.0 * hit
        cm = self.true_cm
        if IR_NOISE_CM and self.rng is not None:
            cm += self.rng.gauss(0.0, IR_NOISE_CM)
        self.raw_cm = volts_to_cm(sharp_volts(cm))   # one reading, before the smoothing
        self.cm = smooth_nan(self.cm, self.raw_cm, IR_ALPHA)


class LineCamera:
    """The line camera: detectLine() + sendLine() of the camera, then handleCamera() of the sensor
    ESP32 (the line steering) and its "line seen lately" for the maze gait."""

    def __init__(self, head, course):
        self.head = head
        self.course = course
        height = head.point(CAMERA_FORWARD, 0.0, CAMERA_UP)[2]   # above the floor, head level
        tilt = math.atan2(height, CAMERA_VIEW_AHEAD)
        c, s = math.cos(tilt), math.sin(tilt)
        self.axis = (c, 0.0, -s)      # optical axis, in head (forward, left, up)
        self.up = (s, 0.0, c)         # picture up
        self.right = (0.0, -1.0, 0.0)
        self.tx = math.tan(math.radians(CAMERA_HFOV_DEG) / 2)
        self.ty = math.tan(math.radians(CAMERA_VFOV_DEG) / 2)
        # what the camera sends: L,seen,steer,near,far,nearSeen,farSeen
        self.seen = self.near_seen = self.far_seen = False
        self.near_pos = self.far_pos = self.steer = 0.0
        # the sensor ESP32
        self.line_steer_deg = 0.0
        self.last_seen = -math.inf

    def _tape_near(self, cam):
        reach = CAMERA_MAX_VIEW + 0.1
        for tape in self.course.tapes:
            for (x0, y0), (x1, y1) in zip(tape[:-1], tape[1:]):
                dx, dy = x1 - x0, y1 - y0
                length2 = dx * dx + dy * dy
                t = clamp(((cam[0] - x0) * dx + (cam[1] - y0) * dy) / length2, 0.0, 1.0) if length2 else 0.0
                if math.hypot(cam[0] - (x0 + t * dx), cam[1] - (y0 + t * dy)) < reach:
                    return True
        return False

    def _floor(self, cam, d):
        """Where the ray from the camera along d meets the floor (z = 0), or None."""
        if d[2] > -1e-6:
            return None
        t = -cam[2] / d[2]
        if t > CAMERA_MAX_VIEW * 2:
            return None
        return (cam[0] + t * d[0], cam[1] + t * d[1])

    def frame(self):
        """detectLine(): find the tape in the far and near bands of the picture."""
        cam = self.head.point(CAMERA_FORWARD, 0.0, CAMERA_UP)
        positions = {'far': [], 'near': []}
        if self._tape_near(cam):
            f = self.head.vector(*self.axis)
            u = self.head.vector(*self.up)
            r = self.head.vector(*self.right)
            for gy in range(FAR_ROW0, GRID_H, ROW_STEP):
                band = 'far' if gy < NEAR_ROW0 else 'near'
                v = (gy + 0.5) / GRID_H * 2.0 - 1.0           # -1 top of the picture, +1 bottom
                edges = []
                for side in (-1.0, 1.0):
                    d = tuple(f[i] + side * self.tx * r[i] - v * self.ty * u[i] for i in range(3))
                    edges.append(self._floor(cam, d))
                if None in edges:
                    continue
                (ax, ay), (bx, by) = edges
                xs = []
                for tape in self.course.tapes:
                    for (px, py), (qx, qy) in zip(tape[:-1], tape[1:]):
                        # where the picture row's line on the floor crosses this piece of tape
                        ex, ey, sx, sy = bx - ax, by - ay, qx - px, qy - py
                        den = ex * sy - ey * sx
                        if abs(den) < 1e-12:
                            continue
                        a = ((px - ax) * sy - (py - ay) * sx) / den
                        b = ((px - ax) * ey - (py - ay) * ex) / den
                        if not (0.0 <= a <= 1.0 and 0.0 <= b <= 1.0):
                            continue
                        point = (ax + a * ex, ay + a * ey, 0.0)
                        rel = _sub(point, cam)
                        depth = _dot(rel, f)
                        if depth <= 0:
                            continue
                        x = _dot(rel, r) / depth / self.tx       # -1 left edge of the picture, +1 right
                        if abs(x) > 1.0:
                            continue
                        dist = math.sqrt(_dot(rel, rel))
                        if TAPE_WIDTH / dist / (2 * self.tx / GRID_W) < MIN_TAPE_PIXELS:
                            continue                               # too thin to find at this distance
                        hit = self.course.ray(cam, _unit(rel), dist)
                        if hit is not None and hit < dist - 0.01:   # a wall or a ramp in the way
                            continue
                        xs.append(x)
                if xs:
                    positions[band].append(sum(xs) / len(xs))
        self.far_seen = len(positions['far']) >= MIN_BAND_ROWS
        self.near_seen = len(positions['near']) >= MIN_BAND_ROWS
        self.far_pos = sum(positions['far']) / len(positions['far']) if self.far_seen else 0.0
        self.near_pos = sum(positions['near']) / len(positions['near']) if self.near_seen else 0.0
        self.seen = self.near_seen or self.far_seen
        if self.near_seen and self.far_seen:
            self.steer = NEAR_WEIGHT * self.near_pos + (1 - NEAR_WEIGHT) * self.far_pos
        elif self.near_seen:
            self.steer = self.near_pos
        elif self.far_seen:
            self.steer = self.far_pos
        else:
            self.steer = 0.0

    def message(self, time):
        """handleCamera(): the sensor ESP32's line steering, once per camera message."""
        if self.seen:
            self.last_seen = time
            target = clamp(LINE_SIGN * LINE_KP * clamp(self.steer, -1.0, 1.0), -LINE_MAX_STEER_DEG, LINE_MAX_STEER_DEG)
            self.line_steer_deg += LINE_SMOOTH * (target - self.line_steer_deg)
        elif time - self.last_seen > LINE_HOLD:
            self.line_steer_deg += LINE_RETURN * (0.0 - self.line_steer_deg)

    def in_maze(self, time):
        """inMaze(): the camera has seen the tape line in the last SIM_MAZE_LINE_S."""
        return time - self.last_seen < SIM_MAZE_LINE_S


# -- the camera as AGX Sensor renders it (needs a graphics backend: the viewer, or record_clip.py) -----
# The camera's own tape detection (snake_camera_line.ino: isTape, the speck filter, findInBand)
MIN_BRIGHTNESS = 60          # r+g+b below this = too dark to judge
TAPE_TOLERANCE = 0.10        # START_TOLERANCE: how close to the picked colour mix
TAPE_MIN_SAT = 30            # START_MIN_SAT: how colourful a pixel must be (grey floor ~0-20)
MIN_BAND_PIXELS = 6
TAPE_COLOR = (0.1, 0.35, 0.9)   # the tape's colour in the scene (course_scene draws it)
CAMERA_FOCAL = 1.88e-3       # m; with the sensor size below it gives the fields of view above


class AgxLineCamera(LineCamera):
    """The line camera with its picture from AGX Sensor's camera (agxSensor.Camera, 80 x 60 colour
    pixels, 20 a second, on the head), searched for the tape with the camera's own code: the colour
    mix of every pixel against the picked tape colour, the speck filter, and the mean position of
    the tape pixels in the far and near bands. The rest (handleCamera, inMaze) is LineCamera's.
    AGX Sensor's camera renders through the graphics backend, so this only works in the viewer or in
    record_clip.py, not in the windowless runs (headless_course.py), which use LineCamera."""

    def __init__(self, head, course):
        super().__init__(head, course)
        import agxSensor
        import snakeapp
        environment = agxSensor.Environment.getOrCreate(snakeapp.sim())
        # the camera looks along its x axis, z up, picture right = -y (checked): in the head's body frame
        tilt = math.atan2(self.up[0], self.up[2])   # the tilt LineCamera worked out
        c, s = math.cos(tilt), math.sin(tilt)
        f, l, u = head.f, head.l, head.u
        x = [c * f[i] - s * u[i] for i in range(3)]
        z = [s * f[i] + c * u[i] for i in range(3)]
        p = [CAMERA_FORWARD * f[i] + CAMERA_UP * u[i] for i in range(3)]
        matrix = agx.AffineMatrix4x4(x[0], x[1], x[2], 0.0, l[0], l[1], l[2], 0.0, z[0], z[1], z[2], 0.0,
                                     p[0], p[1], p[2], 1.0)
        self.frame_node = agx.Frame()
        self.frame_node.setParent(head.body.getFrame())
        self.frame_node.setLocalMatrix(matrix)
        width = 2 * CAMERA_FOCAL * math.tan(math.radians(CAMERA_HFOV_DEG) / 2)
        height = 2 * CAMERA_FOCAL * math.tan(math.radians(CAMERA_VFOV_DEG) / 2)
        lens = agxSensor.CameraLensSingleElement(CAMERA_FOCAL, 2.0)
        cmos = agxSensor.CameraCMOSSensor(agx.Vec2(width, height), agx.Vec2i(320, 240), 100.0, 5.6e-3)
        self.agx_camera = agxSensor.Camera(self.frame_node, agxSensor.CameraModel(lens, cmos))
        environment.add(self.agx_camera)
        self.output = agxSensor.CameraColorOutput()
        self.output.setResolution(agx.Vec2i(GRID_W, GRID_H))
        self.output.setConstantCapture(1.0 / CAMERA_PERIOD)
        self.agx_camera.getOutputHandler().add(1, self.output)
        # The tape colour is picked from the first picture that shows it, as the operator does by
        # tapping the tape on the camera's page (pickColour): the rendered colour mix differs from the
        # scene's colour (lighting), by 0.18 against the 0.10 tolerance.
        self.target = None
        self.images = 0
        self.mask = None
        self._image = (False, False, False, 0.0, 0.0, 0.0)   # the last picture's result
        self.geometric_seen, self.geometric_steer = False, 0.0  # what LineCamera says, to compare

    def pick_colour(self, pixels):
        """pickColour(), as the operator's tap on the tape: the mean colour mix of the clearly tape-
        coloured pixels (strongly coloured, closest to the tape's hue: the scene has grey floor, brown
        walls and the tape). Nothing picked while none are in the picture."""
        tr, tg, tb = TAPE_COLOR
        mixes = []
        for q in pixels:
            r, g, b = int(q[0]), int(q[1]), int(q[2])
            total = r + g + b
            if total < MIN_BRIGHTNESS or max(r, g, b) - min(r, g, b) < 2 * TAPE_MIN_SAT:
                continue
            dominant = max((r, 'r'), (g, 'g'), (b, 'b'))[1]
            if dominant != max((tr, 'r'), (tg, 'g'), (tb, 'b'))[1]:
                continue
            mixes.append((r / total, g / total, b / total))
        if len(mixes) >= 4 * MIN_BAND_PIXELS:
            self.target = [sum(m[i] for m in mixes) / len(mixes) for i in range(3)]

    def is_tape(self, r, g, b):
        """isTape()"""
        total = r + g + b
        if total < MIN_BRIGHTNESS:
            return False
        if max(r, g, b) - min(r, g, b) < TAPE_MIN_SAT:
            return False
        t = self.target
        return abs(r / total - t[0]) + abs(g / total - t[1]) + abs(b / total - t[2]) < TAPE_TOLERANCE

    def frame(self):
        """detectLine() on the newest picture (the last result stays until a new one arrives)."""
        LineCamera.frame(self)   # the geometric answer, kept for comparison
        self.geometric_seen, self.geometric_steer = self.seen, self.steer
        (self.seen, self.near_seen, self.far_seen, self.near_pos, self.far_pos, self.steer) = self._image
        if not self.output.hasUnreadData():
            return
        pixels = self.output.view4U8()
        if len(pixels) != GRID_W * GRID_H:
            return
        self.images += 1
        if self.target is None:
            self.pick_colour(pixels)
            if self.target is None:
                return
        dump = os.environ.get('SNAKE_CAMERA_DUMP')   # folder: save every 20th picture as PNG (debugging)
        if dump and self.images % 20 == 1:
            from PIL import Image
            picture = Image.new('RGB', (GRID_W, GRID_H))
            picture.putdata([(int(q[0]), int(q[1]), int(q[2])) for q in pixels])
            picture.resize((GRID_W * 4, GRID_H * 4), Image.NEAREST).save(
                os.path.join(dump, 'camera_{:04d}.png'.format(self.images)))
        raw = [self.is_tape(int(q[0]), int(q[1]), int(q[2])) for q in pixels]
        mask = [False] * (GRID_W * GRID_H)
        for gy in range(GRID_H):
            for gx in range(GRID_W):
                i = gy * GRID_W + gx
                if not raw[i]:
                    continue
                n = (gx > 0 and raw[i - 1]) + (gx < GRID_W - 1 and raw[i + 1]) + \
                    (gy > 0 and raw[i - GRID_W]) + (gy < GRID_H - 1 and raw[i + GRID_W])
                mask[i] = n >= 2
        self.mask = mask

        def band(y0, y1):   # findInBand()
            xs = [x for y in range(y0, y1) for x in range(GRID_W) if mask[y * GRID_W + x]]
            seen = len(xs) >= MIN_BAND_PIXELS
            return seen, ((sum(xs) / len(xs)) + 0.5) / GRID_W * 2.0 - 1.0 if seen else 0.0

        self.far_seen, self.far_pos = band(FAR_ROW0, NEAR_ROW0)
        self.near_seen, self.near_pos = band(NEAR_ROW0, GRID_H)
        self.seen = self.near_seen or self.far_seen
        if self.near_seen and self.far_seen:
            self.steer = NEAR_WEIGHT * self.near_pos + (1 - NEAR_WEIGHT) * self.far_pos
        elif self.near_seen:
            self.steer = self.near_pos
        elif self.far_seen:
            self.steer = self.far_pos
        else:
            self.steer = 0.0
        self._image = (self.seen, self.near_seen, self.far_seen, self.near_pos, self.far_pos, self.steer)


# How the camera is simulated: 'geometric' (LineCamera: where the tape line falls in the picture,
# worked out from the camera's pose; any run) or 'agx' (AgxLineCamera: AGX Sensor renders the picture and
# the camera's own code finds the tape in it; only with a graphics backend).
CAMERA_MODEL = 'geometric'


class HeadSensors:
    """Both IR sensors and the camera of one snake, read at the firmware's rates."""

    def __init__(self, snake, course, rng=None):
        head = HeadFrame(snake.modules[0].bracket)   # the head is bolted to the first module's arm
        self.left = SharpIr(head, course, +1, rng)
        self.right = SharpIr(head, course, -1, rng)
        self.camera = AgxLineCamera(head, course) if CAMERA_MODEL == 'agx' else LineCamera(head, course)
        self.head = head
        self.ir_cycle = IrCycleSteer()
        self.fold_left, self.fold_right = IrFoldBack(), IrFoldBack()
        self.steer_left_cm = self.steer_right_cm = math.nan   # irSteerLeftCm / irSteerRightCm
        self._ir_due = 0.0
        self._camera_due = 0.0

    def head_pitch_true(self):
        """The head's real pitch, deg (+ = nose up): when there is no simulated head IMU."""
        f = self.head.vector(1.0, 0.0, 0.0)
        return math.degrees(math.asin(clamp(f[2] / math.sqrt(_dot(f, f)), -1.0, 1.0)))

    def update(self, time, head_pitch_deg=None, wave_hz=0.5):
        """head_pitch_deg: the head IMU's pitch as the firmware has it (None: the true head pitch);
        wave_hz: the wave rate (the order's frequency)."""
        if time >= self._ir_due:
            self._ir_due = time + SENSOR_PERIOD
            self.left.read()
            self.right.read()
            self.steer_left_cm = smooth_nan(self.steer_left_cm, self.fold_left.cm(self.left.raw_cm, SENSOR_PERIOD),
                                            IR_ALPHA)
            self.steer_right_cm = smooth_nan(self.steer_right_cm,
                                             self.fold_right.cm(self.right.raw_cm, SENSOR_PERIOD), IR_ALPHA)
            pitch = self.head_pitch_true() if head_pitch_deg is None else head_pitch_deg
            self.ir_cycle.add(time, wave_hz, ir_diff_cm(self.steer_left_cm, self.steer_right_cm), pitch)
        if time >= self._camera_due:
            self._camera_due = time + CAMERA_PERIOD
            self.camera.frame()
            self.camera.message(time)

    def ir_min_cm(self):
        """The nearer of the two IR readings, as the firmware clamps them (10-80 cm; nothing = 80)."""
        values = [IR_MAX_CM if math.isnan(s.cm) else clamp(s.cm, IR_MIN_CM, IR_MAX_CM) for s in (self.left, self.right)]
        return min(values)


class RobotSteering:
    """The steering the robot asks for and gets: steerTarget() and orderSteer() of the sensor ESP32
    (IR auto-steer or line following), then the motor ESP32's steering ramp. Degrees, + = right."""

    def __init__(self, sensors, mode):
        if mode not in ('ir', 'line'):
            raise ValueError("mode must be 'ir' or 'line'")
        self.sensors = sensors
        self.mode = mode
        self.target_deg = 0.0
        self.deg = 0.0

    def update(self, dt, situation, travel_dir, on=True):
        """on=False: the steering is switched off (the manual slider at 0): straight on."""
        if not on:
            target = 0.0
        elif self.mode == 'line':
            # line following only makes sense going forward (the camera never stops sending here)
            target = 0.0 if travel_dir < 0 else self.sensors.camera.line_steer_deg
        elif IR_CYCLE_STEER:
            target = self.sensors.ir_cycle.steer_deg()
        else:
            target = ir_steer_deg(self.sensors.left.cm, self.sensors.right.cm)
        if situation in ('crest', 'valley'):            # orderSteer()
            target = clamp(target, -SIM_BIG_WAVE_STEER_DEG, SIM_BIG_WAVE_STEER_DEG)
        self.target_deg = target
        target = clamp(target, -MOTOR_MAX_STEER_DEG, MOTOR_MAX_STEER_DEG)   # the motor board
        step = STEER_RATE_DPS * dt
        self.deg += clamp(target - self.deg, -step, step)
        return self.deg
