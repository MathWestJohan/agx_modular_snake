
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

import agx
import agxSDK
import agxCollide
import agxRender

import snakeapp
from snakeapp import add, add_event_listener, create_visual, init_camera, sim, register_additional_scenes
from snakeapp.snake_module import Snake
from snakeapp.gait_controller import GaitController, SLITHER_AMPLITUDE
from snakeapp.head_sensors import CourseGeometry, HeadSensors, RobotSteering, MOTOR_MAX_STEER_DEG
from snakeapp.run_logger import RunLogger

# One snake per entry, each in its own lane. 'PYPYP+slither' is a PYPYP that also weaves from side
# to side while it crawls (gait_controller.set_slither); it works for PPYPP too.
CONFIGS = ['PYPYP']
SLITHER = SLITHER_AMPLITUDE   # rad, amplitude of the yaw joints of the '+slither' snakes
# The slither wave swings the line tail -> head that the steering measures the heading from. Without
# smoothing the steering chases that swing to full lock, and full lock on top of both waves rolled the
# snake over. So while it slithers it steers on the heading error averaged over about this long
# (s; one PYPYP wave cycle takes about 1.8 s). Where it does not slither it steers like the plain snake.
SLITHER_STEER_TAU = 3.0
# ... and for this long after it stops slithering (s): the body still swings for a couple of wave
# cycles, and steering on the raw heading then jumped to 13 - 18 deg just as the big hilltop gait
# started, which rolled it over.
SLITHER_STEER_AFTER = 6.0
LANE_SPACING = 0.8    # distance between the lanes' centre lines (m)
REVERSE = False       # set True if the snake crawls backwards
# A positive steer() turns the pitch snakes clockwise (right), so the gain must be negative to turn
# toward a waypoint on the left. With +1 they steered away: heading errors grew until they left the
# track, and they stalled at the first maze corner.
STEER_GAIN = -1.0
# Per-configuration gains that override STEER_GAIN. Serpentine steers the other way round, and its
# tail -> head heading swings with every undulation, so a high gain curls it up.
STEER_GAINS = {'YYPYY': -0.3}
LOOKAHEAD = 0.25      # m along the path ahead of the head that the snakes steer at
# Look-ahead in the maze, where it differs. PPYPP has one yaw joint in the middle, so its stiff rear
# half cuts every corner and its last joint hooks on the inside corner. Turning in later (a shorter
# look-ahead) swings the head wide and leaves the rear room: with 0.25 it jammed at the first corner,
# with 0.15 it got through for every weight split. PYPYP is the other way round (0.25 works, 0.15 jams).
# YYPYY (with wheels) got through with 0.15 but not with 0.25.
MAZE_LOOKAHEADS = {'PPYPP': 0.15, 'YYPYY': 0.15}

# Folder for one data log per snake (snakeapp/run_logger.py), or None. For the viewer; the headless
# runner has --log. Look at the files with environment/analyze_run.py.
LOG_DIR = None

# How the snakes choose their gait on the hills: 'sim' from the world (module positions and ground
# contacts), or 'robot' the way the robot's sensor ESP32 does it, from its two accelerometers and the
# commanded joint angles (snakeapp/robot_sensing.py). With 'robot' the maze gait comes on, as on the
# robot, when the camera sees the tape line, which only runs through the maze.
SENSING = 'robot'
# How far ahead of the head (m, along the course) the camera sees the tape line, so how early the
# robot switches to the maze gait. Not measured; 0.15 m is an assumption. With 0 (the head itself at
# the maze), PYPYP as bare plastic was still in its big flat-ground wave while the steering turned it
# toward the first maze leg, and rolled over at the maze entrance.
# (Only with STEERING = 'path'; with 'line' the simulated camera, snakeapp/head_sensors.py, sees it.)
CAMERA_VIEW_AHEAD = 0.15

# How the snakes steer (snakeapp/head_sensors.py):
#   'path'  an ideal path follower: steers at a point LOOKAHEAD ahead on the course's centre line. It
#           knows where the snake is, which the robot does not; used for every result before 2026-11-27.
#   'ir'    as the robot with "Auto-steer (IR)" on: its two Sharp IR sensors (simulated) steer it away
#           from the nearer wall (AUTO_KP deg per cm), and on flat ground it uses the maze gait
#           (firmware SIM_MAZE_WITH_IR). Switched on at the maze entrance, as the team did ("auto-steer
#           is only switched on for the maze"); before that the snake goes straight. On from the start
#           the IR sees the first ramp as a wall: the simulated snake turned away from the hill and
#           crawled off across the floor (2026-11-27).
#   'line'  as the robot with "Follow line" on: its camera (simulated) follows the tape line, which
#           runs through the maze only; it goes straight where it sees no line, and the line seen in
#           the last 5 s switches on the maze gait (firmware SIM_MAZE_WITH_LINE).
# 'ir' and 'line' need SENSING = 'robot' for the gait choice to work as on the robot.
STEERING = 'ir'
# The offset protocol (snakeapp/recovery.py): stuck in a crest or valley gait -> head lift, stronger
# gait, back off. Needs SENSING = 'robot'.
RECOVERY = True
# What the head sensors can see: every box of the course (add_box fills it) and the tape line on the
# floor (the maze's centre line, add_zigzag_maze).
COURSE_BOXES = []
TAPE_LINES = []
COURSE = CourseGeometry(COURSE_BOXES, TAPE_LINES)


def base_config(name):
    """'PYPYP+slither' -> 'PYPYP'"""
    return name.split('+')[0]


def steer_gain(name):
    return STEER_GAINS.get(base_config(name), STEER_GAIN)

# Hill track: (distance along the track, height of the panel top) at every stand, in metres.
# Straight panels are laid between consecutive points. Layouts:
#   'measured'    the real course as measured (user, 2026-11-22), the default: ramps 0.195 m high, at
#                 RAMP_ANGLE. The measurements give different angles, so the slope is taken as 20-30
#                 deg (user): RAMP_ANGLE is the middle, 25 deg, and headless_course.py --ramp-angle
#                 runs the same course at any angle. The hilltops are rounded, not sharp: the first
#                 hill has a flat top 0.52 m long (measured), the second a rounded top. Both hills are
#                 0.195 m high (the second as high as the first, user). How round the tops are
#                 cannot be measured: CREST_RADIUS, 5-10 cm by the user's estimate
#   'baseline'    the course in the project report (2026-11-21): every slope 30 deg. The report gives no
#                 heights, so they are the earlier ones: a hill 0.12 m high with a sharp top, then one
#                 0.15 m high with a 0.8 m flat top (built in TRACKS below with hill_track(30)).
#                 In the simulation the snakes cannot climb these hills (README: "Can the snake cross
#                 the report's course?"); at 30 deg only hills about 5 cm high were crossed
#   'plateau'     the earlier course: an 11 deg hill 0.12 m high, then a 14 deg ramp up to a 0.8 m flat
#                 top 0.15 m high and down again
#   'flat-start'  a variant: a flat 0.8 m panel first, then 11 and 14 deg hills with a sharp second top
TRACKS = {
    'plateau':    [(0.0, 0.0), (0.6, 0.12), (1.2, 0.0), (1.8, 0.15), (2.6, 0.15), (3.2, 0.0)],
    'flat-start': [(0.0, 0.0), (0.8, 0.0), (1.4, 0.12), (2.0, 0.0), (2.6, 0.15), (3.2, 0.0)],
}
TRACK_LAYOUT = 'measured'  # used when a scene does not name its own


def hill_track(angle_deg, heights=(0.12, 0.15), plateau=0.8, flat_start=0.0, first_top=0.0,
               crest_radius=0.0):
    """Track points for two hills whose slopes are all `angle_deg`: the first `heights[0]` m high with a
    sharp top, the second `heights[1]` m high with a flat top `plateau` m long (0: a sharp top; a
    height of 0 leaves that hill out),
    after a flat panel `flat_start` m long (0: none). `first_top`: a flat top on the first hill too (m).
    `crest_radius` > 0 rounds every hilltop edge (where the slope turns down) into an arc of that
    radius, m; the feet of the ramps and the valley stay sharp. headless_course.py --hill-angle uses it."""
    run = 1.0 / math.tan(math.radians(angle_deg))   # m along per m up
    h1, h2 = heights
    points, x = [(0.0, 0.0)], 0.0
    if flat_start > 0:
        x += flat_start
        points.append((x, 0.0))
    for height, top in ((h1, first_top), (h2, plateau)):
        if height <= 0:   # no such hill
            continue
        x += height * run
        points.append((x, height))
        if top > 0:
            x += top
            points.append((x, height))
        x += height * run
        points.append((x, 0.0))
    if crest_radius > 0:
        points = round_crests(points, crest_radius)
    return [(round(a, 4), round(b, 4)) for a, b in points]


def round_crests(points, radius, step_deg=4.0):
    """Replace every convex corner of a track (the slope turns down) by a circular arc of `radius` m,
    as short straight panels at most `step_deg` apart in direction."""
    out = [points[0]]
    for (ax, az), (bx, bz), (cx, cz) in zip(points[:-2], points[1:-1], points[2:]):
        a1 = math.atan2(bz - az, bx - ax)
        a2 = math.atan2(cz - bz, cx - bx)
        turn = a2 - a1
        if turn >= -1e-6:   # straight on or concave (a foot or the valley): keep the corner
            out.append((bx, bz))
            continue
        tangent = radius * math.tan(-turn / 2)
        tangent = min(tangent, 0.45 * math.hypot(bx - ax, bz - az), 0.45 * math.hypot(cx - bx, cz - bz))
        r = tangent / math.tan(-turn / 2)   # smaller if the panels are too short for `radius`
        t1 = (bx - tangent * math.cos(a1), bz - tangent * math.sin(a1))
        centre = (t1[0] + r * math.sin(a1), t1[1] - r * math.cos(a1))
        n = max(2, int(math.ceil(math.degrees(-turn) / step_deg)))
        for k in range(n + 1):
            heading = a1 + turn * k / n
            out.append((centre[0] - r * math.sin(heading), centre[1] + r * math.cos(heading)))
    out.append(points[-1])
    return out


# Radius of the rounded hilltops on the 'measured' course, m. It cannot be measured; the user's estimate
# is 5-10 cm, so the middle (headless_course.py --crest-radius changes it).
CREST_RADIUS = 0.075
# Slope of the 'measured' course's ramps, deg: the middle of the 20-30 deg the measurements give.
RAMP_ANGLE = 22.0
RAMP_ANGLE_RANGE = (20.0, 30.0)


def measured_track(angle=None):
    """The measured course with its ramps at `angle` deg (default RAMP_ANGLE)."""
    return hill_track(RAMP_ANGLE if angle is None else angle, heights=(0.195, 0.195), first_top=0.52,
                      plateau=0.0, crest_radius=CREST_RADIUS)


TRACKS['baseline'] = hill_track(30.0)
TRACKS['measured'] = measured_track()


def track_points(layout=None):
    """The points of a track layout (default TRACK_LAYOUT)."""
    return TRACKS[layout or TRACK_LAYOUT]
TRACK_WIDTH = 0.45
# Optional ridges (cleats) across the sloped panels, for the teeth to hook onto: (spacing along the
# slope, height), in m, or None. headless_course.py --cleats. Not on the real course (yet).
CLEATS = None
CLEAT_THICKNESS = 0.005
TRACK_THICKNESS = 0.05   # thick, so a module pressed hard into a panel cannot tunnel through it
START_X = -0.06          # x of the snakes' front ends at the start, just before the track

# Zigzag maze: a corridor between two walls of upright plates, starting MAZE_GAP after the track.
MAZE_GAP = 0.3
MAZE_SEGMENTS = 4             # number of straight legs
MAZE_SEGMENT_LENGTH = 0.6     # length of one leg along its centre line
MAZE_ANGLE = math.radians(30) # each leg turns this much left, then right, ...
MAZE_WIDTH = 0.50             # free width of the corridor (project report, 2026-11-21; was 0.30, 0.15)
PLATE_HEIGHT = 0.2
PLATE_THICKNESS = 0.02

# Friction between the snake's printed PLA parts and the scenes (estimates)
FRICTION_FLOOR = 0.5
FRICTION_TRACK = 0.6
FRICTION_PLATES = 0.3
# The hill ramps are covered in a soft, squishy foam that the teeth dig into when the robot climbs
# (user, 2026-11-22; earlier described as fairly solid, like silicone or sandpaper). Estimates, not
# measured: contact stiffness 1 MPa (soft foam; the other surfaces 3 GPa), the rubber teeth 1.1 and
# the PLA parts 0.8 on it. Plain friction cannot model teeth digging in. Raising the teeth friction
# to 2 or 3 did not change where the snake stopped on the measured hill, so 1.1 stays.
# TRACK_GRIP = False gives the hard track used before (3 GPa, FRICTION_TRACK and TEETH_FRICTION).
TRACK_GRIP = True
GRIP_STIFFNESS = 1.0e6        # Pa, Young's modulus of the contact with the ramp surface
GRIP_FRICTION = 0.8           # PLA parts on the ramp surface
GRIP_TEETH_FRICTION = 1.1     # rubber (TPU) teeth on the ramp surface
HARD_STIFFNESS = 3.0e9        # Pa, every other contact
# Friction of the V5 teeth, printed in rubber-like TPU (snake_module.RUBBER_TEETH), on every surface.
# The snake stands on the tips of its teeth, so this sets most of its grip. Estimate: TPU 95A on
# hardwood 0.70 - 0.80 (TPU 85A 0.80 - 0.90, plastic glides about 0.30) in QIDI's table,
# https://qidi3d.com/fr/blogs/print-lab/tpu-furniture-feet-stop-sliding. Measure it on the real
# track: tilt a board with the snake on it until it slides, friction = tan(angle).
TEETH_FRICTION = 0.75

# Passive wheels (or scales) under the modules: low friction along the snake, normal friction sideways.
# Serpentine crawling (YYPYY) cannot move forward without them; with isotropic friction it only
# wiggles and drifts. Set True if the real robot gets wheels. The pitch snakes never get wheels:
# they would roll back down the hills.
YYPYY_WHEELS = False
WHEEL_ROLLING_FRICTION = 0.1   # friction along the snake when it has wheels


# course building
def add_box(half, position, rotation, material, color):
    geometry = agxCollide.Geometry(agxCollide.Box(half[0], half[1], half[2]))
    geometry.setPosition(agx.Vec3(*position))
    geometry.setRotation(rotation)
    geometry.setMaterial(material)
    create_visual(geometry, color)
    add(geometry)
    COURSE_BOXES.append((geometry, tuple(half)))   # for the IR sensors and the camera
    return geometry


def add_floor(material):
    # top surface at z = 0
    add_box((5.0, 3.0, 0.05), (2.0, 0.0, -0.05), agx.EulerAngles(0, 0, 0), material,
            agxRender.Color(0.55, 0.55, 0.55, 1.0))


def add_hill_track(material, y=0.0, start_x=0.0, points=None):
    """One tilted panel between each pair of track points (default: track_points()). Returns the x
    where the track ends."""
    points = points or track_points()
    for (s0, z0), (s1, z1) in zip(points[:-1], points[1:]):
        length = math.hypot(s1 - s0, z1 - z0)
        angle = math.atan2(z1 - z0, s1 - s0)
        # put the panel's top surface through both points
        cx = start_x + (s0 + s1) / 2 + math.sin(angle) * TRACK_THICKNESS / 2
        cz = (z0 + z1) / 2 - math.cos(angle) * TRACK_THICKNESS / 2
        add_box((length / 2, TRACK_WIDTH / 2, TRACK_THICKNESS / 2), (cx, y, cz),
                agx.EulerAngles(0, -angle, 0), material, agxRender.Color(0.15, 0.15, 0.15, 1.0))
        if CLEATS and abs(angle) > 1e-6:   # ridges across the sloped panels
            spacing, height = CLEATS
            ux, uz = math.cos(angle), math.sin(angle)      # along the panel
            nx, nz = -math.sin(angle), math.cos(angle)     # out of its top surface
            d = spacing / 2
            while d < length - CLEAT_THICKNESS:
                px, pz = start_x + s0 + ux * d + nx * height / 2, z0 + uz * d + nz * height / 2
                add_box((CLEAT_THICKNESS / 2, TRACK_WIDTH / 2, height / 2), (px, y, pz),
                        agx.EulerAngles(0, -angle, 0), material, agxRender.Color(0.35, 0.35, 0.35, 1.0))
                d += spacing
    return start_x + points[-1][0]


def add_zigzag_maze(material, start_x, y=0.0):
    """Corridor of MAZE_SEGMENTS legs along +x. Returns the centre-line points (for waypoints)."""
    centre = [(start_x, y)]
    headings = []
    for k in range(MAZE_SEGMENTS):
        heading = MAZE_ANGLE if k % 2 == 0 else -MAZE_ANGLE
        x, y = centre[-1]
        centre.append((x + math.cos(heading) * MAZE_SEGMENT_LENGTH, y + math.sin(heading) * MAZE_SEGMENT_LENGTH))
        headings.append(heading)

    offset = MAZE_WIDTH / 2 + PLATE_THICKNESS / 2   # centre line -> middle of a plate
    for side in (-1, 1):
        # wall line on this side, with mitred corners so the plates meet without gaps
        wall = []
        for i, (x, y) in enumerate(centre):
            h_in = headings[max(i - 1, 0)]
            h_out = headings[min(i, len(headings) - 1)]
            bisector = (h_in + h_out) / 2
            stretch = 1.0 / math.cos((h_out - h_in) / 2)
            wall.append((x - side * math.sin(bisector) * offset * stretch,
                         y + side * math.cos(bisector) * offset * stretch))
        for (x0, y0), (x1, y1) in zip(wall[:-1], wall[1:]):
            length = math.hypot(x1 - x0, y1 - y0) + PLATE_THICKNESS
            add_box((length / 2, PLATE_THICKNESS / 2, PLATE_HEIGHT / 2),
                    ((x0 + x1) / 2, (y0 + y1) / 2, PLATE_HEIGHT / 2),
                    agx.EulerAngles(0, 0, math.atan2(y1 - y0, x1 - x0)), material,
                    agxRender.Color(0.9, 0.8, 0.55, 1.0))
    TAPE_LINES.append(list(centre))   # the tape line the camera follows runs along the centre line
    for (x0, y0), (x1, y1) in zip(centre[:-1], centre[1:]):   # draw it (no collisions, not a box to see)
        tape = agxCollide.Geometry(agxCollide.Box(math.hypot(x1 - x0, y1 - y0) / 2 + 0.0125, 0.0125, 0.0005))
        tape.setPosition(agx.Vec3((x0 + x1) / 2, (y0 + y1) / 2, 0.0005))
        tape.setRotation(agx.EulerAngles(0, 0, math.atan2(y1 - y0, x1 - x0)))
        tape.setEnableCollisions(False)
        create_visual(tape, agxRender.Color(0.1, 0.35, 0.9, 1.0))
        add(tape)
    return centre


def set_friction(snake, material, friction, teeth_friction=None, stiffness=None):
    """Contacts between the snake and one scene material: `friction` for the PLA parts,
    `teeth_friction` (default TEETH_FRICTION) for the rubber teeth, `stiffness` (default HARD_STIFFNESS)
    the Young's modulus of the contact."""
    manager = sim().getMaterialManager()
    teeth_friction = TEETH_FRICTION if teeth_friction is None else teeth_friction
    stiffness = HARD_STIFFNESS if stiffness is None else stiffness
    if not snake.wheels:
        pairs = [(m, friction) for m in [snake.material] + snake.end_materials]
        if getattr(snake, 'teeth_material', None) is not None:
            pairs.append((snake.teeth_material, teeth_friction))
        for snake_material, mu in pairs:
            cm = manager.getOrCreateContactMaterial(snake_material, material)
            cm.setFrictionCoefficient(mu)
            cm.setUseContactAreaApproach(True)
            cm.setYoungsModulus(stiffness)
            cm.setFrictionModel(agx.IterativeProjectedConeFriction(agx.FrictionModel.DIRECT))
        return
    # wheels: every part has its own material, so its friction can follow the part's own x axis
    # (along the snake, for both pitch and yaw modules)
    for body, geometry in snake.contact_parts():
        cm = manager.getOrCreateContactMaterial(geometry.getMaterial(), material)
        cm.setUseContactAreaApproach(True)
        cm.setYoungsModulus(stiffness)
        cm.setFrictionModel(agx.OrientedBoxFrictionModel(body.getFrame(), agx.Vec3.X_AXIS(),
                                                         agx.FrictionModel.DIRECT))
        cm.setFrictionCoefficient(WHEEL_ROLLING_FRICTION, agx.ContactMaterial.PRIMARY_DIRECTION)
        cm.setFrictionCoefficient(friction, agx.ContactMaterial.SECONDARY_DIRECTION)


# snake + behaviour
class CourseRunner(agxSDK.StepEventListener):

    # Steers along the waypoints, switches to the maze gait at the maze and prints progress
    def __init__(self, robot, controller, waypoints, maze_start_x=None, name=None):
        super().__init__(agxSDK.StepEventListener.PRE_STEP)
        self.name = name or robot.config   # the lane's name, e.g. 'PYPYP+slither'
        self.robot = robot
        self.controller = controller
        self.waypoints = list(waypoints)
        start = robot.modules[0].cradle.getPosition()
        self.previous = (start.x(), start.y())   # the path runs from here through the waypoints
        self.maze_start_x = maze_start_x
        self.next_print = 0.0
        self._steer = 0.0        # smoothed steering of a slithering snake, rad
        self._last_time = None
        self._slithered_at = -math.inf   # last time the snake was slithering
        sensors = controller.head_sensors
        self.robot_steering = RobotSteering(sensors, STEERING) if STEERING != 'path' and sensors else None
        # IR auto-steer is ticked at the maze entrance (from the start in the maze scene, which starts
        # in the maze gait; never on the hills alone)
        self.ir_on = self.robot_steering is not None and STEERING == 'ir' and controller.situation == 'maze'
        controller.ir_auto_steer = self.ir_on

    def carrot(self, px, py):
        """Pure pursuit: the point LOOKAHEAD ahead of the head's projection on the waypoint path.
        Steering at it keeps the snake on the line between the waypoints, not just heading for the
        next one (which, far away, hardly notices a snake drifting toward the track edge)."""
        while True:   # drop the waypoints the head has passed
            (ax, ay), (bx, by) = self.previous, self.waypoints[0]
            dx, dy = bx - ax, by - ay
            length = math.hypot(dx, dy)
            t = ((px - ax) * dx + (py - ay) * dy) / length ** 2 if length > 1e-9 else 1.0
            if t < 1.0:
                break
            self.previous = self.waypoints.pop(0)
            if not self.waypoints:
                return None
        look = LOOKAHEAD
        if self.controller.situation == 'maze':
            look = MAZE_LOOKAHEADS.get(self.robot.config, LOOKAHEAD)
        s = max(t, 0.0) * length + look
        points = [self.previous] + self.waypoints
        for (ax, ay), (bx, by) in zip(points[:-1], points[1:]):
            segment = math.hypot(bx - ax, by - ay)
            if s <= segment:
                return ax + (bx - ax) * s / segment, ay + (by - ay) * s / segment
            s -= segment
        # Near the end of the path: carry on along the last segment. A carrot that stops at the last
        # point ends up right beside the head, the steering goes to full lock, and the full bend on
        # top of the wave rolls the snake over.
        if segment < 1e-9:
            return points[-1]
        return bx + (bx - ax) * s / segment, by + (by - ay) * s / segment

    def pre(self, time):
        head = self.robot.modules[0].cradle.getPosition()
        sensors = self.controller.head_sensors
        if sensors is not None:
            # the head IMU's pitch as the firmware has it (IR steering keeps only level readings)
            rs = self.controller.robot_sensing
            pitch = rs.imus[0][0].pitch if rs is not None else None
            sensors.update(time, pitch, self.controller.hz)

        if self.maze_start_x is not None:
            if self.controller.sensing == 'robot':
                if STEERING == 'line':     # the camera has seen the tape line lately (inMaze())
                    self.controller.line_seen = sensors.camera.in_maze(time)
                elif STEERING == 'path':
                    # the robot picks the maze gait itself once its camera sees the tape line, which starts
                    # at the maze entrance; the camera looks CAMERA_VIEW_AHEAD ahead of the head
                    if head.x() > self.maze_start_x - CAMERA_VIEW_AHEAD:
                        self.controller.line_seen = True
                elif STEERING == 'ir' and not self.ir_on and head.x() > self.maze_start_x - CAMERA_VIEW_AHEAD:
                    # the operator ticks "Auto-steer (IR)" at the maze entrance; on flat ground with
                    # auto-steer on the robot then uses the maze gait (GaitController.pre)
                    self.ir_on = True
                    self.controller.ir_auto_steer = True
            elif head.x() > self.maze_start_x and self.controller.situation != 'maze':
                self.controller.auto_slope = False
                self.controller.set_situation('maze')

        if self.robot_steering is not None:   # the robot's own steering: IR or the camera line
            dt = time - self._last_time if self._last_time is not None else 0.0
            deg = self.robot_steering.update(dt, self.controller.situation, self.controller.direction,
                                             on=STEERING != 'ir' or self.ir_on)
            self.controller.steer(math.radians(deg), limit=math.radians(MOTOR_MAX_STEER_DEG))
        elif self.waypoints:
            target = self.carrot(head.x(), head.y())
            if target is None:   # past the last waypoint: go straight on
                self.controller.steer(0.0)
            else:
                self.controller.steer_towards(target[0], target[1], steer_gain(self.name))
            if self.controller.slithering:
                self._slithered_at = time
            if time - self._slithered_at < SLITHER_STEER_AFTER:   # see SLITHER_STEER_TAU
                dt = time - self._last_time if self._last_time is not None else 0.0
                self._steer += (self.controller.steering - self._steer) * min(1.0, dt / SLITHER_STEER_TAU)
                self.controller.steer(self._steer)
            else:
                self._steer = self.controller.steering
        self._last_time = time

        if time >= self.next_print:
            self.next_print = time + 2.0
            extra = ''
            if sensors is not None:
                extra = '  IR L={:4.0f} R={:4.0f} cm  line={}{:+.2f}  steer={:+3.0f}'.format(
                    sensors.left.cm, sensors.right.cm, 'seen ' if sensors.camera.seen else 'none ',
                    sensors.camera.steer, math.degrees(self.controller.steering))
            recovery = self.controller.recovery
            if recovery is not None and recovery.state is not None:
                extra += '  RECOVERY: ' + recovery.label
            print('t={:5.1f} s  {:13s} head x={:5.2f} y={:+5.2f} z={:4.2f} m  slope={:+3.0f} bend={:+3.0f} deg  gait={}{}'.format(
                time, self.name, head.x(), head.y(), head.z(), math.degrees(self.controller.slope),
                math.degrees(self.controller.bend), self.controller.situation, extra))


def add_snake(name, front_x, y, situation, auto_slope, floor, track, plates):
    """A snake facing +x with its front end (the head) at front_x, just above the floor.
    name: its joints, e.g. 'PYPYP', plus '+slither' to make it weave from side to side."""
    config = base_config(name)
    robot = Snake(config, wheels=(config == 'YYPYY' and YYPYY_WHEELS))
    robot.setRotation(agx.EulerAngles(0, 0, math.pi))   # module 0 in front, facing +x
    robot.setPosition(front_x - robot.nose, y, robot.bottom + 0.004)
    add(robot)
    set_friction(robot, floor, FRICTION_FLOOR)
    if TRACK_GRIP:
        set_friction(robot, track, GRIP_FRICTION, GRIP_TEETH_FRICTION, GRIP_STIFFNESS)
    else:
        set_friction(robot, track, FRICTION_TRACK)
    set_friction(robot, plates, FRICTION_PLATES)

    controller = GaitController(robot, situation=situation, auto_slope=auto_slope, sensing=SENSING)
    if STEERING != 'path' or RECOVERY:   # the robot's IR sensors and camera (calibrated here: straight, level)
        controller.head_sensors = HeadSensors(robot, COURSE)
    if RECOVERY:
        controller.enable_recovery()
    if REVERSE:
        controller.reverse()
    if name.endswith('+slither'):
        controller.set_slither(SLITHER)
    add_event_listener(controller)
    if LOG_DIR:
        add_event_listener(RunLogger(robot, controller, os.path.join(LOG_DIR, name + '.csv')))
    return robot, controller


def materials():
    return agx.Material('floor'), agx.Material('track'), agx.Material('plates')


# scenes
def lane_spacing():
    """Distance between lanes: LANE_SPACING, or more when the maze is so wide that the zigzag of one
    lane would reach into the next."""
    zigzag = MAZE_SEGMENT_LENGTH * math.sin(MAZE_ANGLE)                 # sideways reach of the centre line
    walls = (MAZE_WIDTH / 2 + PLATE_THICKNESS) / math.cos(MAZE_ANGLE)  # centre line -> outside of a wall
    return max(LANE_SPACING, zigzag + 2 * walls + 0.1)


def lanes():
    """(configuration, y of its lane) for every snake, centred around y = 0."""
    spacing = lane_spacing()
    first = -spacing * (len(CONFIGS) - 1) / 2
    return [(config, first + k * spacing) for k, config in enumerate(CONFIGS)]


def build_course(hills, maze, layout=None):
    """Build the lanes and snakes, on track layout `layout` (default TRACK_LAYOUT). Returns the
    CourseRunner of every snake."""
    points = track_points(layout)
    floor, track, plates = materials()
    add_floor(floor)
    runners = []
    for config, y in lanes():
        waypoints = []
        maze_start = None
        if hills:
            track_end = add_hill_track(track, y, points=points)
            waypoints.append((track_end, y))
        if maze:
            maze_start = track_end + MAZE_GAP if hills else 0.0
            centre = add_zigzag_maze(plates, maze_start, y)
            waypoints += centre
        last_x, last_y = waypoints[-1]
        waypoints.append((last_x + 0.4, last_y))   # a point just past the finish

        if hills:   # start in front of the track; switch to the maze gait at the maze
            robot, controller = add_snake(config, START_X, y, 'flat', True, floor, track, plates)
        else:       # start at the maze entrance, already in the maze gait
            robot, controller = add_snake(config, -0.01, y, 'maze', False, floor, track, plates)
            waypoints = waypoints[1:]
            maze_start = None
        runner = CourseRunner(robot, controller, waypoints, maze_start_x=maze_start, name=config)
        add_event_listener(runner)
        runners.append(runner)

    length = (points[-1][0] if hills else 0.0) + (MAZE_GAP + MAZE_SEGMENTS * MAZE_SEGMENT_LENGTH if maze else 0.5)
    init_camera(eye=agx.Vec3(length / 2, -length - 1.5, length * 0.6 + 1.0), center=agx.Vec3(length / 2, 0, 0))
    if HUD and not snakeapp.HEADLESS:
        add_event_listener(Hud(runners))
    return runners



# Text in the viewer's window, updated live: each snake's gait, what it senses, and what the offset
# protocol is doing, plus a log of the last detections. False: no text (record_clip.py writes its own).
HUD = True
HUD_LOG_LINES = 8


class Hud(agxSDK.StepEventListener):
    """The viewer's heads-up display: per snake one status line and one sensor line, then a log of the
    last detections (stuck, the change tried, what worked, gait changes)."""

    WHITE = agxRender.Color(1.0, 1.0, 1.0, 1.0)
    GREY = agxRender.Color(1.0, 0.95, 0.55, 1.0)   # sensor lines and the log: light yellow, readable on the floor
    ALERT = agxRender.Color(1.0, 0.55, 0.1, 1.0)
    GOOD = agxRender.Color(0.3, 0.9, 0.3, 1.0)

    def __init__(self, runners):
        super().__init__(agxSDK.StepEventListener.POST_STEP)
        self.runners = runners
        self.next = 0.0
        self.log = []                       # (time, snake, text)
        self.seen_events = [0] * len(runners)
        self.last_gait = [None] * len(runners)
        import agxIO   # the HUD font is in the AGX data folder
        agxIO.Environment.instance().getFilePath(agxIO.Environment.RESOURCE_PATH).addFilePath(
            os.path.join(os.environ.get('AGX_DIR', ''), 'data'))

    def _collect(self, time):
        for k, r in enumerate(self.runners):
            c = r.controller
            if c.situation != self.last_gait[k]:
                if self.last_gait[k] is not None:
                    self.log.append((time, r.name, 'gait: {} -> {}'.format(self.last_gait[k], c.situation)))
                self.last_gait[k] = c.situation
            events = c.recovery.events if c.recovery is not None else []
            for t, situation, what in events[self.seen_events[k]:]:
                self.log.append((t, r.name, '{}: {}'.format(situation, what)))
            self.seen_events[k] = len(events)
        self.log = self.log[-HUD_LOG_LINES:]

    def post(self, time):
        if time < self.next:
            return
        self.next = time + 0.2
        self._collect(time)
        decorator = snakeapp.app().getSceneDecorator()
        row = 0
        decorator.setText(row, 't = {:6.1f} s   sensing: {}   steering: {}   offset protocol: {}'.format(
            time, SENSING, STEERING, 'on' if RECOVERY else 'off'), self.WHITE)
        row += 1
        for r in self.runners:
            c = r.controller
            head = r.robot.modules[0].cradle.getPosition()
            recovery = c.recovery.label if c.recovery is not None else ''
            decorator.setText(row, '{}  gait {} (wants {})  slope {:+.0f}  bend {:+.0f}  steer {:+.0f}  x {:.2f} y {:+.2f}'.format(
                r.name, str(c.situation), str(c.wanted), math.degrees(c.slope), math.degrees(c.bend),
                math.degrees(c.steering), head.x(), head.y()), self.WHITE)
            row += 1
            parts = []
            s = c.head_sensors
            if s is not None:
                ir = lambda v: '-' if math.isnan(v) else '{:.0f}'.format(v)
                parts.append('IR L {} R {} cm'.format(ir(s.left.cm), ir(s.right.cm)))
                parts.append('line ' + ('{:+.2f}'.format(s.camera.steer) if s.camera.seen else 'not seen'))
            if c.robot_sensing is not None and c.robot_sensing.front_avg is not None:
                parts.append('front half {:+.0f}  rear half {:+.0f}'.format(c.robot_sensing.front_avg,
                                                                              c.robot_sensing.rear_avg))
            if recovery:
                parts.append('STUCK -> ' + recovery)
            decorator.setText(row, '   ' + '   '.join(parts), self.ALERT if recovery else self.GREY)
            row += 1
        decorator.setText(row, 'detections:', self.WHITE)
        row += 1
        for t, name, text in self.log:
            colour = self.GOOD if 'works' in text else (self.ALERT if 'stuck' in text or 'trying' in text else self.GREY)
            decorator.setText(row, '  {:6.1f} s  {}  {}'.format(t, name, text), colour)
            row += 1
        for blank in range(row, row + 2):
            decorator.setText(blank, '')


# Hills
def build_scene():
    register_additional_scenes('build_scene_maze', 'build_scene_course', 'build_scene_slither',
                               'build_scene_flat_start')
    build_course(hills=True, maze=False)

# Maze
def build_scene_maze():
    build_course(hills=False, maze=True)

# Both
def build_scene_course():
    build_course(hills=True, maze=True)

# Both, PYPYP side by side with a PYPYP that slithers (weaves from side to side while it crawls)
def build_scene_slither():
    global CONFIGS
    CONFIGS = ['PYPYP', 'PYPYP+slither']
    build_course(hills=True, maze=True)

# Both, on the 'flat-start' track layout
def build_scene_flat_start():
    build_course(hills=True, maze=True, layout='flat-start')