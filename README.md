# agx modular snake

Repository for modular snake project in Mechatronics and System Integration course MMA4004

run this command

``
$projectRoot = (Resolve-Path ..).Path
$env:PYTHONPATH = "$projectRoot;$env:PYTHONPATH"
& "$env:PYTHONHOME\python.exe" .\slope_scene.py
``

Fast run without the viewer, for tuning the gaits (from the project root; prints a summary per snake):

``
& "$env:PYTHONHOME\python.exe" -B .\environment\headless_course.py --configs PPYPP PYPYP --scene hills --time 600
``

Scenes: `hills`, `maze`, `course`, `flat`. Add `--wheels` to give YYPYY passive wheels (serpentine needs them).
Other options: `--design v3` (the earlier robot), `--head-mass` / `--tail-mass` (kg), `--friction` (track), `--cradles`,
`--sensing robot` (choose the gait from the robot's IMUs, see below), `--servo ideal` (the old servo model),
`--steering ir` / `--steering line` (steer with the robot's simulated IR sensors or camera instead of the ideal
path follower), `--recovery` (the offset protocol: getting unstuck on hilltops and in valleys). See "The robot's
head sensors and the offset protocol" below.

In the viewer, keys 1–5 switch scene: 1 hills, 2 maze, 3 hills and maze, 4 hills and maze with a normal
PYPYP next to one that slithers, 5 hills and maze on the flat-start track layout.

Video clips and pictures, recorded without opening a window (AGX's own video capture and ffmpeg):

``
& "$env:PYTHONHOME\python.exe" -B .\environment\record_clip.py --scene hills --ramp-angle 22 --view side --time 420 --out clips\hills_side.mp4 --stills 60 200
``

The camera follows the snake (`--view follow`, `side` or `top`, or `overview` for the whole course), and a line at
the top shows the simulated time and the gait in use. `--stills` saves PNG pictures at those simulated times, next to
the video. `--speed 8` makes the video play eight times faster than real time. The robot (PYPYP, with the firmware's
gait choice) is the default snake. Rendering makes it slower than real time: about 4 s per simulated second at 1920×1080.

The hill track has four layouts (`TRACKS` in `environment/course_scene.py`):

- `measured` (the default): the real course as measured on 2026-11-22.
  - Ramps: both hills 0.195 m high. The measurements give different slopes, so the ramp is taken as
    20–30°: 25° by default (`RAMP_ANGLE`), any other with `--ramp-angle <deg>`.
  - Hilltops: rounded. The first hill has a flat top 0.52 m long and the second a rounded top. The
    rounding can't be measured; the estimate is a radius of 5–10 cm (`CREST_RADIUS`, 7.5 cm, or
    `--crest-radius <m>`).
  - With sharp tops, every simulated gait stuck on the first hilltop. Rounded or flat ones get it
    over, as on the real course;
- `baseline`: the course in the project report, every slope 30°. The report gives no
  heights, so they are the earlier ones: a hill 0.12 m high with a sharp top, then one 0.15 m high
  with a 0.8 m flat top;
- `plateau`: the earlier course, an 11° hill 0.12 m high, then a 14° ramp up to a flat top 0.8 m long and
  0.15 m high, and down again;
- `flat-start`: a flat 0.8 m panel first, then 11° and 14° hills with a sharp second top.

Pick one with `TRACK_LAYOUT`, or `--track plateau` in the headless runner; `--hill-angle <deg>`
(with `--hill-heights h1 h2`, `--plateau <m>`, `--first-top <m>` and `--crest-radius <m>`) builds
hills at any slope. The log's `run.json` records
which track a run used.

The ramps are covered in soft foam that the teeth dig into (`TRACK_GRIP` in `course_scene.py`).
The values are estimates, not measured: contact stiffness 1 MPa, rubber teeth 1.1, PLA parts 0.8.
Plain friction can't model teeth digging in. On the measured hill, teeth friction 2 or 3 didn't
change where the snake stopped.
`--hard-track` gives the hard track used before; `--ramp-teeth-friction` and `--ramp-stiffness` change it.

The maze has four straight legs of 0.6 m, turning 30° left, then right, and so on, between walls 0.2 m
high and 0.50 m apart (`MAZE_WIDTH`, or `--maze-width`; the report's corridor). With `--sensing robot` the
snakes switch to the maze gait when the camera would see the tape line, which starts at the maze
entrance; the camera is assumed to look 0.15 m ahead of the head (`CAMERA_VIEW_AHEAD`).

### The measured course

On the measured course (`--sensing robot`, PYPYP, logs in `runs/2026-11-22`), the simulated robot
behaves like the real one from 20° to 22°. It gets over the rounded first hilltop, then sticks in the
valley with the old 120° valley lag. With a 90° lag it gets out, as the real robot did when its
operator lowered the lag:

| Ramp | Valley lag 120° (old table) | Valley lag 90° (the table now) |
|---|---|---|
| 20° | 1 of 2 out of the valley (128 s) | 2 of 2 out (47–49 s), both finished |
| 22° | 0 of 3 | 3 of 3 out (69–100 s); 2 finished on the track |
| 25° | 0 of 2 (stuck at the foot of the first ramp) | 1 of 2 through the valley, then off the track |
| 30° | 0 of 2 (stuck at the foot of the first ramp) | 0 of 2 (the same) |

- **20–22°:** at 22°, a 70° lag also worked (3 of 3 out, 82–129 s). The real robot spent about 120 s in
  the valley at 90° and about 50 s at 70° with 60° amplitude.
- **25–30°:** the simulated robot can't get from the floor onto the first ramp, although the real
  robot climbed it. So the simulation is still pessimistic at the steep end of the range.

Things that turned out to matter, or not:

- **Hilltop shape matters.** With sharp tops every simulated gait stuck on the first hilltop; rounded
  or flat tops get it over (`runs/2026-11-22/hilltop-shape`).
- **Teeth friction doesn't.** Values of 1.1, 2 and 3 on the foam all gave the same result.
- **Wave direction:** the firmware's tail→head wave (`CATERPILLAR_WAVE` = +1) crawls head first. The
  first sketch's head→tail wave crawls tail first, at any friction (`runs/2026-11-22/wave-direction`).

### Can the snake cross the report's course?

Not the hills, in the simulation (0.75 kg, rubber teeth, the gait choice from exact simulation data):

| Hills | PPYPP | PYPYP |
|---|---|---|
| 30°, 0.12 m and 0.15 m (the baseline) | stuck at the first ramp | stuck at the first ramp |
| 30°, 0.07 m or 0.09 m | stuck | stuck |
| 30°, 0.05 m | crosses (even, tail-heavy, bare) | crosses (even, tail-heavy, bare) |
| 20–25°, 0.12 m and 0.15 m | stuck | stuck (20° with one long ramp only: crosses) |
| 17.5°, 0.12 m and 0.15 m | 1 of 2 weight settings | 0 of 2 |
| 15°, 0.12 m and 0.15 m | 4 of 4 | 2 of 4 |
| 11° and 14° (the earlier course) | 4 of 4 | 4 of 4 |

At 30° nothing tried got the snake up a 0.12 m hill: bigger, smaller, longer, shorter or slower waves,
bent offsets, ideal (stronger) servos, friction 1.5, or the bare 0.61 kg snake. The furthest any of
them got was the head over the top of the first hill with the tail still on the floor. A 30° hill is
crossed only when it is low enough for the 0.55 m snake to bridge it (5 cm). The 0.50 m maze is no
problem (PPYPP 208–222 s, PYPYP 266–269 s). Logs: `runs/2026-11-21/feasibility`.

Comparing ramp angles on the grippy ramp surface with the robot's own gait choice (`--sensing robot`,
four weight settings, hills 0.12 m and 0.15 m high): PYPYP crossed 4 of 4 at 10°, 3 at 12.5°, 2 at 15°
and none at 20° or 30°; PPYPP crossed 4 of 4 up to 15° and none at 20° or 30°. A 0.3 m flat top on the
first hill (`--first-top 0.3`) got 20° over the first hill; PPYPP then crossed 2 of 4, PYPYP none. So
about 10° is the steepest ramp the robot crossed every time at these heights. Logs:
`runs/2026-11-21/slope-comparison`.

Steeper ramps (scratch experiments, not in the simulation code; scripts and logs in
`runs/2026-11-21/steeper-ramps`). One-way claws on the teeth and plates (friction 2.0 sliding backward,
0.3 otherwise) were the only thing that helped. With the robot's own gait choice, PYPYP crossed 15° in
4 of 4 (2 of 4 without) and PPYPP crossed 20° in 3 of 4 (0 without). Nothing crossed 30°. Things that did
not help at 20° or 30°:

- an inchworm gait (pitch joints arching together), even with claws;
- 2× or 4× the servo stall torque;
- seven modules;
- 5 or 10 mm ridges across the ramps.

With the robot's default gait (20°, 0.5 Hz, 120° lag, no switching), the simulated PYPYP never got onto
a 30° ramp at 20°, 30° or 45° amplitude, and at 20° it didn't cross 10° or 15° either. Logs:
`runs/2026-11-21/steeper-ramps/robot-gait`. These results are on assumed sharp-topped hills; see "The
measured course" above for the real geometry.

### How the wave runs

The wave runs on the clock at `WAVE_HZ` cycles per second (PPYPP 0.8, PYPYP 0.45, YYPYY 0.6), like
the robot's motor sketch, and every servo follows its moving target all the time. Earlier the wave only
moved on when every joint had reached its target. That made the snakes jitter: each servo jumped to its
next target and stopped about 4 times a second, and joints overshot and were pulled back. The jitter that
is left comes from the servos at their torque limit (the middle pitch joints at 0.75 kg), where the load
pushes the joint back.

### The servo model

The servos are simulated as DC motors at the 5 V the Servo2 gives them (`SERVOS` in
`snakeapp/snake_control.py`): the speed falls in a straight line with the load, from 4.87 rad/s
(0.215 s per 60°) with no load to zero at the 0.224 N·m stall torque. So a faster wave leaves less
torque. The old model (full speed up to a fixed 0.268 N·m, rigid hold) is still there as `'ideal'`.
The 5 V figures are worked out from the datasheet's 4.8 V and 6 V ones; measure a real servo and
put the numbers in `SERVOS`:

- no-load speed: command a 90° jump, film it in slow motion, count frames;
- speed under load and stall torque: a 10 cm arm on the horn, hang 50 / 100 / 150 g, film the lift;
  the heaviest weight it can still lift gives the stall torque;
- `full_power_error`: how far the arm sags from the commanded angle with a weight hanging.

Results on the real course at 0.75 kg (head-heavy, even, tail-heavy) and as bare plastic, no roll-overs:

| | Hills and maze | Maze |
|---|---|---|
| PPYPP | 330–378 s | 226–240 s |
| PYPYP | 453–583 s | 267–297 s |
| PYPYP+slither | 446–502 s | |
| YYPYY, `--wheels` | | 238 s |

### The robot's own gait choice

`--sensing robot` (or `SENSING` in `course_scene.py`) makes the snakes choose their gait the way the
robot's sensor ESP32 does: from simulated accelerometers in the head and tail and the commanded joint
angles, with the firmware's slope filter and its crest/valley rule, and the maze gait when the camera
sees the tape line (`snakeapp/robot_sensing.py`, a copy of the
firmware that `firmware/test/compare_with_sim.py` checks). The logs then also hold what the
world-based rule would have chosen (`wanted_sim`), and `analyze_run.py` compares the two.

The firmware's crest/valley rule compares the two halves of the body: the slope of the front half
(head IMU) minus that of the rear half (tail IMU), averaged over one wave cycle (`--bend-rule halves`,
the default). On the real course PPYPP and PYPYP finished in all 4 weight settings (PPYPP 381–434 s,
PYPYP 470–541 s). The older rule, the slope minus its 20 s average (`--bend-rule average`), missed most
valleys: PPYPP still finished in all 4 weight settings, but PYPYP in only 2. The robot's slope estimate is good
(about 3° rms) with either rule.

### The robot's head sensors and the offset protocol

The simulated robot can steer and get unstuck with the sensors the real robot has (2026-11-27):

- **IMUs**: AGX Sensor's accelerometer model (`agxSensor.Accelerometer`) on the head and tail, set up like
  the MC6470 (±2 g, no bias). Note: AGX's default accelerometer model has a 260 m/s² bias on every axis, so
  the parameters are set explicitly. The tilt it gives matches the earlier velocity-difference model to
  0.1° rms (`robot_sensing.IMU_MODEL`).
- **IR sensors** (`--steering ir`): the two Sharp GP2Y0A21 on the head, each a ray cast against the course
  with the sensor's voltage curve (including its wrong readings closer than 10 cm), and the sensor board's
  smoothing and auto-steer copied line by line (`snakeapp/head_sensors.py`). AGX Sensor has no IR sensor
  (only a lidar, which the robot does not have). IR auto-steer is switched on at the maze entrance: on from
  the start, the IR sees the first ramp as a wall and the simulated robot turned away from the hill.
- **Camera** (`--steering line`): the tape line follows the maze's centre line. In the windowless runs the
  camera works out where the tape falls in its two picture bands from its pose; with
  `record_clip.py --camera agx` AGX Sensor's camera renders the picture and the camera's own code
  (colour mix, speck filter, bands) finds the tape. The two agreed to 0.08 rms on a maze run.
- **Offset protocol = the stuck search** (`--recovery`, `snakeapp/recovery.py`; the same in the firmware,
  `Recovery` in `firmware/snake_sensors/sim_terrain.h`, checked step by step by `compare_with_sim.py`):
  stuck in the crest or valley gait (the front-half and rear-half slopes and the IR distance unchanged over
  3 wave cycles, about 7 s) → it tries one change after the other, 4 wave cycles each, the gait choice waiting:
  - valley: head lift (first pitch joint +20°, half its wave), lag 70°, push from the rear (front 0.8,
    rear 1.3 of the wave), head lift + lag 70°, bigger middle (1.3), back off, push from the rear + lag 70°;
  - hilltop: lag 90°, push from the rear, smaller middle (0.7), reach down in front (1.3), back off,
    push from the rear + lag 90°.

  A change after which the shape moved is kept while it works and tried first the next time on that
  terrain. After the whole list, every change again 1.5× bigger (3 rounds), no pitch joint past 50° of
  amplitude + bend. On the measured course at 22° it got PYPYP over both hills in 9 of 11 runs, against
  0 of 4 without it and 1 of 5 with the earlier fixed sequence (logs in `runs/2026-11-27`).

Maze alone (PYPYP): ideal path follower 271 s, IR auto-steer 277 s, camera line 298 s.

### Slither

Add `+slither` to a pitch snake (`PYPYP+slither`, `PPYPP+slither`) to make it weave from side to side
while it crawls up and down: its yaw joints run a small wave on top of the pitch wave
(`gait_controller.set_slither`, default 4°, `--slither <deg>` in the headless runner).

It slithers on flat ground and going downhill, and crawls plain while climbing, through the foot of a
ramp, over a hilltop and in the maze (`SLITHER_GAITS`). Slithering through the transitions rolled it
over, and slithering while climbing cost so much grip that it slid back down the steep 14° ramp. Like
this it is as fast as the plain snake (see the table above).
Bigger amplitudes (6°, 10°) roll it over. See the comments in `gait_controller.py`.

``
& "$env:PYTHONHOME\python.exe" -B .\environment\headless_course.py --configs PYPYP PYPYP+slither --scene course --time 800
``

### Data logs and quick analysis

`--log <folder>` writes one CSV per snake, 10 rows a second (position, gait, slope, steering, tilt, every
joint's angle and target, servo torque and time at the torque limit), plus `run.json` with the settings and
results. `analyze_run.py` reads them: distance and speed, time per gait, every stall, servo load, roll-over,
and with `--plot` a picture next to each log. Give it several folders to get a table comparing the runs.

``
& "$env:PYTHONHOME\python.exe" -B .\environment\headless_course.py --configs PYPYP --scene course --time 750 --log runs\test1
& "$env:PYTHONHOME\python.exe" -B .\environment\analyze_run.py runs\test1 --plot
& "$env:PYTHONHOME\python.exe" -B .\environment\analyze_run.py runs\test1 runs\test2 --brief
& "$env:PYTHONHOME\python.exe" -B .\environment\analyze_run.py runs\test1 --from 300 --to 400
``

For the viewer, set `LOG_DIR` in `environment/course_scene.py`. The analyser needs no AGX.

### Charts for comparing runs

`plot_runs.py` draws charts that compare runs, for reports (PNG, SVG or PDF; needs matplotlib, not AGX).
Each run keeps its colour in every chart, up to 8 runs per chart:

- `summary`: finish time of every run, or where it got stuck or rolled over
- `progress`: how far along the course each run was over time, with the hills, maze and finish marked
- `stalls`: the course profile, and where each run stopped for 15 s or more
- `gaits`: which gait each run used over time (for `--sensing robot` runs also the world-based choice)
- `servo_error`, `servo_torque`: how far each joint lagged behind its target, and its mean torque
- `sensing`, `choice`: for `--sensing robot` runs, the robot's slope and bend estimates against the true
  values, and how often its gait choice matched the world-based one

``
& "$env:PYTHONHOME\python.exe" -B .\environment\plot_runs.py runs\even runs\tail-heavy
& "$env:PYTHONHOME\python.exe" -B .\environment\plot_runs.py runs\a runs\b --snakes PYPYP --labels "firmware rule" "proposed rule" --format png pdf --out report\figures
``

## Robot design

The simulation builds the V5 design (`environment/assets/ssv5`) by default; set `DESIGN = 'v3'` in
`snakeapp/snake_module.py` for the earlier bare modules. Assembly, from the front:

- head (`SS_V5_head`) bolted to the first module's head arm (`SS_V5_arm_head`), so the snake leads with an arm
- five modules: cradle (`SS_V5_krybbe_kort`, or `_lang` per module with `cradles`), Parallax servo, arm (`SS_V5_arm_vanlig`)
- a plate (`SS_V5_mellomplate`) between each pair of modules, with a tooth under each bottom corner
- tail (`SS_V5_tail`) bolted to the last module's cradle
- teeth (`SS_V5_tenner`) under the four bottom corners of the head and of the tail; the notched
  `_head_L` / `_head_R` ones at the head's front corners

The snake stands on the tips of the teeth, 5 mm below the modules. After changing the CAD files, run
`python snakeapp/convert_snake_to_mesh.py v5` to remake the meshes the simulation loads.

The teeth are printed in a rubber-like filament (TPU) for grip. In the simulation they have their own
material (`RUBBER_TEETH` in `snake_module.py`) with friction 0.75 on every surface (`TEETH_FRICTION` in
`course_scene.py`; an estimate from a TPU 95A-on-hardwood figure of 0.70–0.80), against 0.5–0.6 for the
PLA parts. The plates between the modules get the same material, since only their teeth touch the
ground. Measure the real value: put the snake on a board of the track material and tilt it until it
slides; the friction is tan(angle). `--teeth-friction <mu>` sets it for a run, `0` makes the teeth PLA.

The robot weighs about 0.75 kg. The extra weight above the printed plastic (ESP32, camera and IR sensors in
the head; ESP32 and Servo2 in the tail) is split evenly between head and tail by default
(`HEAD_MASS = 0.177`, `TAIL_MASS = 0.153` in `snake_module.py`). Weigh the real head and tail and put the
values there; `--head-mass 0 --tail-mass 0` gives the bare plastic snake (0.61 kg).

## Robot firmware

The robot's own sketches are in `esp32_code/` (motor ESP32, sensor ESP32 and the camera). `firmware/`
holds the motor and sensor sketches with the simulation's gaits added, see `firmware/README.md`.
After tuning gaits here, run `python firmware/sync_from_sim.py` to copy them into the firmware.
