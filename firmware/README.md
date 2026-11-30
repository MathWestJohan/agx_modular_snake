# Snake robot firmware with the simulation's gaits

These are the robot's own sketches from `esp32_code/`, plus what the simulation needs. `esp32_code/` is left as it was. Every change in the two sketches here is marked `SIM` in the code.

| Board | Sketch | Compared with `esp32_code/` |
|---|---|---|
| Motor ESP32 | `snake_motor/` | Wave formula from the simulation, pitch offset, wave direction setting, pitch test command |
| Sensor ESP32 | `snake_sensors/` | "Sim gait": gait table from the simulation, gait chosen from the slope the IMUs measure |
| Camera (Timer Camera X) | use `esp32_code/snake_camera_line.ino` | No change. The simulation has no tape line, so nothing in it concerns the camera. |

Wiring, Wi-Fi dashboard, link format and speeds, the Servo2 driver, the BOOT button and auto-start are all unchanged. With "Sim gait" off, the sensor board behaves as before.

## What the simulation needed that the robot did not have

The robot is pitch-yaw-pitch-yaw-pitch, which is the simulation's `PYPYP` snake. In the simulation it crawls in caterpillar mode and steers with the yaw joints, as the robot does. These things were missing or different:

| | `esp32_code/` | Simulation | Here |
|---|---|---|---|
| Caterpillar wave direction | head → tail | tail → head moves the snake head first | tail → head by default (`CATERPILLAR_WAVE` in `snake_motor.ino`) |
| Amplitude | 20° slider default | 35° flat and uphill, 30° downhill, 45° at the foot of a hill, 20° in the maze | from the simulation's table when "Sim gait" is on |
| Hilltops | nothing | "crest" gait: 40° wave plus every pitch joint bent 5° down (tuned for the 0.75 kg robot) | pitch offset in the order to the motor board |
| Choosing the gait | by hand | from the slope of the body | from both IMUs and the joint angles |
| Steering on a hilltop or in a valley | up to 30° | at most 10° in the crest and valley gaits (full lock on top of their big wave rolled it over) | the same, `SIM_BIG_WAVE_STEER_DEG` |
| Getting stuck | nothing (the operator changes the gait by hand) | the offset protocol: no progress in the crest or valley gait -> tries gait changes per module one after the other, keeps what works, bigger changes if nothing does (`snakeapp/recovery.py`) | the same (`SIM_RECOVERY`, `Recovery` in `sim_terrain.h`); the head lift and the wave share of each pitch joint are four more numbers in the order |
| Limits | amplitude 0–45°, steering ±30° | – | amplitude 0–60°, steering ±60° (`MAX_AMP_DEG`, `MAX_STEER_DEG` on both boards, and the dashboard sliders), as in the project report. Line following still steers at most 30° (`LINE_MAX_STEER_DEG`), as tested |

Phase lag (120°) already matched, except in the valley gait, which uses 90°. On the measured course
the simulated robot stayed stuck in the valley at 120° and got out at 90°, as the real robot did
when its operator lowered the lag. Speed stays on the slider. The simulation runs the wave on the clock exactly like `snake_motor.ino` does, and uses **0.45 Hz** for this snake. Its servos are modelled as DC motors at 5 V, which have less torque the faster they turn: with a 35° valley wave at 0.55 Hz the snake got stuck at the foot of the 14° ramp in 2 of 4 weight settings; with 45° at 0.45 Hz it finished in all 4. Start at 0.45–0.5 Hz on the robot.

The wave direction is the one change that alters what the robot does with "Sim gait" off. **Check it first** (below).

## Files

```
firmware/
  snake_motor/
    snake_motor.ino     esp32_code/snake_motor.ino + SIM changes
    sim_gait.h          the wave formula (plain C++, checked against the simulation)
  snake_sensors/
    snake_sensors.ino   esp32_code/snake_sensors.ino + SIM changes
    sim_gaits.h         gait tables, generated from the simulation: do not edit
    sim_terrain.h       body slope from the IMUs + joint angles, gait choice (plain C++)
  sync_from_sim.py      simulation -> snake_sensors/sim_gaits.h
  test/                 PC tests (no ESP32 needed)
```

Open each sketch folder in the Arduino IDE as usual (board "ESP32 Dev Module", library "WebSockets" for the sensor sketch). Both compile with ESP32 core 3.3.12.

The order to the motor board has five more numbers at the end: the pitch offset, and the offset protocol's head lift (degrees, + = head up) and the share of the wave the first, the middle and the last pitch joint swing (1 = as the gait, up to 2):

```
$S,mode,amp,freq,lag,dir,steer,pitchOffset,headLift,headAmpScale,midAmpScale,tailAmpScale*CS
```

Old and new sketches still understand each other: the old motor sketch ignores the extra numbers, and the new one treats missing numbers as 0, 0, 1, 1 and 1 (a motor sketch from before 2026-11-28 applies the head lift but not the middle and rear shares). Use the two from this folder together to get the simulation's gaits and the whole offset protocol.

## Checks on the robot, in this order

### 1. Pitch joints bend the right way (motor board, USB)

The simulation's gaits and the slope measurement both need this sign: a **negative** pitch angle bends the snake like a hilltop, with both ends down.

1. Stop the snake and lay it flat and straight.
2. Type `p` in the motor board's Serial Monitor. Every pitch joint goes to −15° for 3 s.
3. Both ends of the snake must go **down**. A pitch joint that lifts its end instead gets `-1` in `DIRECTION`.

### 2. Caterpillar crawls head first

1. "Sim gait" off, direction "forward", press Caterpillar.
2. The snake must crawl **head first**.
3. If it crawls tail first, set `CATERPILLAR_WAVE = -1` in `snake_motor.ino`. Please tell us if that happens: the real robot then moves the opposite way from the simulated one, and the simulation needs correcting.

### 3. IMUs calibrated

"Sim gait" only measures the slope with calibrated IMUs. Calibrate as before: snake flat, straight and still, STOP, "Calibrate IMUs". Then lift the head end by hand: the dashboard's slope must go **positive**. The front IMU must be in the head and the rear IMU in the tail.

### 4. Sim gait

1. Tick "Sim gait" (or USB `g` on the sensor board), then press Caterpillar.
2. The line under the checkboxes shows the gait in use, the slope and the bend. The amplitude slider follows the table.
3. On a ramp the gait should change to `uphill`; over the top to `crest` for a while, then `flat` or `downhill`.

For a course run without a phone, set `START_SIM_GAIT = true` in `snake_sensors.ino`.

## Data log

The dashboard's "Data log" card records every reading the robot sends (20 a second) on the phone. "Stop & save" downloads it as `snakelog_<date>_<time>.csv`. Keep the screen on while logging. Empty cell = no reading.

Columns: `time_s`, `mode`, one per joint (`J1_pitch` …), `steer_deg`, front and rear IMU pitch and roll, `ir_left_cm`, `ir_right_cm`, `line_seen`, `line_pos`, `line_steer_deg`, `follow_line` (the team's original log), then `amp_deg`, `freq_hz`, `lag_deg`, `auto_steer_ir`, `sim_gait` (the Sim-gait mode in use, or `off`), `sim_slope_deg`, `sim_bend_deg` and `sim_pitch_offset_deg`.

## How the gait is chosen

Four times a second, as in the simulation:

1. **Slope.** Each IMU gives the tilt of its own end, which rocks with the wave. The joint angles from the motor board turn that into the slope of the whole body: the line from the last joint to the first, which is what the simulation measures. Two IMUs give two answers, which are averaged.
2. **Bend.** The simulation feels a hilltop or a valley through the ground contacts under the snake. The robot cannot, so it compares the two halves of its body: the slope of the front half (front IMU through joints 0–2) minus the slope of the rear half (rear IMU through joints 2–4). The front pointing higher than the rear is a valley, lower is a hilltop. The wave bends the body as well, so this is averaged over exactly one wave cycle (from the Speed slider), where the wave's own bending cancels. It needs both IMUs; if one is missing it falls back to the older rule, the slope minus its own average over about 20 s (`SIM_BEND_TAU_S`). `SIM_BEND_FROM_HALVES = false` uses the older rule always. The serial status line says which one is in use.
3. **Choice.** The simulation's thresholds: uphill or downhill beyond ±8°, flat within ±4°, crest or valley when the bend passes ±8°. A gait is kept for at least 3 s.
4. **Maze.** The simulation's maze gait is a 20° wave, because the bigger one rolled the snake over between the walls. Two things switch to it:
   - **IR auto-steer** ("Auto-steer (IR)" on the dashboard, `SIM_MAZE_WITH_IR`) on flat ground. The two Sharp IR sensors steer the snake away from the closer wall.
   - **Line following** (`SIM_MAZE_WITH_LINE`), with the camera having seen the tape line in the last 5 s (`SIM_MAZE_LINE_MS`), whatever the slope: entering the maze, the tail is often still on the last ramp. The tape line only runs through the maze, so seeing it means the snake is in the maze. Line following can stay on for the whole course run: on the hills it sees no line and goes straight.

   Auto-steer and line following are never on together: ticking one unticks the other. "Stop at obstacle" (IR, 15 cm) works with either.
5. **Getting unstuck (the offset protocol, `SIM_RECOVERY`).** The gait choice only reacts to the terrain: if the crest or valley gait does not get the snake out, nothing changes. In the demo the head dug into the slope and kept digging. So, also four times a second:
   - **Stuck?** In the crest or valley gait, the slope of the front half and of the rear half of the body (from the IMUs, as for the bend) and the nearer IR distance are averaged over whole wave cycles and compared 3 cycles apart (about 7 s at 0.45 Hz). If none has changed (2°, 2°, 3 cm), the snake is stuck. (Not on a straight ramp: there the shape does not change even when the snake moves, and the robot has no distance sensor.)
   - **Then it searches**, one change after the other, 4 wave cycles each (back off: 2), while the gait choice waits. "Front", "middle" and "rear" are the first, middle and last pitch joint; 1.3 = 1.3 times the gait's wave on that joint.
     - Valley: head lift (the first pitch joint bends the head up 20° and swings half the wave, so the head rides up the slope instead of digging in), lag 70° (what got the real robot out in run 2), push from the rear (front 0.8, rear 1.3), head lift + lag 70°, bigger middle (1.3), back off, push from the rear + lag 70°.
     - Hilltop: lag 90°, push from the rear, smaller middle (0.7), reach down in front (1.3), back off, push from the rear + lag 90°.
   - **Keep what works.** If the shape moved during a change, it is kept while it keeps working, and remembered for that terrain: the next time the snake is stuck there it is tried first. If nothing works, the list starts again with every change 1.5 times bigger (3 rounds at most). No pitch joint gets more than 50° of amplitude plus bend. A new gait (the terrain changed) ends the search.
   - Only going forward. The serial monitor prints every step ("Offset protocol (valley): stuck, trying head lift"), the dashboard's Sim-gait line shows "STUCK, trying ..." or "STUCK, keeping ...", and the data log's `recovery` column has the same text.
   - In the simulation this got PYPYP over both hills in 9 of 11 runs at 22°, against 0 of 4 without it and 1 of 5 with the earlier fixed sequence (head lift, head lift + lag 70°, back off).

## Not tested, and known gaps

- **Nothing here has run on the robot.** It compiles, and the PC tests pass.
- **Crest and valley detection** (step 2 above) was tested in the simulation (`headless_course.py --sensing robot`, with simulated IMUs and the realistic servo model). The slope it measures is good (about 3° rms). With the older rule (slope minus its 20 s average) it missed most valleys, because the snake climbs onto a ramp so slowly that the average keeps up, and PYPYP (this robot) got stuck at the foot of the 14° ramp in 2 of 4 weight settings. With the front/rear halves rule, now the default, it finished in all 4, and on flat ground it never switched by mistake. `firmware/test/compare_with_sim.py` checks that this sketch's rule gives the same numbers as the simulation's copy. Still to check on the robot: that the dashboard's bend goes clearly positive (valley) when the head starts up a ramp. Set `SIM_CREST_VALLEY = false` to switch crest/valley detection off.
- **Tilt while crawling** comes from accelerometers alone. Knocks show up as tilt errors. The slope is averaged over several seconds, which should cover it.
- **The simulation's robot is not weighed.** Its head and tail masses are guesses without the camera, batteries and boards. Heavier ends change how well it climbs.
- **Serpentine and sidewind** are not from the simulation: it has no such gaits for this joint layout. They are unchanged.
- **IR auto-steer ignores the wave** (`SIM_IR_CYCLE_STEER`, since 2026-11-28). The IR sensors sit on the head, which nods about ±18° with the wave: head down the beams hit the floor, head up they look over the walls, and steering by every reading made the snake twitch from side to side. Now it only uses readings taken while the head is level (head IMU within 6° of its average over the last wave cycle), averages them over the last wave cycle, and steers 0.35° per cm of left/right difference (`AUTO_KP_CYCLE`). A sensor touching a wall reads far (the Sharp's fold-back, closer than 6.5 cm), so a sensor that read close a moment ago and suddenly reads far counts as very close (`IrFoldBack`). In the simulated maze: no more twitching, the head never came within 5 cm of a wall (7 s before), 252 s instead of 277 s. Set `SIM_IR_CYCLE_STEER = false` for the old steering.
- **Line following and IR auto-steer** are in the simulation since 2026-11-27 (`--steering line`, `--steering ir`): simulated Sharp sensors and camera, and this sketch's steering code copied line by line (`snakeapp/head_sensors.py`). Where the sensors sit and point on the head is estimated, not measured.
- **The offset protocol** is checked against the simulation's copy step by step (`compare_with_sim.py`: every change, its size and the order they come in), but has not run on the robot. The simulation cannot make the head dig into the foam the way it did in the demo, so how well it works there is untested. In the simulation both runs that failed with it tipped on the second hill's downslope during "push from the rear + lag 90°". Set `SIM_RECOVERY = false` to switch it off.

## Changing the gaits

Tune the gaits in the simulation (`snakeapp/gait_controller.py`), then run this from the project root and upload `snake_sensors` again:

```
python firmware/sync_from_sim.py
```

## PC tests

These check the plain C++ parts on the PC. No ESP32 is needed.

With Visual Studio (from a "x64 Native Tools Command Prompt"), or the same file with `g++ -std=c++17 -o host_test`:
```
cl /std:c++17 /EHsc /Fe:host_test.exe firmware\test\host_test.cpp
```

Then:
```
host_test checks                                          slope from the IMUs, crest detection, tables, wave direction
python firmware/test/compare_with_sim.py host_test.exe    same joint angles and gait choice as the simulation (needs AGX)
```
