"""Record a video clip of the simulation, plus still pictures, without opening a window.
From the project root (PowerShell):

    & "$env:PYTHONHOME\\python.exe" -B environment\\record_clip.py --scene hills --time 120 --speed 4 --out clips\\hills.mp4 --stills 20 60

Options: --scene hills|maze|course, --configs (default PYPYP, the robot), --sensing sim|robot (default
robot: the gait choice of the firmware), --ramp-angle <deg> (measured course), --time <simulated s>,
--speed <x> (the video plays x times faster than simulated time; recorded at 1x, then sped up with ffmpeg,
which keeps <out>_realtime.mp4 too), --view follow|side|top|overview|auto (camera; auto = follow on the hills,
gliding to top at the maze, whose walls hide the snake from the follow view),
--size <width> <height> (pixels), --stills <t1 t2 ...> (simulated times saved as PNG next to the video),
--no-text (no time / gait line at the top).

It uses AGX's own video capture (ffmpeg from the AGX folder), run with no window (--osgWindow 0).
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, HERE)

import agx
import agxPython

OPTIONS_ENV = 'SNAKE_RECORD_CLIP'

# Camera offsets from the (smoothed) middle of the snake, m: x along the course, y to the side, z up
VIEWS = {
    'follow': (-0.35, -0.85, 0.40),   # a bit behind, to the side and above
    'side':   (0.00, -1.60, 0.30),    # from the side, further away: shows the wave and the hills
    'top':    (-0.30, -0.55, 1.40),   # from above, for the maze
}
CAMERA_TAU = 1.0   # s, how slowly the camera follows (so it does not shake with the wave)


def parse_options():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--scene', choices=['hills', 'maze', 'course'], default='hills')
    parser.add_argument('--configs', nargs='+', default=['PYPYP'])
    parser.add_argument('--sensing', choices=['sim', 'robot'], default='robot')
    parser.add_argument('--ramp-angle', type=float, default=None)
    parser.add_argument('--time', type=float, default=60.0, help='simulated seconds')
    parser.add_argument('--speed', type=float, default=1.0, help='video plays this many times faster')
    parser.add_argument('--view', choices=list(VIEWS) + ['overview', 'auto'], default='follow',
                        help="auto: 'follow' on the hills, gliding to 'top' at the maze (its walls hide the snake "
                             "from the follow view)")
    parser.add_argument('--size', type=int, nargs=2, default=[1920, 1080])
    parser.add_argument('--out', default='clip.mp4')
    parser.add_argument('--stills', type=float, nargs='*', default=[])
    parser.add_argument('--no-text', action='store_true')
    parser.add_argument('--hud', action='store_true',
                        help="the viewer's live HUD (course_scene.Hud) instead of the clip's single line of text")
    parser.add_argument('--steering', choices=['path', 'ir', 'line'], default='path',
                        help="ideal path follower, the robot's IR auto-steer, or its camera line following")
    parser.add_argument('--recovery', action='store_true', help='the offset protocol (snakeapp/recovery.py)')
    parser.add_argument('--camera', choices=['geometric', 'agx'], default='geometric',
                        help="the line camera: worked out from its pose, or rendered by AGX Sensor's camera and "
                             "searched with the camera's own code (writes <out>_camera.csv comparing the two)")
    parser.add_argument('--crest-radius', type=float, default=None, help='hilltop radius, m (measured course)')
    parser.add_argument('--head-mass', type=float, default=None, help='head mass, kg')
    parser.add_argument('--tail-mass', type=float, default=None, help='tail mass, kg')
    args = parser.parse_args()
    args.out = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    return vars(args)


if agxPython.getContext() is None and OPTIONS_ENV not in os.environ:
    # Started from the command line: record in a second python (AGX finishes the video file only
    # when its process ends), then take the still pictures out of the finished video.
    import subprocess
    OPTIONS = parse_options()
    # AGX's capture ignores --captureFPS here (a 20 s run gave a 20 s video at any speed, 2026-11-29), so
    # the video is recorded in simulated time and sped up with ffmpeg afterwards.
    stem = os.path.splitext(OPTIONS['out'])[0]
    speed = OPTIONS['speed']
    recorded = OPTIONS['out'] if speed == 1.0 else stem + '_realtime.mp4'
    agx_args = ['--osgWindow', '0', '--realTime', '0',
                '--window', str(OPTIONS['size'][0]), str(OPTIONS['size'][1]),
                '--captureVideo', '1', '--videoName', recorded,
                '--captureFPS', '30', '--videoFPS', '30',
                '--stopAfter', str(OPTIONS['time'])]
    env = dict(os.environ, **{OPTIONS_ENV: json.dumps(OPTIONS)})
    result = subprocess.run([sys.executable, '-u', '-B', os.path.abspath(__file__)] + agx_args, env=env)
    ffmpeg = os.path.join(os.environ.get('AGX_DIR', ''), 'bin', 'x64', 'ffmpeg.exe')
    for t in OPTIONS['stills']:
        picture = '{}_t{:05.1f}.png'.format(stem, t)
        subprocess.run([ffmpeg, '-v', 'error', '-y', '-ss', str(t), '-i', recorded, '-frames:v', '1', picture])
        print('still:', picture if os.path.exists(picture) else '(failed) ' + picture)
    if speed != 1.0:
        subprocess.run([ffmpeg, '-v', 'error', '-y', '-i', recorded, '-vf', 'setpts=PTS/{}'.format(speed),
                        '-r', '30', '-an', '-c:v', 'libx264', '-crf', '20', '-pix_fmt', 'yuv420p', OPTIONS['out']])
        print('video ({}x):'.format(speed), OPTIONS['out'], ' (simulated time:', recorded + ')')
    else:
        print('video:', OPTIONS['out'])
    sys.exit(result.returncode)

OPTIONS = json.loads(os.environ[OPTIONS_ENV])
if agxPython.getContext() is None:
    # The recording python: snakeapp starts AGX on import and loads this file again as the scene,
    # which calls build_scene below.
    import agxIO   # the fonts of the time / gait line are in the AGX data folder
    agxIO.Environment.instance().getFilePath(agxIO.Environment.RESOURCE_PATH).addFilePath(
        os.path.join(os.environ.get('AGX_DIR', ''), 'data'))
    import snakeapp
    sys.exit(0)

import agxSDK

import course_scene
from snakeapp import add_event_listener, app


class Camera(agxSDK.StepEventListener):
    """Keeps the camera on the snakes (their mean position, smoothed) and writes the status line."""

    def __init__(self, runners, view, text):
        super().__init__(agxSDK.StepEventListener.POST_STEP)
        self.runners = runners
        self.auto = view == 'auto'
        self.offset = agx.Vec3(*VIEWS['follow' if self.auto else view]) if view in VIEWS or self.auto else None
        starts = [r.maze_start_x for r in runners if getattr(r, 'maze_start_x', None) is not None]
        self.maze_x = min(starts) if starts else None
        if self.auto and OPTIONS.get('scene') == 'maze':   # the maze scene starts in the maze: 'top' all along
            self.maze_x = -1e9
        self.text = text
        self.target = None
        if self.offset is None:   # overview: the whole course, from the side
            end = max(x for runner in runners for x, _ in runner.waypoints)
            mid = (end - 0.6) / 2   # the snakes start about 0.5 m before x = 0
            self.look(agx.Vec3(mid, 0, 0), agx.Vec3(mid, -1.2 * end, 0.9 * end))

    @staticmethod
    def look(center, eye):
        data = app().getCameraData()
        data.eye = eye
        data.center = center
        data.up = agx.Vec3.Z_AXIS()
        data.nearClippingPlane = 0.02   # the default cut away the floor close to the camera
        data.farClippingPlane = 50.0
        app().applyCameraData(data)

    def middle(self):
        points = [body.getPosition() for runner in self.runners for body in runner.robot.bodies()]
        mean = agx.Vec3()
        for p in points:
            mean += p
        return mean / len(points)

    def post(self, time):
        if self.offset is not None:
            now = self.middle()
            if self.target is None:
                self.target = now
            else:
                a = min(1.0, self.getSimulation().getTimeStep() / CAMERA_TAU)
                self.target = self.target + (now - self.target) * a
            offset = self.offset
            if self.auto and self.maze_x is not None:   # glide from 'follow' to 'top' over the last 0.6 m
                s = max(0.0, min(1.0, (self.target.x() - (self.maze_x - 0.6)) / 0.6))
                offset = agx.Vec3(*VIEWS['follow']) * (1.0 - s) + agx.Vec3(*VIEWS['top']) * s
            self.look(self.target, self.target + offset)
        if self.text:
            parts = []
            for r in self.runners:
                c = r.controller
                part = '{}: {}'.format(r.name, c.situation)
                if c.recovery is not None and c.recovery.state is not None:
                    part += ' + ' + c.recovery.label
                if c.head_sensors is not None and course_scene.STEERING == 'ir':
                    part += '   IR L {:.0f} R {:.0f} cm'.format(c.head_sensors.left.cm, c.head_sensors.right.cm)
                elif c.head_sensors is not None and course_scene.STEERING == 'line':
                    part += '   line ' + ('{:+.2f}'.format(c.head_sensors.camera.steer) if c.head_sensors.camera.seen else '-')
                    if hasattr(c.head_sensors.camera, 'geometric_steer'):
                        cam = c.head_sensors.camera
                        part += ' (geometric ' + ('{:+.2f}'.format(cam.geometric_steer) if cam.geometric_seen else '-') + ')'
                parts.append(part)
            app().getSceneDecorator().setText(0, 't = {:5.1f} s   {}'.format(time, '   '.join(parts)))


def build_scene():
    course_scene.CONFIGS = list(OPTIONS.get('configs', ['PYPYP']))
    course_scene.SENSING = OPTIONS.get('sensing', 'robot')
    course_scene.STEERING = OPTIONS.get('steering', 'path')
    course_scene.RECOVERY = OPTIONS.get('recovery', False)
    course_scene.HUD = OPTIONS.get('hud', False)   # else the clip writes its own line of text
    from snakeapp import head_sensors
    head_sensors.CAMERA_MODEL = OPTIONS.get('camera', 'geometric')
    from snakeapp import snake_module
    if OPTIONS.get('head_mass') is not None:
        snake_module.HEAD_MASS = OPTIONS['head_mass'] or None
    if OPTIONS.get('tail_mass') is not None:
        snake_module.TAIL_MASS = OPTIONS['tail_mass'] or None
    if OPTIONS.get('crest_radius') is not None:
        course_scene.CREST_RADIUS = OPTIONS['crest_radius']
        course_scene.TRACKS['measured'] = course_scene.measured_track()
    if OPTIONS.get('ramp_angle') is not None:
        course_scene.RAMP_ANGLE = OPTIONS['ramp_angle']
        course_scene.TRACKS['measured'] = course_scene.measured_track()
    scene = OPTIONS.get('scene', 'hills')
    runners = course_scene.build_course(hills=scene in ('hills', 'course'), maze=scene in ('maze', 'course'))

    decorator = app().getSceneDecorator()
    decorator.setEnableLogo(False)
    decorator.setBackgroundColor(agx.Vec3(0.55, 0.70, 0.90), agx.Vec3(0.92, 0.95, 1.0))   # light sky
    view = OPTIONS.get('view', 'follow')
    add_event_listener(Camera(runners, view, not OPTIONS.get('no_text', False) and not OPTIONS.get('hud', False)))
    if OPTIONS.get('camera') == 'agx':
        add_event_listener(CameraLog(runners, os.path.splitext(OPTIONS['out'])[0] + '_camera.csv'))


class CameraLog(agxSDK.StepEventListener):
    """Every camera frame: the tape found in AGX Sensor's picture and where the geometric camera puts it."""

    def __init__(self, runners, path):
        super().__init__(agxSDK.StepEventListener.POST_STEP)
        self.cameras = [(r.name, r.controller.head_sensors.camera) for r in runners if r.controller.head_sensors]
        self.file = open(path, 'w')
        self.file.write('t,snake,images,agx_seen,agx_steer,geometric_seen,geometric_steer\n')
        self.last = {}

    def post(self, time):
        for name, cam in self.cameras:
            if getattr(cam, 'images', 0) != self.last.get(name):
                self.last[name] = cam.images
                self.file.write('{:.2f},{},{},{},{:.3f},{},{:.3f}\n'.format(
                    time, name, cam.images, int(cam.seen), cam.steer, int(cam.geometric_seen), cam.geometric_steer))
                self.file.flush()
