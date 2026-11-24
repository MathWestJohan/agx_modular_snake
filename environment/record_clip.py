"""Record a video clip of the simulation, plus still pictures, without opening a window.
From the project root (PowerShell):

    & "$env:PYTHONHOME\\python.exe" -B environment\\record_clip.py --scene hills --time 120 --speed 4 --out clips\\hills.mp4 --stills 20 60

Options: --scene hills|maze|course, --configs (default PYPYP, the robot), --sensing sim|robot (default
robot: the gait choice of the firmware), --ramp-angle <deg> (measured course), --time <simulated s>,
--speed <x> (the video plays x times faster than real time), --view follow|side|top|overview (camera),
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
    parser.add_argument('--view', choices=list(VIEWS) + ['overview'], default='follow')
    parser.add_argument('--size', type=int, nargs=2, default=[1920, 1080])
    parser.add_argument('--out', default='clip.mp4')
    parser.add_argument('--stills', type=float, nargs='*', default=[])
    parser.add_argument('--no-text', action='store_true')
    args = parser.parse_args()
    args.out = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    return vars(args)


if agxPython.getContext() is None and OPTIONS_ENV not in os.environ:
    # Started from the command line: record in a second python (AGX finishes the video file only
    # when its process ends), then take the still pictures out of the finished video.
    import subprocess
    OPTIONS = parse_options()
    agx_args = ['--osgWindow', '0', '--realTime', '0',
                '--window', str(OPTIONS['size'][0]), str(OPTIONS['size'][1]),
                '--captureVideo', '1', '--videoName', OPTIONS['out'],
                '--captureFPS', str(30.0 / OPTIONS['speed']), '--videoFPS', '30',
                '--stopAfter', str(OPTIONS['time'])]
    env = dict(os.environ, **{OPTIONS_ENV: json.dumps(OPTIONS)})
    result = subprocess.run([sys.executable, '-u', '-B', os.path.abspath(__file__)] + agx_args, env=env)
    ffmpeg = os.path.join(os.environ.get('AGX_DIR', ''), 'bin', 'x64', 'ffmpeg.exe')
    stem = os.path.splitext(OPTIONS['out'])[0]
    for t in OPTIONS['stills']:
        picture = '{}_t{:05.1f}.png'.format(stem, t)
        subprocess.run([ffmpeg, '-v', 'error', '-y', '-ss', str(t / OPTIONS['speed']), '-i', OPTIONS['out'],
                        '-frames:v', '1', picture])
        print('still:', picture if os.path.exists(picture) else '(failed) ' + picture)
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
        self.offset = agx.Vec3(*VIEWS[view]) if view in VIEWS else None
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
            self.look(self.target, self.target + self.offset)
        if self.text:
            gaits = '   '.join('{}: {}'.format(r.name, r.controller.situation) for r in self.runners)
            app().getSceneDecorator().setText(0, 't = {:5.1f} s   {}'.format(time, gaits))


def build_scene():
    course_scene.CONFIGS = list(OPTIONS.get('configs', ['PYPYP']))
    course_scene.SENSING = OPTIONS.get('sensing', 'robot')
    if OPTIONS.get('ramp_angle') is not None:
        course_scene.RAMP_ANGLE = OPTIONS['ramp_angle']
        course_scene.TRACKS['measured'] = course_scene.measured_track()
    scene = OPTIONS.get('scene', 'hills')
    runners = course_scene.build_course(hills=scene in ('hills', 'course'), maze=scene in ('maze', 'course'))

    decorator = app().getSceneDecorator()
    decorator.setEnableLogo(False)
    decorator.setBackgroundColor(agx.Vec3(0.55, 0.70, 0.90), agx.Vec3(0.92, 0.95, 1.0))   # light sky
    view = OPTIONS.get('view', 'follow')
    add_event_listener(Camera(runners, view, not OPTIONS.get('no_text', False)))
