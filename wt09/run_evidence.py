#!/usr/bin/env python3
"""Run one isolated Gazebo experiment and save its logs and actual X11 evidence."""

import argparse
from contextlib import ExitStack
import csv
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import time


HERE = Path(__file__).resolve().parent


class Experiment:
    def __init__(self, args, stack):
        self.out = args.output.resolve()
        self.out.mkdir(parents=True, exist_ok=False)
        self.figures = args.figures.resolve()
        self.figures.mkdir(parents=True, exist_ok=True)
        self.stack = stack
        self.env = os.environ.copy()
        self.env.update(
            ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=str(args.domain),
            RMW_IMPLEMENTATION='rmw_cyclonedds_cpp', ROS_LOG_DIR=str(self.out / 'ros'),
            GAZEBO_MASTER_URI=f'http://127.0.0.1:{14600 + args.domain}',
            GAZEBO_MODEL_DATABASE_URI='', GAZEBO_MODEL_PATH='/usr/share/gazebo-11/models',
            GAZEBO_IP='127.0.0.1', QT_X11_NO_MITSHM='1', LIBGL_ALWAYS_SOFTWARE='1',
        )
        self.env.setdefault('CYCLONEDDS_URI', str(HERE / 'cyclonedds.xml'))
        self.commands = stack.enter_context((self.out / 'commands.txt').open('w', buffering=1))

    def start(self, command, name, **kwargs):
        self.commands.write(shlex.join(map(str, command)) + '\n')
        logfile = self.stack.enter_context((self.out / name).open('w'))
        process = subprocess.Popen(
            command, env=self.env, cwd=self.out, stdout=logfile,
            stderr=subprocess.STDOUT, start_new_session=True, **kwargs,
        )
        self.stack.callback(self.stop, process)
        return process

    @staticmethod
    def stop(process):
        # A launch process can exit before all of its children. Reap its entire
        # private process group, including children that outlived their parent.
        for sig, seconds in ((signal.SIGINT, 6), (signal.SIGTERM, 3), (signal.SIGKILL, 3)):
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                process.poll()
                return
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                process.poll()
                try:
                    os.killpg(process.pid, 0)
                except ProcessLookupError:
                    return
                time.sleep(0.05)
        process.poll()

    def run(self, command, seconds=15):
        self.commands.write(shlex.join(map(str, command)) + '\n')
        return subprocess.run(command, env=self.env, cwd=self.out, check=True,
                              text=True, capture_output=True, timeout=seconds).stdout

    def complete(self, process, name, seconds):
        code = process.wait(timeout=seconds)
        if code:
            raise RuntimeError(f'{name} returned {code}; see {self.out}')

    def await_log(self, filename, phrase, process, seconds, node=''):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            lines = (self.out / filename).read_text(errors='replace').splitlines()
            if any(phrase in line and node in line for line in lines):
                return
            if process.poll() is not None:
                break
            time.sleep(0.15)
        raise RuntimeError(f'{phrase!r} never appeared in {self.out / filename}')

    def display(self, number):
        self.env['DISPLAY'] = f':{number}'
        xvfb = self.start(['Xvfb', f':{number}', '-screen', '0', '1600x1000x24',
                           '-nolisten', 'tcp'], 'xvfb.log')
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            try:
                if xvfb.poll() is not None:
                    raise RuntimeError('Xvfb exited')
                self.run(['xdpyinfo'], seconds=2)
                break
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
                time.sleep(0.15)
        else:
            raise RuntimeError('Isolated Xvfb did not become ready')
        self.start(['openbox'], 'openbox.log')

    def window(self, pattern):
        windows = self.run(['xdotool', 'search', '--sync', '--onlyvisible', '--name', pattern])
        return windows.splitlines()[0]

    def place(self, window, x, y, w, h):
        self.run(['xdotool', 'windowsize', window, str(w), str(h)])
        self.run(['xdotool', 'windowmove', window, str(x), str(y)])
        self.run(['xdotool', 'windowactivate', '--sync', window])

    def screenshot(self, filename, window='root'):
        self.run(['import', '-window', window, str(self.figures / filename)])

    def terminal(self, title, command, geometry, font='18'):
        self.start(['xterm', '-T', title, '-fa', 'DejaVu Sans Mono', '-fs', font,
                    '-geometry', geometry, '-bg', '#141b24', '-fg', '#f4f6f7',
                    '-hold', '-e', *command], f'{title}.log')
        return self.window(f'^{re.escape(title)}$')

    def show_terminal(self, filename, title, command):
        wid = self.terminal(title, command, '103x34+16+12')
        time.sleep(0.55)
        self.screenshot(filename, wid)
        self.run(['xdotool', 'windowminimize', wid])

    def bringup(self, mode):
        nav = mode in ('basic', 'obstacle')
        launch = ['ros2', 'launch', 'robot_description', 'ros2_control.launch.py',
                  f'backend:={"legacy" if mode == "legacy" else "ros2_control"}',
                  f'nav2:={str(nav).lower()}', f'obstacle:={str(mode == "obstacle").lower()}',
                  f'gui:={str(mode != "obstacle").lower()}', f'rviz:={str(mode == "basic").lower()}']
        process = self.start(launch, 'launch.log')
        self.await_log('launch.log', 'Control data readiness succeeded', process, 75)
        daemon_start = self.run(['ros2', 'daemon', 'start'])
        if 'has been started' in daemon_start:
            self.stack.callback(self.stop_daemon)
        return process

    def stop_daemon(self):
        try:
            self.run(['ros2', 'daemon', 'stop'], seconds=5)
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
            print('ROS daemon cleanup returned an error on the isolated domain', flush=True)

    def drive(self, legacy):
        gazebo = self.window('^Gazebo')
        self.run(['xdotool', 'key', '--window', gazebo, 'alt+F10'])
        self.place(gazebo, 5, 30, 1020 if not legacy else 1540, 875)
        if legacy:
            time.sleep(2.5)
            self.screenshot('09_00_baseline.png', gazebo)
            process = self.start([str(HERE / 'verify.sh'), 'graph', 'legacy'], 'verify.log')
            sample = self.start(['python3', str(HERE / 'measure_motion.py'), 'reverse',
                                 '--legacy'], 'reverse.log')
            self.complete(sample, 'legacy reverse', 40)
            self.complete(process, 'legacy graph', 80)
            return

        process = self.start([str(HERE / 'verify.sh'), 'graph'], 'verify.log')
        teleop = self.terminal(
            'WT09 Keyboard Teleop', ['ros2', 'run', 'teleop_twist_keyboard',
                                     'teleop_twist_keyboard', '--ros-args',
                                     '-p', 'speed:=0.2', '-p', 'turn:=0.5'],
            '46x31+1028+35', font='14',
        )
        keys = self.start(['python3', str(HERE / 'measure_motion.py'), 'keyboard',
                           '--window', teleop, '--capture', self.figures / '09_03_teleop.png'],
                          'keyboard.log')
        self.complete(keys, 'keyboard measurement', 45)
        self.run(['xdotool', 'key', '--window', teleop, 'ctrl+c'])
        self.run(['xdotool', 'windowminimize', teleop])

        data = self.start(['python3', str(HERE / 'measure_motion.py'), 'motion'], 'motion.log')
        echo = (
            'printf "$ ros2 topic echo --no-daemon /odom --once --field twist.twist\n"; '
            'timeout 8 ros2 topic echo --no-daemon /odom --once --field twist.twist; '
            'printf "\n$ ros2 topic echo --no-daemon /joint_states --once\n"; '
            'timeout 8 ros2 topic echo --no-daemon /joint_states --once'
        )
        terminal = self.terminal('WT09 Odometry and JointState', ['bash', '-c', echo],
                                 '94x38+13+25', font='16')
        time.sleep(2.8)
        self.screenshot('09_05_odom_joint.png', terminal)
        self.run(['xdotool', 'windowminimize', terminal])
        self.complete(data, 'deterministic motion', 95)
        self.complete(process, 'ROS graph verification', 100)

        self.show_terminal('09_01_controllers.png', 'WT09 Active Controllers',
                           ['cat', 'graph/controllers.txt', 'graph/manager_params.txt'])
        self.show_terminal('09_02_interfaces.png', 'WT09 Hardware Interfaces',
                           ['cat', 'graph/hardware.txt', 'graph/interfaces.txt'])
        self.show_terminal('09_04_topics.png', 'WT09 ROS Topic Ownership', [
            'awk', '/^\$|^Type:|^Publisher count:|^Subscription count:|^Node name:|^Endpoint type:/',
            'graph/topic_cmd_vel.txt', 'graph/topic_odom.txt', 'graph/topic_joint_states.txt',
        ])
        self.run(['pdftoppm', '-png', '-scale-to', '1200', '-singlefile',
                  'graph/frames.pdf', 'tf_render'])
        self.start(['display', '-title', 'WT09 TF - tf2_tools view_frames', 'tf_render.png'],
                   'tf_display.log')
        self.screenshot('09_06_tf.png', self.window('WT09 TF'))

    def navigation(self, mode, launch):
        self.await_log('launch.log', 'Managed nodes are active', launch, 75,
                       node='lifecycle_manager_navigation')
        if mode == 'basic':
            rviz = self.window('RViz|rviz2')
            self.place(rviz, 10, 25, 1500, 910)
        graph = self.start([str(HERE / 'verify.sh'), 'graph', 'nav'], 'verify.log')
        script = ['ros2', 'run', 'robot_description', 'nav_mission', '--ros-args',
                  '-p', f'out_dir:={self.out}', '-p', 'run_name:=mission']
        if mode == 'basic':
            script += ['-p', "goals:=['A']"]
        mission = self.start(script, 'mission.log')
        if mode == 'basic':
            self.await_log('mission.log', '] accepted', mission, 45)
            self.run(['ros2', 'topic', 'echo', '--no-daemon', '/plan', '--once', '--field', 'header'], seconds=8)
            time.sleep(1)
            self.screenshot('09_07_nav2_path.png', rviz)
        self.complete(mission, 'nav_mission', 380 if mode == 'obstacle' else 75)
        self.complete(graph, 'navigation graph verification', 135)
        if mode == 'basic':
            with (self.out / 'mission' / 'goals.csv').open() as stream:
                if next(csv.DictReader(stream))['status'] != 'SUCCEEDED':
                    raise RuntimeError('Basic navigation did not succeed')
            self.show_terminal('09_08_nav2_result.png', 'WT09 NavigateToPose Result', [
                'bash', '-c', "grep -E 'send_goal|accepted|result SUCCEEDED' mission.log; "
                "printf '\n$ cat mission/goals.csv\n'; cat mission/goals.csv",
            ])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('legacy', 'control', 'basic', 'obstacle'))
    parser.add_argument('output', type=Path)
    parser.add_argument('figures', type=Path)
    parser.add_argument('--domain', type=int, required=True)
    parser.add_argument('--display', type=int, required=True)
    args = parser.parse_args()
    with ExitStack() as stack:
        test = Experiment(args, stack)
        if args.mode != 'obstacle':
            test.display(args.display)
        launch = test.bringup(args.mode)
        if args.mode in ('legacy', 'control'):
            test.drive(args.mode == 'legacy')
        else:
            test.navigation(args.mode, launch)
        print(f'{args.mode}: experiment complete, evidence in {test.out}', flush=True)


def interrupt(signum, frame):
    raise KeyboardInterrupt


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, interrupt)
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
