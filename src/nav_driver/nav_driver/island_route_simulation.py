"""Prepare and run an exported island route with the latest Prius algorithms."""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
from time import monotonic
from uuid import uuid4

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .island_route import load_planner
from .island_trajectory import build_island_trajectory
from .prius_autonomy import START_SERVICE, STATUS_TOPIC
from .prius_speed_profile import SpeedLimits, retime_route


TERMINAL_ERRORS = {'tracking_error', 'feedback_timeout', 'operator_stop'}


def stop_launch(process):
    if process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=8)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def run_gazebo(directory, *, headless, cancelled):
    session = f'qt_{uuid4().hex[:12]}'
    argv = [
        'ros2', 'launch', 'nav_driver', 'prius_route.launch.py',
        f'route_file:={directory / "trajectory.json"}', 'autonomous:=true',
        f'gui:={"false" if headless else "true"}', f'session:={session}',
        'tracking_method:=rear_feedforward', f'drive_log:={directory / "drive.csv"}',
    ]
    env = dict(os.environ, ROS_LOG_DIR=str(directory / 'ros'))
    print('Starting Gazebo and waiting for Prius feedback…', flush=True)
    with (directory / 'launch.log').open('w', encoding='utf-8') as log:
        process = subprocess.Popen(argv, stdout=log, stderr=subprocess.STDOUT,
                                   env=env, start_new_session=True)
        try:
            monitor(process, session, headless, cancelled)
        finally:
            stop_launch(process)


def monitor(process, session, headless, cancelled):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('island_route_runner', namespace=f'/{session}')
    state = None

    def receive(msg):
        nonlocal state
        state = msg.data

    subscription = node.create_subscription(String, f'/{session}{STATUS_TOPIC}', receive, 10)
    client = node.create_client(Trigger, f'/{session}{START_SERVICE}')
    deadline = monotonic() + 360
    next_request = 0.
    pending = None
    started = False
    arrived = False
    try:
        while not cancelled():
            if process.poll() is not None:
                if arrived:
                    return
                raise RuntimeError('Gazebo closed before the route finished. See launch.log.')
            rclpy.spin_once(node, timeout_sec=.2)
            if state in TERMINAL_ERRORS:
                raise RuntimeError(f'Prius stopped with status {state}. See drive.csv and launch.log.')
            if state == 'arrived' and not arrived:
                print('Arrived and stopped.' if headless else
                      'Arrived and stopped. Close Gazebo or stop the simulation here.', flush=True)
                arrived = True
                if headless:
                    return
            if started:
                continue
            now = monotonic()
            if now > deadline:
                raise RuntimeError('Timed out waiting for Prius feedback. See launch.log.')
            if pending is not None and pending.done():
                response = pending.result()
                pending = None
                if response and response.success:
                    started = True
                    print('Prius is driving.', flush=True)
            if not started and pending is None and now >= next_request and client.service_is_ready():
                pending = client.call_async(Trigger.Request())
                next_request = now + .5
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('route', type=Path, help='Global route JSON')
    parser.add_argument('--run-dir', required=True, type=Path, help='Directory for the generated trajectory and logs')
    parser.add_argument('--map', type=Path)
    parser.add_argument('--reviews', type=Path)
    parser.add_argument('--method', choices=('quintic_centerline', 'quintic_fillet'),
                        default='quintic_centerline')
    parser.add_argument('--headless', action='store_true')
    args = parser.parse_args()
    cancelled = False
    preparing = True

    def cancel(_sig, _frame):
        nonlocal cancelled
        cancelled = True
        if preparing:
            raise InterruptedError

    signal.signal(signal.SIGINT, cancel)
    signal.signal(signal.SIGTERM, cancel)
    try:
        directory = args.run_dir.resolve()
        directory.mkdir(parents=True, exist_ok=True)
        route = json.loads(args.route.read_text(encoding='utf-8'))
        print('Generating and checking the quintic Prius trajectory…', flush=True)
        data, planner = load_planner(args.map, args.reviews)
        trajectory = retime_route(
            build_island_trajectory(data, planner, route, method=args.method), SpeedLimits(),
        )
        pending = directory / 'trajectory.json.tmp'
        pending.write_text(
            json.dumps(trajectory, ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8',
        )
        pending.replace(directory / 'trajectory.json')
        preparing = False
        if not cancelled:
            run_gazebo(directory, headless=args.headless, cancelled=lambda: cancelled)
        if cancelled:
            print('Simulation stopped.', flush=True)
    except InterruptedError:
        if not cancelled:
            raise
        print('Simulation stopped.', flush=True)
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        parser.exit(1, f'Simulation failed: {exc}\n')


if __name__ == '__main__':
    main()
