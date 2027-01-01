"""ROS nodes for Gazebo Prius path tracking and independent command expiry."""

import argparse
import csv
import json
import math
from pathlib import Path
import sys
from time import monotonic

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .prius_lateral_tracking import TRACKING_METHODS, RearFeedforward
from .prius_speed_profile import METHOD as CURVATURE_ENVELOPE, SpeedLimits
from .prius_trajectory import MAX_CURVATURE, WHEELBASE


ODOMETRY = '/model/prius/ground_truth'
COMMAND_TOPIC = '/model/prius/cmd_vel'
REQUEST_TOPIC = '/nav_driver/prius/drive_request'
START_SERVICE = '/nav_driver/prius/start'
STOP_SERVICE = '/nav_driver/prius/stop'
STATUS_TOPIC = '/nav_driver/prius/status'
TIMEOUT = .5
PERIOD = .04


def heading(rotation):
    return math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                      1 - 2 * (rotation.y**2 + rotation.z**2))


class CommandGuard(Node):
    """Keep the Gazebo command at zero when the controller or its feedback disappears."""

    def __init__(self):
        super().__init__('prius_command_guard')
        self.request = Twist()
        self.request_time = self.pose_time = -math.inf
        self.output = self.create_publisher(Twist, COMMAND_TOPIC, 1)
        self.create_subscription(Twist, REQUEST_TOPIC, self.receive, 1)
        self.create_subscription(Odometry, ODOMETRY, self.feedback, 1)
        self.create_timer(PERIOD, self.publish)

    def receive(self, msg):
        self.request = msg
        self.request_time = monotonic()

    def feedback(self, _):
        self.pose_time = monotonic()

    def publish(self):
        current = monotonic()
        fresh = current - min(self.pose_time, self.request_time) < TIMEOUT
        self.output.publish(self.request if fresh else Twist())


class RouteController(Node):
    def __init__(self, route_file, log_path, tracking_method='pure_pursuit'):
        super().__init__('prius_route_controller')
        payload = json.loads(Path(route_file).read_text())
        self.path = np.asarray(payload.get('trajectory', []), dtype=float)
        if (self.path.ndim != 2 or self.path.shape[1] != 6 or len(self.path) < 2
                or not np.isfinite(self.path).all() or np.any(np.diff(self.path[:, 0]) <= 0)):
            raise ValueError('Route JSON must contain a validated autonomous trajectory.')
        if tracking_method not in TRACKING_METHODS:
            raise ValueError(f'Unknown tracking method: {tracking_method}')
        self.lateral_tracker = RearFeedforward(self.path) if tracking_method == 'rear_feedforward' else None
        self.speed_limits = None
        profile = payload.get('speed_profile', {})
        if profile.get('method') == CURVATURE_ENVELOPE:
            self.speed_limits = SpeedLimits(**{key: value for key, value in profile.items() if key != 'method'})
            if np.any(self.path[:, 5] < 0) or np.any(self.path[:, 5] > self.speed_limits.max_speed_mps + 1e-9):
                raise ValueError('Reference speeds exceed the configured cruise limit.')
        self.pose = None
        self.pose_time = -math.inf
        self.state = 'ready'
        self.speed_command = 0.
        self.index = 0
        self.stopped_at = None
        self.last_logged = 0.
        self.log_file = Path(log_path).expanduser().open('w', newline='', buffering=1) if log_path else None
        self.csv = csv.writer(self.log_file) if self.log_file else None
        if self.csv:
            self.csv.writerow(('wall_time', 'state', 'x_m', 'y_m', 'yaw_rad', 'speed_mps',
                               'ref_x_m', 'ref_y_m', 'ref_speed_mps', 'progress_m', 'offset_m',
                               'goal_error_m', 'command_mps', 'command_yaw_rate_rad_s', 'steering_rad'))
        self.publisher = self.create_publisher(Twist, REQUEST_TOPIC, 1)
        self.status = self.create_publisher(String, STATUS_TOPIC, 1)
        self.create_subscription(Odometry, ODOMETRY, self.feedback, 1)
        self.create_service(Trigger, START_SERVICE, self.start)
        self.create_service(Trigger, STOP_SERVICE, self.stop)
        self.create_timer(PERIOD, self.tick)
        self.create_timer(.5, self.publish_status)

    def publish_status(self):
        self.status.publish(String(data=self.state))

    def feedback(self, msg):
        pose = msg.pose.pose
        values = (pose.position.x, pose.position.y, heading(pose.orientation), msg.twist.twist.linear.x)
        if all(math.isfinite(v) for v in values):
            self.pose = values
            self.pose_time = monotonic()

    def set_state(self, state):
        if state != self.state:
            self.get_logger().info(state)
            self.state = state
            self.publish_status()

    def start(self, _, response):
        if monotonic() - self.pose_time >= TIMEOUT:
            response.message = 'Waiting for Gazebo ground truth.'
        elif self.state == 'arrived':
            response.message = 'Route completed. Reopen the simulation to restart.'
        elif np.linalg.norm(self.path[self.index, 1:3] - self.pose[:2]) > 1.1:
            response.message = 'Vehicle is too far from its current route position.'
        else:
            self.set_state('driving')
            response.success = True
            response.message = 'Autonomous driving started.'
        return response

    def stop(self, _, response):
        if self.state != 'arrived':
            self.set_state('operator_stop')
        self.speed_command = 0.
        self.publisher.publish(Twist())
        response.success = True
        response.message = 'Stop requested.'
        return response

    def tick(self):
        now = monotonic()
        command = Twist()
        if self.state == 'driving' and now - self.pose_time >= TIMEOUT:
            self.set_state('feedback_timeout')
        if self.pose is None:
            self.publisher.publish(command)
            return
        x, y, yaw, speed = self.pose
        if self.state == 'driving':
            end = np.searchsorted(self.path[:, 0], self.path[self.index, 0] + 4)
            candidates = self.path[self.index:max(end, self.index + 1), 1:3]
            self.index += int(np.argmin(np.linalg.norm(candidates - (x, y), axis=1)))
        progress, rx, ry, ref_yaw, _, ref_speed = self.path[self.index]
        projected_progress = progress
        if self.speed_limits or self.lateral_tracker:
            along = (x-rx)*math.cos(ref_yaw) + (y-ry)*math.sin(ref_yaw)
            projected_progress = float(np.clip(progress+along, self.path[max(self.index-1, 0), 0],
                                                self.path[min(self.index+1, len(self.path)-1), 0]))
        if self.speed_limits:
            ref_speed = float(np.interp(projected_progress, self.path[:, 0], self.path[:, 5]))
        offset = math.hypot(x - rx, y - ry)
        goal_error = math.dist((x, y), self.path[-1, 1:3])
        remaining = self.path[-1, 0] - (projected_progress if self.speed_limits else progress)
        stop_distance, goal_tolerance = (.12, .23) if self.speed_limits else (.30, .35)
        curvature = 0.
        target_speed = None
        if self.state == 'driving':
            if (remaining <= stop_distance and goal_error < goal_tolerance) or self.stopped_at is not None:
                self.stopped_at = now if self.stopped_at is None else self.stopped_at
                if now - self.stopped_at >= .35 and abs(speed) < .08 and (
                    self.speed_limits is None or self.speed_command < .02
                ):
                    self.set_state('arrived')
                elif self.speed_limits:
                    target_speed = 0.
            elif offset > .8:
                self.set_state('tracking_error')
            else:
                if self.lateral_tracker:
                    curvature = self.lateral_tracker.curvature(projected_progress, x, y, yaw)
                else:
                    lookahead = 1.55 + .35 * min(abs(speed), 1)
                    at = min(progress + lookahead, self.path[-1, 0])
                    tx, ty, tyaw = [np.interp(at, self.path[:, 0], self.path[:, i]) for i in (1, 2, 3)]
                    rear = WHEELBASE / 2
                    dx = tx - rear * math.cos(tyaw) - (x - rear * math.cos(yaw))
                    dy = ty - rear * math.sin(tyaw) - (y - rear * math.sin(yaw))
                    curvature = float(np.clip(2 * (-math.sin(yaw)*dx + math.cos(yaw)*dy)
                                              / max(dx*dx + dy*dy, .4), -MAX_CURVATURE, MAX_CURVATURE))
                if self.speed_limits:
                    # Read slightly ahead only at departure to leave the zero-speed anchor.
                    departure = self.path[0, 0] + .06
                    target_speed = (float(np.interp(departure, self.path[:, 0], self.path[:, 5]))
                                    if projected_progress < departure else ref_speed)
                else:
                    slow = min(ref_speed, math.sqrt(.76 * max(remaining, .03)))
                    self.speed_command = min(max(slow, .15), self.speed_command + .50 * PERIOD)
                    command.linear.x = float(self.speed_command)
                    command.angular.z = float(self.speed_command * curvature)
        if target_speed is not None:
            lower = self.speed_command - self.speed_limits.decel_mps2 * PERIOD
            upper = self.speed_command + self.speed_limits.accel_mps2 * PERIOD
            self.speed_command = float(np.clip(target_speed, lower, upper))
            command.linear.x = self.speed_command
            command.angular.z = self.speed_command * curvature
        if command.linear.x == 0:
            self.speed_command = 0.
        self.publisher.publish(command)
        if self.csv and now - self.last_logged >= .095:
            self.last_logged = now
            self.csv.writerow((now, self.state, *self.pose, rx, ry, ref_speed, projected_progress, offset,
                               goal_error, command.linear.x, command.angular.z,
                               math.atan(WHEELBASE * curvature)))

    def destroy_node(self):
        if self.log_file:
            self.log_file.close()
        return super().destroy_node()


def run(node_type, *args):
    rclpy.init()
    node = None
    try:
        node = node_type(*args)
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node:
            node.destroy_node()
        rclpy.try_shutdown()


def controller_main():
    parser = argparse.ArgumentParser(description='Track a validated Prius trajectory.')
    parser.add_argument('route_file')
    parser.add_argument('drive_log', nargs='?', default='')
    parser.add_argument('--tracking-method', choices=TRACKING_METHODS, default='pure_pursuit')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(args=sys.argv)[1:])
    run(RouteController, args.route_file, args.drive_log, args.tracking_method)


def guard_main():
    run(CommandGuard)
