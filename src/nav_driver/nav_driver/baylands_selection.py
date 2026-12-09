"""World coordinates and the ROS data contract for the Baylands pose picker."""

from dataclasses import dataclass
import json
import math
from pathlib import Path

from geometry_msgs.msg import Pose
from geometry_msgs.msg import PoseArray
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


FRAME = 'baylands'
TOPIC = '/nav_driver/selection'


@dataclass(frozen=True)
class WorldPose:
    x: float
    y: float
    z: float
    yaw_rad: float

    def __post_init__(self):
        if not all(type(value) in (int, float) and math.isfinite(value)
                   for value in (self.x, self.y, self.z, self.yaw_rad)):
            raise ValueError('Pose requires finite numeric x, y, z and yaw_rad')

    def to_message(self):
        pose = Pose()
        pose.position.x = float(self.x)
        pose.position.y = float(self.y)
        pose.position.z = float(self.z)
        pose.orientation.z = math.sin(self.yaw_rad / 2)
        pose.orientation.w = math.cos(self.yaw_rad / 2)
        return pose

    def launch_argument(self):
        return f'{self.x:.3f} {self.y:.3f} {self.z:.3f} 0 0 {self.yaw_rad:.7f}'


@dataclass(frozen=True)
class BaylandsMap:
    image: Path
    width: int
    height: int
    xmin: float
    ymax: float
    metres_per_pixel: float
    spawn: WorldPose

    @classmethod
    def read(cls, path):
        data = json.loads(path.read_text())
        return cls(
            path.parent / data['image'], data['width_px'], data['height_px'],
            data['xmin'], data['ymax'], data['metres_per_pixel'],
            WorldPose(**data['prius_spawn']),
        )

    @property
    def xmax(self):
        return self.xmin + self.width * self.metres_per_pixel

    @property
    def ymin(self):
        return self.ymax - self.height * self.metres_per_pixel

    def pixel_to_world(self, u, v):
        return self.xmin + u * self.metres_per_pixel, self.ymax - v * self.metres_per_pixel

    def world_to_pixel(self, x, y):
        return (x - self.xmin) / self.metres_per_pixel, (self.ymax - y) / self.metres_per_pixel

    def contains(self, pose):
        return self.xmin <= pose.x <= self.xmax and self.ymin <= pose.y <= self.ymax


def selection_qos():
    return QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


def selection_message(spawn, goal, stamp):
    message = PoseArray()
    message.header.frame_id = FRAME
    message.header.stamp = stamp
    message.poses = [spawn.to_message(), goal.to_message()]
    return message
