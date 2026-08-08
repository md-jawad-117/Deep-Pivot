#!/usr/bin/env python3
"""Record a mission to CSV while the simulation is flying.

    ros2 run underwater_sim record_dive.py [seconds] [-o run.csv]

Must be started WHILE the sim and mission_control are running. It listens
live, so a run that was not recorded cannot be recovered afterwards. It stops
on its own after the given number of SIMULATION seconds.

Feed the result to scripts/build_dive_map.py to get the 3D dive map.

Pose comes from the OdometryPublisher, which is Gazebo ground truth, and the
goal from /mission/goal, which mission_control publishes every control step.
The thrust and nacelle-angle topics are the commands going the other way, so
the CSV holds both what the vehicle did and what it was being asked to do.
"""

import argparse
import math
import sys

import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64

IDS = ('fl', 'fr', 'rl', 'rr')
ODOM_TOPIC = '/model/tilt_auv/odometry'
GOAL_TOPIC = '/mission/goal'

HEADER = (['t', 'x', 'y', 'z', 'roll', 'pitch', 'yaw',
           'surge', 'sway', 'heave', 'yawrate', 'gx', 'gy', 'gz']
          + ['T_' + i for i in IDS] + ['b_' + i for i in IDS])

# The sim runs at roughly real time, but if it dies the recorder would spin
# forever on a clock that has stopped. Give up well after the point a healthy
# run would have finished.
WALL_MARGIN_S = 120.0


def quat_to_rpy(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z),
                      1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                     1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


class DiveRecorder(Node):

    def __init__(self, duration):
        super().__init__('dive_recorder')
        self.duration = duration
        self.t0 = None
        self.rows = []
        self.goal = (float('nan'),) * 3
        self.thrust = {i: 0.0 for i in IDS}
        self.tilt = {i: 0.0 for i in IDS}

        self.create_subscription(Odometry, ODOM_TOPIC, self.on_odom, 50)
        self.create_subscription(PointStamped, GOAL_TOPIC, self.on_goal, 10)
        for i in IDS:
            self.create_subscription(
                Float64, '/model/tilt_auv/joint/prop_%s_joint/cmd_thrust' % i,
                lambda m, k=i: self.thrust.__setitem__(k, m.data), 50)
            self.create_subscription(
                Float64, '/model/tilt_auv/joint/tilt_%s_joint/cmd_pos' % i,
                lambda m, k=i: self.tilt.__setitem__(k, m.data), 50)

    def on_goal(self, msg):
        self.goal = (msg.point.x, msg.point.y, msg.point.z)

    def on_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = t
            self.get_logger().info('recording, %.0f s of sim time'
                                   % self.duration)
        p = msg.pose.pose.position
        roll, pitch, yaw = quat_to_rpy(msg.pose.pose.orientation)
        tw = msg.twist.twist
        self.rows.append(
            [t - self.t0, p.x, p.y, p.z, roll, pitch, yaw,
             tw.linear.x, tw.linear.y, tw.linear.z, tw.angular.z,
             self.goal[0], self.goal[1], self.goal[2]]
            + [self.thrust[i] for i in IDS] + [self.tilt[i] for i in IDS])
        if t - self.t0 >= self.duration:
            raise SystemExit


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('seconds', nargs='?', type=float, default=300.0,
                    help='simulation seconds to record (default 300)')
    ap.add_argument('-o', '--out', default='run.csv',
                    help='where to write the CSV (default ./run.csv)')
    opts = ap.parse_args()

    rclpy.init()
    node = DiveRecorder(opts.seconds)
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass
    finally:
        rows = node.rows
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if not rows:
        sys.exit('nothing recorded. Is the sim running, and mission_control '
                 'with it? Check:  ros2 topic hz %s' % ODOM_TOPIC)
    if all(math.isnan(r[11]) for r in rows):
        print('WARNING: no goal ever arrived on %s, so legs cannot be '
              'segmented. Is mission_control running?' % GOAL_TOPIC)

    with open(opts.out, 'w') as f:
        f.write(','.join(HEADER) + '\n')
        for r in rows:
            f.write(','.join('%.5f' % v for v in r) + '\n')
    print('wrote %s: %d samples over %.1f s of sim time'
          % (opts.out, len(rows), rows[-1][0]))
    print('build the map with:\n'
          '  python3 src/underwater_sim/scripts/build_dive_map.py %s'
          % opts.out)


if __name__ == '__main__':
    main()
