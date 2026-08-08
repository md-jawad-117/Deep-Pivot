#!/usr/bin/env python3
"""Continuous waypoint mission for the tilt-rotor AUV.

Flies a 3D potential field to a goal, holds station there for a moment, then a
new goal appears somewhere else in the pool at a different depth and it sets off
again. Runs until you stop it.

The vehicle controls surge, heave, roll, pitch and yaw. It has no sway, because
every thrust vector stays in the body XZ plane, so it turns towards where it
wants to go rather than strafing.

Known limitation: potential fields have local minima. With a richer obstacle
layout the vehicle can settle where attraction and repulsion cancel and never
arrive. See k_vortex for the one degenerate case this handles.
"""

import math
import random
import subprocess
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

from tilt_allocator import MODEL_NAME, TiltThrustPublisher

ODOM_TOPIC = '/model/tilt_auv/odometry'

# Known map. No sensing involved, these are hardcoded to match the world.
OBSTACLES = [
    {'name': 'pillar_1', 'x': 5.0, 'y': 0.0, 'radius': 0.35},
    {'name': 'pillar_2', 'x': 12.0, 'y': 4.5, 'radius': 0.35},
    {'name': 'pillar_3', 'x': 12.0, 'y': -4.5, 'radius': 0.35},
    {'name': 'pillar_4', 'x': 2.5, 'y': 5.5, 'radius': 0.35},
    {'name': 'pillar_5', 'x': 2.5, 'y': -5.5, 'radius': 0.35},
]

# Pool interior, from worlds/underwater_world.sdf.
POOL = {'xmin': -5.0, 'xmax': 20.0, 'ymin': -10.0, 'ymax': 10.0,
        'zmin': -5.0, 'zmax': 0.0}

# First goal is the original straight-line-through-the-pillar run, so the
# avoidance behaviour is the first thing you see. After that they are random.
FIRST_GOAL = (10.0, 0.0, -3.0)


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def quat_to_rpy(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


class MissionControl(Node):

    def __init__(self):
        super().__init__('mission_control')
        p = self.declare_parameter

        p('world_name', 'underwater_world')
        p('camera_follow', True)
        p('camera_follow_offset', [-1.5, 0.0, 0.6])
        p('goal_marker_name', 'goal_marker')
        p('random_seed', 0)
        p('hold_time_s', 5.0)
        p('leg_timeout_s', 90.0)
        p('goal_tolerance_m', 0.45)
        p('settle_speed_mps', 0.25)

        p('k_attractive', 8.0)          # horizontal goal pull
        p('k_attractive_z', 16.0)       # vertical goal pull
        p('k_repulsive', 200.0)
        p('k_vortex', 0.45)
        p('k_damping', 12.0)
        p('k_wall', 45.0)
        p('wall_margin_m', 1.0)
        p('obstacle_influence_radius_m', 3.1)
        p('obstacle_floor', 0.2)   # repulsion left when it is not in the way
        p('max_repulsive_force_n', 45.0)
        p('robot_radius_m', 1.00)   # hull+props reach 0.51 m, rest is margin

        p('max_surge_force_n', 35.0)
        p('max_heave_force_n', 40.0)
        p('max_yaw_torque_nm', 8.0)
        p('max_rp_torque_nm', 10.0)
        p('kp_yaw', 8.0)
        p('kd_yaw', 6.0)
        p('heading_hold_radius_m', 0.25)
        p('max_yaw_rate_demand', 1.5)
        p('max_avoid_turn_deg', 55.0)
        p('approach_taper_m', 1.5)
        p('reverse_radius_m', 4.0)
        p('terminal_damping', 0.5)
        p('kp_rp', 14.0)
        p('kd_rp', 9.0)

        g = lambda n: self.get_parameter(n).value
        self.world = g('world_name')
        self.camera_follow = g('camera_follow')
        self.camera_offset = list(g('camera_follow_offset'))
        self.marker = g('goal_marker_name')
        self.hold_time = g('hold_time_s')
        self.leg_timeout = g('leg_timeout_s')
        self.goal_tol = g('goal_tolerance_m')
        self.settle_speed = g('settle_speed_mps')
        self.k_att = g('k_attractive')
        self.k_att_z = g('k_attractive_z')
        self.k_rep = g('k_repulsive')
        self.k_vortex = g('k_vortex')
        self.k_damping = g('k_damping')
        self.k_wall = g('k_wall')
        self.wall_margin = g('wall_margin_m')
        self.rho0 = g('obstacle_influence_radius_m')
        self.obstacle_floor = g('obstacle_floor')
        self.max_rep_force = g('max_repulsive_force_n')
        self.robot_radius = g('robot_radius_m')
        self.max_surge = g('max_surge_force_n')
        self.max_heave = g('max_heave_force_n')
        self.max_yaw = g('max_yaw_torque_nm')
        self.max_rp = g('max_rp_torque_nm')
        self.kp_yaw = g('kp_yaw')
        self.kd_yaw = g('kd_yaw')
        self.heading_hold_radius = g('heading_hold_radius_m')
        self.max_yaw_rate_demand = g('max_yaw_rate_demand')
        self.max_avoid_turn = math.radians(g('max_avoid_turn_deg'))
        self.approach_taper = g('approach_taper_m')
        self.reverse_radius = g('reverse_radius_m')
        self.terminal_damping = g('terminal_damping')
        self.kp_rp = g('kp_rp')
        self.kd_rp = g('kd_rp')

        self.rng = random.Random(g('random_seed'))
        self.odom = None
        self.goal = np.array(FIRST_GOAL)
        self.goal_index = 1
        self.arrived_at = None
        self.leg_started_at = None
        self.desired_yaw = 0.0
        self.travel_reversed = False
        self.turn_sign = 0.0
        self.marker_failed = False
        self.camera_engaged = False

        # The goal only ever existed as a Python attribute, which meant a
        # recorder could not tell one leg from the next. Publishing it costs
        # nothing and makes the telemetry self-contained.
        self.goal_pub = self.create_publisher(PointStamped, '/mission/goal', 10)

        self.thrusters = TiltThrustPublisher(self)
        self.create_subscription(Odometry, ODOM_TOPIC, self.on_odom, 10)
        self.create_timer(0.02, self.control_step)

        self.get_logger().info(
            'mission_control up, waypoint 1 at (%.1f, %.1f, %.1f), waiting for %s'
            % (self.goal[0], self.goal[1], self.goal[2], ODOM_TOPIC))
        self.move_marker(self.goal)

    def on_odom(self, msg):
        self.odom = msg
        if self.camera_follow and not self.camera_engaged:
            self.camera_engaged = True
            self.engage_camera_follow()

    def engage_camera_follow(self):
        """Put the GUI camera behind the vehicle and make it chase.

        The world file configures <follow_target> on the CameraTracking plugin,
        but that only primes it, the follow does not actually start. Calling
        /gui/follow is what engages it. Done from here rather than from the
        launch file because by the time odometry is flowing, the GUI is
        certainly up and the model certainly exists.

        Runs on a worker thread: in headless mode there is no GUI, so these
        calls sit there until they time out, and that must not stall control.
        """
        requests = [
            ('/gui/follow', 'gz.msgs.StringMsg',
             'data: "%s"' % MODEL_NAME),
            ('/gui/follow/offset', 'gz.msgs.Vector3d',
             'x: %f, y: %f, z: %f' % tuple(self.camera_offset)),
        ]

        def call():
            for service, req_type, req in requests:
                try:
                    subprocess.run(
                        ['gz', 'service', '-s', service,
                         '--reqtype', req_type, '--reptype', 'gz.msgs.Boolean',
                         '--timeout', '3000', '--req', req],
                        timeout=6, stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL)
                except (OSError, subprocess.SubprocessError):
                    return

        threading.Thread(target=call, daemon=True).start()

    # -- mission ---------------------------------------------------------

    def move_marker(self, g):
        """Drag the green goal sphere to the new waypoint.

        Shells out to gz because the pose service is a Gazebo service, not a
        ROS one, and bridging it for one call per waypoint is not worth it.
        Purely cosmetic, so a failure here is logged once and ignored.
        """
        req = ('name: "%s", position: {x: %f, y: %f, z: %f}, '
               'orientation: {w: 1}' % (self.marker, g[0], g[1], g[2]))
        try:
            subprocess.Popen(
                ['gz', 'service', '-s', '/world/%s/set_pose' % self.world,
                 '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '2000', '--req', req],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError:
            if not self.marker_failed:
                self.marker_failed = True
                self.get_logger().warn(
                    'could not move the goal marker, gz not on PATH. '
                    'Navigation is unaffected.')

    def next_goal(self, pos):
        """Pick a fresh waypoint: inside the pool, clear of the pillar, and far
        enough away to be worth the trip, at a genuinely different depth."""
        for _ in range(200):
            gx = self.rng.uniform(POOL['xmin'] + 2.0, POOL['xmax'] - 2.0)
            gy = self.rng.uniform(POOL['ymin'] + 2.0, POOL['ymax'] - 2.0)
            # Stay clear of the floor and surface keep-out bands, otherwise
            # the wall force fights the goal and the vehicle never settles.
            gz = self.rng.uniform(POOL['zmin'] + 1.2, POOL['zmax'] - 1.2)
            g = np.array([gx, gy, gz])
            if any(math.hypot(gx - o['x'], gy - o['y']) < o['radius'] + 2.0
                   for o in OBSTACLES):
                continue
            if np.linalg.norm(g - pos) < 5.0:
                continue
            if abs(gz - pos[2]) < 0.8:
                continue
            return g
        return np.array([0.0, 0.0, -3.0])

    # -- field -----------------------------------------------------------

    def obstacle_force(self, pos, vel_world):
        """Repulsion from each known obstacle, in the horizontal plane.

        The pillar spans the full depth of the pool, so there is no point
        trying to swim over it.

        The repulsion is gated on whether the obstacle is actually in the way.
        A plain potential field only knows how far away the obstacle is, not
        whether you are heading at it, so it shoves just as hard at something
        you were going to sail safely past as at something you were about to
        hit. That is what makes the vehicle veer wide of a pillar sitting near
        its route but not on it.
        """
        total = np.zeros(3)
        speed = float(np.linalg.norm(vel_world[:2]))
        to_goal = self.goal[:2] - pos[:2]
        goal_dist = float(np.linalg.norm(to_goal))

        for obs in OBSTACLES:
            centre = np.array([obs['x'], obs['y']])
            away = pos[:2] - centre
            dist = np.linalg.norm(away)
            if dist < 1e-6:
                continue
            margin = obs['radius'] + self.robot_radius
            clearance = max(dist - margin, 0.05)
            influence = self.rho0 - margin
            if influence <= 0.0 or clearance >= influence:
                continue
            unit = away / dist
            toward = -unit                      # from vehicle to obstacle

            # Bounded quadratic ramp, not the textbook FIRAS 1/d^2 gradient.
            # FIRAS is unbounded and brutally stiff: with these numbers it goes
            # from 10 N at 1.0 m of clearance to 105 N at 0.5 m to 15000 N at
            # 0.1 m, against an attractive force capped at 40 N. The vehicle
            # feels nothing, then hits a wall, and throws itself sideways.
            ratio = (influence - clearance) / influence
            mag = self.k_rep * ratio * ratio
            # Hard cap, and it matters more than the shape of the ramp.
            # Uncapped, this peaks at 191 N against a vehicle that can produce
            # 40, so close in the field demands a force that cannot be made, in
            # a direction that swings quickly because the geometry changes fast
            # at short range. The controller saturates and thrashes: measured
            # 2.3 times the nacelle activity and 4.6 times the roll inside 2 m
            # of the pillar compared with just outside it. Capping near the
            # vehicle's own authority flattens the field close in, so there is
            # a firm steady push instead of a wall.
            mag = min(mag, self.max_rep_force)

            # How much the obstacle is in the way. Two independent reasons to
            # care, and either alone is enough:
            #   align   - it sits along the line to the goal
            #   closing - we are moving towards it, whatever the goal is
            # Off to one side and not closing, both fall away and only a small
            # floor of repulsion is left, enough to stay honest if the vehicle
            # drifts in later.
            align = (float(np.dot(toward, to_goal / goal_dist))
                     if goal_dist > 1e-6 else 0.0)
            closing = (float(np.dot(toward, vel_world[:2] / speed))
                       if speed > 0.05 else 0.0)
            gate = max(0.0, align, closing)
            mag *= self.obstacle_floor + (1.0 - self.obstacle_floor) * gate

            total[:2] += mag * unit

            # Symmetry breaker: with start, obstacle and goal collinear the
            # repulsion is exactly opposite the attraction and the vehicle
            # parks head-on. A tangential component sweeps it round one side.
            # The sign must push it further onto the side it is already on, so
            # that the centreline is a repeller and not an attractor.
            #
            # Only needed when the obstacle really is between us and the goal,
            # which is the only case that can deadlock. Applying it to an
            # obstacle off to one side just shoves the vehicle sideways for no
            # reason, and that is most of the detour.
            if self.k_vortex > 0.0 and align > 0.5:
                swirl = (align - 0.5) / 0.5
                side = ((self.goal[0] - centre[0]) * away[1]
                        - (self.goal[1] - centre[1]) * away[0])
                sign = 1.0 if side >= 0.0 else -1.0
                total[:2] += (self.k_vortex * swirl * mag
                              * np.array([unit[1], -unit[0]]) * sign)
        return total

    def wall_force(self, pos):
        """Soft push away from the pool floor, surface and four walls.

        Linear ramp rather than the 1/d^2 form used for the pillar: the walls
        are never a goal, only a boundary, so a gentle nudge that cannot blow
        up is the right shape.
        """
        f = np.zeros(3)
        m = self.wall_margin
        for axis, lo, hi in ((0, POOL['xmin'], POOL['xmax']),
                             (1, POOL['ymin'], POOL['ymax']),
                             (2, POOL['zmin'], POOL['zmax'])):
            d_lo = pos[axis] - lo
            d_hi = hi - pos[axis]
            if d_lo < m:
                f[axis] += self.k_wall * (m - max(d_lo, 0.0)) / m
            if d_hi < m:
                f[axis] -= self.k_wall * (m - max(d_hi, 0.0)) / m
        return f

    # -- control ---------------------------------------------------------

    def control_step(self):
        if self.odom is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9

        goal_msg = PointStamped()
        goal_msg.header.stamp = self.get_clock().now().to_msg()
        goal_msg.header.frame_id = 'odom'
        goal_msg.point.x = float(self.goal[0])
        goal_msg.point.y = float(self.goal[1])
        goal_msg.point.z = float(self.goal[2])
        self.goal_pub.publish(goal_msg)
        if self.leg_started_at is None:
            self.leg_started_at = now

        pose = self.odom.pose.pose
        pos = np.array([pose.position.x, pose.position.y, pose.position.z])
        roll, pitch, yaw = quat_to_rpy(pose.orientation)
        rot = quat_to_matrix(pose.orientation)
        tw = self.odom.twist.twist
        # OdometryPublisher reports twist in robot_base_frame, so body already.
        vel_body = np.array([tw.linear.x, tw.linear.y, tw.linear.z])
        rate_body = np.array([tw.angular.x, tw.angular.y, tw.angular.z])

        to_goal = self.goal - pos
        distance = np.linalg.norm(to_goal)
        speed = np.linalg.norm(vel_body)

        # Waypoint sequencing.
        #
        # Arrival latches. It used to be that the whole hold countdown lived
        # inside the "am I there yet" test, which looks reasonable and is
        # badly wrong: the vehicle arrives, drifts a few centimetres back
        # outside the tolerance while station-keeping, and the countdown can no
        # longer run. It then sits there until it happens to wander back inside
        # AND be slow at the same instant. Observed stalls of 70 to 80 seconds
        # on a 5 second hold. Once arrival is latched, the hold always
        # completes and the mission always moves on.
        #
        # The timeout is the matching safety net for the other direction: if a
        # leg is somehow unreachable, give up on it rather than hang forever.
        if self.arrived_at is None:
            if distance < self.goal_tol and speed < self.settle_speed:
                self.arrived_at = now
                self.get_logger().info(
                    'waypoint %d reached at (%.2f, %.2f, %.2f), %.2f m out, '
                    'holding %.0fs' % (self.goal_index, pos[0], pos[1], pos[2],
                                       distance, self.hold_time))
            elif (self.leg_started_at is not None
                    and now - self.leg_started_at > self.leg_timeout):
                self.get_logger().warn(
                    'waypoint %d not reached after %.0fs, %.2f m out, skipping'
                    % (self.goal_index, self.leg_timeout, distance))
                self.arrived_at = now - self.hold_time
        elif now - self.arrived_at > self.hold_time:
            self.goal = self.next_goal(pos)
            self.goal_index += 1
            self.arrived_at = None
            self.leg_started_at = now
            self.get_logger().info(
                'waypoint %d: heading for (%.2f, %.2f, %.2f), depth change '
                '%.2f m' % (self.goal_index, self.goal[0], self.goal[1],
                            self.goal[2], self.goal[2] - pos[2]))
            self.move_marker(self.goal)

        # Attractive term, horizontal and vertical capped separately so that a
        # long transit does not swamp a small depth correction.
        f_world = np.zeros(3)
        f_world[:2] = self.k_att * to_goal[:2]
        horiz = np.linalg.norm(f_world[:2])
        if horiz > self.max_surge:
            f_world[:2] *= self.max_surge / horiz
        f_world[2] = float(np.clip(self.k_att_z * to_goal[2],
                                   -self.max_heave, self.max_heave))

        vel_world = rot @ vel_body
        f_world += self.obstacle_force(pos, vel_world) + self.wall_force(pos)

        # Heading: point the nose along the horizontal force, or point the
        # tail along it and back up.
        #
        # Backing up is not a limp mode on this vehicle. The nacelles tilt
        # through vertical to -90 degrees, so reverse thrust is available at
        # exactly the same authority as forward. That means the vehicle never
        # needs to turn more than 90 degrees to go anywhere.
        #
        # It matters most at the goal. Insisting on nose-first travel means
        # that every time the vehicle overshoots, the demand flips 180 degrees
        # and it turns round while still carrying speed, which sends it round
        # the waypoint in a circle rather than into it. Backing up instead
        # kills the speed along the axis it is already on.
        #
        # Only allowed close in. On a long leg, turning round once is cheaper
        # and looks far more natural than reversing the whole way.
        horiz_force = math.hypot(f_world[0], f_world[1])
        horiz_dist = float(np.linalg.norm(to_goal[:2]))
        if horiz_force > 1.0 and horiz_dist > self.heading_hold_radius:
            raw_yaw = math.atan2(f_world[1], f_world[0])

            # Cap how far avoidance may swing the nose off the direct bearing
            # to the goal. Left to the force balance alone the angle is decided
            # by three numbers that were never chosen with it in mind: at full
            # repulsion against full attraction the demand reaches 116 degrees,
            # past a right angle, and it reads as the vehicle hurling itself
            # sideways. Clamping the demand is far more direct than trying to
            # reverse-engineer the angle out of force gains.
            goal_bearing = math.atan2(to_goal[1], to_goal[0])
            deviation = wrap_pi(raw_yaw - goal_bearing)
            if abs(deviation) > self.max_avoid_turn:
                raw_yaw = wrap_pi(goal_bearing
                                  + math.copysign(self.max_avoid_turn, deviation))
            # Deliberately NOT enabled near obstacles, only near the goal.
            # Allowing it near a pillar was tried and made things markedly
            # worse: the forward/reverse decision flips back and forth as the
            # vehicle rounds the obstacle, and every flip jumps the heading
            # demand by 180 degrees. Nacelle activity within 2 m of the pillar
            # went from 0.089 to 0.146.
            if horiz_dist < self.reverse_radius:
                # Hysteresis on the choice, or it dithers on the boundary.
                err_fwd = abs(wrap_pi(raw_yaw - yaw))
                self.travel_reversed = (err_fwd > math.radians(80)
                                        if self.travel_reversed
                                        else err_fwd > math.radians(95))
            else:
                self.travel_reversed = False
            target_yaw = (wrap_pi(raw_yaw + math.pi) if self.travel_reversed
                          else raw_yaw)
            step = wrap_pi(target_yaw - self.desired_yaw)
            # A goal spawning directly astern is the one genuinely ambiguous
            # case: +pi and -pi are the same demand, so which way to turn is a
            # coin toss decided by the last bit of a float. Worse, it can be
            # tossed again on the next tick, so the vehicle starts one way,
            # reverses, and skids. Commit to a direction once a big turn
            # starts, and hold it until the turn is mostly done.
            if self.turn_sign == 0.0:
                if abs(step) > 0.9 * math.pi:
                    self.turn_sign = 1.0 if step >= 0.0 else -1.0
            elif abs(step) < 0.3 * math.pi:
                self.turn_sign = 0.0
            if self.turn_sign != 0.0:
                step = math.copysign(abs(step), self.turn_sign)
            limit = self.max_yaw_rate_demand * 0.02
            self.desired_yaw = wrap_pi(
                self.desired_yaw + max(-limit, min(limit, step)))
        yaw_err = wrap_pi(self.desired_yaw - yaw)

        f_body = rot.T @ f_world
        # Surge and heave are the only translational axes the vehicle has.
        # f_body[1], sway, is unreachable and is handled by yawing instead.
        # Damping rises as the goal approaches, so it actually stops there
        # rather than sailing through and having to come back.
        damping = self.k_damping * (
            1.0 + self.terminal_damping * (1.0 - min(1.0, distance / 2.0)))
        surge = f_body[0] - damping * vel_body[0]
        heave = f_body[2] - damping * vel_body[2]
        # Do not drive hard while badly misaligned, turn first. With tail-first
        # travel allowed the misalignment is never more than 90 degrees close
        # in, so this rarely bites now.
        surge *= max(0.2, math.cos(yaw_err))

        # Ease off on the approach. Full authority right up to the goal makes
        # for an abrupt, twitchy arrival; tapering the caps with distance
        # gives a gentler one without giving up the ability to get there.
        taper = min(1.0, max(0.4, distance / self.approach_taper))
        surge = float(np.clip(surge, -self.max_surge * taper,
                              self.max_surge * taper))
        heave = float(np.clip(heave, -self.max_heave * taper,
                              self.max_heave * taper))

        # Attitude: hold level. The CoM sits below the CoB so the hull already
        # self-rights; this damps that pendulum and stiffens it.
        tau_roll = float(np.clip(-self.kp_rp * roll - self.kd_rp * rate_body[0],
                                 -self.max_rp, self.max_rp))
        tau_pitch = float(np.clip(-self.kp_rp * pitch - self.kd_rp * rate_body[1],
                                  -self.max_rp, self.max_rp))
        tau_yaw = float(np.clip(self.kp_yaw * yaw_err - self.kd_yaw * rate_body[2],
                                -self.max_yaw, self.max_yaw))

        self.thrusters.publish_wrench(surge, heave, tau_roll, tau_pitch, tau_yaw)


def main():
    rclpy.init()
    node = MissionControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.thrusters.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
