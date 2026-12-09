#!/usr/bin/env python3
"""Kinematic stand-in for the rover + mocap, for offline MPPI tests.

Integrates the ROVER (base_link: rover centre, true heading) from /cmd_vel (TwistStamped, as
the base controller gets it) and publishes what the live stack sees from mocap and path_follower:
  - TF world -> FitRosey_passive and /FitRosey_passive/pose: the OptiTrack rigid body, i.e. the
    rover pose moved to the rear-right marker and rotated ~6 deg (config/rover_geometry.yaml,
    geometry_offset:=true, default) -- the rover_pose node turns it back into base_link /
    /rover/pose, as live. geometry_offset:=false: the rigid body IS the rover (the old sim).
  - /odometry/filtered                      (base_link twist from the last 5 poses, like
                                             path_follower.vel_interp on /rover/pose)
  - /roseybot_base_controller/cmd_vel_out   (the command actually applied)
  - rover_tf:=true (default): the rover's own TF, like the real rover (diff_drive odom TF +
    robot_state_publisher): odom -> base_footprint at a deliberately wrong (wheel-odometry) pose,
    and static base_footprint -> base_link. Nav2 must not resolve its robot through it (11/22
    trial 6: our frame was also called base_link -> two parents -> robot at the odometry pose).
The start pose and /sim/reset_pose are rover (base_link) poses.

Base controller rate limiter (on by default, like the real diff_drive_controller
with the Pi's live config): every 1/limit_rate s the applied command moves
toward the latest /cmd_vel by at most accel_vx / accel_wz per second, and is
held in between; /roseybot_base_controller/cmd_vel_out is that applied command.

yaw_scale (default 1.0 = pure kinematics) scales the rover's yaw response to
the applied wz (~0.24 measured over all bags, 10/09), so a rover that turns
less than commanded can be tried without code changes.
Reset the pose by publishing a PoseStamped on /sim/reset_pose.
"""
import collections
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def yaw_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class RoverSim(Node):
    def __init__(self):
        super().__init__('rover_sim')
        self.declare_parameter('rate', 100.0)
        self.declare_parameter('yaw_scale', 1.0)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('start', [0.0, 0.0, 0.0])
        self.declare_parameter('frame', 'FitRosey_passive')
        self.declare_parameter('rate_limiter', True)
        # bench (12/02 bag 35): applied command the base controller still holds when the first
        # /cmd_vel arrives (e.g. [-0.2, 0.53]: MPPI was reversing + turning left just before)
        self.declare_parameter('residual', [0.0, 0.0])
        self.declare_parameter('limit_rate', 10.0)       # Hz, controller_manager update_rate
        self.declare_parameter('accel_vx', 0.5)          # m/s^2, linear.x.max_acceleration (Pi)
        self.declare_parameter('accel_wz', 0.4)  # rad/s^2, angular.z.max_acceleration (0.2117 before 12/09)
        self.declare_parameter('geometry_offset', True)  # publish the rigid body offset from the rover
        self.declare_parameter('base_height', 0.2644)    # m, base_link above the ground (URDF)
        self.declare_parameter('rover_tf', True)         # publish the rover's own odom/base_footprint/base_link TF
        self.declare_parameter('rover_tf_offset', [6.5, 4.2])  # m, wheel-odometry error of that TF
        # re-send the static base_footprint -> base_link every N s (live, zenoh re-delivered the rover's
        # /tf_static mid-run, which is when Nav2 switched base_link's parent): makes the test deterministic
        self.declare_parameter('rover_tf_static_period', 5.0)
        self.geo = None
        if self.get_parameter('geometry_offset').value:
            from nav2_stack import rover_geometry
            self.geo = rover_geometry.load()
        self.applied = (0.0, 0.0)
        self.next_limit = None
        x, y, yaw = self.get_parameter('start').value
        self.state = [x, y, yaw]
        self.cmd = (0.0, 0.0)
        self.cmd_time = None
        self.frame = self.get_parameter('frame').value
        self.hist = collections.deque(maxlen=5)  # (t, x, y, yaw), like path_follower
        self.tf = TransformBroadcaster(self)
        if self.get_parameter('rover_tf').value:
            st = TransformStamped()
            st.header.stamp = self.get_clock().now().to_msg()
            st.header.frame_id, st.child_frame_id = 'base_footprint', 'base_link'
            st.transform.rotation.w = 1.0
            self.static_tf = StaticTransformBroadcaster(self)
            self.static_tf.sendTransform(st)

            def resend():
                st.header.stamp = self.get_clock().now().to_msg()
                self.static_tf.sendTransform(st)
            self.create_timer(self.get_parameter('rover_tf_static_period').value, resend)
        self.pose_pub = self.create_publisher(PoseStamped, f'/{self.frame}/pose', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.out_pub = self.create_publisher(TwistStamped, '/roseybot_base_controller/cmd_vel_out', 10)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(PoseStamped, '/sim/reset_pose', self.on_reset, 10)
        self.dt = 1.0 / self.get_parameter('rate').value
        self.last = self.get_clock().now()
        self.create_timer(self.dt, self.step)

    def on_cmd(self, msg):
        if self.cmd_time is None and not getattr(self, 'residual_done', False):
            self.residual_done = True
            r = self.get_parameter('residual').value
            if any(abs(v) > 1e-9 for v in r):
                self.applied = (float(r[0]), float(r[1]))
                self.get_logger().info(f'residual applied command {self.applied} on the first /cmd_vel')
        self.cmd = (msg.twist.linear.x, msg.twist.angular.z)
        self.cmd_time = self.get_clock().now()

    def on_reset(self, msg):
        q = msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.state = [msg.pose.position.x, msg.pose.position.y, yaw]
        self.cmd, self.cmd_time = (0.0, 0.0), None
        self.applied = (0.0, 0.0)
        self.hist.clear()
        self.get_logger().info(f'reset to ({self.state[0]:.2f}, {self.state[1]:.2f}, '
                               f'{math.degrees(yaw):.1f} deg)')

    def step(self):
        now = self.get_clock().now()
        dt = (now - self.last).nanoseconds * 1e-9
        self.last = now
        vx, wz = self.cmd
        timeout = self.get_parameter('cmd_timeout').value
        if self.cmd_time is None or (now - self.cmd_time).nanoseconds * 1e-9 > timeout:
            vx, wz = 0.0, 0.0
        if self.get_parameter('rate_limiter').value:
            # base controller update: step the applied command toward the target
            t = now.nanoseconds * 1e-9
            period = 1.0 / self.get_parameter('limit_rate').value
            if self.next_limit is None or t >= self.next_limit:
                self.next_limit = t + period
                ax = self.get_parameter('accel_vx').value * period
                az = self.get_parameter('accel_wz').value * period
                avx, awz = self.applied
                self.applied = (avx + max(-ax, min(ax, vx - avx)), awz + max(-az, min(az, wz - awz)))
            vx, wz = self.applied
        else:
            self.applied = (vx, wz)
        applied_vx, applied_wz = vx, wz
        wz *= self.get_parameter('yaw_scale').value
        x, y, yaw = self.state
        # exact arc integration
        if abs(wz) > 1e-9:
            x += vx / wz * (math.sin(yaw + wz * dt) - math.sin(yaw))
            y -= vx / wz * (math.cos(yaw + wz * dt) - math.cos(yaw))
        else:
            x += vx * dt * math.cos(yaw)
            y += vx * dt * math.sin(yaw)
        yaw = math.atan2(math.sin(yaw + wz * dt), math.cos(yaw + wz * dt))
        self.state = [x, y, yaw]
        self.publish(now, applied_vx, applied_wz)   # cmd_vel_out = applied command, before the rover's response

    def rigid_body(self, x, y, yaw):
        """OptiTrack rigid-body pose (position, quaternion xyzw) for the rover pose (x, y, yaw)."""
        if self.geo is None:
            return (x, y, 0.0), yaw_quat(yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        rot_bl = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        rot_rb = rot_bl @ self.geo["R"].T
        pos_rb = np.array([x, y, self.get_parameter('base_height').value]) - rot_rb @ self.geo["t"]
        from scipy.spatial.transform import Rotation
        return tuple(float(v) for v in pos_rb), tuple(float(v) for v in Rotation.from_matrix(rot_rb).as_quat())

    def publish(self, now, vx_applied, wz_applied):
        x, y, yaw = self.state
        stamp = now.to_msg()
        (px, py, pz), (qx, qy, qz, qw) = self.rigid_body(x, y, yaw)
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'world'
        t.child_frame_id = self.frame
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = px, py, pz
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = qx, qy, qz, qw
        tfs = [t]
        if self.get_parameter('rover_tf').value:
            ox, oy = self.get_parameter('rover_tf_offset').value
            w = TransformStamped()
            w.header.stamp = stamp
            w.header.frame_id, w.child_frame_id = 'odom', 'base_footprint'
            w.transform.translation.x, w.transform.translation.y = x + ox, y + oy
            (w.transform.rotation.x, w.transform.rotation.y,
             w.transform.rotation.z, w.transform.rotation.w) = yaw_quat(yaw)
            tfs.append(w)
        self.tf.sendTransform(tfs)

        p = PoseStamped()
        p.header.stamp = stamp
        p.header.frame_id = 'world'
        p.pose.position.x, p.pose.position.y, p.pose.position.z = px, py, pz
        p.pose.orientation.x, p.pose.orientation.y = qx, qy
        p.pose.orientation.z, p.pose.orientation.w = qz, qw
        self.pose_pub.publish(p)

        # odometry like path_follower.opti_callback: pose + twist from the
        # last 5 poses, rotated into the body frame
        self.hist.append((now.nanoseconds * 1e-9, x, y, yaw))
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = 'odom'
        o.child_frame_id = 'rover_centre' if self.geo is not None else self.frame
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        bq = yaw_quat(yaw)
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = bq[2], bq[3]
        if len(self.hist) == self.hist.maxlen:
            t0, x0, y0, h0 = self.hist[0]
            t1, x1, y1, h1 = self.hist[-1]
            T = t1 - t0
            if T > 0:
                vxw, vyw = (x1 - x0) / T, (y1 - y0) / T
                o.twist.twist.linear.x = math.cos(h1) * vxw + math.sin(h1) * vyw
                o.twist.twist.linear.y = -math.sin(h1) * vxw + math.cos(h1) * vyw
                o.twist.twist.angular.z = math.remainder(h1 - h0, 2 * math.pi) / T
        self.odom_pub.publish(o)

        out = TwistStamped()
        out.header.stamp = stamp
        out.header.frame_id = 'rover_centre' if self.geo is not None else self.frame
        out.twist.linear.x, out.twist.angular.z = vx_applied, wz_applied
        self.out_pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(RoverSim())


if __name__ == '__main__':
    main()
