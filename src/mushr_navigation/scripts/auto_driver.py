#!/usr/bin/env python
# auto_driver.py -- autonomous ("auto") driving for the MuSHR car.
#
# Reactive potential-field navigator. Click a goal in rviz (the "2D Nav Goal"
# tool, which publishes geometry_msgs/PoseStamped on /move_base_simple/goal) and
# the car drives itself there while steering around walls and pedestrians.
#
# How it works each control cycle:
#   1. Read the car's pose (x, y, theta) in the map frame.
#   2. Build an ATTRACTIVE vector pointing from the car toward the goal.
#   3. Query the ESDF (esdf_node's get_distance_gradient service) a little ahead
#      of the car. The ESDF gradient already points toward open space, so it is
#      used directly as a REPULSIVE vector whose strength grows as the nearest
#      obstacle gets closer.
#   4. desired_heading = atan2(attractive + repulsive).
#   5. Turn the heading error into an Ackermann steering angle (the car cannot
#      turn in place, so we steer proportionally and let it arc), and pick a
#      forward speed that eases off near obstacles and near the goal, with a
#      hard safety stop at d_hardstop.
#
# This runs against the simulator as-is. On the real car, point ~pose_source at
# your localization output (see the pose section below) -- everything else is
# identical.
#
# python2 (ROS Melodic default). rosrun mushr_navigation auto_driver.py
from __future__ import division

import math

import rospy
import tf
from ackermann_msgs.msg import AckermannDrive, AckermannDriveStamped
from geometry_msgs.msg import Pose2D, PoseStamped
from std_msgs.msg import Bool
from mushr_gazebo.srv import GetDistanceGradient


def wrap_to_pi(a):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def clip(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


class AutoDriver(object):
    def __init__(self):
        rospy.init_node("auto_driver")

        # --- topics / services (overridable so this ports to the real car) ---
        self.cmd_topic = rospy.get_param("~cmd_topic", "/ackermann_cmd")
        # The sim's ackermann plugin listens on AckermannDrive (unstamped); the
        # real car's vesc ackermann_to_vesc listens on AckermannDriveStamped.
        # Set ~stamped:=true on the robot.
        self.stamped = rospy.get_param("~stamped", False)
        self.goal_topic = rospy.get_param("~goal_topic", "/move_base_simple/goal")
        self.enable_topic = rospy.get_param("~enable_topic", "/auto_enable")
        self.esdf_service = rospy.get_param(
            "~esdf_service", "/esdf_node/get_distance_gradient")

        # Pose source. "pose2d": subscribe to a geometry_msgs/Pose2D topic
        # (default, matches the sim's /ground_truth_pose). "tf": look up
        # map_frame -> base_frame from tf (use this on the real car, pointing at
        # whatever your localization stack publishes).
        self.pose_source = rospy.get_param("~pose_source", "pose2d")
        self.pose_topic = rospy.get_param("~pose_topic", "/ground_truth_pose")
        self.map_frame = rospy.get_param("~map_frame", "map")
        self.base_frame = rospy.get_param("~base_frame", "base_footprint")

        # --- tuning ---
        self.rate_hz = rospy.get_param("~rate", 20.0)
        self.base_speed = rospy.get_param("~base_speed", 1.0)   # m/s cruise
        self.max_steer = rospy.get_param("~max_steer", 0.34)    # rad, mech. limit
        self.k_steer = rospy.get_param("~k_steer", 1.2)         # heading err -> steer
        self.goal_tol = rospy.get_param("~goal_tol", 0.4)       # m, "arrived"
        self.slowdown_radius = rospy.get_param("~slowdown_radius", 1.0)  # m to goal

        # Obstacle response (metres). Beyond d_influence obstacles are ignored;
        # inside d_slow speed eases down; at/inside d_hardstop we stop.
        self.d_influence = rospy.get_param("~d_influence", 1.2)
        self.d_slow = rospy.get_param("~d_slow", 0.8)
        self.d_hardstop = rospy.get_param("~d_hardstop", 0.3)
        self.k_att = rospy.get_param("~k_att", 1.0)
        self.k_rep = rospy.get_param("~k_rep", 1.6)
        self.lookahead = rospy.get_param("~lookahead", 0.25)    # m ahead to sample ESDF

        # Turn-around / unstuck maneuvering. When the target is well behind the
        # car it cannot be reached by steering alone (Ackermann can't spin in
        # place), so we do a reactive K-turn: arc forward toward the target,
        # and when blocked ahead, reverse with counter-steer (if the rear is
        # clear per the ESDF) to keep rotating the nose around.
        self.turn_thresh = rospy.get_param("~turn_thresh", 1.4)   # rad, "behind"
        self.maneuver_speed = rospy.get_param("~maneuver_speed", 0.5)
        self.clearance_margin = rospy.get_param("~clearance_margin", 0.15)

        self.pose_timeout = rospy.get_param("~pose_timeout", 0.5)  # s

        # --- state ---
        self.pose = None            # (x, y, theta) or None
        self.pose_stamp = None
        self.goal = None            # (x, y) or None
        self.enabled = True

        # --- io ---
        cmd_type = AckermannDriveStamped if self.stamped else AckermannDrive
        self.cmd_pub = rospy.Publisher(self.cmd_topic, cmd_type, queue_size=1)
        rospy.Subscriber(self.goal_topic, PoseStamped, self.goal_cb)
        rospy.Subscriber(self.enable_topic, Bool, self.enable_cb)

        self.tf_listener = None
        if self.pose_source == "tf":
            self.tf_listener = tf.TransformListener()
        else:
            rospy.Subscriber(self.pose_topic, Pose2D, self.pose_cb)

        # ESDF service: optional. If it never comes up (e.g. mapping not running)
        # we still goal-seek, just without obstacle avoidance.
        self.esdf = None
        try:
            rospy.loginfo("auto_driver: waiting for ESDF service %s ...",
                          self.esdf_service)
            rospy.wait_for_service(self.esdf_service, timeout=10.0)
            self.esdf = rospy.ServiceProxy(
                self.esdf_service, GetDistanceGradient)
            rospy.loginfo("auto_driver: ESDF service connected.")
        except rospy.ROSException:
            rospy.logwarn("auto_driver: ESDF service unavailable -- running "
                          "WITHOUT obstacle avoidance (goal-seek only).")

        rospy.loginfo("auto_driver ready. Set a goal with rviz '2D Nav Goal' "
                      "(publishes on %s).", self.goal_topic)

    # ------------------------------------------------------------------ #
    # callbacks
    # ------------------------------------------------------------------ #
    def pose_cb(self, msg):
        self.pose = (msg.x, msg.y, msg.theta)
        self.pose_stamp = rospy.Time.now()

    def goal_cb(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        rospy.loginfo("auto_driver: new goal (%.2f, %.2f)", *self.goal)

    def enable_cb(self, msg):
        self.enabled = msg.data
        if not self.enabled:
            self.stop()
            rospy.loginfo("auto_driver: DISABLED (holding).")
        else:
            rospy.loginfo("auto_driver: ENABLED.")

    # ------------------------------------------------------------------ #
    # helpers
    # ------------------------------------------------------------------ #
    def update_pose_from_tf(self):
        try:
            (trans, rot) = self.tf_listener.lookupTransform(
                self.map_frame, self.base_frame, rospy.Time(0))
            yaw = tf.transformations.euler_from_quaternion(rot)[2]
            self.pose = (trans[0], trans[1], yaw)
            self.pose_stamp = rospy.Time.now()
        except (tf.LookupException, tf.ConnectivityException,
                tf.ExtrapolationException):
            pass

    def query_esdf(self, x, y):
        """Return (distance, gx, gy) at map point (x, y), or None."""
        if self.esdf is None:
            return None
        try:
            r = self.esdf(x, y)
        except rospy.ServiceException:
            return None
        if not r.success:
            return None
        return (r.distance, r.gradient_x, r.gradient_y)

    def publish_cmd(self, speed, steer):
        """Publish a drive command in whichever message type this build uses."""
        if self.stamped:
            cmd = AckermannDriveStamped()
            cmd.header.stamp = rospy.Time.now()
            cmd.drive.speed = speed
            cmd.drive.steering_angle = steer
        else:
            cmd = AckermannDrive()
            cmd.speed = speed
            cmd.steering_angle = steer
        self.cmd_pub.publish(cmd)

    def stop(self):
        self.publish_cmd(0.0, 0.0)

    # ------------------------------------------------------------------ #
    # main loop
    # ------------------------------------------------------------------ #
    def spin(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            if self.pose_source == "tf":
                self.update_pose_from_tf()
            self.step()
            rate.sleep()

    def step(self):
        if not self.enabled:
            return

        # No goal yet, or no/stale pose -> hold still.
        if self.goal is None or self.pose is None:
            self.stop()
            return
        if (rospy.Time.now() - self.pose_stamp).to_sec() > self.pose_timeout:
            rospy.logwarn_throttle(2.0, "auto_driver: pose stale, stopping.")
            self.stop()
            return

        x, y, theta = self.pose
        gx, gy = self.goal

        # Arrived?
        dist_to_goal = math.hypot(gx - x, gy - y)
        if dist_to_goal < self.goal_tol:
            self.stop()
            rospy.loginfo_throttle(5.0, "auto_driver: goal reached, holding.")
            return

        # Attractive vector (unit toward goal, scaled by k_att).
        ang_goal = math.atan2(gy - y, gx - x)
        ax = self.k_att * math.cos(ang_goal)
        ay = self.k_att * math.sin(ang_goal)

        # Repulsive vector from the ESDF, sampled just ahead of the car so we
        # react to what we are driving into rather than what is beside us.
        sx = x + self.lookahead * math.cos(theta)
        sy = y + self.lookahead * math.sin(theta)
        esdf = self.query_esdf(sx, sy)

        rx = ry = 0.0
        obstacle_dist = None
        if esdf is not None:
            obstacle_dist, ggx, ggy = esdf
            if obstacle_dist < self.d_influence:
                gnorm = math.hypot(ggx, ggy)
                if gnorm > 1e-6:
                    # strength: 0 at the influence edge -> k_rep as dist -> 0
                    strength = self.k_rep * (self.d_influence - obstacle_dist) \
                        / self.d_influence
                    rx = strength * (ggx / gnorm)
                    ry = strength * (ggy / gnorm)

        # Desired heading from the blended field.
        desired = math.atan2(ay + ry, ax + rx)
        heading_err = wrap_to_pi(desired - theta)

        # Front clearance (already sampled above); rear clearance for reversing.
        front_dist = obstacle_dist
        rx2 = x - self.lookahead * math.cos(theta)
        ry2 = y - self.lookahead * math.sin(theta)
        rear = self.query_esdf(rx2, ry2)
        rear_dist = rear[0] if rear is not None else None
        front_clear = front_dist is None or \
            front_dist > self.d_hardstop + self.clearance_margin
        rear_clear = rear_dist is None or \
            rear_dist > self.d_hardstop + self.clearance_margin

        # Target well behind us -> K-turn instead of trying to steer straight to it.
        if abs(heading_err) > self.turn_thresh:
            side = 1.0 if heading_err > 0.0 else -1.0
            if front_clear:
                # arc forward, wheels toward the target side (nose swings toward it)
                self.publish_cmd(self.maneuver_speed, side * self.max_steer)
                rospy.loginfo_throttle(1.0, "auto_driver: turning (fwd arc).")
                return
            elif rear_clear:
                # blocked ahead: back up with counter-steer, keep rotating same way
                self.publish_cmd(-self.maneuver_speed, -side * self.max_steer)
                rospy.loginfo_throttle(1.0, "auto_driver: turning (reverse).")
                return
            else:
                self.stop()  # boxed in front and back
                rospy.logwarn_throttle(1.0, "auto_driver: boxed in, holding.")
                return

        # Heading error -> steering angle (clamped to the mechanical limit).
        steer = clip(self.k_steer * heading_err, -self.max_steer, self.max_steer)

        # Speed: cruise, eased down for sharp turns, near obstacles, near goal.
        speed = self.base_speed
        speed *= clip(math.cos(heading_err), 0.25, 1.0)          # sharp turn -> slower
        if obstacle_dist is not None and obstacle_dist < self.d_slow:
            speed *= clip(
                (obstacle_dist - self.d_hardstop)
                / max(1e-3, (self.d_slow - self.d_hardstop)), 0.0, 1.0)
        if dist_to_goal < self.slowdown_radius:
            speed *= clip(dist_to_goal / self.slowdown_radius, 0.2, 1.0)

        # Hard safety stop if we are right up against something ahead.
        if obstacle_dist is not None and obstacle_dist <= self.d_hardstop:
            speed = 0.0
            rospy.logwarn_throttle(
                1.0, "auto_driver: obstacle %.2fm ahead -- safety stop.",
                obstacle_dist)

        self.publish_cmd(speed, steer)

        rospy.loginfo_throttle(
            1.0, "auto_driver: goal %.1fm | obst %s | steer %+.2f | v %.2f",
            dist_to_goal,
            ("%.2fm" % obstacle_dist) if obstacle_dist is not None else "n/a",
            steer, speed)


if __name__ == "__main__":
    try:
        node = AutoDriver()
        node.spin()
    except rospy.ROSInterruptException:
        pass
