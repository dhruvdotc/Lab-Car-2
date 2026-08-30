#!/usr/bin/env python
# global_planner.py -- global route planning for the MuSHR car.
#
# Turns "auto" mode from a reactive wall-follower into a real navigator: it
# finds a route around obstacles to the goal instead of stopping at the first
# wall in the way.
#
# Pipeline (the standard global-planner + local-controller split):
#   * Build a 2D occupancy grid in the map frame from /cloud (the same laser
#     pointcloud mapping_node/esdf_node use). Recently-hit cells are obstacles;
#     cells decay when not re-observed, so moving pedestrians fade and don't
#     leave permanent walls. Never-seen cells are treated as free, so the car
#     will head into unexplored space toward the goal.
#   * On a goal (/move_base_simple/goal, e.g. rviz "2D Nav Goal"), run A* over
#     the grid with obstacles inflated by the robot radius, producing a route.
#   * Publish that route as nav_msgs/Path on /planned_path (view it in rviz).
#   * Follow it pure-pursuit style: publish a "carrot" waypoint a fixed distance
#     ahead along the route on /local_goal, which auto_driver.py chases while its
#     ESDF repulsion dodges anything dynamic. Re-plan periodically so newly seen
#     walls reshape the route.
#
# So: user goal -> global_planner (route) -> /local_goal -> auto_driver -> car.
#
# python2 (ROS Melodic). rosrun mushr_navigation global_planner.py
from __future__ import division

import heapq
import math

import numpy as np

import rospy
import tf
from geometry_msgs.msg import Pose2D, PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import Bool

SQRT2 = math.sqrt(2.0)


class OccupancyGrid2D(object):
    """Decaying 2D hit grid in the map frame, built from laser points."""

    def __init__(self, origin_x, origin_y, width_m, height_m, res):
        self.res = res
        self.ox = origin_x
        self.oy = origin_y
        self.W = int(round(width_m / res))
        self.H = int(round(height_m / res))
        self.hits = np.zeros((self.H, self.W), dtype=np.float32)

    def in_bounds(self, r, c):
        return 0 <= r < self.H and 0 <= c < self.W

    def world_to_cell(self, x, y):
        c = int((x - self.ox) / self.res)
        r = int((y - self.oy) / self.res)
        return r, c

    def cell_to_world(self, r, c):
        x = self.ox + (c + 0.5) * self.res
        y = self.oy + (r + 0.5) * self.res
        return x, y

    def add_hits(self, xs, ys, inc=1.0, cap=5.0):
        cols = ((xs - self.ox) / self.res).astype(np.int32)
        rows = ((ys - self.oy) / self.res).astype(np.int32)
        m = (rows >= 0) & (rows < self.H) & (cols >= 0) & (cols < self.W)
        rows, cols = rows[m], cols[m]
        np.add.at(self.hits, (rows, cols), inc)
        np.clip(self.hits, 0.0, cap, out=self.hits)

    def decay(self, factor):
        self.hits *= factor


def _disk_offsets(radius_cells):
    r = int(radius_cells)
    return [(dr, dc) for dr in range(-r, r + 1) for dc in range(-r, r + 1)
            if dr * dr + dc * dc <= r * r]


def _shift_or(dst, src, dr, dc):
    """dst[r,c] |= src[r-dr, c-dc], with clipping at the borders (no wrap)."""
    H, W = src.shape
    if dr >= 0:
        rd0, rd1, rs0, rs1 = dr, H, 0, H - dr
    else:
        rd0, rd1, rs0, rs1 = 0, H + dr, -dr, H
    if dc >= 0:
        cd0, cd1, cs0, cs1 = dc, W, 0, W - dc
    else:
        cd0, cd1, cs0, cs1 = 0, W + dc, -dc, W
    dst[rd0:rd1, cd0:cd1] |= src[rs0:rs1, cs0:cs1]


def _dilate(mask, offsets):
    out = np.zeros_like(mask)
    for dr, dc in offsets:
        _shift_or(out, mask, dr, dc)
    return out


class GlobalPlanner(object):
    def __init__(self):
        rospy.init_node("global_planner")

        # --- io / frames ---
        self.goal_topic = rospy.get_param("~goal_topic", "/move_base_simple/goal")
        self.local_goal_topic = rospy.get_param("~local_goal_topic", "/local_goal")
        self.path_topic = rospy.get_param("~path_topic", "/planned_path")
        self.cloud_topic = rospy.get_param("~cloud_topic", "/cloud")
        self.map_frame = rospy.get_param("~map_frame", "map")
        self.base_frame = rospy.get_param("~base_frame", "base_footprint")
        self.pose_source = rospy.get_param("~pose_source", "pose2d")
        self.pose_topic = rospy.get_param("~pose_topic", "/ground_truth_pose")

        # --- grid ---
        res = rospy.get_param("~resolution", 0.1)
        ox = rospy.get_param("~origin_x", -10.0)
        oy = rospy.get_param("~origin_y", -10.0)
        w = rospy.get_param("~width", 40.0)
        h = rospy.get_param("~height", 40.0)
        self.grid = OccupancyGrid2D(ox, oy, w, h, res)
        self.hit_threshold = rospy.get_param("~hit_threshold", 1.0)
        # Slow decay: walls that leave the ~270 deg lidar FOV must persist long
        # enough that the route doesn't thrash as the car turns. Dynamic
        # obstacles (people) still fade over ~15 s, and the local ESDF layer
        # handles them live anyway.
        self.decay_factor = rospy.get_param("~decay_factor", 0.9)
        self.decay_period = rospy.get_param("~decay_period", 1.0)
        self.cloud_stride = rospy.get_param("~cloud_stride", 2)  # subsample points

        # inflation (m -> cells)
        self.inflation_radius = rospy.get_param("~inflation_radius", 0.3)
        self.soft_radius = rospy.get_param("~soft_radius", 0.6)
        self.soft_cost = rospy.get_param("~soft_cost", 0.6)
        self.hard_offsets = _disk_offsets(self.inflation_radius / res)
        self.soft_offsets = _disk_offsets(self.soft_radius / res)

        # --- planning / following ---
        self.lookahead = rospy.get_param("~lookahead", 1.5)
        self.goal_tol = rospy.get_param("~goal_tol", 0.4)
        self.replan_period = rospy.get_param("~replan_period", 3.0)
        self.max_expansions = rospy.get_param("~max_expansions", 300000)
        self.control_rate = rospy.get_param("~control_rate", 10.0)

        # --- state ---
        self.pose = None          # (x, y, theta)
        self.goal = None          # (x, y)
        self.path = None          # Nx2 world points, start -> goal
        self.enabled = True
        self.last_plan_time = rospy.Time(0)
        self.tf_listener = tf.TransformListener()

        # --- io ---
        self.local_goal_pub = rospy.Publisher(
            self.local_goal_topic, PoseStamped, queue_size=1)
        self.path_pub = rospy.Publisher(self.path_topic, Path, queue_size=1, latch=True)
        rospy.Subscriber(self.cloud_topic, PointCloud2, self.cloud_cb, queue_size=2)
        rospy.Subscriber(self.goal_topic, PoseStamped, self.goal_cb)
        rospy.Subscriber(rospy.get_param("~enable_topic", "/auto_enable"),
                         Bool, self.enable_cb)
        if self.pose_source != "tf":
            rospy.Subscriber(self.pose_topic, Pose2D, self.pose_cb)

        rospy.Timer(rospy.Duration(self.decay_period), self.decay_cb)
        rospy.loginfo("global_planner ready. Grid %dx%d @ %.2fm. Set a goal on %s.",
                      self.grid.W, self.grid.H, res, self.goal_topic)

    # ------------------------------------------------------------------ #
    # sensing
    # ------------------------------------------------------------------ #
    def cloud_cb(self, msg):
        try:
            self.tf_listener.waitForTransform(
                self.map_frame, msg.header.frame_id, msg.header.stamp,
                rospy.Duration(0.05))
            (trans, rot) = self.tf_listener.lookupTransform(
                self.map_frame, msg.header.frame_id, msg.header.stamp)
        except (tf.Exception, tf.LookupException, tf.ConnectivityException,
                tf.ExtrapolationException):
            return

        pts = list(point_cloud2.read_points(
            msg, field_names=("x", "y", "z"), skip_nans=True))
        if not pts:
            return
        pts = np.asarray(pts[:: max(1, self.cloud_stride)], dtype=np.float64)

        # rotate+translate the laser points into the map frame (2D is enough)
        yaw = tf.transformations.euler_from_quaternion(rot)[2]
        cs, sn = math.cos(yaw), math.sin(yaw)
        xs = cs * pts[:, 0] - sn * pts[:, 1] + trans[0]
        ys = sn * pts[:, 0] + cs * pts[:, 1] + trans[1]
        self.grid.add_hits(xs, ys)

    def decay_cb(self, _):
        self.grid.decay(self.decay_factor)

    # ------------------------------------------------------------------ #
    # callbacks
    # ------------------------------------------------------------------ #
    def pose_cb(self, msg):
        self.pose = (msg.x, msg.y, msg.theta)

    def update_pose_from_tf(self):
        try:
            (t, r) = self.tf_listener.lookupTransform(
                self.map_frame, self.base_frame, rospy.Time(0))
            self.pose = (t[0], t[1], tf.transformations.euler_from_quaternion(r)[2])
        except (tf.LookupException, tf.ConnectivityException,
                tf.ExtrapolationException):
            pass

    def goal_cb(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        rospy.loginfo("global_planner: goal (%.2f, %.2f)", *self.goal)
        self.replan()

    def enable_cb(self, msg):
        self.enabled = msg.data

    # ------------------------------------------------------------------ #
    # planning
    # ------------------------------------------------------------------ #
    def build_costmaps(self):
        occ = self.grid.hits >= self.hit_threshold
        hard = _dilate(occ, self.hard_offsets)
        soft = _dilate(occ, self.soft_offsets)
        cost = np.where(soft & ~hard, self.soft_cost, 0.0).astype(np.float32)
        return hard, cost

    def nearest_free(self, hard, r, c, max_ring=40):
        """Spiral out from (r,c) to the closest non-blocked cell."""
        if self.grid.in_bounds(r, c) and not hard[r, c]:
            return r, c
        for ring in range(1, max_ring):
            for dr in range(-ring, ring + 1):
                for dc in range(-ring, ring + 1):
                    if max(abs(dr), abs(dc)) != ring:
                        continue
                    rr, cc = r + dr, c + dc
                    if self.grid.in_bounds(rr, cc) and not hard[rr, cc]:
                        return rr, cc
        return None

    def astar(self, hard, cost, start, goal):
        H, W = hard.shape
        sr, sc = start
        gr, gc = goal
        hard = hard.copy()
        hard[sr, sc] = False  # never let the robot's own cell block the search

        nbrs = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2)]

        def h(r, c):
            return math.hypot(r - gr, c - gc)

        open_heap = [(h(sr, sc), 0.0, sr, sc)]
        g_score = {(sr, sc): 0.0}
        came = {}
        expansions = 0

        while open_heap:
            _, g, r, c = heapq.heappop(open_heap)
            if (r, c) == (gr, gc):
                return self._reconstruct(came, (gr, gc))
            if g > g_score.get((r, c), 1e18):
                continue
            expansions += 1
            if expansions > self.max_expansions:
                rospy.logwarn("global_planner: A* expansion cap hit.")
                return None
            for dr, dc, step in nbrs:
                nr, nc = r + dr, c + dc
                if not (0 <= nr < H and 0 <= nc < W) or hard[nr, nc]:
                    continue
                ng = g + step + cost[nr, nc]
                if ng < g_score.get((nr, nc), 1e18):
                    g_score[(nr, nc)] = ng
                    came[(nr, nc)] = (r, c)
                    heapq.heappush(open_heap, (ng + h(nr, nc), ng, nr, nc))
        return None

    @staticmethod
    def _reconstruct(came, node):
        cells = [node]
        while node in came:
            node = came[node]
            cells.append(node)
        cells.reverse()
        return cells

    def _line_free(self, hard, a, b):
        """Bresenham line-of-sight check between two cells over `hard`."""
        (r0, c0), (r1, c1) = a, b
        dr, dc = abs(r1 - r0), abs(c1 - c0)
        sr = 1 if r0 < r1 else -1
        sc = 1 if c0 < c1 else -1
        err = dr - dc
        r, c = r0, c0
        while True:
            if hard[r, c]:
                return False
            if (r, c) == (r1, c1):
                return True
            e2 = 2 * err
            if e2 > -dc:
                err -= dc
                r += sr
            if e2 < dr:
                err += dr
                c += sc

    def simplify(self, hard, cells):
        """Greedy string-pulling: keep only cells needed for line-of-sight."""
        if len(cells) <= 2:
            return cells
        out = [cells[0]]
        i = 0
        while i < len(cells) - 1:
            j = len(cells) - 1
            while j > i + 1 and not self._line_free(hard, cells[i], cells[j]):
                j -= 1
            out.append(cells[j])
            i = j
        return out

    def _path_blocked(self, hard, pts):
        """True if any segment of the committed path now crosses an obstacle."""
        cells = [self.grid.world_to_cell(x, y) for (x, y) in pts]
        for a, b in zip(cells[:-1], cells[1:]):
            if not self.grid.in_bounds(*a) or not self.grid.in_bounds(*b):
                return True
            if not self._line_free(hard, a, b):
                return True
        return False

    def replan(self, hard=None, cost=None):
        if self.goal is None or self.pose is None:
            return
        if hard is None or cost is None:
            hard, cost = self.build_costmaps()
        start = self.grid.world_to_cell(self.pose[0], self.pose[1])
        goal_c = self.grid.world_to_cell(self.goal[0], self.goal[1])
        if not self.grid.in_bounds(*goal_c):
            rospy.logwarn_throttle(5.0, "global_planner: goal outside grid.")
            return
        goal_c = self.nearest_free(hard, *goal_c)
        if goal_c is None:
            rospy.logwarn_throttle(2.0, "global_planner: goal is boxed in.")
            return
        cells = self.astar(hard, cost, start, goal_c)
        if cells is None:
            rospy.logwarn_throttle(2.0, "global_planner: no route found (yet).")
            return
        cells = self.simplify(hard, cells)
        pts = np.array([self.grid.cell_to_world(r, c) for (r, c) in cells])
        # snap the final waypoint to the true goal for a clean arrival
        pts[-1] = self.goal
        self.path = pts
        self.last_plan_time = rospy.Time.now()
        self.publish_path(pts)

    # ------------------------------------------------------------------ #
    # following (pure pursuit carrot)
    # ------------------------------------------------------------------ #
    def carrot(self):
        """Point ~lookahead ahead along the path from the robot."""
        p = self.path
        rob = np.array([self.pose[0], self.pose[1]])
        d = np.linalg.norm(p - rob, axis=1)
        i = int(np.argmin(d))
        acc = 0.0
        for k in range(i, len(p) - 1):
            seg = np.linalg.norm(p[k + 1] - p[k])
            acc += seg
            if acc >= self.lookahead:
                return p[k + 1]
        return p[-1]

    def publish_local_goal(self, xy):
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.map_frame
        msg.pose.position.x = float(xy[0])
        msg.pose.position.y = float(xy[1])
        msg.pose.orientation.w = 1.0
        self.local_goal_pub.publish(msg)

    def publish_path(self, pts):
        path = Path()
        path.header.stamp = rospy.Time.now()
        path.header.frame_id = self.map_frame
        for x, y in pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)

    # ------------------------------------------------------------------ #
    # main loop
    # ------------------------------------------------------------------ #
    def spin(self):
        rate = rospy.Rate(self.control_rate)
        while not rospy.is_shutdown():
            if self.pose_source == "tf":
                self.update_pose_from_tf()
            self.step()
            rate.sleep()

    def step(self):
        if not self.enabled or self.goal is None or self.pose is None:
            return

        # arrived at the final goal?
        if math.hypot(self.goal[0] - self.pose[0],
                      self.goal[1] - self.pose[1]) < self.goal_tol:
            self.publish_local_goal(self.goal)  # let auto_driver settle & stop
            self.path = None
            rospy.loginfo_throttle(5.0, "global_planner: goal reached.")
            return

        # Re-plan on a cadence, but only if the committed route is missing or has
        # become blocked by newly seen obstacles -- otherwise keep following it,
        # which stops the route from thrashing as the map updates.
        if (rospy.Time.now() - self.last_plan_time).to_sec() > self.replan_period:
            hard, cost = self.build_costmaps()
            if self.path is None or self._path_blocked(hard, self.path):
                self.replan(hard, cost)
            self.last_plan_time = rospy.Time.now()

        if self.path is None or len(self.path) < 2:
            # no route yet -> fall back to heading straight at the goal, letting
            # auto_driver's reactive layer cope until a plan appears
            self.publish_local_goal(self.goal)
            return

        self.publish_local_goal(self.carrot())


if __name__ == "__main__":
    try:
        GlobalPlanner().spin()
    except rospy.ROSInterruptException:
        pass
