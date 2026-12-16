# Use cubic spline interpolation to command the movement type for a smooth trajectory through a series of teleop selected waypoints

import math
from typing import List, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32, String, UInt8
from visualization_msgs.msg import Marker, MarkerArray

from hexabot_control.config import MODE_ESTOP, MODE_SIT, MODE_STAND, MODE_WALK
from hexabot_control.obstacle_avoidance import plan_path


class CubicSpline2D:
    """Natural 2D cubic spline parameterized by cumulative chord length s."""

    def __init__(self, points: List[Tuple[float, float]]):
        pts = np.asarray(points, dtype=float)
        diffs = np.diff(pts, axis=0)
        self.s = np.concatenate(([0.0], np.cumsum(np.hypot(diffs[:, 0], diffs[:, 1]))))
        self.total_length = float(self.s[-1])
        self.cx = self._fit_1d(self.s, pts[:, 0])
        self.cy = self._fit_1d(self.s, pts[:, 1])

    @staticmethod
    def _fit_1d(s: np.ndarray, a: np.ndarray) -> np.ndarray:
        n, h = len(s), np.diff(s)
        A = np.zeros((n, n))
        rhs = np.zeros(n)
        A[0, 0] = A[-1, -1] = 1.0
        for i in range(1, n - 1):
            A[i, i - 1 : i + 2] = [h[i - 1], 2.0 * (h[i - 1] + h[i]), h[i]]
            rhs[i] = 3.0 * ((a[i + 1] - a[i]) / h[i] - (a[i] - a[i - 1]) / h[i - 1])
        c = np.linalg.solve(A, rhs)
        b = (a[1:] - a[:-1]) / h - h * (2.0 * c[:-1] + c[1:]) / 3.0
        d = (c[1:] - c[:-1]) / (3.0 * h)
        return np.column_stack((a[:-1], b, c[:-1], d))

    def sample(self, step: float = 0.02) -> np.ndarray:
        s_vals = np.linspace(0.0, self.total_length, max(2, int(self.total_length / step) + 1))
        idx = np.clip(np.searchsorted(self.s, s_vals, side='right') - 1, 0, len(self.s) - 2)
        ds = s_vals - self.s[idx]
        powers = np.vstack((np.ones_like(ds), ds, ds**2, ds**3))
        return np.column_stack((
            np.sum(self.cx[idx] * powers.T, axis=1),
            np.sum(self.cy[idx] * powers.T, axis=1),
        ))


class TrajectoryPlanner(Node):
    def __init__(self):
        super().__init__('trajectory_planner')

        d = self.declare_parameter
        self.linear_speed = d('linear_speed', 0.06).value
        self.angular_speed = d('angular_speed', 0.5).value
        self.rate = d('rate', 20.0).value
        self.lookahead_dist = d('lookahead_dist', 0.12).value
        self.goal_tolerance = d('goal_tolerance', 0.04).value
        self.turn_in_place_thresh = d('turn_in_place_thresh', 0.35).value
        self.heading_gain = d('heading_gain', 1.5).value
        self.default_gait = d('gait', 'tripod').value
        self.max_waypoints = 4
        # flat list of x, y, radius (odom frame, meters); the robot starts facing +y
        # the two rows make a slalom: pass the first on the left, the second on the right
        flat = d('obstacles', [0.15, 0.6, 0.08,
                               0.75, 0.6, 0.08,
                               -0.15, 1.35, 0.08,
                               -0.75, 1.35, 0.08]).value
        self.obstacles = [tuple(flat[i:i + 3]) for i in range(0, len(flat) - 2, 3)]
        # distance to keep between body center and obstacle surface (feet reach ~0.19 m)
        self.clearance = d('robot_clearance', 0.22).value

        # Publishers matching keyboard_teleop.py
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.gait_pub = self.create_publisher(String, 'gait_cmd', 10)
        self.mode_pub = self.create_publisher(UInt8, 'mode_cmd', 10)
        self.plan_pub = self.create_publisher(Path, 'planned_path', 10)
        self.error_pub = self.create_publisher(Float32, 'tracking_error', 10)

        # latched, so RViz gets the obstacles even if it starts late
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.obstacle_pub = self.create_publisher(MarkerArray, 'obstacles', latched)
        self._publish_obstacles()

        self.create_subscription(PoseStamped, 'goal_pose', self._goal_cb, 10)
        self.create_subscription(Odometry, 'odom', self._odom_cb, 10)
        self.create_subscription(PoseArray, 'waypoints', self._waypoints_cb, 10)
        self.create_subscription(UInt8, 'mode_cmd', self._mode_cb, 10)

        self.curr_x = self.curr_y = self.curr_yaw = 0.0
        self.has_odom = self.walking = False
        self.spline_samples: np.ndarray | None = None
        self.goal_xy: Tuple[float, float] | None = None

        self.timer = self.create_timer(1.0 / self.rate, self._control_loop)

        # demo: stand up, then plan to demo_goal and walk there
        self.demo_goal = d('demo_goal', [0.0, 2.0]).value
        self.demo_timer = None
        if d('demo', False).value:
            # wait for RViz and the other nodes to start
            self.demo_timer = self.create_timer(5.0, self._demo_stand)
        self.get_logger().info('TrajectoryPlanner ready. Publish up to 4 poses to /waypoints.')

    def _demo_stand(self):
        if not self.has_odom:
            return  # try again on the next timer tick
        self.demo_timer.cancel()
        self.get_logger().info('Demo: standing up.')
        self.mode_pub.publish(UInt8(data=MODE_STAND))
        self.demo_timer = self.create_timer(3.0, self._demo_walk)

    def _demo_walk(self):
        self.demo_timer.cancel()
        self.get_logger().info('Demo: planning path and walking to goal.')
        goal = PoseStamped()
        goal.pose.position.x, goal.pose.position.y = map(float, self.demo_goal)
        self._goal_cb(goal)

    def _odom_cb(self, msg: Odometry):
        self.curr_x = msg.pose.pose.position.x
        self.curr_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.curr_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.has_odom = True

    def _mode_cb(self, msg: UInt8):
        if msg.data == MODE_ESTOP:
            if self.demo_timer is not None:
                self.demo_timer.cancel()
            self.spline_samples = self.goal_xy = None
            self.walking = False
            self._publish_stop()
            self.get_logger().warn('ESTOP received; trajectory cleared.')

    def _publish_obstacles(self):
        markers = MarkerArray()
        for i, (x, y, r) in enumerate(self.obstacles):
            m = Marker()
            m.header.frame_id = 'odom'
            m.ns, m.id = 'obstacles', i
            m.type, m.action = Marker.CYLINDER, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), 0.075
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 2.0 * float(r)
            m.scale.z = 0.15
            m.color.r, m.color.g, m.color.b, m.color.a = 0.9, 0.2, 0.2, 1.0
            markers.markers.append(m)
        self.obstacle_pub.publish(markers)

    # RViz "2D Goal Pose" tool: a single waypoint
    def _goal_cb(self, msg: PoseStamped):
        poses = PoseArray()
        poses.poses.append(msg.pose)
        self._waypoints_cb(poses)

    def _waypoints_cb(self, msg: PoseArray):
        if not self.has_odom:
            self.get_logger().warn('Ignoring waypoints: no /odom received yet.')
            return
        if not msg.poses:
            self._stop_and_sit('Empty waypoint list received; trajectory aborted.')
            return
        if len(msg.poses) > self.max_waypoints:
            self.get_logger().warn(f'Truncating {len(msg.poses)} waypoints to {self.max_waypoints}.')

        raw_pts: List[Tuple[float, float]] = [(self.curr_x, self.curr_y)]
        for pose in msg.poses[:self.max_waypoints]:
            pt = (pose.position.x, pose.position.y)
            if math.dist(pt, raw_pts[-1]) <= 0.01:
                continue
            leg = plan_path(raw_pts[-1], pt, self.obstacles, self.clearance)
            if leg is None:
                self.get_logger().warn(
                    f'No path to ({pt[0]:.2f}, {pt[1]:.2f}): blocked or too close to an obstacle.')
                return
            raw_pts.extend(leg)
        if len(raw_pts) < 2:
            self.get_logger().warn('No waypoint is far enough from the robot.')
            return
        self.spline_samples = CubicSpline2D(raw_pts).sample()
        self._publish_plan()
        self.goal_xy = raw_pts[-1]
        self.progress = 0
        self.gait_pub.publish(String(data=self.default_gait))
        self.mode_pub.publish(UInt8(data=MODE_WALK))
        self.walking = True

    def _publish_plan(self):
        path = Path()
        path.header.frame_id = 'odom'
        for x, y in self.spline_samples:
            ps = PoseStamped()
            ps.header.frame_id = 'odom'
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            path.poses.append(ps)
        self.plan_pub.publish(path)

    def _control_loop(self):
        if self.spline_samples is None:
            return
        pos = np.array([self.curr_x, self.curr_y])
        dists = np.linalg.norm(self.spline_samples - pos, axis=1)

        # shouldn't search the whole way ahead, 
        window = dists[self.progress:self.progress + 15]      
        self.progress += int(np.argmin(window))
        # approximate distance off the path
        self.error_pub.publish(Float32(data=float(dists[self.progress])))

        near_end = self.progress >= len(dists) - 5
        if near_end and math.dist(pos, self.goal_xy) < self.goal_tolerance:
            self._stop_and_sit('Goal reached.')
            return

        ahead = np.nonzero(dists[self.progress:] >= self.lookahead_dist)[0]
        i = self.progress + int(ahead[0]) if ahead.size else len(dists) - 1
        tx, ty = self.spline_samples[i]

        heading = self.curr_yaw + math.pi /2
        err = math.atan2(ty-self.curr_y, tx - self.curr_x) - heading
        err = math.atan2(math.sin(err), math.cos(err))

        cmd = Twist()
        wz = self.heading_gain * err
        cmd.angular.z = max(-self.angular_speed, min(self.angular_speed, wz))

        if abs(err) < self.turn_in_place_thresh:
            cmd.linear.x = self.linear_speed

        self.cmd_pub.publish(cmd)

    # publish empty twist to stop robot
    def _publish_stop(self):
        self.cmd_pub.publish(Twist())

    def _stop_and_sit(self, reason: str):
        self.spline_samples = self.goal_xy = None
        self.walking = False
        self._publish_stop()
        self.mode_pub.publish(UInt8(data=MODE_SIT))
        self.get_logger().info(reason)

def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
