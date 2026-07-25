#!/usr/bin/env python3
"""
EKF-SLAM from scratch — slam_bot
=================================
State vector:  x = [x_r, y_r, theta_r, x_L1, y_L1, x_L2, y_L2, ...]
               robot pose (3) + N landmark positions (2 each)

Inputs:
  /odom        → motion model (prediction step)
  /scan        → landmark extraction + update step

Publishes:
  /slam/path       → estimated robot trajectory
  /slam/landmarks  → estimated landmark positions
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray

import numpy as np
import math


# Tuning parameters 
# Motion noise (how much we trust the odometry)
ALPHA1 = 0.1   # rot noise from rotation
ALPHA2 = 0.01  # rot noise from translation
ALPHA3 = 0.01  # trans noise from translation
ALPHA4 = 0.1   # trans noise from rotation

# Sensor noise (how much we trust the LiDAR)
SIGMA_R     = 0.1   # range std dev (meters)
SIGMA_PHI   = 0.05  # bearing std dev (radians)

# Landmark extraction
RANGE_MIN       = 0.2    # ignore readings closer than this (meters)
RANGE_MAX       = 6.0    # ignore readings farther than this (meters)
CLUSTER_DIST    = 0.3    # max distance between points in a cluster
CLUSTER_MIN_PTS = 3      # min points to form a cluster
MAX_LANDMARKS   = 20     # cap on number of landmarks

# Data association
ASSOCIATION_GATE = 1.5   # Mahalanobis distance threshold for matching


class EkfSlam(Node):

    def __init__(self):
        super().__init__('ekf_slam')

        # State vector and covariance
        # Start with robot pose only: [x, y, theta]
        self.mu = np.zeros(3)          # state mean
        self.sigma = np.eye(3) * 0.01  # state covariance (start confident)

        # Landmark registry: maps landmark_id → index in state vector
        self.landmarks = {}   # { lm_id: state_index }  e.g. {0: 3, 1: 5, ...}
        self.n_landmarks = 0

        # Odometry tracking
        self.last_odom = None
        self.odom_received = False

        # Path for visualization
        self.path_msg = Path()
        self.path_msg.header.frame_id = 'odom'

        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)

        # Publishers 
        self.path_pub    = self.create_publisher(Path,        '/slam/path',      10)
        self.lm_pub      = self.create_publisher(MarkerArray, '/slam/landmarks', 10)
        self.pose_pub    = self.create_publisher(PoseStamped, '/slam/pose',      10)

        self.get_logger().info('EKF-SLAM node started.')

    #  STEP 1 — PREDICTION (motion model)
    def odom_callback(self, msg: Odometry):
        """
        Every time we get a new odometry reading, compute how much the robot
        moved (delta) and propagate the state estimate forward using the
        differential-drive motion model.
        """
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # Extract yaw from quaternion
        q = msg.pose.pose.orientation
        theta = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        if self.last_odom is None:
            self.last_odom = (x, y, theta)
            return

        # Compute odometry delta 
        x_prev, y_prev, theta_prev = self.last_odom
        self.last_odom = (x, y, theta)

        dx    = x - x_prev
        dy    = y - y_prev
        dtheta = self._angle_diff(theta, theta_prev)

        trans = math.sqrt(dx**2 + dy**2)
        rot1  = math.atan2(dy, dx) - theta_prev if trans > 1e-4 else 0.0
        rot2  = dtheta - rot1

        if abs(trans) < 1e-4 and abs(dtheta) < 1e-4:
            return  # Robot not moving — skip prediction

        self._predict(rot1, trans, rot2)
        self.odom_received = True

    def _predict(self, rot1, trans, rot2):
        """
        EKF prediction step.

        Motion model (velocity model, differential drive):
          x'     = x     + trans * cos(theta + rot1)
          y'     = y     + trans * sin(theta + rot1)
          theta' = theta + rot1 + rot2

        We linearize this model with Jacobian G_t to propagate uncertainty.
        """
        n = len(self.mu)
        x, y, theta = self.mu[0], self.mu[1], self.mu[2]

        angle = theta + rot1

        # ── Apply motion model to robot pose
        self.mu[0] += trans * math.cos(angle)
        self.mu[1] += trans * math.sin(angle)
        self.mu[2] = self._wrap_angle(self.mu[2] + rot1 + rot2)

        # Jacobian of motion model w.r.t. state (robot part only)
        # G_robot is 3x3 — derivative of new pose w.r.t. old pose
        G_robot = np.array([
            [1, 0, -trans * math.sin(angle)],
            [0, 1,  trans * math.cos(angle)],
            [0, 0,  1                      ]
        ])

        # Full Jacobian: robot part changes, landmark part is identity
        G = np.eye(n)
        G[0:3, 0:3] = G_robot

        # Motion noise covariance
        # Map noise from control space (rot1, trans, rot2) to state space
        M = np.array([
            [ALPHA1*rot1**2  + ALPHA2*trans**2, 0,                               0],
            [0,                                  ALPHA3*trans**2 + ALPHA4*(rot1**2+rot2**2), 0],
            [0,                                  0,               ALPHA1*rot2**2 + ALPHA2*trans**2]
        ])

        # V maps control noise into state space (3x3 robot block)
        V = np.array([
            [-trans * math.sin(angle), math.cos(angle), 0],
            [ trans * math.cos(angle), math.sin(angle), 0],
            [1,                        0,               1]
        ])

        R = V @ M @ V.T  # 3x3 process noise in state space

        # Propagate covariance: sigma = G * sigma * G^T + R_full
        R_full = np.zeros((n, n))
        R_full[0:3, 0:3] = R

        self.sigma = G @ self.sigma @ G.T + R_full

    #  STEP 2 — LANDMARK EXTRACTION from LiDAR
    def scan_callback(self, msg: LaserScan):
        """
        Process a LaserScan message:
          1. Extract landmark candidates by clustering LiDAR points
          2. For each landmark: associate with known landmarks or add new one
          3. Run EKF update step for each matched landmark
          4. Publish results
        """
        if not self.odom_received:
            return

        landmarks_robot = self._extract_landmarks(msg)

        for (r, phi) in landmarks_robot:
            lm_id = self._associate(r, phi)
            if lm_id == -1:
                lm_id = self._add_landmark(r, phi)
            self._update(r, phi, lm_id)

        self._publish()

    def _extract_landmarks(self, msg: LaserScan):
        """
        Convert LiDAR scan to Cartesian points, cluster them,
        and return the centroid of each cluster as a landmark candidate.

        Returns: list of (range, bearing) tuples in robot frame.
        """
        points = []
        angle = msg.angle_min

        for r in msg.ranges:
            if RANGE_MIN < r < RANGE_MAX and not math.isinf(r) and not math.isnan(r):
                px = r * math.cos(angle)
                py = r * math.sin(angle)
                points.append((px, py))
            angle += msg.angle_increment

        if not points:
            return []

        # Simple distance-based clustering
        clusters = []
        current = [points[0]]

        for i in range(1, len(points)):
            dx = points[i][0] - current[-1][0]
            dy = points[i][1] - current[-1][1]
            if math.sqrt(dx**2 + dy**2) < CLUSTER_DIST:
                current.append(points[i])
            else:
                if len(current) >= CLUSTER_MIN_PTS:
                    clusters.append(current)
                current = [points[i]]

        if len(current) >= CLUSTER_MIN_PTS:
            clusters.append(current)

        # Compute centroid of each cluster → landmark candidate
        landmarks = []
        for cluster in clusters:
            cx = np.mean([p[0] for p in cluster])
            cy = np.mean([p[1] for p in cluster])
            r   = math.sqrt(cx**2 + cy**2)
            phi = math.atan2(cy, cx)
            landmarks.append((r, phi))

        return landmarks

    #  STEP 3 — DATA ASSOCIATION
    def _associate(self, r_obs, phi_obs):
        """
        Match an observed landmark to a known landmark using Mahalanobis distance.

        For each known landmark, compute the expected observation from current
        pose estimate, then measure how surprising the actual observation is
        given our uncertainty. If the closest match is below the gate threshold,
        return that landmark's id. Otherwise return -1 (new landmark).
        """
        if self.n_landmarks == 0:
            return -1

        x_r, y_r, theta = self.mu[0], self.mu[1], self.mu[2]

        best_id   = -1
        best_dist = ASSOCIATION_GATE

        for lm_id, idx in self.landmarks.items():
            lm_x = self.mu[idx]
            lm_y = self.mu[idx + 1]

            # Expected observation
            dx = lm_x - x_r
            dy = lm_y - y_r
            q  = dx**2 + dy**2

            r_hat   = math.sqrt(q)
            phi_hat = self._wrap_angle(math.atan2(dy, dx) - theta)

            # Innovation
            innov = np.array([r_obs - r_hat,
                               self._angle_diff(phi_obs, phi_hat)])

            # Jacobian of observation model H (2 x n)
            n = len(self.mu)
            H = np.zeros((2, n))
            sq = math.sqrt(q)

            H[0, 0] = -dx / sq;   H[0, 1] = -dy / sq
            H[1, 0] =  dy / q;    H[1, 1] = -dx / q;  H[1, 2] = -1.0
            H[0, idx]   =  dx / sq;  H[0, idx+1] =  dy / sq
            H[1, idx]   = -dy / q;   H[1, idx+1] =  dx / q

            # Innovation covariance S
            Q = np.diag([SIGMA_R**2, SIGMA_PHI**2])
            S = H @ self.sigma @ H.T + Q

            # Mahalanobis distance
            try:
                d = math.sqrt(innov @ np.linalg.inv(S) @ innov)
            except np.linalg.LinAlgError:
                continue

            if d < best_dist:
                best_dist = d
                best_id   = lm_id

        return best_id

    def _add_landmark(self, r, phi):
        """
        Add a new landmark to the state vector.
        Initialize its position from current robot pose + observation.
        Initialize its uncertainty as large (we just saw it for the first time).
        """
        if self.n_landmarks >= MAX_LANDMARKS:
            return -1

        x_r, y_r, theta = self.mu[0], self.mu[1], self.mu[2]

        lm_x = x_r + r * math.cos(theta + phi)
        lm_y = y_r + r * math.sin(theta + phi)

        # Expand state vector
        self.mu = np.append(self.mu, [lm_x, lm_y])

        # Expand covariance: new landmark starts with high uncertainty
        n = len(self.sigma)
        new_sigma = np.zeros((n+2, n+2))
        new_sigma[:n, :n] = self.sigma
        new_sigma[n,   n]   = 10.0
        new_sigma[n+1, n+1] = 10.0
        self.sigma = new_sigma

        lm_id = self.n_landmarks
        self.landmarks[lm_id] = n  # state index where this landmark starts
        self.n_landmarks += 1

        self.get_logger().info(
            f'New landmark {lm_id} at ({lm_x:.2f}, {lm_y:.2f}). '
            f'Total: {self.n_landmarks}')

        return lm_id
    
    #  STEP 4 — EKF UPDATE
    def _update(self, r_obs, phi_obs, lm_id):
        """
        EKF update step for one landmark observation.

        Given:
          - Predicted observation (r_hat, phi_hat) from current state estimate
          - Actual observation    (r_obs, phi_obs)  from LiDAR

        Compute Kalman gain K, then correct both mu and sigma.
        """
        if lm_id == -1:
            return

        idx = self.landmarks[lm_id]
        x_r, y_r, theta = self.mu[0], self.mu[1], self.mu[2]
        lm_x = self.mu[idx]
        lm_y = self.mu[idx + 1]

        dx = lm_x - x_r
        dy = lm_y - y_r
        q  = dx**2 + dy**2
        sq = math.sqrt(q)

        r_hat   = sq
        phi_hat = self._wrap_angle(math.atan2(dy, dx) - theta)

        # Innovation vector z - z_hat
        innov = np.array([
            r_obs - r_hat,
            self._angle_diff(phi_obs, phi_hat)
        ])

        # Observation Jacobian H (2 x n)
        n = len(self.mu)
        H = np.zeros((2, n))

        H[0, 0] = -dx / sq;    H[0, 1] = -dy / sq
        H[1, 0] =  dy / q;     H[1, 1] = -dx / q;   H[1, 2] = -1.0
        H[0, idx]   =  dx / sq;   H[0, idx+1] =  dy / sq
        H[1, idx]   = -dy / q;    H[1, idx+1] =  dx / q

        # Sensor noise
        Q = np.diag([SIGMA_R**2, SIGMA_PHI**2])

        # Innovation covariance
        S = H @ self.sigma @ H.T + Q

        # Kalman gain
        K = self.sigma @ H.T @ np.linalg.inv(S)

        # State update
        self.mu    = self.mu    + K @ innov
        self.sigma = (np.eye(n) - K @ H) @ self.sigma

        # Keep angle wrapped
        self.mu[2] = self._wrap_angle(self.mu[2])

    #  PUBLISHING
    def _publish(self):
        now = self.get_clock().now().to_msg()

        # Robot pose
        pose_msg = PoseStamped()
        pose_msg.header.stamp    = now
        pose_msg.header.frame_id = 'odom'
        pose_msg.pose.position.x = float(self.mu[0])
        pose_msg.pose.position.y = float(self.mu[1])
        q = self._yaw_to_quat(self.mu[2])
        pose_msg.pose.orientation.z = q[2]
        pose_msg.pose.orientation.w = q[3]
        self.pose_pub.publish(pose_msg)

        # Path
        self.path_msg.header.stamp = now
        self.path_msg.poses.append(pose_msg)
        if len(self.path_msg.poses) > 2000:
            self.path_msg.poses.pop(0)
        self.path_pub.publish(self.path_msg)

        # Landmarks
        marker_array = MarkerArray()
        for lm_id, idx in self.landmarks.items():
            m = Marker()
            m.header.stamp    = now
            m.header.frame_id = 'odom'
            m.ns     = 'landmarks'
            m.id     = lm_id
            m.type   = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = float(self.mu[idx])
            m.pose.position.y = float(self.mu[idx + 1])
            m.pose.position.z = 0.5
            m.pose.orientation.w = 1.0
            m.scale.x = 0.2
            m.scale.y = 0.2
            m.scale.z = 1.0
            m.color.r = 0.0
            m.color.g = 1.0
            m.color.b = 0.4
            m.color.a = 0.8
            marker_array.markers.append(m)
        self.lm_pub.publish(marker_array)
   
    #  HELPERS
    @staticmethod
    def _wrap_angle(a):
        return math.atan2(math.sin(a), math.cos(a))

    @staticmethod
    def _angle_diff(a, b):
        return EkfSlam._wrap_angle(a - b)

    @staticmethod
    def _yaw_to_quat(yaw):
        return [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]


def main(args=None):
    rclpy.init(args=args)
    node = EkfSlam()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()