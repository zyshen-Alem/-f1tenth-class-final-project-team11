#!/usr/bin/env python3
"""
Raceline Collector Node
-----------------------
Click points on the map in Foxglove/RViz and this node fits a smooth curve
through them, publishing the interpolated raceline live so you can tune it
before saving.

Subscribe:  /clicked_point         (geometry_msgs/PointStamped)
            /raceline_speed        (std_msgs/Float32)  — set speed before each click
Publish:    /raceline               (nav_msgs/Path)           — Foxglove path panel
            /raceline_marker        (visualization_msgs/Marker) — speed-colored LINE_STRIP

On shutdown (Ctrl-C) the raceline is saved to
  ~/roboracer_ws/src/lab-5-slam-and-pure-pursuit-team11/waypoints/raceline_<timestamp>.csv
in x, y, yaw, speed format that pure_pursuit_node can load directly.

Speed workflow
--------------
In Foxglove, add a Publish panel:
  Topic: /raceline_speed   Type: std_msgs/Float32
Configure a slider (e.g. 0.5 – 6.0 m/s).

1. Slide speed to the desired value for the next section (e.g. 3.0 for a straight).
2. Click the waypoint on the map.
3. Repeat — each control point stores the speed active at click time.
4. Speed is linearly interpolated along arc-length between control points, so
   transitions are smooth in the saved CSV.
5. The marker is colored blue (slow) → red (fast) for live feedback.

Interpolation
-------------
Uses centripetal Catmull-Rom splines rather than a global B-spline
(scipy.interpolate.splprep with s=0).

Why Catmull-Rom instead of splprep?
  splprep with s=0 is a *global* cubic B-spline: satisfying C² continuity
  everywhere means a straight section can bow outward to match the curvature
  of adjacent corners. With per=True (closed loop) this effect is amplified —
  the entire track must be globally consistent, causing overshoots that push
  the raceline outside the map.

  Centripetal Catmull-Rom is *local*: each segment only uses its four
  neighbouring control points, so:
    • Straight sections between two consecutive points stay straight.
    • Corners are smoothed without affecting distant segments.
    • The centripetal parameterisation (α = 0.5) mathematically prevents
      cusps and self-intersections even with unevenly spaced points.
"""

import math
import os
from time import gmtime, strftime
from os.path import expanduser

import numpy as np
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PointStamped, PoseStamped, Point
from nav_msgs.msg import Path
from std_msgs.msg import Float32, Header, ColorRGBA
from visualization_msgs.msg import Marker

# Total number of points sampled along the curve for publication / CSV export.
N_INTERP = 500

# The loop is treated as closed when the last clicked point is within this
# fraction of the track's bounding-box diagonal from the first point.
CLOSE_LOOP_FRACTION = 0.20

# Default speed (m/s) used until the user publishes to /raceline_speed.
DEFAULT_SPEED = 1.5


class RacelineCollector(Node):
    def __init__(self):
        super().__init__('raceline_collector')

        # Each element is (x, y, speed).
        self.points: list[tuple[float, float, float]] = []
        self.current_speed: float = DEFAULT_SPEED

        self.speed_sub = self.create_subscription(
            Float32,
            '/raceline_speed',
            self._speed_callback,
            10)

        self.point_sub = self.create_subscription(
            PointStamped,
            '/clicked_point',
            self._clicked_point_callback,
            10)

        self.path_pub = self.create_publisher(Path, '/raceline', 10)
        self.marker_pub = self.create_publisher(Marker, '/raceline_marker', 10)

        self.get_logger().info(
            f'Raceline collector ready (default speed {DEFAULT_SPEED} m/s). '
            'Publish to /raceline_speed to change speed, then click points on the map.')

    # ------------------------------------------------------------------
    # Subscriber callbacks
    # ------------------------------------------------------------------

    def _speed_callback(self, msg: Float32) -> None:
        self.current_speed = float(msg.data)
        self.get_logger().info(f'Speed set to {self.current_speed:.2f} m/s')

    def _clicked_point_callback(self, msg: PointStamped) -> None:
        x, y = msg.point.x, msg.point.y
        self.points.append((x, y, self.current_speed))
        n = len(self.points)
        self.get_logger().info(
            f'Point {n} added: ({x:.3f}, {y:.3f}) @ {self.current_speed:.2f} m/s')

        if n >= 2:
            self._fit_and_publish()

    # ------------------------------------------------------------------
    # Interpolation: centripetal Catmull-Rom
    # ------------------------------------------------------------------

    def _is_closed(self, xs: np.ndarray, ys: np.ndarray) -> bool:
        """Return True when the last point is near the first (loop is closing)."""
        if len(xs) < 4:
            return False
        dist_to_start = np.hypot(xs[-1] - xs[0], ys[-1] - ys[0])
        track_span = np.hypot(xs.max() - xs.min(), ys.max() - ys.min())
        return dist_to_start < CLOSE_LOOP_FRACTION * track_span

    @staticmethod
    def _cr_segment(p: np.ndarray, n: int, endpoint: bool = True) -> np.ndarray:
        """
        Evaluate one centripetal Catmull-Rom segment.

        Parameters
        ----------
        p        : (4, 2) array — four consecutive control points
        n        : number of output samples
        endpoint : whether to include the endpoint p[2]

        Returns
        -------
        (n, 2) array of interpolated positions
        """
        def t_next(t_prev: float, a: np.ndarray, b: np.ndarray) -> float:
            # Centripetal parameterisation: Δt = |Δp|^0.5  (α = 0.5)
            d = np.hypot(b[0] - a[0], b[1] - a[1])
            return t_prev + max(d ** 0.5, 1e-10)

        t0 = 0.0
        t1 = t_next(t0, p[0], p[1])
        t2 = t_next(t1, p[1], p[2])
        t3 = t_next(t2, p[2], p[3])

        if abs(t2 - t1) < 1e-10:
            # Degenerate: p[1] == p[2], return constant segment
            return np.tile(p[1], (n, 1))

        t = np.linspace(t1, t2, n, endpoint=endpoint)[:, None]  # (n, 1)

        # Barry–Goldman algorithm (numerically stable recursive interpolation)
        A1 = (t1 - t) / (t1 - t0) * p[0] + (t - t0) / (t1 - t0) * p[1]
        A2 = (t2 - t) / (t2 - t1) * p[1] + (t - t1) / (t2 - t1) * p[2]
        A3 = (t3 - t) / (t3 - t2) * p[2] + (t - t2) / (t3 - t2) * p[3]
        B1 = (t2 - t) / (t2 - t0) * A1 + (t - t0) / (t2 - t0) * A2
        B2 = (t3 - t) / (t3 - t1) * A2 + (t - t1) / (t3 - t1) * A3
        C  = (t2 - t) / (t2 - t1) * B1 + (t - t1) / (t2 - t1) * B2

        return C  # (n, 2)

    def _interpolate(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """
        Fit centripetal Catmull-Rom through all clicked points and return
        (x_out, y_out, yaw_out, speed_out) arrays of length ≈ N_INTERP.

        Speed is linearly interpolated along arc-length between control points.
        """
        xs = np.array([p[0] for p in self.points])
        ys = np.array([p[1] for p in self.points])
        speeds = np.array([p[2] for p in self.points])
        pts = np.column_stack([xs, ys])
        n = len(pts)
        closed = self._is_closed(xs, ys)

        if closed:
            # Extend with wrap-around ghost points so the loop joins smoothly.
            pts_ext = np.vstack([pts[-1], pts, pts[0], pts[1]])
            n_segs = n
        else:
            # Mirror the endpoints to give natural (zero-curvature) end tangents.
            pts_ext = np.vstack([2 * pts[0] - pts[1], pts, 2 * pts[-1] - pts[-2]])
            n_segs = n - 1

        n_per_seg = max(4, N_INTERP // n_segs)

        x_all, y_all = [], []
        for i in range(n_segs):
            p = pts_ext[i: i + 4]
            is_last = (i == n_segs - 1)
            # Exclude endpoint on all but the last segment to avoid duplicates.
            seg = self._cr_segment(p, n_per_seg, endpoint=is_last)
            x_all.extend(seg[:, 0])
            y_all.extend(seg[:, 1])

        x_out = np.array(x_all)
        y_out = np.array(y_all)

        # Yaw from finite-difference tangents along the curve.
        dx = np.gradient(x_out)
        dy = np.gradient(y_out)
        yaw_out = np.arctan2(dy, dx)

        # --- Speed interpolation along arc-length ---
        # Normalize the arc-length of the dense output to [0, 1].
        seg_lens = np.hypot(np.diff(x_out), np.diff(y_out))
        arc_out = np.concatenate([[0.0], np.cumsum(seg_lens)])
        arc_out /= arc_out[-1]

        # Normalize the chord-length of the control points to [0, 1].
        ctrl_dists = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(xs), np.diff(ys)))])
        ctrl_t = ctrl_dists / ctrl_dists[-1]

        # Linear interpolation: map each dense output position to a speed.
        speed_out = np.interp(arc_out, ctrl_t, speeds)

        return x_out, y_out, yaw_out, speed_out

    # ------------------------------------------------------------------
    # Fit and publish
    # ------------------------------------------------------------------

    def _fit_and_publish(self) -> None:
        try:
            x_out, y_out, yaw_out, speed_out = self._interpolate()
        except Exception as e:
            self.get_logger().warn(f'Interpolation failed: {e}')
            return

        now = self.get_clock().now().to_msg()
        frame = 'map'
        self._publish_path(x_out, y_out, yaw_out, now, frame)
        self._publish_marker(x_out, y_out, speed_out, now, frame)

    def _publish_path(self, x_out, y_out, yaw_out, stamp, frame) -> None:
        path = Path()
        path.header = Header(stamp=stamp, frame_id=frame)

        for x, y, yaw in zip(x_out, y_out, yaw_out):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.position.z = 0.0
            # Encode yaw as a quaternion (rotation around Z axis).
            ps.pose.orientation.z = math.sin(yaw / 2.0)
            ps.pose.orientation.w = math.cos(yaw / 2.0)
            path.poses.append(ps)

        self.path_pub.publish(path)

    def _publish_marker(self, x_out, y_out, speed_out, stamp, frame) -> None:
        marker = Marker()
        marker.header = Header(stamp=stamp, frame_id=frame)
        marker.ns = 'raceline'
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.05  # line width in metres

        v_min = float(speed_out.min())
        v_max = float(speed_out.max())
        v_range = max(v_max - v_min, 1e-6)

        for x, y, v in zip(x_out, y_out, speed_out):
            p = Point(x=float(x), y=float(y), z=0.0)
            marker.points.append(p)

            # Blue (slow) → red (fast) heat-map per point.
            t = (float(v) - v_min) / v_range
            marker.colors.append(ColorRGBA(r=t, g=0.0, b=1.0 - t, a=1.0))

        self.marker_pub.publish(marker)

    # ------------------------------------------------------------------
    # Clean shutdown: save CSV
    # ------------------------------------------------------------------

    def destroy_node(self) -> None:
        if len(self.points) >= 2:
            self._save_csv()
        else:
            self.get_logger().info(
                'Not enough points to save a raceline (need at least 2).')
        super().destroy_node()

    def _save_csv(self) -> None:
        try:
            x_out, y_out, yaw_out, speed_out = self._interpolate()
        except Exception as e:
            self.get_logger().error(f'Could not interpolate for CSV export: {e}')
            return

        timestamp = strftime('%Y-%m-%d-%H-%M-%S', gmtime())
        save_dir = os.path.join(
            expanduser('~'), 'roboracer_ws', 'src',
            'lab-5-slam-and-pure-pursuit-team11', 'waypoints')
        os.makedirs(save_dir, exist_ok=True)
        file_path = os.path.join(save_dir, f'raceline_{timestamp}.csv')

        with open(file_path, 'w') as f:
            for x, y, yaw, v in zip(x_out, y_out, yaw_out, speed_out):
                f.write(f'{x:.6f}, {y:.6f}, {yaw:.6f}, {v:.6f}\n')

        self.get_logger().info(
            f'Raceline saved to {file_path} '
            f'({len(x_out)} points, speed range {speed_out.min():.2f}–{speed_out.max():.2f} m/s)')


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = RacelineCollector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
