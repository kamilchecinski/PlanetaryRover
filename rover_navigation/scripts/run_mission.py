#!/usr/bin/env python3
"""Autonomous waypoint mission runner and telemetry logger for A/B Nav2 benchmarking."""

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime
import json
import math
import os
import sys
from typing import List, Optional, Tuple

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.utilities import remove_ros_args


@dataclass
class Waypoint:
    name: str
    x: float
    y: float
    yaw_deg: float = 0.0


# Default 2-waypoint plateau mission:
# 1) Directly behind the 28 deg hazard ridge (forces 10 deg ramp detour)
# 2) Secondary science site further across the plateau
DEFAULT_MISSION: List[Waypoint] = [
    Waypoint('plateau_rim', 12.5, 0.0, 0.0),
    Waypoint('plateau_science_site', 14.2, -0.2, 0.0),
]


def quat_to_rpy_deg(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    """Convert quaternion to roll, pitch, yaw in degrees without external deps."""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def status_to_str(status: int) -> str:
    mapping = {
        GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
        GoalStatus.STATUS_CANCELED: 'CANCELED',
        GoalStatus.STATUS_ABORTED: 'ABORTED',
    }
    return mapping.get(status, f'UNKNOWN({status})')


class MissionRunner(Node):
    def __init__(self, mode: str, output_dir: str, timeout_sec: float):
        super().__init__(
            'mission_runner',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )
        self.mode = mode
        self.timeout_sec = timeout_sec
        self.output_dir = output_dir
        os.makedirs(self.output_dir, exist_ok=True)

        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self._odom_callback, 50
        )

        # Live telemetry state
        self._recording = False
        self._active_wp_idx = -1
        self._latest_odom: Optional[Odometry] = None
        self._start_sim_time: Optional[float] = None
        self._last_sim_time: float = 0.0
        self._prev_xy: Optional[Tuple[float, float]] = None

        # Aggregate benchmark metrics
        self.path_length_m = 0.0
        self.max_abs_roll_deg = 0.0
        self.max_abs_pitch_deg = 0.0
        self.max_z_m = float('-inf')
        self.telemetry_rows: List[Tuple] = []

    def _stamp_sec(self, msg: Odometry) -> float:
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _odom_callback(self, msg: Odometry) -> None:
        self._latest_odom = msg
        sim_t = self._stamp_sec(msg)
        self._last_sim_time = sim_t

        if not self._recording:
            return

        if self._start_sim_time is None:
            self._start_sim_time = sim_t

        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        twist = msg.twist.twist

        roll_deg, pitch_deg, yaw_deg = quat_to_rpy_deg(ori.x, ori.y, ori.z, ori.w)

        if self._prev_xy is not None:
            step = math.hypot(pos.x - self._prev_xy[0], pos.y - self._prev_xy[1])
            # Ignore tiny EKF jitter while stationary
            if step > 1e-4:
                self.path_length_m += step
        self._prev_xy = (pos.x, pos.y)

        self.max_abs_roll_deg = max(self.max_abs_roll_deg, abs(roll_deg))
        self.max_abs_pitch_deg = max(self.max_abs_pitch_deg, abs(pitch_deg))
        self.max_z_m = max(self.max_z_m, pos.z)

        self.telemetry_rows.append((
            round(sim_t - self._start_sim_time, 3),
            round(pos.x, 4),
            round(pos.y, 4),
            round(pos.z, 4),
            round(roll_deg, 3),
            round(pitch_deg, 3),
            round(yaw_deg, 3),
            round(twist.linear.x, 4),
            round(twist.angular.z, 4),
            self._active_wp_idx,
        ))

    def wait_for_ready(self, wall_timeout_sec: float = 30.0) -> bool:
        self.get_logger().info('Waiting for /navigate_to_pose action server and /odometry/filtered...')
        if not self._nav_client.wait_for_server(timeout_sec=wall_timeout_sec):
            self.get_logger().error('Timed out waiting for navigate_to_pose action server.')
            return False

        ticks = int(wall_timeout_sec / 0.1)
        for _ in range(ticks):
            rclpy.spin_once(self, timeout_sec=0.1)
            if self._latest_odom is not None:
                return True

        self.get_logger().error('Timed out waiting for /odometry/filtered.')
        return False

    def _build_goal(self, wp: Waypoint) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = wp.x
        pose.pose.position.y = wp.y
        pose.pose.position.z = 0.0

        half_yaw = math.radians(wp.yaw_deg) * 0.5
        pose.pose.orientation.z = math.sin(half_yaw)
        pose.pose.orientation.w = math.cos(half_yaw)

        goal.pose = pose
        return goal

    def execute_waypoint(self, idx: int, wp: Waypoint) -> dict:
        self._active_wp_idx = idx
        wp_start_sim = self._last_sim_time

        self.get_logger().info(
            f'[{idx + 1}] Sending waypoint "{wp.name}" -> (x={wp.x:.2f}, y={wp.y:.2f}, yaw={wp.yaw_deg:.1f} deg)'
        )
        send_future = self._nav_client.send_goal_async(self._build_goal(wp))
        while rclpy.ok() and not send_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warning(f'Waypoint "{wp.name}" was REJECTED by Nav2.')
            return {
                'name': wp.name,
                'target': [wp.x, wp.y],
                'status': 'REJECTED',
                'sim_duration_s': 0.0,
                'final_xy_error_m': self._xy_error(wp),
            }

        result_future = goal_handle.get_result_async()
        timed_out = False
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if (self._last_sim_time - wp_start_sim) >= self.timeout_sec:
                timed_out = True
                self.get_logger().warning(
                    f'Waypoint "{wp.name}" exceeded {self.timeout_sec:.1f}s sim timeout; canceling.'
                )
                cancel_future = goal_handle.cancel_goal_async()
                while rclpy.ok() and not cancel_future.done():
                    rclpy.spin_once(self, timeout_sec=0.05)
                break

        wp_duration = max(0.0, self._last_sim_time - wp_start_sim)
        if timed_out:
            status_str = 'TIMEOUT'
        else:
            wrapped = result_future.result()
            status_str = status_to_str(wrapped.status) if wrapped is not None else 'FAILED'

        xy_err = self._xy_error(wp)
        self.get_logger().info(
            f'[{idx + 1}] "{wp.name}" finished: {status_str} '
            f'(sim_t={wp_duration:.1f}s, xy_err={xy_err:.2f}m)'
        )
        return {
            'name': wp.name,
            'target': [wp.x, wp.y],
            'status': status_str,
            'sim_duration_s': round(wp_duration, 2),
            'final_xy_error_m': round(xy_err, 3),
        }

    def _xy_error(self, wp: Waypoint) -> float:
        if self._latest_odom is None:
            return float('nan')
        pos = self._latest_odom.pose.pose.position
        return math.hypot(wp.x - pos.x, wp.y - pos.y)

    def run_mission(self, waypoints: List[Waypoint]) -> dict:
        self._recording = True
        mission_start = self._last_sim_time
        wp_results = []

        for idx, wp in enumerate(waypoints):
            res = self.execute_waypoint(idx, wp)
            wp_results.append(res)
            if res['status'] != 'SUCCEEDED':
                break

        self._recording = False
        total_sim_s = max(0.0, self._last_sim_time - mission_start)
        succeeded = sum(1 for r in wp_results if r['status'] == 'SUCCEEDED')
        mission_status = 'SUCCEEDED' if succeeded == len(waypoints) else wp_results[-1]['status']

        summary = {
            'mode': self.mode,
            'timestamp': datetime.now().isoformat(timespec='seconds'),
            'mission_status': mission_status,
            'waypoints_reached': f'{succeeded}/{len(waypoints)}',
            'total_sim_time_s': round(total_sim_s, 2),
            'path_length_m': round(self.path_length_m, 2),
            'max_abs_pitch_deg': round(self.max_abs_pitch_deg, 2),
            'max_abs_roll_deg': round(self.max_abs_roll_deg, 2),
            'peak_z_m': round(self.max_z_m if self.max_z_m > -1e9 else 0.0, 2),
            'final_xy_error_m': wp_results[-1]['final_xy_error_m'] if wp_results else None,
            'waypoints': wp_results,
        }

        self._save_outputs(summary)
        self._print_markdown_summary(summary)
        return summary

    def _save_outputs(self, summary: dict) -> None:
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        csv_path = os.path.join(self.output_dir, f'telemetry_{self.mode}_{stamp}.csv')
        json_path = os.path.join(self.output_dir, f'summary_{self.mode}_{stamp}.json')

        with open(csv_path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow([
                'sim_time_s', 'x', 'y', 'z',
                'roll_deg', 'pitch_deg', 'yaw_deg',
                'linear_vel_x', 'angular_vel_z', 'waypoint_idx',
            ])
            writer.writerows(self.telemetry_rows)

        with open(json_path, 'w', encoding='utf-8') as f:
            json.dump(summary, f, indent=2)

        self.get_logger().info(f'Saved telemetry CSV: {csv_path}')
        self.get_logger().info(f'Saved summary JSON:  {json_path}')

    def _print_markdown_summary(self, s: dict) -> None:
        print('\n### Benchmark Run Summary (Markdown)\n')
        print(
            '| Mode | Status | Waypoints | Sim Time (s) | Path Length (m) | '
            'Max |Pitch| (deg) | Max |Roll| (deg) | Final XY Err (m) |'
        )
        print('|---|---|---|---|---|---|---|---|')
        print(
            f"| `{s['mode']}` | **{s['mission_status']}** | {s['waypoints_reached']} | "
            f"{s['total_sim_time_s']:.2f} | {s['path_length_m']:.2f} | "
            f"{s['max_abs_pitch_deg']:.2f} | {s['max_abs_roll_deg']:.2f} | "
            f"{s['final_xy_error_m']:.3f} |\n"
        )


def main() -> int:
    parser = argparse.ArgumentParser(
        description='Run automated Nav2 plateau mission and record telemetry.'
    )
    parser.add_argument(
        '--mode',
        default='slope_layer',
        choices=['slope_layer', 'baseline'],
        help='Label for output logs (matches use_slope_layer:=true|false).',
    )
    parser.add_argument(
        '--output-dir',
        default=os.path.expanduser('~/rover_ws/benchmarks'),
        help='Directory where CSV telemetry and JSON summary files are written.',
    )
    parser.add_argument(
        '--timeout',
        type=float,
        default=120.0,
        help='Per-waypoint simulation-time timeout in seconds.',
    )
    cli_args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])

    rclpy.init(args=sys.argv)
    runner = MissionRunner(cli_args.mode, cli_args.output_dir, cli_args.timeout)
    try:
        if not runner.wait_for_ready():
            return 1
        runner.run_mission(DEFAULT_MISSION)
    except KeyboardInterrupt:
        runner.get_logger().info('Mission interrupted by user.')
    finally:
        runner.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())