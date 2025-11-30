#!/usr/bin/env python3
"""Collect paired TF samples for eye-in-hand calibration."""

from __future__ import annotations

import json
import math
import os
import queue
import sys
import threading
from dataclasses import asdict, dataclass
from typing import List, Optional

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


@dataclass
class TransformRecord:
    parent_frame: str
    child_frame: str
    translation: List[float]
    rotation: List[float]
    stamp_nanoseconds: int


@dataclass
class SampleRecord:
    robot: TransformRecord
    target: TransformRecord
    saved_at_ns: int


class HandeyeSampler(Node):
    """Sample robot and target transforms once they remain stable."""

    def __init__(self) -> None:
        super().__init__('handeye_sampler')

        # TF frame parameters
        self.base_frame = self.declare_parameter('base_frame', 'robot_base_frame').value
        self.effector_frame = self.declare_parameter('effector_frame', 'robot_effector_frame').value
        self.camera_frame = self.declare_parameter('camera_frame', 'camera_color_optical_frame').value
        self.target_frame = self.declare_parameter('target_frame', 'chessboard').value

        # Sampling behavior parameters
        self.poll_rate = float(self.declare_parameter('poll_rate', 30.0).value)
        self.tf_timeout = float(self.declare_parameter('tf_timeout', 0.5).value)
        self.translation_threshold = float(
            self.declare_parameter('translation_threshold', 0.0008).value
        )  # meters
        self.rotation_threshold_deg = float(
            self.declare_parameter('rotation_threshold_deg', 0.15).value
        )
        self.consecutive_required = int(self.declare_parameter('consecutive_required', 5).value)
        self.min_sample_interval = float(self.declare_parameter('min_sample_interval', 1.0).value)
        self.max_samples = int(self.declare_parameter('max_samples', 30).value)
        self.duplicate_translation_threshold = float(
            self.declare_parameter('duplicate_translation_threshold', 0.005).value
        )
        self.duplicate_rotation_threshold_deg = float(
            self.declare_parameter('duplicate_rotation_threshold_deg', 1.0).value
        )

        # Output parameters
        self.output_file = self.declare_parameter('output_file', 'handeye_samples.json').value
        self.append_mode = bool(self.declare_parameter('append', True).value)

        cache_dur = Duration(seconds=20.0)
        self.buffer = Buffer(cache_time=cache_dur)
        self.listener = TransformListener(self.buffer, self)

        self.latest_robot_tf: Optional[TransformStamped] = None
        self.latest_target_tf: Optional[TransformStamped] = None
        self.stable_counter = 0
        self.last_ready_time: Optional[Time] = None
        self.sample_count = 0
        self.last_saved_robot_tf: Optional[TransformStamped] = None
        self.last_saved_target_tf: Optional[TransformStamped] = None
        self.ready_robot_tf: Optional[TransformStamped] = None
        self.ready_target_tf: Optional[TransformStamped] = None
        self.sample_ready = False
        self.command_queue: "queue.Queue[str]" = queue.Queue()

        if self.poll_rate <= 0:
            raise ValueError('poll_rate must be > 0')

        self.timer = self.create_timer(1.0 / self.poll_rate, self._poll_transforms)
        self.get_logger().info(
            f"Waiting for stable TFs ({self.base_frame}→{self.effector_frame}) and "
            f"({self.camera_frame}→{self.target_frame})..."
        )
        self.get_logger().info('Type "save" then press Enter to store the latest stable sample.')

        self.command_thread = threading.Thread(target=self._command_loop, daemon=True)
        self.command_thread.start()

    # ------------------------------------------------------------------
    def _poll_transforms(self) -> None:
        try:
            robot_tf = self._lookup(self.base_frame, self.effector_frame)
            target_tf = self._lookup(self.camera_frame, self.target_frame)
        except TransformException as exc:
            self.get_logger().warning(f'TF lookup failed: {exc}')
            self.stable_counter = 0
        else:
            self._update_stability(robot_tf, target_tf)

        self._process_pending_commands()

    # ------------------------------------------------------------------
    def _lookup(self, parent: str, child: str) -> TransformStamped:
        return self.buffer.lookup_transform(
            parent,
            child,
            Time(),
            timeout=Duration(seconds=self.tf_timeout),
        )

    # ------------------------------------------------------------------
    def _update_stability(self, robot_tf: TransformStamped, target_tf: TransformStamped) -> None:
        if self.latest_robot_tf is None or self.latest_target_tf is None:
            self.latest_robot_tf = robot_tf
            self.latest_target_tf = target_tf
            return

        stable_robot = self._is_stable(self.latest_robot_tf, robot_tf)
        stable_target = self._is_stable(self.latest_target_tf, target_tf)

        if stable_robot and stable_target:
            self.stable_counter += 1
        else:
            self.stable_counter = 0

        self.latest_robot_tf = robot_tf
        self.latest_target_tf = target_tf

        if self.stable_counter < self.consecutive_required:
            return

        now = self.get_clock().now()
        if self.last_ready_time and (now - self.last_ready_time).nanoseconds < self.min_sample_interval * 1e9:
            return

        self.last_ready_time = now
        self.stable_counter = 0
        self._prepare_sample(robot_tf, target_tf)

    def _prepare_sample(self, robot_tf: TransformStamped, target_tf: TransformStamped) -> None:
        self.ready_robot_tf = robot_tf
        self.ready_target_tf = target_tf
        if not self.sample_ready:
            self.get_logger().info('Transforms stable. Type "save" to record this pose pair.')
        self.sample_ready = True

    # ------------------------------------------------------------------
    def _is_stable(self, prev: TransformStamped, curr: TransformStamped) -> bool:
        t_delta = self._translation_delta(prev, curr)
        r_delta = self._rotation_delta(prev, curr)
        return (t_delta <= self.translation_threshold) and (
            r_delta <= math.radians(self.rotation_threshold_deg)
        )

    @staticmethod
    def _translation_delta(prev: TransformStamped, curr: TransformStamped) -> float:
        dx = curr.transform.translation.x - prev.transform.translation.x
        dy = curr.transform.translation.y - prev.transform.translation.y
        dz = curr.transform.translation.z - prev.transform.translation.z
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    @staticmethod
    def _rotation_delta(prev: TransformStamped, curr: TransformStamped) -> float:
        q1 = prev.transform.rotation
        q2 = curr.transform.rotation
        dot = q1.x * q2.x + q1.y * q2.y + q1.z * q2.z + q1.w * q2.w
        dot = max(min(dot, 1.0), -1.0)
        return 2.0 * math.acos(abs(dot))

    # ------------------------------------------------------------------
    def _record_sample(self, robot_tf: TransformStamped, target_tf: TransformStamped) -> None:
        if self._is_duplicate_sample(robot_tf, target_tf):
            self.get_logger().debug('Skipping near-duplicate sample (pose change below thresholds).')
            return

        sample = SampleRecord(
            robot=self._to_record(robot_tf),
            target=self._to_record(target_tf),
            saved_at_ns=self.get_clock().now().nanoseconds,
        )
        self._flush_sample(sample)
        self.sample_count += 1
        self.get_logger().info(f'Sample #{self.sample_count} stored.')
        self.last_saved_robot_tf = robot_tf
        self.last_saved_target_tf = target_tf

        if self.sample_count >= self.max_samples:
            self.get_logger().info(f'Reached max_samples ({self.max_samples}). Shutting down...')
            self._shutdown()

    def _process_pending_commands(self) -> None:
        while True:
            try:
                command = self.command_queue.get_nowait()
            except queue.Empty:
                break

            if command == 'save':
                self._handle_save_command()
            elif command in {'exit', 'quit'}:
                self.get_logger().info('Exit command received. Shutting down...')
                self._shutdown()
            elif command:
                self.get_logger().warning(f'Unknown command "{command}". Type "save" to store a sample.')

    def _handle_save_command(self) -> None:
        if not self.sample_ready or self.ready_robot_tf is None or self.ready_target_tf is None:
            self.get_logger().warning('No stable sample ready. Hold the pose steady until prompted and try again.')
            return

        if self._is_duplicate_sample(self.ready_robot_tf, self.ready_target_tf):
            self.get_logger().info('Ready sample matches the last saved pose. Move to a new pose before saving.')
            self.sample_ready = False
            self.ready_robot_tf = None
            self.ready_target_tf = None
            return

        self._record_sample(self.ready_robot_tf, self.ready_target_tf)
        self.sample_ready = False
        self.ready_robot_tf = None
        self.ready_target_tf = None

    def _command_loop(self) -> None:
        for line in sys.stdin:
            command = line.strip().lower()
            self.command_queue.put(command)

    def _is_duplicate_sample(
        self, robot_tf: TransformStamped, target_tf: TransformStamped
    ) -> bool:
        if self.last_saved_robot_tf is None or self.last_saved_target_tf is None:
            return False

        robot_translate = self._translation_delta(self.last_saved_robot_tf, robot_tf)
        robot_rotate = self._rotation_delta(self.last_saved_robot_tf, robot_tf)
        target_translate = self._translation_delta(self.last_saved_target_tf, target_tf)
        target_rotate = self._rotation_delta(self.last_saved_target_tf, target_tf)

        translation_ok = (
            robot_translate <= self.duplicate_translation_threshold
            and target_translate <= self.duplicate_translation_threshold
        )
        rotation_ok = (
            robot_rotate <= math.radians(self.duplicate_rotation_threshold_deg)
            and target_rotate <= math.radians(self.duplicate_rotation_threshold_deg)
        )
        return translation_ok and rotation_ok

    def _flush_sample(self, sample: SampleRecord) -> None:
        data = []
        if self.append_mode and os.path.exists(self.output_file):
            try:
                with open(self.output_file, 'r', encoding='utf-8') as infile:
                    data = json.load(infile)
            except (json.JSONDecodeError, OSError):
                self.get_logger().warning(f'Failed to read {self.output_file}, overwriting.')
                data = []

        data.append(asdict(sample))
        try:
            with open(self.output_file, 'w', encoding='utf-8') as outfile:
                json.dump(data, outfile, indent=2)
        except OSError as exc:
            self.get_logger().error(f'Failed to write {self.output_file}: {exc}')

    def _to_record(self, tf_msg: TransformStamped) -> TransformRecord:
        t = tf_msg.transform.translation
        q = tf_msg.transform.rotation
        stamp_ns = Time.from_msg(tf_msg.header.stamp).nanoseconds
        return TransformRecord(
            parent_frame=tf_msg.header.frame_id,
            child_frame=tf_msg.child_frame_id,
            translation=[t.x, t.y, t.z],
            rotation=[q.x, q.y, q.z, q.w],
            stamp_nanoseconds=stamp_ns,
        )

    def _shutdown(self) -> None:
        if self.timer is not None:
            self.timer.cancel()
            self.timer = None
        self.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# ----------------------------------------------------------------------
def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = HandeyeSampler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Interrupted by user, shutting down...')
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
