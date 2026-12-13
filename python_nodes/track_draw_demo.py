#!/usr/bin/env python3

import subprocess, sys, signal
from copy import deepcopy

import numpy as np
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, WrenchStamped
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.duration import Duration
from rclpy.time import Time


from statemachine import State
from scipy.spatial.transform import Rotation as R
from scipy.spatial.transform import Slerp

from behaviors import StateBehavior, BehaviorGraph
from tracker import TrackMarkerSB
from python_nodes.old.trajectories import generate_trajectory


class FreeContactFSM(BehaviorGraph):
    init = State(initial=True)
    track = State()
    approach = State()
    contact = State()
    retracting = State()
    resetting = State()
    done = State(final=True)
    stopped = State(final=True)

    begin_task = init.to(track)
    track_done = track.to(approach)
    contact_detected = approach.to(contact)
    trigger_retracting = contact.to(retracting)
    cleanup = retracting.to(resetting)
    finish = resetting.to(done)
    abort = (
            init.to(stopped)
            | track.to(stopped)
            | approach.to(stopped)
            | contact.to(stopped)
            | retracting.to(stopped)
            | resetting.to(stopped)
    )

    def __init__(self, node):
        super().__init__(node)
        self.node = node

        self.attach_behavior('init', InitSB())
        self.attach_behavior('track', TrackMarkerSB())
        self.attach_behavior('approach', ApproachSB())
        self.attach_behavior('contact', ContactSB())
        self.attach_behavior('retracting', RetractSB())
        self.attach_behavior('resetting', ResetSB())
        self.attach_behavior('done', DoneSB())


class FreeContactExperimentNode(Node):
    def __init__(self):
        super().__init__('free_contact_node')
        # Configuration & Variables
        self.logger = None
        self.exp_number = 77

        self.base_frame = 'fr3_link0'
        self.marker_frame = 'cam1_marker'
        self.marker_max_age = 0.5

        self.dt = 0.05  # 20 Hz
        self.angular_speed = 0.1
        self.linear_speed = 0.01
        self.standoff = 0.2

        self.reset_speed = 0.04

        self.contact_threshold_N = 0.5
        self.target_push_force_z = 1.0
        self.ff_wrench = 2.0
        self.surface_offset = 0.005
        self.default_stiffness = [1100.0, 1100.0, 1100.0]
        self.drawing_stiffness = [1100.0, 1100.0, 250.0]
        self.k_i = 0.000
        self.k_p = 0.0015
        self.k_d = 0.00006
        self.max_correction = 0.02

        #self.waypoints = [(0.1, 0.0), (0.0, -0.03), (-0.1, 0.0), (0.0, 0.03)]
        self.waypoints = [(-0.01, 0.0)]
        self.current_force = 0.0
        self.surface_point = np.array([0, 0, 0], dtype=float)
        self.surface_normal = np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
        self.initial_orientation = np.array([1.0, 0, 0, 0.0], dtype=float)

        # ROS Setup
        self.current_pose = PoseStamped()
        self.target_pose = PoseStamped()
        self.initial_pose = PoseStamped()
        self.init_pose_received = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pose_pub = self.create_publisher(PoseStamped, 'target_pose', 10)
        self.wrench_pub = self.create_publisher(WrenchStamped, 'target_wrench', 10)
        self.stiffness_pub = self.create_publisher(Float64MultiArray, '/target_stiffness', 10)

        self.force_sub = self.create_subscription(
            WrenchStamped, '/bota_ft/wrench_compensated', self.force_callback, 10
        )
        self.pose_sub = self.create_subscription(
            PoseStamped, '/current_pose', self.current_pose_callback, 10
        )

        # Attach State Coordinator
        self.fsm = FreeContactFSM(node=self)
        self.fsm.validate()
        self.fsm.start_fsm()

        self.timer = self.create_timer(self.dt, self.control_loop)

    def force_callback(self, msg: WrenchStamped):
        self.current_force = msg.wrench.force.z * -1.0

    def current_pose_callback(self, msg: PoseStamped):
        self.current_pose = msg
        if not self.init_pose_received:
            self.target_pose = deepcopy(msg)
            self.initial_pose = deepcopy(msg)
            self.init_pose_received = True           # was never set before
            if msg.header.frame_id and msg.header.frame_id != self.base_frame:
                self.get_logger().warn(
                    f"current_pose frame '{msg.header.frame_id}' != base_frame "
                    f"'{self.base_frame}'; marker poses will be in the wrong frame."
                )
            self.get_logger().info('Pose init done.')

    def publish_wrench(self, force_z):
        msg = WrenchStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'fr3_link8'
        msg.wrench.force.z = force_z
        self.wrench_pub.publish(msg)

    def publish_stiffness(self, k_trans):
        msg = Float64MultiArray()

        msg.data = [
            float(k_trans[0]),
            float(k_trans[1]),
            float(k_trans[2]),
            float(30.0),
            float(30.0),
            float(30.0),
        ]

        self.stiffness_pub.publish(msg)
        self.get_logger().info(
            f'Published Stiffness -> {msg.data}'
        )

    def control_loop(self):
        self.fsm.tick()
        if not self.init_pose_received:
            return
        # 2. Publish pose target
        self.target_pose.header.stamp = self.get_clock().now().to_msg()
        self.pose_pub.publish(self.target_pose)

    def get_marker_pose(self):
        """Marker pose in base_frame as (Rotation, np.ndarray(3)), or None if missing/stale."""
        try:
            t = self.tf_buffer.lookup_transform(
                self.base_frame, self.marker_frame, Time(),
                timeout=Duration(seconds=0.0),       # non-blocking
            )
        except TransformException as e:
            self.get_logger().warn(f"Marker TF unavailable: {e}", throttle_duration_sec=2.0)
            return None

        age = (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9
        if age > self.marker_max_age:
            self.get_logger().warn(f"Marker TF stale ({age:.2f} s)", throttle_duration_sec=2.0)
            return None

        q, p = t.transform.rotation, t.transform.translation
        return R.from_quat([q.x, q.y, q.z, q.w]), np.array([p.x, p.y, p.z])

    def get_ee_pose(self):
        """Measured EE pose in base_frame (only needed if you re-add the lead clamp)."""
        o, p = self.current_pose.pose.orientation, self.current_pose.pose.position
        return R.from_quat([o.x, o.y, o.z, o.w]), np.array([p.x, p.y, p.z])

    def start_logger(self):
        self.logger = subprocess.Popen([sys.executable, "force_logger.py", str(self.exp_number)])

    def stop_logger(self):
        if self.logger and self.logger.poll() is None:
            try:
                self.logger.send_signal(signal.SIGINT)
                self.logger.wait(timeout=5)
            except (subprocess.TimeoutExpired, KeyboardInterrupt):
                self.logger.kill()
                self.logger.wait()
            self.logger = None

    def cleanup_and_shutdown(self):
        self.get_logger().info("Experiment complete. Shutting down...")
        if self.timer:
            self.timer.cancel()

        raise SystemExit
        


def main(args=None):
    rclpy.init(args=args)
    node = FreeContactExperimentNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class InitSB(StateBehavior):
    """Initial state. Capture start state."""

    def tick(self, node):
        if node.init_pose_received:
            node.publish_stiffness(node.default_stiffness)
            node.fsm.begin_task()
        else:
            node.get_logger().info_throttle_monotonic(
                node, 2000, "Waiting for initial pose from state broadcaster..."
            )


class ApproachSB(StateBehavior):
    """Move the arm along the local Z-axis of the end effector until contact is detected."""

    def on_enter(self, node):
        node.get_logger().info("Moving towards surface...")

    def tick(self, node):
        # 1. Maintain zero wrench during approach
        node.publish_wrench(0.0)

        # 2. Extract current orientation quaternion [x, y, z, w]
        o = node.current_pose.pose.orientation
        q_curr = [o.x, o.y, o.z, o.w]

        # 3. Transform local +Z direction vector [0, 0, 1] into world coordinates
        rot = R.from_quat(q_curr)
        local_z_in_world = rot.apply([0.0, 0.0, 1.0])

        # 4. Advance target position along transformed local Z vector
        step = node.linear_speed * node.dt
        node.target_pose.pose.position.x += float(local_z_in_world[0] * step)
        node.target_pose.pose.position.y += float(local_z_in_world[1] * step)
        node.target_pose.pose.position.z += float(local_z_in_world[2] * step)

        # 5. Check contact condition
        if node.current_force >= node.contact_threshold_N:
            # Store contact location
            node.surface_point = np.array([
                node.current_pose.pose.position.x,
                node.current_pose.pose.position.y,
                node.current_pose.pose.position.z,
            ], dtype=float)
            node.surface_normal = np.array([
                node.current_pose.pose.orientation.x,
                node.current_pose.pose.orientation.y,
                node.current_pose.pose.orientation.z,
                node.current_pose.pose.orientation.w
            ], dtype=float)

            node.fsm.contact_detected()

    def on_leave(self, node):
        node.get_logger().info(
            f"Contact detected! Force={node.current_force:.2f}N at Z={node.target_pose.pose.position.z:.4f}m."
        )


class ContactSB(StateBehavior):
    """Maintain contact with target force for 2 seconds with a 5mm position offset."""

    def __init__(self):
        super().__init__()
        self.log_freq = 0.5
        self.elapsed_time = 0.0
        self.trajectory = None
        self.acc_error = 0.0
        self.prev_force_z = None
        self.d_filtered = 0.0

    def on_enter(self, node):
        node.get_logger().info("Maintaining contact...")

        o = node.target_pose.pose.orientation
        rot = R.from_quat([o.x, o.y, o.z, o.w])
        local_z_in_world = rot.apply([0.0, 0.0, 1.0])

        offset = node.surface_offset
        node.target_pose.pose.position.x -= float(local_z_in_world[0] * offset)
        node.target_pose.pose.position.y -= float(local_z_in_world[1] * offset)
        node.target_pose.pose.position.z -= float(local_z_in_world[2] * offset)
        node.publish_stiffness(node.drawing_stiffness)
        
        self.trajectory = generate_trajectory(node.waypoints, node.linear_speed, node.dt)
        self.acc_error = 0.0
        node.start_logger()

    def tick(self, node):
        self.elapsed_time += node.dt
        if self.elapsed_time <= 0.5:
            return
        node.publish_wrench(node.ff_wrench)

        force_z = float(node.current_force)
        force_error_z = node.target_push_force_z - force_z
        self.acc_error += node.k_i * force_error_z * node.dt
        self.acc_error = max(-node.max_correction, min(node.max_correction, self.acc_error))

        if self.prev_force_z is None:
            self.prev_force_z = force_z
        d_offset = -node.k_d * (force_z - self.prev_force_z) / node.dt      # d(error)/dt for a constant setpoint
        self.prev_force_z = force_z


        p_offset = node.k_p * force_error_z
        total_z_correction = max(-node.max_correction, 
                             min(node.max_correction, p_offset + self.acc_error + d_offset))
        if self.elapsed_time > self.log_freq: 
            print(f"Total correction: {total_z_correction: 8.4f} || I error (K_p): {p_offset: 8.4f} || P error (K_d): {d_offset: 8.4f} || F error: {force_error_z: 8.4f} || Curr F: {node.current_force: 8.4f}")
            self.log_freq += 0.5

        if self.trajectory is None:
            return
        
        dx, dy = next(self.trajectory, (None, None))
        if dx is None or dy is None:
            node.fsm.trigger_retracting()
            node.stop_logger()
            self.force_correction_z = 0.0
            return
        o = node.surface_normal
        q_curr = [o[0], o[1], o[2], o[3]]
        
        rot = R.from_quat(q_curr)
        translation_in_world = rot.apply([dx, dy, total_z_correction])
        
        node.target_pose.pose.position.x += float(translation_in_world[0])
        node.target_pose.pose.position.y += float(translation_in_world[1])
        node.target_pose.pose.position.z += float(translation_in_world[2])

    def on_leave(self, node):
        node.publish_wrench(0.0)


class RetractSB(StateBehavior):
    """Retract arm away from the surface along local -Z."""

    RETRACT_DIST = 0.05  # total distance [m], adjust as needed

    def __init__(self):
        self.travelled = 0.0

    def on_enter(self, node):
        node.get_logger().info("Task complete. Retracting arm...")

        # Start from the actual pose to avoid a jump
        node.target_pose.pose = deepcopy(node.current_pose.pose)

        node.publish_wrench(0.0)
        node.publish_stiffness(node.default_stiffness)

    def tick(self, node):
        node.publish_wrench(0.0)

        # Local +Z in world coordinates
        o = node.target_pose.pose.orientation
        local_z = R.from_quat([o.x, o.y, o.z, o.w]).apply([0.0, 0.0, 1.0])

        # Small step along local -Z
        step = node.linear_speed * node.dt
        node.target_pose.pose.position.x -= float(local_z[0] * step)
        node.target_pose.pose.position.y -= float(local_z[1] * step)
        node.target_pose.pose.position.z -= float(local_z[2] * step)
        self.travelled += step

        if self.travelled >= self.RETRACT_DIST:
            node.fsm.cleanup()


class ResetSB(StateBehavior):
    """Linearly interpolates position and SLERP interpolates orientation back to initial_pose."""

    def on_enter(self, node):
        node.get_logger().info("Resetting arm back to initial pose and orientation...")

    def tick(self, node):
        epsilon = 0.001

        node.publish_wrench(0.0)

        # --- 1. Position Interpolation ---
        curr_p = node.target_pose.pose.position
        init_p = node.initial_pose.pose.position

        dx = init_p.x - curr_p.x
        dy = init_p.y - curr_p.y
        dz = init_p.z - curr_p.z
        dist_pos = math.sqrt(dx * dx + dy * dy + dz * dz)

        step_pos = node.reset_speed * node.dt
        pos_done = False

        if dist_pos <= step_pos:
            curr_p.x = init_p.x
            curr_p.y = init_p.y
            curr_p.z = init_p.z
            pos_done = True
        else:
            ratio_pos = step_pos / dist_pos
            curr_p.x += dx * ratio_pos
            curr_p.y += dy * ratio_pos
            curr_p.z += dz * ratio_pos

        # --- 2. Orientation Interpolation ---
        o_curr = node.target_pose.pose.orientation

        q_curr = np.array([o_curr.x, o_curr.y, o_curr.z, o_curr.w])
        q_init = np.array(node.initial_orientation)

        norm_c = np.linalg.norm(q_curr)
        norm_i = np.linalg.norm(q_init)
        if norm_c > 0:
            q_curr /= norm_c
        if norm_i > 0:
            q_init /= norm_i

        # Shortest path handling across antipodal quaternions
        if np.dot(q_curr, q_init) < 0:
            q_init = -q_init

        dot_prod = np.clip(abs(np.dot(q_curr, q_init)), -1.0, 1.0)
        angle_error = 2.0 * np.arccos(dot_prod)

        ang_speed = node.angular_speed
        step_rot = ang_speed * node.dt
        rot_done = False

        if angle_error <= epsilon:
            o_curr.x = float(q_init[0])
            o_curr.y = float(q_init[1])
            o_curr.z = float(q_init[2])
            o_curr.w = float(q_init[3])
            rot_done = True
        else:
            ratio_rot = min(step_rot / angle_error, 1.0)
            slerp = Slerp([0.0, 1.0], R.from_quat([q_curr, q_init]))
            q_next = slerp(ratio_rot).as_quat()

            o_curr.x = float(q_next[0])
            o_curr.y = float(q_next[1])
            o_curr.z = float(q_next[2])
            o_curr.w = float(q_next[3])

        # --- 3. Completion Check ---
        if pos_done and rot_done:
            node.fsm.finish()


class DoneSB(StateBehavior):
    """Cleanup after experiment."""

    def on_enter(self, node):
        node.get_logger().info("Finished operation successfully.")
        node.cleanup_and_shutdown()

    def tick(self, node):
        pass


if __name__ == '__main__':
    main()
