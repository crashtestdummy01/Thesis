import numpy as np
from scipy.spatial.transform import Rotation as R
from behaviors import StateBehavior

def clip_norm(v, max_norm):
    n = np.linalg.norm(v)
    return v if n <= max_norm or n < 1e-12 else v * (max_norm / n)


class ContactSB(StateBehavior):
    """Follow a marker-anchored 2D trajectory while regulating contact force along the EE +z axis."""

    E_SOFT         = 0.003   # m, pause progress above this tangential error
    E_HARD         = 0.010   # m, abort above this
    ROT_SOFT       = 0.05    # rad
    ROT_HARD       = 0.20    # rad
    MARKER_JUMP    = 0.02    # m, abort if the marker position jumps more than this from the filtered value
    MARKER_ALPHA   = 0.7     # EMA weight on the new marker position (1.0 = no filtering)
    FORCE_ALPHA    = 0.3     # EMA weight on the new force sample
    FORCE_LIMIT    = 10.0    # N, abort above this
    START_TIMEOUT  = 5.0     # s allowed to reach the first waypoint

    def __init__(self):
        super().__init__()
        self.reset()

    def reset(self):
        self.log_freq = 0.5
        self.elapsed_time = 0.0
        self.finished = False
        self.pending_abort = None
        self.started = False
        self.start_time = 0.0
        self.s = 0.0
        self.i_term = 0.0
        self.f_filt = None
        self.prev_f_filt = None
        self.normal_offset = 0.0
        self.marker_pos_f = None
        self.prev_marker_pos_f = None
        self.desired_prev = None     # (pos, Rotation) of the last ideal target
        self.cmd_prev = None         # (pos, Rotation) of the last commanded target
        self.P_m = None
        self.arc_len = None
        self.R_m_des = None
        self.z_hold = 0.0

    # ------------------------------------------------------------------
    def on_enter(self, node):
        node.get_logger().info("Maintaining contact...")
        self.reset()
        node.publish_stiffness(node.drawing_stiffness)

        marker = node.get_marker_pose()
        if marker is None:
            self.pending_abort = "no marker pose at start"
            return
        R_bm0, p_bm0 = marker
        R_ee0, p_ee0 = node.get_ee_pose()

        # EE orientation relative to the marker, held constant (EE starts aligned with the marker)
        self.R_m_des = R_bm0.inv() * R_ee0
        # EE height along the marker z at start (includes the tool offset)
        self.z_hold = float(R_bm0.inv().apply(p_ee0 - p_bm0)[2])

        # 2D trajectory in the marker frame, duplicate points removed, arc length per point
        P = np.asarray(node.traj_points_m, dtype=float)
        if P.ndim != 2 or P.shape[0] == 0:
            self.pending_abort = "empty trajectory"
            return
        seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
        self.P_m = P[np.concatenate([[True], seg > 1e-6])]
        self.arc_len = np.concatenate(
            [[0.0], np.cumsum(np.linalg.norm(np.diff(self.P_m, axis=0), axis=1))])

        # Start slewing from the currently commanded pose
        tp = node.target_pose.pose
        self.cmd_prev = (
            np.array([tp.position.x, tp.position.y, tp.position.z]),
            R.from_quat([tp.orientation.x, tp.orientation.y, tp.orientation.z, tp.orientation.w]),
        )
        node.start_logger()

    # ------------------------------------------------------------------
    def tick(self, node):
        if self.finished:
            return
        if self.pending_abort:
            return self._abort(node, self.pending_abort)

        self.elapsed_time += node.dt
        if self.elapsed_time <= 0.5:
            return
        node.publish_wrench(node.ff_wrench)

        # 1. marker -------------------------------------------------------
        marker = node.get_marker_pose()
        if marker is None:
            return self._abort(node, "marker lost or stale")
        R_bm, p_bm = marker
        if self.marker_pos_f is None:
            self.marker_pos_f = p_bm.copy()
        elif np.linalg.norm(p_bm - self.marker_pos_f) > self.MARKER_JUMP:
            return self._abort(node, "marker jump")
        else:
            self.marker_pos_f = (self.MARKER_ALPHA * p_bm
                                 + (1 - self.MARKER_ALPHA) * self.marker_pos_f)
        p_bm_f = self.marker_pos_f

        # Desired orientation and push axis (EE +z), both follow the marker rotation
        rot_des = R_bm * self.R_m_des
        n = rot_des.apply([0.0, 0.0, 1.0])

        # 2. force loop -> absolute offset along EE +z ------------------------
        # error > 0 (force too low)  -> positive offset (push further)
        # error < 0 (force too high) -> negative offset (back off)
        force = float(node.current_force)
        if abs(force) > self.FORCE_LIMIT:
            return self._abort(node, f"force limit ({force:.2f} N)")
        if self.f_filt is None:
            self.f_filt = self.prev_f_filt = force
        self.prev_f_filt = self.f_filt
        self.f_filt = self.FORCE_ALPHA * force + (1 - self.FORCE_ALPHA) * self.f_filt

        err = node.target_push_force_z - self.f_filt
        self.i_term = float(np.clip(self.i_term + node.k_i * err * node.dt,
                                    -node.max_correction, node.max_correction))
        p_off = node.k_p * err
        d_off = -node.k_d * (self.f_filt - self.prev_f_filt) / node.dt
        self.normal_offset = float(np.clip(p_off + self.i_term + d_off,
                                           -node.max_correction, node.max_correction))

        # 3. tracking error against the ideal target of the previous tick ---------
        e_tan, e_rot = np.inf, np.inf
        if self.desired_prev is not None:
            pos_d, rot_d = self.desired_prev
            R_ee, p_ee = node.get_ee_pose()
            e = p_ee - pos_d
            e_tan = float(np.linalg.norm(e - np.dot(e, n) * n))   # push-axis error belongs to the force loop
            e_rot = float((R_ee * rot_d.inv()).magnitude())
            if self.started and (e_tan > self.E_HARD or e_rot > self.ROT_HARD):
                return self._abort(node, f"tracking error tan={e_tan:.4f} rot={e_rot:.3f}")

        # 4. progress -----------------------------------------------------------
        if not self.started:
            if e_tan < self.E_SOFT and e_rot < self.ROT_SOFT:
                self.started = True
                node.get_logger().info("At first waypoint, starting trajectory.")
            else:
                self.start_time += node.dt
                if self.start_time > self.START_TIMEOUT:
                    return self._abort(node, "could not reach first waypoint")
        else:
            paused = e_tan > self.E_SOFT or e_rot > self.ROT_SOFT
            v_path = 0.0 if paused else node.linear_speed
            self.s = min(self.s + v_path * node.dt, self.arc_len[-1])
        
        # 5. ideal target for this tick -------------------------------------------
        x = np.interp(self.s, self.arc_len, self.P_m[:, 0])
        y = np.interp(self.s, self.arc_len, self.P_m[:, 1])
        pos_des = (R_bm.apply([x, y, self.z_hold]) + p_bm_f
                   + n * (-node.surface_offset + self.normal_offset))
        self.desired_prev = (pos_des, rot_des)

        # 6. slew limit the command (push axis separately, looser) --------------------
        pos_prev, rot_prev = self.cmd_prev
        max_step = self.SPEED_CAP_FACTOR * node.linear_speed * node.dt
        pos_cmd = pos_prev + clip_norm(pos_des - pos_prev, max_step)

        rv = (rot_des * rot_prev.inv()).as_rotvec()
        ang = np.linalg.norm(rv)
        if ang > 1e-9:
            rot_cmd = R.from_rotvec(rv / ang * min(ang, node.angular_speed * node.dt)) * rot_prev
        else:
            rot_cmd = rot_prev
        self.cmd_prev = (pos_cmd, rot_cmd)

        pose = node.target_pose.pose
        pose.position.x, pose.position.y, pose.position.z = map(float, pos_cmd)
        qx, qy, qz, qw = rot_cmd.as_quat()
        pose.orientation.x, pose.orientation.y = float(qx), float(qy)
        pose.orientation.z, pose.orientation.w = float(qz), float(qw)

        if self.elapsed_time > self.log_freq:
            print(f"offset: {self.normal_offset: 8.4f} || P: {p_off: 8.4f} || I: {self.i_term: 8.4f} "
                  f"|| D: {d_off: 8.4f} || F err: {err: 8.4f} || F: {force: 8.4f} "
                  f"|| s: {self.s: 6.3f}/{self.arc_len[-1]: 6.3f} || e_tan: {e_tan: 7.4f}")
            self.log_freq += 0.5

        # 7. finish ------------------------------------------------------------------
        if self.started and self.s >= self.arc_len[-1] and e_tan < self.E_SOFT:
            self.finished = True
            node.fsm.trigger_retracting()
            node.stop_logger()

    # ------------------------------------------------------------------
    def _abort(self, node, reason):
        node.get_logger().error(f"ABORT: {reason}")
        self.finished = True
        node.publish_wrench(0.0)
        node.stop_logger()
        node.fsm.abort()

    def on_leave(self, node):
        node.publish_wrench(0.0)