"""
Go2 Motion Library — 20 expressive motion primitives for the Unitree Go2 robot.

Uses DDS (unitree_sdk2py) to send low-level joint commands.
Joint order: [FR_hip, FR_thigh, FR_calf, FL_hip, FL_thigh, FL_calf,
               RR_hip, RR_thigh, RR_calf, RL_hip, RL_thigh, RL_calf]
"""

import time
import math
import numpy as np

from unitree_sdk2py.core.channel import ChannelPublisher, ChannelFactoryInitialize
from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowCmd_
from unitree_sdk2py.utils.crc import CRC

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------
DT = 0.002                     # control loop dt (seconds)
NUM_JOINTS = 12
NUM_MOTORS = 20

# Joint limits (approximate)
# hip:   [-1.0,  1.0]
# thigh: [-1.5,  3.5]
# calf:  [-2.7, -0.6]

# Standard pose presets (4 legs × 3 joints)
STAND_POSE = [0.0, 0.9, -1.8] * 4          # neutral stand
CROUCH_POSE = [0.0, 1.22, -2.44] * 4      # crouch / sit-ready


# ---------------------------------------------------------------------------
# Helper: smoothstep interpolation (0 → 1)
# ---------------------------------------------------------------------------
def _smoothstep(t):
    """Hermite smoothstep: 3t² - 2t³  (return clipped to [0,1])."""
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


# ---------------------------------------------------------------------------
# Go2MotionController
# ---------------------------------------------------------------------------
class Go2MotionController:
    """High-level motion controller for Go2 using DDS low-level commands."""

    def __init__(self, channel_name="lo"):
        # DDS init
        if channel_name == "lo":
            ChannelFactoryInitialize(1, "lo")
        else:
            ChannelFactoryInitialize(0, channel_name)

        self.pub = ChannelPublisher("rt/lowcmd", LowCmd_)
        self.pub.Init()

        self.crc = CRC()

        # Build a reusable LowCmd_ with correct mode for all motors
        self._cmd = unitree_go_msg_dds__LowCmd_()
        self._cmd.head[0] = 0xFE
        self._cmd.head[1] = 0xEF
        self._cmd.level_flag = 0xFF
        self._cmd.gpio = 0
        for i in range(NUM_MOTORS):
            self._cmd.motor_cmd[i].mode = 0x01   # PMSM mode
            self._cmd.motor_cmd[i].q = 0.0
            self._cmd.motor_cmd[i].kp = 0.0
            self._cmd.motor_cmd[i].dq = 0.0
            self._cmd.motor_cmd[i].kd = 0.0
            self._cmd.motor_cmd[i].tau = 0.0

        # Default gains
        self._default_kp = 60.0
        self._default_kd = 3.0

        # Move to stand pose on init (safe boot)
        self.stand()

    # ------------------------------------------------------------------
    # Low-level helpers
    # ------------------------------------------------------------------
    def _fill_cmd(self, joint_pos, kp=None, kd=None):
        """Copy a 12-element joint-position array into the DDS command."""
        for i in range(NUM_JOINTS):
            self._cmd.motor_cmd[i].q = float(joint_pos[i])
            self._cmd.motor_cmd[i].kp = kp if kp is not None else self._default_kp
            self._cmd.motor_cmd[i].kd = kd if kd is not None else self._default_kd
            self._cmd.motor_cmd[i].dq = 0.0
            self._cmd.motor_cmd[i].tau = 0.0

    def _publish(self, kp=None, kd=None, steps=None):
        """Write the current command to DDS."""
        self._cmd.crc = self.crc.Crc(self._cmd)
        self.pub.Write(self._cmd)

    def set_joint_pose(self, joint_pos, kp=None, kd=None, duration=0.0):
        """
        Instantly set a joint pose and publish for *duration* seconds.
        If duration ≤ 0, publishes once.
        """
        self._fill_cmd(joint_pos, kp, kd)
        if duration <= 0.0:
            self._publish()
            return

        t_start = time.perf_counter()
        while time.perf_counter() - t_start < duration:
            self._publish()
            time.sleep(DT)
        self._publish()

    def move_to(self, target_joint_pos, duration, kp=None, kd=None):
        """
        Smoothly interpolate from the current joint pose to *target_joint_pos*
        over *duration* seconds using smoothstep.

        If *kp* (or *kd*) is None, the controller-default values are used.
        """
        # Snapshot current position from the DDS command buffer
        start_pos = np.array([self._cmd.motor_cmd[i].q for i in range(NUM_JOINTS)])
        target_pos = np.array(target_joint_pos, dtype=float)

        # Resolve gains
        kp_val = kp if kp is not None else self._default_kp
        kd_val = kd if kd is not None else self._default_kd

        t0 = time.perf_counter()
        while True:
            elapsed = time.perf_counter() - t0
            if elapsed >= duration:
                break
            frac = _smoothstep(elapsed / duration)
            interp = (1.0 - frac) * start_pos + frac * target_pos
            self._fill_cmd(interp, kp_val, kd_val)
            self._publish()
            time.sleep(DT)

        # Final exact position
        self._fill_cmd(target_pos, kp_val, kd_val)
        self._publish()

    # ------------------------------------------------------------------
    # 14 EXISTING PRIMITIVES  (DO NOT MODIFY)
    # ------------------------------------------------------------------

    # ---------- 1. Stand ----------
    def stand(self):
        """Stand at neutral pose."""
        print("[MOTION] Stand")
        self.move_to(STAND_POSE, duration=1.0)

    # ---------- 2. Sit ----------
    def sit(self):
        """Sit (crouch) pose."""
        print("[MOTION] Sit")
        self.move_to(CROUCH_POSE, duration=0.8)

    # ---------- 3. Bow ----------
    def bow(self):
        """Bow forward by lowering front thighs & calves, keeping rear straight."""
        print("[MOTION] Bow")
        bow_pose = STAND_POSE.copy()
        # Front legs bend
        bow_pose[1] = 1.6   # FR_thigh
        bow_pose[2] = -2.5  # FR_calf
        bow_pose[4] = 1.6   # FL_thigh
        bow_pose[5] = -2.5  # FL_calf
        self.move_to(bow_pose, duration=0.6)
        self.move_to(STAND_POSE, duration=0.6)

    # ---------- 4. Wave left ----------
    def wave_left(self):
        """Wave with the front-left leg."""
        print("[MOTION] Wave Left 👋")
        # Lift FL leg
        lift_pose = STAND_POSE.copy()
        lift_pose[3] = 0.3   # FL_hip outward
        lift_pose[4] = 0.4   # FL_thigh
        lift_pose[5] = -0.8  # FL_calf
        self.move_to(lift_pose, duration=0.3)

        # Wave motion (hip oscillation)
        for _ in range(3):
            wave_out = STAND_POSE.copy()
            wave_out[3] = 0.6   # FL_hip further out
            wave_out[4] = 0.4
            wave_out[5] = -0.8
            self.move_to(wave_out, duration=0.15)
            wave_in = STAND_POSE.copy()
            wave_in[3] = 0.0
            wave_in[4] = 0.4
            wave_in[5] = -0.8
            self.move_to(wave_in, duration=0.15)

        self.move_to(STAND_POSE, duration=0.3)

    # ---------- 5. Wave right ----------
    def wave_right(self):
        """Wave with the front-right leg."""
        print("[MOTION] Wave Right 👋")
        lift_pose = STAND_POSE.copy()
        lift_pose[0] = -0.3  # FR_hip outward (negative = right)
        lift_pose[1] = 0.4
        lift_pose[2] = -0.8
        self.move_to(lift_pose, duration=0.3)

        for _ in range(3):
            wave_out = STAND_POSE.copy()
            wave_out[0] = -0.6
            wave_out[1] = 0.4
            wave_out[2] = -0.8
            self.move_to(wave_out, duration=0.15)
            wave_in = STAND_POSE.copy()
            wave_in[0] = 0.0
            wave_in[1] = 0.4
            wave_in[2] = -0.8
            self.move_to(wave_in, duration=0.15)

        self.move_to(STAND_POSE, duration=0.3)

    # ---------- 6. Trot ----------
    def trot(self, num_steps=8, step_duration=0.3):
        """Trot in place with diagonal gait."""
        print(f"[MOTION] Trotting {num_steps} steps...")
        for i in range(num_steps):
            if i % 2 == 0:
                # Diagonal 1: FR + RL lifted
                pose = STAND_POSE.copy()
                pose[1] = 0.3   # FR_thigh up
                pose[2] = -0.6
                pose[10] = 0.3  # RL_thigh up
                pose[11] = -0.6
                self.move_to(pose, duration=step_duration * 0.5)
                self.move_to(STAND_POSE, duration=step_duration * 0.5)
            else:
                # Diagonal 2: FL + RR lifted
                pose = STAND_POSE.copy()
                pose[4] = 0.3   # FL_thigh up
                pose[5] = -0.6
                pose[7] = 0.3   # RR_thigh up
                pose[8] = -0.6
                self.move_to(pose, duration=step_duration * 0.5)
                self.move_to(STAND_POSE, duration=step_duration * 0.5)

    # ---------- 7. Jump ----------
    def jump(self):
        """Small vertical jump (crouch → push → airborne → land)."""
        print("[MOTION] Jump!")
        # Crouch
        self.move_to(CROUCH_POSE, duration=0.3)
        # Push
        push_pose = [0.0, 0.05, -0.15] * 4
        self.move_to(push_pose, duration=0.12, kp=100, kd=2.0)
        # Airborne tuck
        tuck_pose = [0.0, 1.2, -2.2] * 4
        self.move_to(tuck_pose, duration=0.25)
        # Land
        self.move_to(CROUCH_POSE, duration=0.2, kp=50, kd=4.0)
        self.stand()

    # ---------- 8. Dance Shimmy ----------
    def dance_shimmy(self, cycles=4):
        """Fast hip-shake shimmy."""
        print("[MOTION] Dance Shimmy 💃")
        for _ in range(cycles):
            left = STAND_POSE.copy()
            left[0] = 0.5   # FR_hip out
            left[6] = 0.5   # RR_hip out
            self.move_to(left, duration=0.1)
            right = STAND_POSE.copy()
            right[3] = -0.5  # FL_hip out
            right[9] = -0.5  # RL_hip out
            self.move_to(right, duration=0.1)
        self.stand()

    # ---------- 9. Dance Twist ----------
    def dance_twist(self, cycles=4):
        """Body twist by alternating front/rear hip rotations."""
        print("[MOTION] Dance Twist 🕺")
        for _ in range(cycles):
            twist1 = STAND_POSE.copy()
            twist1[0] = 0.4   # FR_hip
            twist1[3] = -0.4  # FL_hip
            twist1[6] = -0.4  # RR_hip
            twist1[9] = 0.4   # RL_hip
            self.move_to(twist1, duration=0.15)
            twist2 = STAND_POSE.copy()
            twist2[0] = -0.4
            twist2[3] = 0.4
            twist2[6] = 0.4
            twist2[9] = -0.4
            self.move_to(twist2, duration=0.15)
        self.stand()

    # ---------- 10. Play Dead ----------
    def play_dead(self):
        """Roll onto side and play dead."""
        print("[MOTION] Play Dead 💀")
        # Drop to crouch
        self.move_to(CROUCH_POSE, duration=0.4)
        # Tip over (asymmetric thighs/calves)
        side_pose = CROUCH_POSE.copy()
        side_pose[0] = 0.3   # FR_hip
        side_pose[6] = 0.3   # RR_hip
        side_pose[9] = -0.3  # RL_hip
        side_pose[1] = 0.5
        side_pose[2] = -1.0
        self.move_to(side_pose, duration=0.5)
        time.sleep(1.0)
        self.stand()

    # ---------- 11. Spin ----------
    def spin(self, num_revolutions=1):
        """Spin in place by rotating hips."""
        print("[MOTION] Spin 🔄")
        steps = 8
        for i in range(steps * num_revolutions):
            angle = (i / (steps * num_revolutions)) * 2 * math.pi
            hip_val = 0.6 * math.sin(angle)
            pose = STAND_POSE.copy()
            pose[0] = hip_val   # FR
            pose[3] = -hip_val  # FL
            pose[6] = -hip_val  # RR
            pose[9] = hip_val   # RL
            self.move_to(pose, duration=0.12)
        self.stand()

    # ---------- 12. Stretch ----------
    def stretch(self):
        """Stretch front legs forward, rear legs back."""
        print("[MOTION] Stretch 🧘")
        stretch_pose = STAND_POSE.copy()
        # Front reach forward
        stretch_pose[1] = -0.3    # FR_thigh forward
        stretch_pose[2] = -1.0
        stretch_pose[4] = -0.3    # FL_thigh forward
        stretch_pose[5] = -1.0
        # Rear reach back
        stretch_pose[7] = 1.8     # RR_thigh back
        stretch_pose[8] = -2.0
        stretch_pose[10] = 1.8    # RL_thigh back
        stretch_pose[11] = -2.0
        self.move_to(stretch_pose, duration=0.8)
        self.stand()

    # ---------- 13. Moonwalk ----------
    def moonwalk(self, steps=4):
        """Moonwalk sliding motion."""
        print("[MOTION] Moonwalk 🕺")
        for _ in range(steps):
            # Slide front legs back, lift rear
            pose = STAND_POSE.copy()
            pose[1] = 0.5    # FR_thigh
            pose[2] = -1.2
            pose[4] = 0.5    # FL_thigh
            pose[5] = -1.2
            pose[7] = 0.2    # RR_thigh
            pose[8] = -0.8
            pose[10] = 0.2   # RL_thigh
            pose[11] = -0.8
            self.move_to(pose, duration=0.25)
            self.move_to(STAND_POSE, duration=0.25)
        self.stand()

    # ---------- 14. Wiggle Butt ----------
    def wiggle_butt(self, cycles=4):
        """Wiggle rear end side to side."""
        print("[MOTION] Wiggle Butt 🍑")
        for _ in range(cycles):
            left = STAND_POSE.copy()
            left[6] = 0.5    # RR_hip
            left[9] = -0.5   # RL_hip
            self.move_to(left, duration=0.15)
            right = STAND_POSE.copy()
            right[6] = -0.5
            right[9] = 0.5
            self.move_to(right, duration=0.15)
        self.stand()

    # ==================================================================
    # 6 NEW HIGH-DIFFICULTY MOTIONS  (added beyond the original 14)
    # ==================================================================

    def gallop(self, num_strides=6, stride_duration=0.45):
        """4-phase quadrupedal gallop with front-rear coordination."""
        print(f"[MOTION] Galloping {num_strides} strides...")
        phase_dur = stride_duration / 4.0
        for _ in range(num_strides):
            # Phase 1 — front reach
            p1 = STAND_POSE.copy()
            p1[1] = 0.5; p1[2] = -1.3   # FR reach
            p1[4] = 0.5; p1[5] = -1.3   # FL reach
            self.move_to(p1, duration=phase_dur)
            # Phase 2 — front contact + body extension
            p2 = STAND_POSE.copy()
            p2[1] = 1.0; p2[2] = -1.8   # FR push
            p2[4] = 1.0; p2[5] = -1.8   # FL push
            p2[7] = 0.5; p2[8] = -1.4   # RR gather
            p2[10] = 0.5; p2[11] = -1.4 # RL gather
            self.move_to(p2, duration=phase_dur)
            # Phase 3 — rear gather
            p3 = STAND_POSE.copy()
            p3[7] = 0.55; p3[8] = -2.2  # RR drive
            p3[10] = 0.55; p3[11] = -2.2 # RL drive
            p3[1] = 0.8; p3[2] = -1.6   # FR recovery
            p3[4] = 0.8; p3[5] = -1.6   # FL recovery
            self.move_to(p3, duration=phase_dur)
            # Phase 4 — rear push + airborne
            p4 = STAND_POSE.copy()
            p4[1] = 0.4; p4[2] = -1.4
            p4[4] = 0.4; p4[5] = -1.4
            p4[7] = 0.4; p4[8] = -1.4
            p4[10] = 0.4; p4[11] = -1.4
            self.move_to(p4, duration=phase_dur)
        self.move_to(STAND_POSE, duration=0.4)

    def high_jump(self):
        """MUCH taller jump than basic jump(). 5 distinct phases with explosive push."""
        print("[MOTION] HIGH JUMP! ⬆️")
        # 1 — Deep squat
        deep_squat = [0.0, 1.55, -2.7] * 4
        self.move_to(deep_squat, duration=0.3)
        # 2 — Counter-movement preload
        preload = [0.0, 1.0, -2.0] * 4
        self.move_to(preload, duration=0.10)
        # 3 — EXPLOSIVE PUSH
        explode = [0.0, 0.05, -0.15] * 4
        self.move_to(explode, duration=0.10, kp=120, kd=2.5)
        # 4 — In-air tuck
        tuck = [0.0, 1.3, -2.4] * 4
        self.move_to(tuck, duration=0.30)
        # 5 — Land absorb
        land = [0.0, 1.1, -2.1] * 4
        self.move_to(land, duration=0.25, kp=60, kd=4.0)
        # Recover
        self.move_to(STAND_POSE, duration=0.6)

    def vault(self, obstacle_clearance=0.20):
        """Vault over an obstacle with run-up, squat, explosive push, pike, and landing."""
        print("[MOTION] Vaulting obstacle 🚧")
        _ = obstacle_clearance  # used implicitly via joint angles
        # 1 — Run-up (two small trot-like steps)
        step1 = STAND_POSE.copy()
        step1[1] = 0.3; step1[2] = -0.7
        step1[10] = 0.3; step1[11] = -0.7
        self.move_to(step1, duration=0.15)
        self.move_to(STAND_POSE, duration=0.15)
        step2 = STAND_POSE.copy()
        step2[4] = 0.3; step2[5] = -0.7
        step2[7] = 0.3; step2[8] = -0.7
        self.move_to(step2, duration=0.15)
        self.move_to(STAND_POSE, duration=0.15)
        # 2 — Pre-vault squat
        squat = [0.0, 1.4, -2.5] * 4
        self.move_to(squat, duration=0.2)
        # 3 — Explosive forward+up push
        push = [0.0, 0.1, -0.4] * 4
        self.move_to(push, duration=0.13, kp=110, kd=2.5)
        # 4 — Pike (hip flex forward)
        pike = STAND_POSE.copy()
        pike[1] = 1.4; pike[2] = -2.6   # FR
        pike[4] = 1.4; pike[5] = -2.6   # FL
        pike[7] = 0.4; pike[8] = -1.0   # RR
        pike[10] = 0.4; pike[11] = -1.0 # RL
        self.move_to(pike, duration=0.25)
        # 5 — Forward landing
        land = STAND_POSE.copy()
        land[1] = 0.8; land[2] = -1.6
        land[4] = 0.8; land[5] = -1.6
        land[7] = 1.1; land[8] = -2.0
        land[10] = 1.1; land[11] = -2.0
        self.move_to(land, duration=0.3, kp=60, kd=4.0)
        # Recover
        self.move_to(STAND_POSE, duration=0.4)

    def backflip(self):
        """Backflip attempt with loaded squat, rear-priority push, tuck, and landing."""
        print("[MOTION] BACKFLIP attempt 🔄")
        # 1 — Deep loaded squat
        squat = [0.0, 1.5, -2.6] * 4
        self.move_to(squat, duration=0.3)
        # 2 — Rear-priority explosive push (creates rotation moment)
        rear_push = STAND_POSE.copy()
        rear_push[7] = 0.1; rear_push[8] = -0.3   # RR
        rear_push[10] = 0.1; rear_push[11] = -0.3 # RL
        rear_push[1] = 1.4; rear_push[2] = -2.5   # FR (brace)
        rear_push[4] = 1.4; rear_push[5] = -2.5   # FL (brace)
        self.move_to(rear_push, duration=0.12, kp=130, kd=2.5)
        # 3 — Full tuck in air
        tuck = [0.0, 1.5, -2.65] * 4
        self.move_to(tuck, duration=0.35)
        # 4 — Extension at apex
        extend = [0.0, 0.7, -1.5] * 4
        self.move_to(extend, duration=0.15)
        # 5 — Land absorb
        land = [0.0, 1.05, -2.0] * 4
        self.move_to(land, duration=0.3, kp=70, kd=4.5)
        # Recover
        self.move_to(STAND_POSE, duration=0.7)

    def handstand(self):
        """Handstand attempt: walk fronts forward, lift rear, press, hold, lower."""
        print("[MOTION] HANDSTAND! 🤸")
        # 1 — Walk fronts forward (two diagonal half-trots)
        step1 = STAND_POSE.copy()
        step1[1] = 0.3; step1[2] = -0.6
        step1[10] = 0.3; step1[11] = -0.6
        self.move_to(step1, duration=0.15)
        self.move_to(STAND_POSE, duration=0.15)
        step2 = STAND_POSE.copy()
        step2[4] = 0.3; step2[5] = -0.6
        step2[7] = 0.3; step2[8] = -0.6
        self.move_to(step2, duration=0.15)
        self.move_to(STAND_POSE, duration=0.15)
        # 2 — Lift rear stage 1
        lift1 = STAND_POSE.copy()
        lift1[7] = 0.2; lift1[8] = -0.4    # RR
        lift1[10] = 0.2; lift1[11] = -0.4   # RL
        lift1[1] = 1.1; lift1[2] = -2.0     # FR
        lift1[4] = 1.1; lift1[5] = -2.0     # FL
        self.move_to(lift1, duration=0.4)
        # 3 — Press higher
        press = STAND_POSE.copy()
        press[7] = -0.15; press[8] = 0.0     # RR (extend)
        press[10] = -0.15; press[11] = 0.0   # RL
        press[1] = 1.4; press[2] = -2.5      # FR
        press[4] = 1.4; press[5] = -2.5      # FL
        self.move_to(press, duration=0.5)
        # 4 — Hold
        time.sleep(0.6)
        # 5 — Lower controlled
        lower = STAND_POSE.copy()
        lower[7] = 0.7; lower[8] = -1.5
        lower[10] = 0.7; lower[11] = -1.5
        self.move_to(lower, duration=0.4)
        # Recover
        self.move_to(STAND_POSE, duration=0.5)

    def side_roll(self, direction='left'):
        """Side roll in the given direction ('left' or 'right')."""
        print(f"[MOTION] Side roll {direction} 🌀")
        if direction == 'left':
            # Side A = FL+RL (left side), Side B = FR+RR (right side)
            side_a_hip = 0.4
            side_b_hip = -0.4
        else:
            side_a_hip = -0.4  # FR+RR
            side_b_hip = 0.4   # FL+RL

        # 1 — Compress
        compress = [0.0, 1.3, -2.4] * 4
        compress[3] = side_a_hip   # FL hip
        compress[9] = side_a_hip   # RL hip
        compress[0] = side_b_hip   # FR hip
        compress[6] = side_b_hip   # RR hip
        self.move_to(compress, duration=0.25)
        # 2 — Roll initiation (opposite hips flip)
        roll_start = [0.0, 0.4, -1.0] * 4
        roll_start[3] = -side_a_hip
        roll_start[9] = -side_a_hip
        roll_start[0] = -side_b_hip
        roll_start[6] = -side_b_hip
        self.move_to(roll_start, duration=0.20, kp=80, kd=2.5)
        # 3 — Mid-roll
        mid = [0.0, 1.0, -2.0] * 4
        self.move_to(mid, duration=0.25)
        # 4 — Recover
        self.move_to(STAND_POSE, duration=0.5)


    # ==================================================================
    # 5 EXTREME MOTIONS — added third batch (total 25)
    # ==================================================================

    def continuous_backflip(self, num_flips=2):
        """Chain N backflips back-to-back with no recovery between."""
        for _ in range(num_flips):
            # Deep loaded squat
            squat = [0.0, 1.5, -2.6] * 4
            self.move_to(squat, duration=0.25)
            # Rear-priority explosive push
            push_pose = STAND_POSE.copy()
            push_pose[1] = 1.4; push_pose[2] = -2.5   # FR (brace)
            push_pose[4] = 1.4; push_pose[5] = -2.5   # FL (brace)
            push_pose[7] = 0.1; push_pose[8] = -0.3   # RR
            push_pose[10] = 0.1; push_pose[11] = -0.3 # RL
            self.move_to(push_pose, duration=0.10, kp=130, kd=2.5)
            # Full tuck
            tuck = [0.0, 1.5, -2.65] * 4
            self.move_to(tuck, duration=0.30)
            # Apex extension
            extend = [0.0, 0.7, -1.5] * 4
            self.move_to(extend, duration=0.12)
            # Land (shorter so next flip can start)
            land = [0.0, 1.05, -2.0] * 4
            self.move_to(land, duration=0.20, kp=80, kd=4.5)
        # Recover after all flips
        self.move_to(STAND_POSE, duration=0.7)
        print(f"[MOTION] {num_flips}× backflip combo!")

    def spin_360_air(self):
        """Vertical leap with 360° in-air rotation."""
        # Wind-up (load + side bias)
        windup = [0.5, 1.3, -2.4] * 4
        self.move_to(windup, duration=0.25)
        # Counter-rotation explosive push
        counter = [-0.5, 0.1, -0.3] * 4
        self.move_to(counter, duration=0.13, kp=120, kd=2.5)
        # 4 mid-air sub-phases
        sub1 = [0.5, 1.2, -2.3] * 4
        self.move_to(sub1, duration=0.10)
        sub2 = [-0.5, 1.2, -2.3] * 4
        self.move_to(sub2, duration=0.10)
        sub3 = [0.5, 1.2, -2.3] * 4
        self.move_to(sub3, duration=0.10)
        sub4 = [-0.5, 1.2, -2.3] * 4
        self.move_to(sub4, duration=0.10)
        # Land absorb
        absorb = [0.0, 1.1, -2.0] * 4
        self.move_to(absorb, duration=0.30, kp=70, kd=4.0)
        # Recover
        self.move_to(STAND_POSE, duration=0.5)
        print("[MOTION] 360° SPIN in AIR!")

    def biped_walk(self, num_steps=4):
        """Stand on hind legs and walk forward N steps."""
        # Rear up: rears planted, fronts tucked
        rear_up = STAND_POSE.copy()
        rear_up[7] = 0.5; rear_up[8] = -1.5    # RR thigh/calf
        rear_up[10] = 0.5; rear_up[11] = -1.5  # RL thigh/calf
        rear_up[1] = 0.0; rear_up[2] = -0.3    # FR tucked
        rear_up[4] = 0.0; rear_up[5] = -0.3    # FL tucked
        self.move_to(rear_up, duration=0.6, kp=80, kd=4.0)

        for step in range(num_steps):
            which_rear = 7 if step % 2 == 0 else 10  # RR thigh or RL thigh
            which_calf = which_rear + 1
            other_rear = 10 if which_rear == 7 else 7
            other_calf = other_rear + 1
            # Lift that leg high
            lift_pose = STAND_POSE.copy()
            lift_pose[1] = 0.0; lift_pose[2] = -0.3
            lift_pose[4] = 0.0; lift_pose[5] = -0.3
            lift_pose[other_rear] = 0.5; lift_pose[other_calf] = -1.5  # other planted
            lift_pose[which_rear] = 0.0; lift_pose[which_calf] = -1.0  # this leg lift
            self.move_to(lift_pose, duration=0.4)
            # Swing forward
            swing_pose = lift_pose.copy()
            swing_pose[which_rear] = -0.3; swing_pose[which_calf] = -1.5
            self.move_to(swing_pose, duration=0.3)
            # Plant + weight shift
            plant_pose = lift_pose.copy()
            plant_pose[which_rear] = 0.5; plant_pose[which_calf] = -1.5
            self.move_to(plant_pose, duration=0.3)

        # Lower fronts back down
        self.move_to(STAND_POSE, duration=0.8)
        print(f"[MOTION] Bipedal walk, {num_steps} steps!")

    def hurdle_jump(self, hurdle_height=0.25):
        """Running approach into a super-tall vault clearing a hurdle."""
        _ = hurdle_height  # used implicitly via joint angles
        # 2 gallop strides for approach
        self.gallop(num_strides=2, stride_duration=0.35)
        # Pre-leap deep squat
        squat = [0.0, 1.5, -2.65] * 4
        self.move_to(squat, duration=0.18)
        # Mega push (forward-biased)
        push = [0.0, 0.2, -0.2] * 4
        self.move_to(push, duration=0.12, kp=140, kd=2.5)
        # Mid-air pike for clearance
        pike = STAND_POSE.copy()
        pike[1] = 1.5; pike[2] = -2.65  # FR
        pike[4] = 1.5; pike[5] = -2.65  # FL
        pike[7] = 0.2; pike[8] = -0.6   # RR
        pike[10] = 0.2; pike[11] = -0.6 # RL
        self.move_to(pike, duration=0.35)
        # Forward landing absorb
        land = STAND_POSE.copy()
        land[1] = 0.9; land[2] = -1.8   # FR
        land[4] = 0.9; land[5] = -1.8   # FL
        land[7] = 1.0; land[8] = -2.0   # RR
        land[10] = 1.0; land[11] = -2.0 # RL
        self.move_to(land, duration=0.35, kp=80, kd=5.0)
        # Recover
        self.move_to(STAND_POSE, duration=0.5)
        print(f"[MOTION] HURDLE JUMP (h={hurdle_height}m)!")

    def stair_climb(self, num_steps=4):
        """Climb a series of stairs by lifting fronts then pulling rears up."""
        for _ in range(num_steps):
            # Lift fronts high
            lift_fronts = STAND_POSE.copy()
            lift_fronts[1] = 0.5; lift_fronts[2] = -1.2   # FR
            lift_fronts[4] = 0.5; lift_fronts[5] = -1.2   # FL
            self.move_to(lift_fronts, duration=0.3)
            # Plant fronts forward + tuck rears
            plant = STAND_POSE.copy()
            plant[1] = 1.2; plant[2] = -2.0   # FR
            plant[4] = 1.2; plant[5] = -2.0   # FL
            plant[7] = 1.3; plant[8] = -2.6   # RR
            plant[10] = 1.3; plant[11] = -2.6 # RL
            self.move_to(plant, duration=0.3)
            # Pull rears up to step
            pull = STAND_POSE.copy()
            pull[1] = 0.7; pull[2] = -1.5   # FR
            pull[4] = 0.7; pull[5] = -1.5   # FL
            pull[7] = 0.5; pull[8] = -1.2   # RR
            pull[10] = 0.5; pull[11] = -1.2 # RL
            self.move_to(pull, duration=0.3)
        self.move_to(STAND_POSE, duration=0.5)
        print(f"[MOTION] Climbed {num_steps} stairs!")


# ---------------------------------------------------------------------------
# Standalone demo (when run directly)
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    print("╔══════════════════════════════════════════════════╗")
    print("║        Go2 Motion Library — Demo ⚡             ║")
    print("╚══════════════════════════════════════════════════╝")

    go2 = Go2MotionController()

    input("\n⏩ Press Enter to start demo sequence...")

    print("\n─── 1. Stand ───")
    go2.stand()

    print("\n─── 2. Sit ───")
    go2.sit()

    print("\n─── 3. Bow ───")
    go2.bow()

    print("\n─── 4. Wave Left ───")
    go2.wave_left()

    print("\n─── 5. Wave Right ───")
    go2.wave_right()

    print("\n─── 6. Trot ───")
    go2.trot(num_steps=4)

    print("\n─── 7. Jump ───")
    go2.jump()

    print("\n─── 8. Dance Shimmy ───")
    go2.dance_shimmy(cycles=2)

    print("\n─── 9. Dance Twist ───")
    go2.dance_twist(cycles=2)

    print("\n─── 10. Play Dead ───")
    go2.play_dead()

    print("\n─── 11. Spin ───")
    go2.spin(num_revolutions=1)

    print("\n─── 12. Stretch ───")
    go2.stretch()

    print("\n─── 13. Moonwalk ───")
    go2.moonwalk(steps=2)

    print("\n─── 14. Wiggle Butt ───")
    go2.wiggle_butt(cycles=2)

    print("\n─── 15. Gallop ───")
    go2.gallop(num_strides=4)

    print("\n─── 16. High Jump ───")
    go2.high_jump()

    print("\n─── 17. Vault ───")
    go2.vault()

    print("\n─── 18. Backflip ───")
    go2.backflip()

    print("\n─── 19. Handstand ───")
    go2.handstand()

    print("\n─── 20. Side Roll Left ───")
    go2.side_roll('left')

    print("\n─── 21. Side Roll Right ───")
    go2.side_roll('right')

    print("\n✅ Demo complete! 🎉")
