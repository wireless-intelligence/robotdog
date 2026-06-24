"""
Windows-native Go2 motion runner — bypasses unitree_sdk2py + DDS.
Loads scene with mujoco directly, drives joint actuators in mj_data.ctrl,
opens viewer in one process. Works on Windows native (no WSL).

Usage:
    py go2_windows_runner.py              # freestyle (default)
    py go2_windows_runner.py dance
    py go2_windows_runner.py tricks
    py go2_windows_runner.py extreme      # 6 high-difficulty motions
"""
import sys
import time
import math
import os
import numpy as np

# Windows GBK codec breaks on emojis — force UTF-8 stdout
try:
    sys.stdout.reconfigure(encoding='utf-8')
except (AttributeError, Exception):
    pass

import mujoco
import mujoco.viewer

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SCENE_PATH = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "..", "unitree_robots", "go2", "scene.xml"))

STAND_POSE = np.array([0.0, 0.9, -1.8] * 4, dtype=float)
CROUCH_POSE = np.array([0.0, 1.22, -2.44] * 4, dtype=float)


class Go2Runner:
    def __init__(self):
        print(f"Loading scene: {SCENE_PATH}")
        self.model = mujoco.MjModel.from_xml_path(SCENE_PATH)
        self.data = mujoco.MjData(self.model)
        self.model.opt.timestep = 0.002
        self.dt = 0.002
        self.viewer = mujoco.viewer.launch_passive(self.model, self.data)
        self.current_pose = CROUCH_POSE.copy()
        for i in range(12):
            self.data.ctrl[i] = self.current_pose[i]
        for _ in range(20):
            mujoco.mj_step(self.model, self.data)
        self.viewer.sync()
        print("Viewer opened. Robot in crouch.")

    def sleep(self, seconds):
        steps = int(seconds / self.dt)
        for s in range(steps):
            mujoco.mj_step(self.model, self.data)
            if s % 10 == 0:
                self.viewer.sync()
            time.sleep(self.dt * 0.5)

    def move_to(self, target, duration=1.0, start_pose=None, kp=None, kd=None):
        if start_pose is None:
            start = self.current_pose.copy()
        else:
            start = np.array(start_pose, dtype=float)
        target = np.array(target, dtype=float)
        steps = max(2, int(duration / self.dt))
        render_every = max(1, steps // max(1, int(duration * 60)))
        t0 = time.perf_counter()
        for s in range(steps):
            t = (s + 1) / steps
            alpha = t * t * (3 - 2 * t)
            interp = start * (1 - alpha) + target * alpha
            for i in range(12):
                self.data.ctrl[i] = float(interp[i])
            mujoco.mj_step(self.model, self.data)
            if s % render_every == 0:
                self.viewer.sync()
            wall_elapsed = time.perf_counter() - t0
            target_elapsed = (s + 1) * self.dt
            if wall_elapsed < target_elapsed:
                time.sleep(target_elapsed - wall_elapsed)
        self.current_pose = target.copy()

    # ── BASIC MOTIONS ────────────────────────────────────────────────────

    def stand(self, duration=2.0):
        print("[MOTION] Standing up...")
        self.move_to(STAND_POSE, duration=duration)

    def crouch(self, duration=1.5):
        print("[MOTION] Crouching...")
        self.move_to(CROUCH_POSE, duration=duration)

    def sit(self, duration=1.5):
        print("[MOTION] Sitting...")
        sit_pose = STAND_POSE.copy()
        sit_pose[7] = 1.6;  sit_pose[8] = -2.6
        sit_pose[10] = 1.6; sit_pose[11] = -2.6
        self.move_to(sit_pose, duration=duration)

    def bow(self, duration=1.5):
        print("[MOTION] Bowing...")
        bow_pose = STAND_POSE.copy()
        bow_pose[1] = 1.6;  bow_pose[2] = -2.6
        bow_pose[4] = 1.6;  bow_pose[5] = -2.6
        self.move_to(bow_pose, duration=duration)

    def wave_left(self, duration=1.0):
        print("[MOTION] Waving left paw...")
        wave_up = STAND_POSE.copy()
        wave_up[3] = 0.6;  wave_up[4] = -0.5; wave_up[5] = -0.8
        for _ in range(3):
            self.move_to(wave_up, duration=duration / 6)
            wave_up[3] = -wave_up[3]
            self.move_to(wave_up, duration=duration / 6)
        self.move_to(STAND_POSE, duration=0.3)

    def wave_right(self, duration=1.0):
        print("[MOTION] Waving right paw...")
        wave_up = STAND_POSE.copy()
        wave_up[0] = -0.6; wave_up[1] = -0.5; wave_up[2] = -0.8
        for _ in range(3):
            self.move_to(wave_up, duration=duration / 6)
            wave_up[0] = -wave_up[0]
            self.move_to(wave_up, duration=duration / 6)
        self.move_to(STAND_POSE, duration=0.3)

    def trot(self, num_steps=8, step_duration=0.35):
        print(f"[MOTION] Trotting {num_steps} steps...")
        lift = 0.4
        for s in range(num_steps):
            phase = STAND_POSE.copy()
            if s % 2 == 0:
                phase[1] -= lift; phase[10] -= lift
            else:
                phase[4] -= lift; phase[7] -= lift
            self.move_to(phase, duration=step_duration)
        self.move_to(STAND_POSE, duration=0.3)

    def jump(self, squat_duration=0.4, launch_duration=0.18, air_time=0.25):
        print("[MOTION] Jumping!")
        squat = STAND_POSE.copy()
        for i in (1, 4, 7, 10): squat[i] = 1.5
        for i in (2, 5, 8, 11): squat[i] = -2.6
        launch = STAND_POSE.copy()
        for i in (1, 4, 7, 10): launch[i] = 0.3
        for i in (2, 5, 8, 11): launch[i] = -0.5
        tuck = STAND_POSE.copy()
        for i in (1, 4, 7, 10): tuck[i] = 1.2
        self.move_to(squat, duration=squat_duration)
        self.move_to(launch, duration=launch_duration)
        self.move_to(tuck, duration=air_time)
        self.move_to(STAND_POSE, duration=0.6)

    def dance_shimmy(self, duration=2.0):
        print("[MOTION] Dancing shimmy...")
        steps = 8
        for i in range(steps):
            pose = STAND_POSE.copy()
            offset = 0.3 * math.sin(i / steps * math.pi * 4)
            pose[0] = offset;  pose[3] = -offset
            pose[6] = offset;  pose[9] = -offset
            self.move_to(pose, duration=duration / steps)
        self.move_to(STAND_POSE, duration=0.3)

    def dance_twist(self, duration=2.0):
        print("[MOTION] Dancing twist...")
        steps = 8
        for i in range(steps):
            pose = STAND_POSE.copy()
            offset = 0.25 * math.sin(i / steps * math.pi * 4)
            pose[0] = offset; pose[3] = offset
            pose[6] = -offset; pose[9] = -offset
            self.move_to(pose, duration=duration / steps)
        self.move_to(STAND_POSE, duration=0.3)

    def play_dead(self, duration=2.0):
        print("[MOTION] Playing dead...")
        roll_pose = STAND_POSE.copy()
        for i in (1, 4, 7, 10): roll_pose[i] = 0.3
        for i in (2, 5, 8, 11): roll_pose[i] = -0.4
        self.move_to(roll_pose, duration=duration)
        twitch = roll_pose.copy()
        for _ in range(3):
            twitch[0] = 0.4
            self.move_to(twitch, duration=0.15)
            twitch[0] = -0.4
            self.move_to(twitch, duration=0.15)
        self.move_to(STAND_POSE, duration=1.5)

    def spin(self, duration=2.0):
        print("[MOTION] Spinning...")
        steps = 12
        for i in range(steps):
            pose = STAND_POSE.copy()
            ang = 0.4 * math.sin(i / steps * math.pi * 2)
            pose[0] = ang; pose[3] = ang
            pose[6] = -ang; pose[9] = -ang
            self.move_to(pose, duration=duration / steps)
        self.move_to(STAND_POSE, duration=0.3)

    def stretch(self, duration=2.0):
        print("[MOTION] Stretching...")
        fwd = STAND_POSE.copy()
        for i in (1, 4): fwd[i] = 1.6
        for i in (2, 5): fwd[i] = -2.6
        for i in (7, 10): fwd[i] = 0.5
        for i in (8, 11): fwd[i] = -1.0
        self.move_to(fwd, duration=duration / 2)
        back = STAND_POSE.copy()
        for i in (1, 4): back[i] = 0.5
        for i in (2, 5): back[i] = -1.0
        for i in (7, 10): back[i] = 1.6
        for i in (8, 11): back[i] = -2.6
        self.move_to(back, duration=duration / 2)
        self.move_to(STAND_POSE, duration=0.5)

    def moonwalk(self, num_steps=4):
        print(f"[MOTION] Moonwalking {num_steps} steps...")
        for s in range(num_steps):
            pose = STAND_POSE.copy()
            pose[1] = 0.7;  pose[4] = 1.1
            pose[7] = 1.1;  pose[10] = 0.7
            self.move_to(pose, duration=0.3)
            pose = STAND_POSE.copy()
            pose[1] = 1.1;  pose[4] = 0.7
            pose[7] = 0.7;  pose[10] = 1.1
            self.move_to(pose, duration=0.3)
        self.move_to(STAND_POSE, duration=0.3)

    def wiggle_butt(self, duration=1.5):
        print("[MOTION] Wiggling butt...")
        steps = 6
        for i in range(steps):
            pose = STAND_POSE.copy()
            wig = 0.35 * math.sin(i / steps * math.pi * 3)
            pose[6] = wig; pose[9] = -wig
            self.move_to(pose, duration=duration / steps)
        self.move_to(STAND_POSE, duration=0.3)

    # ── HIGH-DIFFICULTY MOTIONS ──────────────────────

    def gallop(self, num_strides=6, stride_duration=0.45):
        print(f"[MOTION] Galloping {num_strides} strides...")
        phase_dur = stride_duration / 4.0
        for _ in range(num_strides):
            p1 = STAND_POSE.copy()
            p1[1] = 0.5; p1[2] = -1.3; p1[4] = 0.5; p1[5] = -1.3
            self.move_to(p1, duration=phase_dur)
            p2 = STAND_POSE.copy()
            p2[1] = 1.0; p2[2] = -1.8; p2[4] = 1.0; p2[5] = -1.8
            p2[7] = 0.5; p2[8] = -1.4; p2[10] = 0.5; p2[11] = -1.4
            self.move_to(p2, duration=phase_dur)
            p3 = STAND_POSE.copy()
            p3[7] = 0.55; p3[8] = -2.2; p3[10] = 0.55; p3[11] = -2.2
            p3[1] = 0.8; p3[2] = -1.6; p3[4] = 0.8; p3[5] = -1.6
            self.move_to(p3, duration=phase_dur)
            p4 = np.array([0.0, 0.4, -1.4] * 4, dtype=float)
            self.move_to(p4, duration=phase_dur)
        self.move_to(STAND_POSE, duration=0.4)

    def high_jump(self):
        print("[MOTION] HIGH JUMP! UP!")
        self.move_to(np.array([0.0, 1.55, -2.7] * 4, dtype=float), duration=0.3)
        self.move_to(np.array([0.0, 1.0, -2.0] * 4, dtype=float), duration=0.10)
        self.move_to(np.array([0.0, 0.05, -0.15] * 4, dtype=float), duration=0.10, kp=120, kd=2.5)
        self.move_to(np.array([0.0, 1.3, -2.4] * 4, dtype=float), duration=0.30)
        self.move_to(np.array([0.0, 1.1, -2.1] * 4, dtype=float), duration=0.25, kp=60, kd=4.0)
        self.move_to(STAND_POSE, duration=0.6)

    def vault(self, obstacle_clearance=0.20):
        print("[MOTION] Vaulting obstacle!")
        step1 = STAND_POSE.copy()
        step1[1] = 0.3; step1[2] = -0.7; step1[10] = 0.3; step1[11] = -0.7
        self.move_to(step1, duration=0.15)
        self.move_to(STAND_POSE, duration=0.15)
        step2 = STAND_POSE.copy()
        step2[4] = 0.3; step2[5] = -0.7; step2[7] = 0.3; step2[8] = -0.7
        self.move_to(step2, duration=0.15)
        self.move_to(STAND_POSE, duration=0.15)
        self.move_to(np.array([0.0, 1.4, -2.5] * 4, dtype=float), duration=0.2)
        self.move_to(np.array([0.0, 0.1, -0.4] * 4, dtype=float), duration=0.13, kp=110, kd=2.5)
        pike = STAND_POSE.copy()
        pike[1] = 1.4; pike[2] = -2.6; pike[4] = 1.4; pike[5] = -2.6
        pike[7] = 0.4; pike[8] = -1.0; pike[10] = 0.4; pike[11] = -1.0
        self.move_to(pike, duration=0.25)
        land = STAND_POSE.copy()
        land[1] = 0.8; land[2] = -1.6; land[4] = 0.8; land[5] = -1.6
        land[7] = 1.1; land[8] = -2.0; land[10] = 1.1; land[11] = -2.0
        self.move_to(land, duration=0.3, kp=60, kd=4.0)
        self.move_to(STAND_POSE, duration=0.4)

    def backflip(self):
        print("[MOTION] BACKFLIP attempt!")
        self.move_to(np.array([0.0, 1.5, -2.6] * 4, dtype=float), duration=0.3)
        rear_push = STAND_POSE.copy()
        rear_push[7] = 0.1;  rear_push[8] = -0.3
        rear_push[10] = 0.1; rear_push[11] = -0.3
        rear_push[1] = 1.4;  rear_push[2] = -2.5
        rear_push[4] = 1.4;  rear_push[5] = -2.5
        self.move_to(rear_push, duration=0.12, kp=130, kd=2.5)
        self.move_to(np.array([0.0, 1.5, -2.65] * 4, dtype=float), duration=0.35)
        self.move_to(np.array([0.0, 0.7, -1.5] * 4, dtype=float), duration=0.15)
        self.move_to(np.array([0.0, 1.05, -2.0] * 4, dtype=float), duration=0.3, kp=70, kd=4.5)
        self.move_to(STAND_POSE, duration=0.7)

    def handstand(self):
        print("[MOTION] HANDSTAND!")
        step1 = STAND_POSE.copy()
        step1[1] = 0.3; step1[2] = -0.6; step1[10] = 0.3; step1[11] = -0.6
        self.move_to(step1, duration=0.15)
        self.move_to(STAND_POSE, duration=0.15)
        step2 = STAND_POSE.copy()
        step2[4] = 0.3; step2[5] = -0.6; step2[7] = 0.3; step2[8] = -0.6
        self.move_to(step2, duration=0.15)
        self.move_to(STAND_POSE, duration=0.15)
        lift1 = STAND_POSE.copy()
        lift1[7] = 0.2;  lift1[8] = -0.4
        lift1[10] = 0.2; lift1[11] = -0.4
        lift1[1] = 1.1;  lift1[2] = -2.0
        lift1[4] = 1.1;  lift1[5] = -2.0
        self.move_to(lift1, duration=0.4)
        press = STAND_POSE.copy()
        press[7] = -0.15; press[8] = 0.0
        press[10] = -0.15; press[11] = 0.0
        press[1] = 1.4;  press[2] = -2.5
        press[4] = 1.4;  press[5] = -2.5
        self.move_to(press, duration=0.5)
        self.sleep(0.6)
        lower = STAND_POSE.copy()
        lower[7] = 0.7;  lower[8] = -1.5
        lower[10] = 0.7; lower[11] = -1.5
        self.move_to(lower, duration=0.4)
        self.move_to(STAND_POSE, duration=0.5)

    def side_roll(self, direction='left'):
        print(f"[MOTION] Side roll {direction}!")
        if direction == 'left':
            side_a_hip = 0.4; side_b_hip = -0.4
        else:
            side_a_hip = -0.4; side_b_hip = 0.4
        compress = np.array([0.0, 1.3, -2.4] * 4, dtype=float)
        compress[3] = side_a_hip; compress[9] = side_a_hip
        compress[0] = side_b_hip; compress[6] = side_b_hip
        self.move_to(compress, duration=0.25)
        roll_start = np.array([0.0, 0.4, -1.0] * 4, dtype=float)
        roll_start[3] = -side_a_hip; roll_start[9] = -side_a_hip
        roll_start[0] = -side_b_hip; roll_start[6] = -side_b_hip
        self.move_to(roll_start, duration=0.20, kp=80, kd=2.5)
        self.move_to(np.array([0.0, 1.0, -2.0] * 4, dtype=float), duration=0.25)
        self.move_to(STAND_POSE, duration=0.5)

    def close(self):
        print("\n[done] closing viewer in 3s...")
        time.sleep(3)
        self.viewer.close()


# ── Demo sequences ─────────────────────────────────────────────────────────

def freestyle(go2):
    print("\n=== Go2 Freestyle Performance ===")
    print("\nACT 1: Wake Up");      go2.stretch(); go2.stand()
    print("\nACT 2: Greetings");    go2.bow(); go2.stand(); go2.wave_left(); go2.wave_right()
    print("\nACT 3: Dance Break");  go2.wiggle_butt(); go2.dance_shimmy(); go2.dance_twist(); go2.spin(); go2.stand()
    print("\nACT 4: Show Off");     go2.moonwalk(4); go2.trot(6); go2.jump()
    print("\nACT 5: Drama");        go2.play_dead(); go2.stand(); go2.sit(); go2.stand()
    print("\nACT 6: Grand Finale"); go2.dance_shimmy(); go2.wiggle_butt(); go2.bow()
    print("\n[OK] Performance complete!")


def dance(go2):
    print("\n=== Go2 Dance Routine ===")
    go2.stand()
    print("\nVerse 1");      go2.dance_shimmy()
    print("\nChorus");       go2.dance_twist(); go2.spin()
    print("\nVerse 2");      go2.wiggle_butt(); go2.wave_left(); go2.wave_right()
    print("\nBridge");       go2.moonwalk(5)
    print("\nFinal Chorus"); go2.dance_shimmy(); go2.dance_twist(); go2.wiggle_butt()
    print("\nFinale");       go2.spin(); go2.sit(); go2.bow(); go2.stand(); go2.bow()
    print("\n[OK] Dance complete!")


def tricks(go2):
    print("\n=== Go2 Tricks Show ===")
    go2.stand()
    print("\nTrick 1: JUMP");        go2.jump()
    print("\nTrick 2: PLAY DEAD");   go2.play_dead()
    print("\nTrick 3: MOONWALK");    go2.moonwalk(8)
    print("\nTrick 4: SPIN");        go2.spin()
    print("\nTrick 5: DOUBLE JUMP"); go2.jump(); go2.stand(); go2.jump()
    print("\nTrick 6: STRETCH");     go2.stretch()
    print("\nTrick 7: BUTT WIGGLE"); go2.wiggle_butt(); go2.bow()
    print("\n[OK] Tricks complete!")


def extreme(go2):
    print("\n=== Go2 Extreme Routine ===")
    go2.stand()
    print("\n*** 1: HIGH JUMP ***");     go2.high_jump()
    print("\n*** 2: GALLOP ***");        go2.gallop(num_strides=6)
    print("\n*** 3: VAULT ***");         go2.vault()
    print("\n*** 4: BACKFLIP ***");      go2.backflip()
    print("\n*** 5: HANDSTAND ***");     go2.handstand()
    print("\n*** 6: SIDE ROLL ***");     go2.side_roll('left'); go2.side_roll('right')
    print("\nFinale");                   go2.stand(); go2.bow()
    print("\n[OK] Extreme routine complete!")


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "freestyle"
    go2 = Go2Runner()
    time.sleep(1)
    try:
        if mode == "freestyle":  freestyle(go2)
        elif mode == "dance":    dance(go2)
        elif mode == "tricks":   tricks(go2)
        elif mode == "extreme":  extreme(go2)
        else:
            print(f"Unknown mode '{mode}'. Use: freestyle | dance | tricks | extreme")
    finally:
        go2.close()
