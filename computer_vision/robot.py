
import cv2
import numpy as np
import serial
import serial.tools.list_ports
import time
import os
import argparse
import math
from enum import IntEnum

# CONFIG 
# ═════════════════════════════════════════════════════════════════════════════

REAL_DIAMETER = 4.0             # ping pong ball diameter (cm)
FOCAL_LENGTH = 725              # camera focal length (pixels) — calibrate this
SERIAL_PORT = "COM3"            # Arduino port (Windows)
BAUD = 9600

SHOOT_DIST_CM = 14.5            # when ball distance ≤ this → auto-shoot:
US_WALL_CM = 12.0               # if US reading below this → auto-stop (wall ahead)

# Robot leg lengths for FK/IK (cm) — measure your robot's actual segments
THIGH_LENGTH = 7.0              # L1: hip → knee
SHIN_LENGTH = 7.0               # L2: knee → foot

# Reachable workspace limits (for FK validation at runtime)
MAX_REACH = THIGH_LENGTH + SHIN_LENGTH          # 14.0 cm
MIN_REACH = abs(THIGH_LENGTH - SHIN_LENGTH)     # 0.0 cm (when bent double)


# STATE MACHINE  
# ═════════════════════════════════════════════════════════════════════════════

class State(IntEnum):
    SAFE      = 0   # waiting for arm key
    STANDING  = 1   # idle, armed
    WALKING   = 2   # gait active
    AIMING    = 3   # IK computing, servos moving
    KICKING   = 4   # shot sequence running
    WALL      = 5   # obstacle detected, stopped
    EMERGENCY = 6   # X key pressed

STATE_LABEL   = ["SAFE", "STANDING", "WALKING", "AIMING", "KICKING", "WALL", "EMERGENCY"]
STATE_COLOR   = [(200,200,200), (0,255,0), (0,255,255), (255,0,255), (0,0,255), (0,0,255), (0,0,255)]



# 2-DOF PLANAR LEG KINEMATICS
# ═════════════════════════════════════════════════════════════════════════════
# FK:  given joint angles → foot position (x, y)
# IK:  given foot target (x, y) → joint angles using law of cosines
#
# Coordinate convention: x = forward, y = downward (positive = below hip)
# Standing pose: θ1=90° (thigh down), θ2=0° (knee straight)
#   → foot at (0, L1+L2)

def fk(theta1_deg, theta2_deg, L1=THIGH_LENGTH, L2=SHIN_LENGTH):
    # Forward kinematics: joint angles (deg) → foot position (x, y) in cm
    #   x = L1·cos(θ1) + L2·cos(θ1+θ2)
    #   y = L1·sin(θ1) + L2·sin(θ1+θ2)
    t1 = math.radians(theta1_deg)
    t2 = math.radians(theta2_deg)
    x = L1 * math.cos(t1) + L2 * math.cos(t1 + t2)
    y = L1 * math.sin(t1) + L2 * math.sin(t1 + t2)
    return x, y

def ik(x, y, L1=THIGH_LENGTH, L2=SHIN_LENGTH):
    # Inverse kinematics: foot target (x, y) in cm → joint angles (deg)
    # Uses law of cosines for the 2-DOF planar leg.
    d2 = x * x + y * y
    d = math.sqrt(d2)
    cos_t2 = (d2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    cos_t2 = max(-1.0, min(1.0, cos_t2))   # clamp to [-1, 1] for acos
    t2 = math.acos(cos_t2)                  # knee angle
    t1 = math.atan2(y, x) - math.atan2(L2 * math.sin(t2), L1 + L2 * math.cos(t2))
    return math.degrees(t1), math.degrees(t2)


# BALL TRACKER
# ═════════════════════════════════════════════════════════════════════════════

class BallTracker:
    def __init__(self):
        self.x = None
        self.y = None
        self.r = None
        self.distance = None

    def update(self, x, y, r):
        self.x = x
        self.y = y
        self.r = r
        pixel_diameter = r * 2
        if pixel_diameter > 0:
            self.distance = (REAL_DIAMETER * FOCAL_LENGTH) / pixel_diameter
        else:
            self.distance = None

    def has_ball(self):
        return self.r is not None

    def release(self):
        self.x = None
        self.y = None
        self.r = None
        self.distance = None


# ROBOT CONTROLLER  (SERIAL)
# ═════════════════════════════════════════════════════════════════════════════

class RobotController:
    def __init__(self, port, baud):
        self.port = port
        self.baud = baud
        self.ser = None

        available = [p.device for p in serial.tools.list_ports.comports()]
        if port not in available:
            print(f"Port {port} not found")
            print(f"Available ports: {available if available else 'none'}")
            print("Robot disabled — run without Arduino")
            return

        try:
            self.ser = serial.Serial(port, baud, timeout=1)
            start = time.time()
            while time.time() - start < 30:
                line = self.ser.readline().decode(errors="ignore").strip()
                if "READY" in line:
                    print(f"Connected to Arduino on {port}  ({time.time()-start:.0f}s)")
                    break
            else:
                print(f"Connected to Arduino on {port} (no READY, continuing)")
        except serial.SerialException as e:
            print(f"Could not open {port}: {e}")
            print("Robot disabled — run without Arduino")

    def read_distance(self):
        if self.ser is None:
            return None
        try:
            while self.ser.in_waiting:
                line = self.ser.readline().decode(errors="ignore").strip()
                if line.startswith("US:"):
                    val = float(line[3:])
                    return val if val > 0 else None
        except (serial.SerialException, ValueError):
            pass
        return None

    def _send(self, cmd):
        if self.ser is None:
            return
        try:
            self.ser.write(f"{cmd}\n".encode())
        except serial.SerialException:
            print("Serial disconnected")

    def walk(self):
        self._send("WALK")

    def stop(self):
        self._send("STOP")

    def shoot(self):
        self._send("SHOT")

    def set_servo(self, name, ang):
        self._send(f"{name}{ang}")

    def send_ik(self, x, y):
        self._send(f"IK{x},{y}")

    def close(self):
        self.stop()
        if self.ser is not None:
            try:
                self.ser.close()
            except serial.SerialException:
                pass
            print("Serial closed")


# TEXT RENDERER
# ═════════════════════════════════════════════════════════════════════════════

def draw_text_bg(img, text, pos, scale=0.5, color=(255, 255, 255), thickness=1, bg_color=(0, 0, 0)):
    (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)
    x, y = pos
    cv2.rectangle(img, (x - 2, y - th - 2), (x + tw + 2, y + 4), bg_color, -1)
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, thickness)


# MAIN
# ═════════════════════════════════════════════════════════════════════════════

def main():
    # -------------------------------------------------------------------
    # 1. INITIALIZATION
    # -------------------------------------------------------------------

    parser = argparse.ArgumentParser(description="Robot Soccer - Autonomous ball seeking + kick")
    parser.add_argument("--camera", type=int, default=0,
                        help="Camera device index (0=built-in, 1=USB webcam)")
    args = parser.parse_args()

    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        print("Error: Could not open camera")
        return

    tracker = BallTracker()
    controller = RobotController(SERIAL_PORT, BAUD)

    # --- FK/IK Validation (project Chapter 5: FK accuracy) ---
    print("")
    print("--- 2-DOF Planar Leg Kinematics ---")
    print(f"  L1 (thigh) = {THIGH_LENGTH} cm, L2 (shin) = {SHIN_LENGTH} cm")
    print(f"  Reachable: {MIN_REACH:.1f} cm ≤ d ≤ {MAX_REACH:.1f} cm")
    print("")
    print("  FK / IK round-trip validation (FK→IK→FK error):")
    total_err = 0.0
    count = 0
    for a1, a2 in [(90, 0), (90, 30), (60, 0), (60, 30), (45, 45)]:
        fx, fy = fk(a1, a2)
        i1, i2 = ik(fx, fy)
        fx2, fy2 = fk(i1, i2)
        err = math.hypot(fx - fx2, fy - fy2)
        total_err += err
        count += 1
        print(f"    FK({a1:3g}°, {a2:3g}°) → ({fx:6.2f}, {fy:6.2f}) cm  "
              f"IK→({i1:6.1f}°, {i2:6.1f}°)  "
              f"FK→({fx2:6.2f}, {fy2:6.2f})  round-trip err={err:.6f} cm")
    print(f"  Mean round-trip error: {total_err/count:.8f} cm  (should be ~0)")
    print("")
    print("  Workspace reachability check (IK validation at runtime):")
    for test_x, test_y in [(5, 10), (10, 5), (14, 0), (2, 14), (0, 14), (15, 5)]:
        d = math.hypot(test_x, test_y)
        if MIN_REACH <= d <= MAX_REACH:
            t1, t2 = ik(test_x, test_y)
            fx, fy = fk(t1, t2)
            print(f"    target ({test_x:5.1f}, {test_y:5.1f})  d={d:5.1f}  →  "
                  f"IK({t1:6.1f}°, {t2:6.1f}°)  →  FK({fx:5.1f}, {fy:5.1f})  REACHABLE")
        else:
            print(f"    target ({test_x:5.1f}, {test_y:5.1f})  d={d:5.1f}  →  OUT OF REACH")
    print("-------------------------------")
    print("")

    # --- State machine ---
    state = State.SAFE
    auto_shoot_cooldown = 0.0
    last_ik_angles = None

    # --- FPS / latency counter ---
    fps_timer = time.time()
    fps_frames = 0
    fps_display = 0
    vision_latency = 0.0

    print("=== ROBOT SOCCER ===")
    print("Enter = Arm  |  W = Walk  |  Space = Stop  |  S = Shoot  |  X = Emergency  |  Q = Quit")
    print("Camera looking DOWN. US looking FORWARD.")

    # -------------------------------------------------------------------
    # 2. MAIN LOOP
    # -------------------------------------------------------------------

    while True:
        loop_start = time.time()

        # --- Grab frame ---
        ret, frame = cap.read()
        if not ret:
            controller.stop()
            break

        t = time.time()
        H, W = frame.shape[:2]

        # --- FPS measurement (Chapter 5: vision latency) ---
        fps_frames += 1
        if t - fps_timer >= 1.0:
            fps_display = fps_frames
            fps_timer = t
            fps_frames = 0

        # --- Ball detection ---
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (9, 9), 0)
        display = frame.copy()

        circles = cv2.HoughCircles(blurred, cv2.HOUGH_GRADIENT, dp=1.2,
                                   minDist=100, param1=60, param2=35,
                                   minRadius=8, maxRadius=250)

        ball_visible = False
        if circles is not None:
            best = np.round(circles[0][0]).astype("int")
            x, y, r = best
            tracker.update(x, y, r)
            ball_visible = True
            vision_latency = (time.time() - t) * 1000  # ms to detect

        # --- Read ultrasonic ---
        us_distance = controller.read_distance()

        # --- SAFETY: US wall detection ---
        wall_warning = False
        if us_distance is not None and us_distance < US_WALL_CM:
            wall_warning = True
            controller.stop()
            state = State.WALL

        # --- Auto-shoot ---
        # FK validation: check target is within reachable workspace
        if (ball_visible and tracker.distance is not None
                and tracker.distance <= SHOOT_DIST_CM
                and t - auto_shoot_cooldown > 3.0
                and state not in (State.SAFE, State.EMERGENCY, State.WALL)):

            controller.stop()

            if tracker.distance is not None and tracker.distance > 0:
                # Convert ball distance to IK target in robot frame
                ik_x = tracker.distance * 0.6
                ik_y = (THIGH_LENGTH + SHIN_LENGTH) * 0.85
                ik_x = max(2.0, min(ik_x, MAX_REACH * 0.95))

                # FK validation: check target is reachable before sending
                target_dist = math.hypot(ik_x, ik_y)
                if MIN_REACH <= target_dist <= MAX_REACH:
                    t1, t2 = ik(ik_x, ik_y)
                    last_ik_angles = (t1, t2)

                    # Validate: re-run FK on IK result, check error
                    fx, fy = fk(t1, t2)
                    ik_err = math.hypot(fx - ik_x, fy - ik_y)

                    if ik_err < 1.0:  # sub-cm error is acceptable
                        controller.send_ik(ik_x, ik_y)
                        state = State.AIMING
                        time.sleep(1.0)  # wait for smooth ramp to finish

                        controller.shoot()
                        auto_shoot_cooldown = t
                        state = State.KICKING
                    else:
                        print(f"IK validation failed: error={ik_err:.3f} cm — target too far")

        # --- KEYBOARD ---
        key = cv2.waitKey(1) & 0xFF
        if key != 0xFF:
            if key == ord('q'):
                break
            elif key == ord('x'):
                controller.stop()
                state = State.EMERGENCY
            elif key == 13:     # Enter
                state = State.STANDING
            elif state == State.EMERGENCY:
                continue
            elif state == State.SAFE:
                continue
            elif key == ord('w'):
                controller.walk()
                state = State.WALKING
            elif key == ord(' '):
                controller.stop()
                state = State.STANDING
            elif key == ord('s'):
                controller.shoot()
                state = State.KICKING

        # --- 4. HEADS-UP DISPLAY ---

        # Ball circle + pixel coords
        if tracker.has_ball():
            cv2.circle(display, (tracker.x, tracker.y), tracker.r, (0, 255, 255), 2)
            ball_info = f"Ball ({tracker.x},{tracker.y})  r={tracker.r}px"
            if tracker.distance:
                ball_info += f"  d={tracker.distance:.0f}cm"
            draw_text_bg(display, ball_info, (tracker.x - 30, tracker.y - tracker.r - 10),
                         0.45, (0, 255, 255), 1)

        # State + US + FPS
        us_text = f"US: {us_distance:.1f}cm" if us_distance is not None else "US: ---"
        status = f"{STATE_LABEL[state]}  |  {us_text}  |  FPS={fps_display}  |  det={vision_latency:.0f}ms"
        if wall_warning:
            status = f"WALL! {us_text}  |  FPS={fps_display}"
        draw_text_bg(display, status, (10, 25), 0.5, STATE_COLOR[state], 1)

        # Center action
        action_label = f">>>  {STATE_LABEL[state]}  <<<"
        (tw, th), _ = cv2.getTextSize(action_label, cv2.FONT_HERSHEY_SIMPLEX, 0.8, 2)
        action_x = (W - tw) // 2
        draw_text_bg(display, action_label, (action_x, 60), 0.8, STATE_COLOR[state], 2)

        # IK + FK display
        if last_ik_angles is not None:
            t1d, t2d = last_ik_angles
            ik_line = f"IK: theta1={t1d:.1f} deg  theta2={t2d:.1f} deg"
            draw_text_bg(display, ik_line, (W - 280, 25), 0.45, (255, 0, 255), 1)
            fx, fy = fk(t1d, t2d)
            fk_line = f"FK: foot=({fx:.1f}, {fy:.1f}) cm"
            draw_text_bg(display, fk_line, (W - 280, 45), 0.4, (200, 200, 200), 1)

        # Bottom legend
        if state == State.EMERGENCY:
            legend = "[Enter=Re-arm] [Q=Quit]"
        elif state == State.SAFE:
            legend = "[Enter=Arm Controls] [Q=Quit]"
        else:
            legend = "[W=Walk] [Space=Stop] [S=Shoot] [X=EMRG] [Q=Quit]"
        draw_text_bg(display, legend, (10, H - 10), 0.45, (200, 200, 200), 1)

        # Shoot threshold
        thresh = f"SHOOT when d <= {SHOOT_DIST_CM}cm  (now: {tracker.distance:.0f}cm)" if tracker.distance else f"SHOOT when d <= {SHOOT_DIST_CM}cm"
        draw_text_bg(display, thresh, (10, 50), 0.4, (100, 200, 100), 1)

        # --- 5. RENDER ---
        cv2.imshow("Robot Soccer", display)

    # -------------------------------------------------------------------
    # 3. CLEANUP
    # -------------------------------------------------------------------
    controller.stop()
    controller.close()
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
