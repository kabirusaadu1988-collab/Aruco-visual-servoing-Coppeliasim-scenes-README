import time
import cv2
import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# --- Target & Control Configuration ---
TARGET_LIST = [1, 2, 3]   # Sequence of target IDs to track one at a time
LOOP_TARGETS = True       # Set False to stop after completing TARGET_LIST once
Smax = 10000              # Apparent pixel area threshold to capture a target

Kv = 4.0                  # Linear approach gain (rad/s)
Kw = 2.5                  # Angular centering gain (rad/s)
V_MAX = 5.0               # Max forward wheel speed (rad/s)
V_SEARCH = 1.2            # In-place search rotation speed (rad/s)
STEER_SIGN = -1.0         # Flip between -1.0 and +1.0 if robot steers away from target

HOLD_DURATION = 2.0       # Seconds to pause at target upon capture
BACKUP_DURATION = 1.0     # Seconds to reverse before searching for the next target

# --- Connect to CoppeliaSim ---
client = RemoteAPIClient()
sim = client.require('sim')

camera_handle = sim.getObject('/camera')
left_motor = sim.getObject('/moteur_gauche')
right_motor = sim.getObject('/moteur_droit')


def setRobotVelocities(v_left: float, v_right: float) -> None:
    sim.setJointTargetVelocity(left_motor, float(v_left))
    sim.setJointTargetVelocity(right_motor, float(v_right))


# --- ArUco Detector Setup (DICT_5X5_50) ---
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_50)
aruco_params = cv2.aruco.DetectorParameters()
detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)

if sim.getSimulationState() == sim.simulation_stopped:
    sim.startSimulation()

target_idx = 0
current_target = TARGET_LIST[target_idx]
search_dir = 1.0
state = "SEARCH"          # States: SEARCH, APPROACH, HOLD, BACKUP, DONE
state_timer = 0.0

try:
    while sim.getSimulationState() != sim.simulation_stopped:
        # 1. Acquire frame from /camera
        raw_img, res = sim.getVisionSensorImg(camera_handle)
        if not raw_img:
            continue

        w, h = res[0], res[1]
        frame = np.frombuffer(raw_img, dtype=np.uint8).reshape(h, w, 3)
        frame = cv2.flip(frame, 0)
        frame_bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)

        # 2. Detect all markers, then isolate ONLY current_target
        corners, ids, _ = detector.detectMarkers(gray)
        target_pts = None

        if ids is not None:
            ids_flat = ids.flatten()
            for i, marker_id in enumerate(ids_flat):
                pts = corners[i][0].astype(int)
                if marker_id == current_target:
                    target_pts = corners[i][0]
                    cv2.polylines(frame_bgr, [pts], True, (0, 255, 0), 2)
                else:
                    # Draw non-active markers in gray to show they are ignored
                    cv2.polylines(frame_bgr, [pts], True, (160, 160, 160), 1)
                    cv2.putText(frame_bgr, f"ID {marker_id} (IGNORED)",
                                tuple(pts[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (160, 160, 160), 1)

        # 3. Single-Target State Machine
        if state == "DONE":
            setRobotVelocities(0.0, 0.0)
            status = "ALL TARGETS CAPTURED"

        elif state == "HOLD":
            setRobotVelocities(0.0, 0.0)
            remaining = max(0.0, HOLD_DURATION - (time.time() - state_timer))
            status = f"CAPTURED ID {current_target} | Holding ({remaining:.1f}s)"
            if time.time() - state_timer >= HOLD_DURATION:
                state = "BACKUP"
                state_timer = time.time()

        elif state == "BACKUP":
            # Reverse slightly so turning does not bump the captured cube
            setRobotVelocities(-2.0, -2.0)
            status = f"CLEARING ID {current_target}..."
            if time.time() - state_timer >= BACKUP_DURATION:
                target_idx += 1
                if target_idx >= len(TARGET_LIST):
                    if LOOP_TARGETS:
                        target_idx = 0
                        current_target = TARGET_LIST[target_idx]
                        state = "SEARCH"
                    else:
                        state = "DONE"
                else:
                    current_target = TARGET_LIST[target_idx]
                    state = "SEARCH"

        elif target_pts is not None:
            # Active target is visible -> APPROACH
            state = "APPROACH"
            xc = float(np.mean(target_pts[:, 0]))
            yc = float(np.mean(target_pts[:, 1]))
            area = float(cv2.contourArea(target_pts))

            ex = (xc - (w / 2.0)) / (w / 2.0)
            search_dir = 1.0 if ex >= 0 else -1.0

            if area >= Smax:
                setRobotVelocities(0.0, 0.0)
                cv2.imwrite(f"captured_target_{current_target}.png", frame_bgr)
                print(f"[CAPTURED] Target ID {current_target} (Area={area:.0f})")
                state = "HOLD"
                state_timer = time.time()
                status = f"CAPTURED ID {current_target}!"
            else:
                es = (Smax - area) / Smax
                alignment_factor = max(0.0, 1.0 - abs(ex))
                v_lin = float(np.clip(Kv * es * alignment_factor, 0.0, V_MAX))
                dv = STEER_SIGN * Kw * ex

                setRobotVelocities(v_lin + dv, v_lin - dv)
                status = f"TRACKING ID {current_target} | S={area:.0f}/{Smax} | ex={ex:+.2f}"

            cv2.circle(frame_bgr, (int(xc), int(yc)), 5, (0, 255, 0), -1)

        else:
            # Active target not in view -> SEARCH
            state = "SEARCH"
            setRobotVelocities(STEER_SIGN * search_dir * V_SEARCH,
                               -STEER_SIGN * search_dir * V_SEARCH)
            status = f"SEARCHING FOR ID {current_target}..."

        # HUD overlay
        cv2.putText(frame_bgr, status, (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
        cv2.putText(frame_bgr, f"Queue: {TARGET_LIST} | Active: {current_target} (Keys 1-9, n=next, q=quit)",
                    (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)

        cv2.imshow("Single-Target ArUco Visual Servoing", frame_bgr)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('n'):
            target_idx = (target_idx + 1) % len(TARGET_LIST)
            current_target = TARGET_LIST[target_idx]
            state = "SEARCH"
            print(f"[SWITCH] Now tracking Target ID {current_target}")
        elif ord('1') <= key <= ord('9'):
            current_target = int(chr(key))
            state = "SEARCH"
            print(f"[MANUAL] Locked onto Target ID {current_target}")

finally:
    setRobotVelocities(0.0, 0.0)
    cv2.destroyAllWindows()
