# ArUco Single-Target Visual Servoing in CoppeliaSim

Image-based visual servoing (IBVS) controller for a differential-drive mobile robot in CoppeliaSim. The robot uses an onboard vision sensor (`/camera`) and OpenCV ArUco detection (`DICT_5X5_50`) to search for, align with, approach, and capture one target marker at a time.

## Project Files

- `aruco-simulator-student.py` — External Python controller communicating with CoppeliaSim via the ZMQ Remote API.
- `simulation-aruco.ttt` — CoppeliaSim scene containing the differential-drive robot (`/base`, `/moteur_gauche`, `/moteur_droit`, `/camera`) and ArUco-tagged target cubes.
- `.gitignore` — Excludes Python cache files, virtual environments, simulator backup files (`*.ttt~`), and local capture snapshots.

## Prerequisites

- **CoppeliaSim Edu** (v4.9 or compatible)
- **Python 3.8+**
- Required Python libraries:
  ```bash
  pip install numpy opencv-python coppeliasim-zmqremoteapi-client

## How to Run
Open simulation-aruco.ttt in CoppeliaSim.
Open aruco-simulator-student.py and set your target sequence and stopping threshold:
TARGET_LIST = [1, 2, 3]  # Marker IDs to pursue sequentially
Smax = 10000             # Apparent marker area (pixels^2) at capture distance
Run the Python controller from a terminal while CoppeliaSim is open:python aruco-simulator-test_file.py

Interactive Controls
While the OpenCV camera window is focused:
1–9: Lock onto and track a specific ArUco marker ID immediately.
n: Skip the active target and advance to the next ID in TARGET_LIST.
q: Stop the robot and exit the controller.
