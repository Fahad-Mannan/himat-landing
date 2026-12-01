# Raspberry Pi 4 setup for the bench tools and the field app (no ROS)

Pi: Raspberry Pi OS 64-bit, Debian 13 trixie, libcamera v0.7.1 (checked 2026-11-27). Fahad runs every `sudo`
command himself; nothing here touches the Pixhawk.

Tools (plain Python):
- `field/tools/capture_calib.py`: ChArUco stills for calibration.
- `field/tools/bench_detect.py`: AprilTag rate, latency, decision margin and pixel size.

Shared code is in `field/himat_field/`.

## 1. System packages (sudo, once)
```
sudo apt update
sudo apt install -y python3-picamera2 python3-opencv python3-numpy python3-yaml python3-venv \
    v4l-utils git cmake build-essential python3-dev
```
- `python3-picamera2` is usually preinstalled on Pi OS.
- `python3-opencv` provides `cv2.aruco` (OpenCV >= 4.7: `CharucoDetector`).

Check:
```
python3 -c "import cv2, picamera2, numpy; print(cv2.__version__, numpy.__version__)"
```

## 2. AprilTag C library + its Python wrapper, same version as the sim (apriltag 3.4.5)
```
cd ~ && git clone https://github.com/AprilRobotics/apriltag.git && cd apriltag && git checkout v3.4.5
cmake -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_PYTHON_WRAPPER=ON -DBUILD_EXAMPLES=OFF
cmake --build build -j4
sudo cmake --install build && sudo ldconfig
```
Check:
```
python3 -c "import apriltag; d = apriltag.apriltag('tag36h11'); print('ok', apriltag.__file__)"
```

Not tested on trixie yet. trixie ships Python 3.13 and NumPy 2, and the v3.4.5 wrapper was written against the
older NumPy C API.
- If the wrapper fails to build or import: send me the error first.
- Fallback, inside the venv of step 3: `pip install pupil-apriltags`. It is a separate build of the same
  algorithm, and the bench tool records which backend ran.

## 3. venv with system site-packages (picamera2 only comes from apt)
```
python3 -m venv --system-site-packages ~/himat-venv
source ~/himat-venv/bin/activate
python3 -c "import picamera2, cv2, apriltag"
pip install pymavlink          # field app MAVLink link (pure Python)
```

## 4. Copy the code from the OMEN
Run on the OMEN; replace the user/host:
```
rsync -av --exclude __pycache__ ~/himat/field/ <user>@<pi-host>:~/himat/field/
```

## 5. Cameras
- Down B0445 (CSI): `rpicam-hello --list-cameras` lists imx296 1456x1088.
- Front B0495 (USB3): use the stable path `ls -l /dev/v4l/by-id/` (the /dev/videoN number changed from video0 to video1
  after a reboot on 2026-11-29); `v4l2-ctl -d /dev/v4l/by-id/<name>-video-index0 --list-formats-ext` lists YUYV,
  1920x1200 and 960x600. Tools and the app take `--device`/`--front-device auto` (the by-id node) or an explicit path.
- Use a blue USB3 port.

## 6. Calibration capture (board: results/calibration/charuco_8x6_30mm.pdf, printed at 100 %)
```
python3 ~/himat/field/tools/capture_calib.py --camera down  --n 30 --out ~/calib/down_1456x1088
python3 ~/himat/field/tools/capture_calib.py --camera front --n 30 --out ~/calib/front_960x600
```
- Hold the board still for about 1 s per pose.
- Cover the image corners and edges, and tilt the board 20-45 degrees in different directions.
- Vary the distance so the board fills about 20-80 % of the image.
- The tool prints corners per frame and the coverage map; aim for at least 25 stills and at least 90 % coverage.
- Copy `~/calib/` back to the OMEN under `~/himat/data/calib/`.

## 7. Bench detection
```
python3 ~/himat/field/tools/bench_detect.py --camera both --threads 2 --duration 60 --label "<condition>"
```
- Write the condition into `--label`: tag distances and angles, light, exposure.
- Output goes to `~/himat/data/bench/<time>_<label>/`; copy it back to the OMEN.

## 8. Field app
See field/FIELD_RUNBOOK.md (start commands for OBSERVE and COMMAND with --pilot-takeoff, abort, logs) and
field/FIELD_PARAMS.md (TELEM2 link, stream rates, flight modes; Fahad applies them). Tested against SITL + Gazebo
(results/field_app_sitl); not yet run on the Pi. Connecting it to the Pixhawk needs Fahad's approval in the session.
