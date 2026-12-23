@echo off
chcp 65001 >nul
rem read the Pi address from pi_address.txt (change it there if the Pi gets a new address)
for /f "usebackq eol=# tokens=1" %%a in ("%~dp0pi_address.txt") do set PI=%%a
echo ===== Pi address: %PI% =====
rem check that the Pi answers before doing anything (5 s)
ssh -o ConnectTimeout=5 -o BatchMode=no pi@%PI% "true"
if errorlevel 1 (
  echo.
  echo ===== Cannot reach the Pi at %PI% =====
  echo  - Same Wi-Fi as the robot?
  echo  - Pi address changed? On the Pi run: hostname -I  then fix pi_address.txt
  pause
  exit /b 1
)
rem Send the self_driving package to the Pi  ->  ~/ros2_ws/src/self_driving, then build it
rem Model too (optional): drag a best.pt file and drop it ON this .cmd file
rem    -> it is copied to ~/ros2_ws/src/yolov5_ros2/config/traffic_sign_custom.pt  (no build needed for the model)
rem  The old package on the Pi is kept as ~/ros2_ws_backup/self_driving_<time> first
rem go to the repository root (this file is in mobile_robot\pc_tools)
cd /d "%~dp0..\.."
if "%~1"=="" goto package
echo.
echo ===== [model] %~1 =====
ssh pi@%PI% "mkdir -p ~/ros2_ws_backup && cp -f ~/ros2_ws/src/yolov5_ros2/config/traffic_sign_custom.pt ~/ros2_ws_backup/traffic_sign_custom_$(date +%%m%%d_%%H%%M).pt 2>/dev/null; true"
scp "%~1" pi@%PI%:ros2_ws/src/yolov5_ros2/config/traffic_sign_custom.pt
:package
echo.
echo ===== [self_driving package] backup on the Pi, then send =====
ssh pi@%PI% "mkdir -p ~/ros2_ws_backup && cp -r ~/ros2_ws/src/self_driving ~/ros2_ws_backup/self_driving_$(date +%%m%%d_%%H%%M)"
scp -r mobile_robot\self_driving pi@%PI%:ros2_ws/src/
if errorlevel 1 (
  echo ===== send failed - show the lines above to Claude =====
  pause
  exit /b 1
)
echo.
echo ===== [yolov5_ros2] our yolo_detect.py (faster: size 416, newest frame) =====
rem LED files are shared by the host and container. This does not enable board RGB.
ssh pi@%PI% "mkdir -p ~/ros2_ws/car_lights"
if errorlevel 1 exit /b 1
scp -r common\car_lights\lights common\car_lights\COLCON_IGNORE pi@%PI%:ros2_ws/car_lights/
if errorlevel 1 exit /b 1
rem keep the instructor's original once: ~/ros2_ws_backup/yolo_detect_orig.py (cp -n = never overwrite)
ssh pi@%PI% "mkdir -p ~/ros2_ws_backup && cp -n ~/ros2_ws/src/yolov5_ros2/yolov5_ros2/yolo_detect.py ~/ros2_ws_backup/yolo_detect_orig.py"
scp mobile_robot\yolov5_ros2_patch\yolo_detect.py pi@%PI%:ros2_ws/src/yolov5_ros2/yolov5_ros2/yolo_detect.py
echo.
echo ===== building self_driving in the container =====
ssh pi@%PI% "tr -d '\r' | bash -s build" < "%~dp0pi_web_ui.sh"
echo.
echo ===== DONE: next drive (web_ui Run button) uses the new code =====
pause
