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
rem Send the web control page (web_ui) to the Pi, then restart web_ui with the new files
rem  mobile_robot/web_ui -> ~/ros2_ws/web_ui   (not in src: no colcon build needed)
rem  Run this after "git pull" so the Pi gets the newest web_ui
rem  Only the program files are sent: the Pi's photos / run records / videos are NOT touched,
rem  and test files made on this laptop (python web_ui.py --fake) are NOT sent
rem  If a drive or photo mode is running, web_ui is NOT restarted (it would cut it off)
rem go to the repository root (this file is in mobile_robot\pc_tools)
cd /d "%~dp0..\.."
echo.
echo ===== sending web_ui =====
scp mobile_robot\web_ui\web_ui.py mobile_robot\web_ui\index.html mobile_robot\web_ui\README.md mobile_robot\traffic_sign_training\capture_all.launch.py docs\course_layout.json pi@%PI%:ros2_ws/web_ui/
if errorlevel 1 (
  echo ===== send failed - show the lines above to Claude =====
  pause
  exit /b 1
)
echo ===== restarting web_ui =====
ssh pi@%PI% "tr -d '\r' | bash -s restart" < "%~dp0pi_web_ui.sh"
echo.
echo ===== DONE: http://%PI%:5000 (F5 to reload the page) =====
pause
