@echo off
chcp 65001 >nul
for /f "usebackq eol=# tokens=1" %%a in ("%~dp0pi_address.txt") do set PI=%%a
cd /d "%~dp0..\.."
echo This stops current programs, backs up, uploads, builds and installs board-button waiting.
echo No robot terminal commands are needed. Enter passwords here when asked.
echo [1/8] Stopping the board-button service (can take up to 1 minute, please wait)...
ssh -t pi@%PI% "if systemctl cat robot-button-start.service >/dev/null 2>&1; then sudo systemctl stop robot-button-start.service; fi"
if errorlevel 1 goto failed
echo [2/8] Stopping web UI...
call "%~dp0stop_web_ui.cmd" nopause
if errorlevel 1 goto failed
echo [3/8] Backing up the current self_driving on the Pi...
ssh -n pi@%PI% "mkdir -p ~/ros2_ws_backup ~/ros2_ws/web_ui; if test -d ~/ros2_ws/src/self_driving; then cp -rL ~/ros2_ws/src/self_driving ~/ros2_ws_backup/self_driving_$(date +%%Y%%m%%d_%%H%%M%%S); fi"
if errorlevel 1 goto failed
echo [4/8] Sending self_driving...
scp -r mobile_robot\self_driving pi@%PI%:ros2_ws/src/
if errorlevel 1 goto failed
echo [5/8] Sending web UI...
scp mobile_robot\web_ui\web_ui.py mobile_robot\web_ui\index.html mobile_robot\web_ui\README.md mobile_robot\traffic_sign_training\capture_all.launch.py docs\course_layout.json pi@%PI%:ros2_ws/web_ui/
if errorlevel 1 goto failed
echo [6/8] Sending lights...
ssh -n pi@%PI% "mkdir -p ~/ros2_ws/car_lights"
if errorlevel 1 goto failed
scp -r common\car_lights\lights common\car_lights\COLCON_IGNORE pi@%PI%:ros2_ws/car_lights/
if errorlevel 1 goto failed
echo [7/8] Sending service files...
ssh -n pi@%PI% "mkdir -p ~/robot_button_setup"
if errorlevel 1 goto failed
scp scripts\setup_button_autostart.sh config\systemd\robot-button-start.service config\systemd\car-lights-led-server.service pi@%PI%:robot_button_setup/
if errorlevel 1 goto failed
echo [8/8] Building on the Pi and installing (1-2 minutes, enter the sudo password if asked)...
ssh -t pi@%PI% "sed -i 's/\r$//' ~/robot_button_setup/setup_button_autostart.sh ~/robot_button_setup/robot-button-start.service ~/robot_button_setup/car-lights-led-server.service && bash ~/robot_button_setup/setup_button_autostart.sh install"
if errorlevel 1 goto failed
echo DONE: press board Button1 to start camera and traffic-light checking.
start "" "http://%PI%:5000"
pause
exit /b 0
:failed
echo Setup failed. Read the message above. Nothing was driven by this PC tool.
pause
exit /b 1
