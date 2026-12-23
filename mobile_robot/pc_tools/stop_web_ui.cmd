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
rem Turn off web_ui on the Pi (also stops a running drive / photo mode, wheels get speed 0)
echo.
ssh pi@%PI% "tr -d '\r' | bash -s stop" < "%~dp0pi_web_ui.sh"
if errorlevel 1 (
  echo ===== Stop failed. The robot programs were not confirmed stopped. =====
  pause
  exit /b 1
)
rem When called from setup_button_start.cmd with "nopause", do not wait for a key
if /i not "%~1"=="nopause" pause
exit /b 0
