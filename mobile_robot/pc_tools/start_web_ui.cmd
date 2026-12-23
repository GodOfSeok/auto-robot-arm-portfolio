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
rem One click: make sure web_ui is running on the Pi, then open it in the browser
rem  - already running (someone else started it)  -> just opens the page, nothing is restarted
rem  - not running -> stops the auto-start apps (camera/wheels) and starts web_ui in the background
rem  web_ui keeps running after this window closes. To turn it off: stop_web_ui.cmd
rem  Before the first use: send_web_ui.cmd (copies web_ui to the Pi)
echo.
ssh pi@%PI% "tr -d '\r' | bash -s start" < "%~dp0pi_web_ui.sh"
if errorlevel 1 (
  echo ===== web_ui did not start - show the lines above to Claude =====
  pause
  exit /b 1
)
start "" "http://%PI%:5000"
echo ===== Opened http://%PI%:5000 (this window closes in 5 s) =====
timeout /t 5 >nul
