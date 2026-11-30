@echo off
setlocal
cd /d "%~dp0"
set "APP=%~dp0app\index.html"
set "URL=file:///%APP:\=/%#route=olympic"
set "PROFILE=%LOCALAPPDATA%\RobotaxiFSD\browser-profile"
set "EDGE=%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe"
if not exist "%EDGE%" set "EDGE=%ProgramFiles%\Microsoft\Edge\Application\msedge.exe"
if exist "%EDGE%" (
  start "" "%EDGE%" --app="%URL%" --start-fullscreen --user-data-dir="%PROFILE%" --no-first-run --no-default-browser-check --ignore-gpu-blocklist --autoplay-policy=no-user-gesture-required
  goto :eof
)
set "CHROME=%ProgramFiles%\Google\Chrome\Application\chrome.exe"
if exist "%CHROME%" (
  start "" "%CHROME%" --app="%URL%" --start-fullscreen --user-data-dir="%PROFILE%-chrome" --no-first-run --ignore-gpu-blocklist
  goto :eof
)
start "" "%APP%"
