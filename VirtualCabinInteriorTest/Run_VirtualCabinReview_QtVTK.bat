@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
set "EXE=%~dp0out\build\x64-release\VirtualCabinReview.exe"
if not exist "%EXE%" (
  echo 실행 파일이 없습니다. 먼저 Build_VirtualCabinReview_QtVTK.bat 를 실행하세요.
  pause & exit /b 1
)
rem DLL 을 못 찾는 경우를 대비해 Qt / VTK bin 경로도 추가
set "PATH=%~dp0out\build\x64-release;D:\dev\VTK\vtk-install\bin;D:\dev\Qt\6.10.2\msvc2022_64\bin;%PATH%"
start "" "%EXE%"
