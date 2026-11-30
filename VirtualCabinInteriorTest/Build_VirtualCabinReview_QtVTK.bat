@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
rem ============================================================
rem  인체공학 데이터 기반 차량 인테리어 구조 가상 시뮬레이션 검증 프로그램
rem  C++ / Qt6 Widgets / VTK 빌드 스크립트 (CMakePresets.json 사용)
rem  - Qt  : D:\dev\Qt\6.10.2\msvc2022_64   (수업 환경과 동일 경로)
rem  - VTK : D:\dev\VTK\vtk-install          (Qt 모듈 포함 빌드)
rem  경로가 다르면 아래 두 줄과 CMakePresets.json 의 CMAKE_PREFIX_PATH 를 함께 수정
rem ============================================================
set "QT_DIR=D:\dev\Qt\6.10.2\msvc2022_64"
set "VTK_DIR=D:\dev\VTK\vtk-install"

set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSWHERE%" (
  echo [오류] Visual Studio 2022 를 찾을 수 없습니다.
  pause & exit /b 1
)
for /f "usebackq tokens=*" %%i in (`"%VSWHERE%" -latest -products * -property installationPath`) do set "VSPATH=%%i"
call "%VSPATH%\VC\Auxiliary\Build\vcvars64.bat" >nul

echo [1/3] CMake 구성 (x64-release)
cmake --preset x64-release || (pause & exit /b 1)
echo [2/3] 빌드
cmake --build --preset build-release || (pause & exit /b 1)

echo [3/3] 실행 파일 옆에 Qt / VTK DLL 배치
set "OUT=out\build\x64-release"
"%QT_DIR%\bin\windeployqt.exe" --release --no-translations --no-system-d3d-compiler "%OUT%\VirtualCabinReview.exe"
copy /y "%VTK_DIR%\bin\*.dll" "%OUT%\" >nul
echo.
echo 빌드 완료: %OUT%\VirtualCabinReview.exe
echo Run_VirtualCabinReview_QtVTK.bat 로 실행하세요.
pause
