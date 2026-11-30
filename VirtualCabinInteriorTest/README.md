# Virtual Cabin Review - C++ · Qt6 Widgets · VTK 버전

인체공학 데이터 기반 차량 인테리어 구조 가상 시뮬레이션 검증 프로그램을 수업 실습 환경(`vtk/drive-vehicle`과 같은 C++17 · Qt6 · VTK · CMake 구성)으로 다시 구현한 버전입니다.
같은 폴더의 기존 WebGL 버전(`Run_VirtualCabinReview.bat`, `app/`)은 그대로 두었습니다.

## 1. 빌드 · 실행

| 순서 | 내용 |
|---|---|
| 준비 | Visual Studio 2022 (C++ 데스크톱 개발, CMake 도구), Qt 6.10.2 msvc2022_64, VTK (Qt 모듈 포함, `configure-vtk.bat` 방식) |
| 빌드 | `Build_VirtualCabinReview_QtVTK.bat` 실행 → `out\build\x64-release\VirtualCabinReview.exe` 생성, Qt · VTK DLL 자동 복사 |
| 실행 | `Run_VirtualCabinReview_QtVTK.bat` 실행 |

- Qt / VTK 경로가 `D:\dev\...` 와 다르면 `CMakePresets.json`의 `CMAKE_PREFIX_PATH`, `PATH`와 빌드 배치 파일 상단 경로를 함께 수정
- VTK를 Debug로만 설치했다면 `x64-relwithdebinfo` 대신 Debug 구성으로 맞춰야 함 (MSVC는 Debug/Release 라이브러리 혼용 불가)
- Visual Studio에서 폴더 열기 → `CMakePresets.json` 의 `x64-release` 선택 후 빌드해도 동일

## 2. 소스 구성

| 파일 | 역할 |
|---|---|
| `src/main.cpp` | 앱 시작, 기본 OpenGL 포맷 설정, 스타일시트 적용 |
| `src/MainWindow.*` | 상단 메뉴 · 우측 패널(인체공학 / 시야 / 디자인 / 조립) Qt Widgets UI |
| `src/CabinView.*` | `QVTKOpenGLNativeWidget` 기반 3D 뷰, 궤도 카메라 · 부품 드래그 마우스 조작, 치수 라벨 · 토스트 오버레이 |
| `src/CabinScene.h`, `src/Scene.cpp` | 렌더러 3층(메인 / 보조 표시 / 탑승자 PiP), 조명, 스튜디오 환경맵(IBL), 섀도맵 + ACES 톤 매핑 패스, 클리핑 |
| `src/Sedan.cpp` | 중형 세단 차체(초타원 단면 로프트), 그린하우스 유리 분류, 실내 · 시트 · 조립 부품 생성 |
| `src/Avatar.cpp` | GLB(glTF) 직접 파싱, 뼈대 계층 · 역바인드 행렬, CPU 선형 블렌드 스키닝, 일상복 정점 색, 마네킹형 머리 |
| `src/Ergo.cpp` | 착석 자세(2관절 IK, 쿼터니언 뼈 정렬), 상체 숙임 확장 도달, 머리 · 무릎 여유 레이캐스트, 관절 판정, 충돌 더미 |
| `src/Vision.cpp` | 눈 위치 6방향 오프스크린 렌더 → 등장방형 360°×180° 지도 → 시야 확보율 · A필러 사각 산출 |
| `src/Assembly.cpp` | 분해도, 부품 드래그(카메라 수직 평면), 경계 상자 16개 모서리 레이 간섭 검사, 조립 경로 스윕 |
| `src/Geom.*`, `src/Math3.h` | 기본 도형 메시 생성기, 벡터 · 쿼터니언 · 행렬 |
| `res/` | 인체 모델 GLB 2종(lo-th/phy avatar, MIT), 스타일시트 → Qt 리소스로 실행 파일에 내장 |

## 3. WebGL(Three.js) 버전과의 대응

| 기능 | Three.js 버전 | 이번 C++ · VTK 버전 |
|---|---|---|
| 렌더링 | WebGLRenderer, PBR, PMREM 환경맵, 섀도맵, ACES | vtkRenderer PBR, 이미지 기반 조명(IBL), vtkShadowMapPass, vtkToneMappingPass(ACES) |
| 계층 변환 | Object3D 부모-자식 | 자체 장면 그래프(SNode) → 액터 UserMatrix |
| 인체 스키닝 | SkinnedMesh (GPU) | glTF 직접 파싱 + CPU 스키닝 → vtkPolyData 갱신 |
| 머리 · 무릎 여유 | Raycaster | vtkCellLocator::IntersectWithLine (부품 로컬 좌표로 변환 후 교차) |
| 도달 범위 구 | ShaderMaterial (프레넬) | vtkShaderProperty 프래그먼트 셰이더 교체 (프레넬) |
| 루프 컷어웨이 · 단면 | clippingPlanes | vtkPlane + 매퍼 AddClippingPlane |
| 탑승자 PiP | setViewport / setScissor | 레이어 2 렌더러 + SetViewport |
| 시야 지도 | CubeCamera + 등장방형 셰이더 | 오프스크린 6방향 렌더 + 등장방형 변환(CPU) |
| UI | HTML + CSS | Qt Widgets + Qt 스타일시트 |
| 실행 | Edge 앱 모드 .bat | 네이티브 실행 파일(.exe) + .bat |

- 같은 조건(AM50, 운전석, 등받이 24°)에서 머리 여유 67 mm, 무릎 여유 227 mm, 관절 5/6, 관절 각도 표가 WebGL 버전과 같게 나옴. 전방 시야 확보율은 86.0 % → 86.1 % (큐브맵 렌더 방식 차이로 0.1 %p 내외)

## 4. 기존 버전과 다른 점

- VR 품평: WebXR 대신 VTK OpenXR 모듈이 필요. 일반 VTK 빌드에는 포함되지 않아 버튼은 비활성 상태로 표시
- 시트 원단 범프맵(퀼팅 패턴)은 생략
- 반구광(HemisphereLight)은 위 · 아래 방향광 2개로 근사, 발광 재질(LED · 디스플레이 · 앰비언트 라이트)은 조명 영향 없는 단색으로 표현
