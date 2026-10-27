# PyBullet 이동로봇 시뮬레이션

가상 LiDAR와 카메라 관측을 바탕으로 이동로봇의 경로계획, 경로추종, 목표 접근, 안전 정지와 복구 동작을 단계별로 구현한 프로젝트입니다. PyBullet 시뮬레이션에서 인지·계획·제어 모듈을 연결하고, Behavior Tree와 명령 큐로 작업의 실행 흐름을 구성했습니다.

## 주요 구현

| 영역 | 구현 내용 | 관련 코드 |
|---|---|---|
| 이동과 상태 추정 | 차동구동 기구학, 바퀴 속도 제어, 오도메트리 | [kinematics.py](src/core/kinematics.py), [controllers.py](src/core/controllers.py), [odom.py](src/core/odom.py) |
| 센서와 목표 인식 | 레이캐스팅 기반 가상 LiDAR, 전방 RGB 카메라, 색상 기반 목표 검출 | [sensors.py](src/core/sensors.py) |
| 지도와 계획 | 점유 격자, 장애물 팽창, A* 경로계획, 재계획 실습 | [mapping.py](src/core/mapping.py), [planning.py](src/core/planning.py) |
| 경로추종 | Pure Pursuit를 이용한 선속도·각속도 명령 생성 | [tracking.py](src/core/tracking.py) |
| 행동 구성 | Sequence·Selector·Condition·Action, Timeout·Retry, 블랙보드와 실행 추적 | [behavior.py](src/core/behavior.py), [skills.py](src/core/skills.py) |
| 명령 실행 | 명령 문자열 파싱, 순차 실행, 완료 판정, 시간초과 시 복구, 전방 장애물 안전 정지 | [commands.py](src/core/commands.py) |
| 시각화 | 추적·탑다운 카메라, 프레임 수집, GIF·영상 저장 | [src/viz](src/viz) |

센서 관측으로 상태를 갱신하고, 계획기·경로추종기 또는 행동 실행기가 속도 명령을 정한 뒤, 이를 좌우 바퀴 속도로 변환해 시뮬레이션에 적용합니다. 각 기능은 단계별 노트북에서 실행하며, 공통 구현은 `src/core`와 `src/viz`에 분리했습니다.

## 대표 시연

저장소에 포함된 단계별 시연 기록입니다.

### A* 경로계획과 재계획

![A* 경로계획과 재계획 시연](<output/gifs/step4.A*_replanning.gif>)

관련 실습: [Step 4 노트북](<notebooks/step4.A*_pure_pursuit.ipynb>)

### 명령 실행 중 타임아웃과 복구

![명령 큐의 타임아웃과 복구 시연](output/gifs/step8.command_queue_test2_timeout_and_recover.gif)

관련 실습: [Step 8 노트북](notebooks/step8.command_queue.ipynb)

추가 시연: [카메라 기반 목표 탐색·접근](output/gifs/step6.find_blue_box.gif), [Behavior Tree의 안전 정지](output/gifs/step7.BTtest2_stop.gif), [명령 큐의 장애물 안전 정지](output/gifs/step8.command_queue_test3_obstacle_stop.gif)

## 단계별 실습

| 단계 | 내용 | 노트북 |
|---|---|---|
| 1 | 차동구동 제어와 기본 주행 | [step1_diff_drive_control](notebooks/step1_diff_drive_control.ipynb) |
| 2 | 오도메트리와 이동 궤적 확인 | [step2.odometry](notebooks/step2.odometry.ipynb) |
| 3 | 가상 LiDAR와 장애물 대응 | [step3.Lidar(fake)_multilay](<notebooks/step3.Lidar(fake)_multilay.ipynb>) |
| 4 | A*와 Pure Pursuit, 경로 재계획 | [step4.A*_pure_pursuit](<notebooks/step4.A*_pure_pursuit.ipynb>) |
| 5 | 로컬 점유 지도 갱신 | [step5.local_occupancy_map](notebooks/step5.local_occupancy_map.ipynb) |
| 6 | 카메라 기반 색상 목표 정렬·접근 | [step6.color_align_approach](notebooks/step6.color_align_approach.ipynb) |
| 7 | Behavior Tree로 탐색·접근·정지·재시도 구성 | [step7.behavior_bt](notebooks/step7.behavior_bt.ipynb) |
| 8 | 명령 큐로 순차 실행·타임아웃·복구 구성 | [step8.command_queue](notebooks/step8.command_queue.ipynb) |

## 실행 방법

### Google Colab 기준

기존 노트북과 [sim.py](src/core/sim.py)는 다음 Google Drive 경로를 기준으로 작성되어 있습니다.

```text
/content/drive/MyDrive/Colab Notebooks/Robot_Simulation
```

1. Colab에서 Google Drive를 연결합니다.

   ```python
   from google.colab import drive
   drive.mount("/content/drive")
   ```

2. 저장소를 위 경로에 복제하고 의존성을 설치합니다. 이미 해당 경로에 프로젝트가 있다면 복제 단계는 생략합니다.

   ```python
   !git clone https://github.com/sion0507/Robot-Simulation-practice.git "/content/drive/MyDrive/Colab Notebooks/Robot_Simulation"
   %pip install pybullet numpy matplotlib imageio imageio-ffmpeg
   ```

3. Google Drive에 복제된 프로젝트의 `notebooks`에서 원하는 실습을 Colab으로 열고, 초기 설정 셀부터 순서대로 실행합니다. 경로계획은 Step 4, 행동 구성은 Step 7, 명령 큐는 Step 8에서 확인할 수 있습니다.

Colab에서는 화면 창을 여는 PyBullet GUI 대신 `DIRECT` 연결과 이미지 렌더링을 사용합니다. 결과 GIF는 `output/gifs`에 저장합니다.

### 다른 경로 또는 로컬 환경에서 실행할 때

노트북의 `PROJ`·`sys.path`·출력 경로와 `src/core/sim.py`의 URDF 로딩 경로를 실제 저장소 위치에 맞춰 조정해야 합니다. `urdf/r2d2.urdf`와 같은 폴더의 STL 파일을 함께 유지합니다.

## 현재 범위

이 저장소는 이동로봇 시뮬레이션과 단계별 구현·시연 기록을 담고 있습니다. 실제 로봇 실험과 정량 성능 평가는 후속 과제입니다. LLM 연동용 [Last_step_robot_with_llm.ipynb](notebooks/Last_step_robot_with_llm.ipynb)는 현재 빈 코드 셀만 있는 준비 단계입니다.
