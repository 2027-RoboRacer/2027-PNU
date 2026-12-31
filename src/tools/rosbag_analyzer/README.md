# rosbag 자동 분석

rosbag(`.db3`) 하나를 넣으면 주행, 경로 추종, 위치추정, 제어, 계획 품질, 토픽 상태를 브라우저에서 한 번에
분석하는 도구다. 문제로 보이는 항목을 맨 위에 모아 보여 준다. bag은 이 컴퓨터 밖으로 나가지 않는다.

Python 3와 브라우저만 있으면 된다. ROS를 켜거나 `colcon build`를 할 필요가 없다.

## 실행

저장소 루트에서 실행한다.

```bash
# bag을 지정하면 바로 분석한다 (폴더 또는 .db3 파일)
python3 src/tools/rosbag_analyzer/run.py ~/bags/run_1230_223120

# 지정하지 않으면 예시가 열린다. 화면에 .db3 파일을 끌어다 놓아 분석한다
python3 src/tools/rosbag_analyzer/run.py
```

- 브라우저가 자동으로 열리지 않으면 터미널에 나온 주소를 직접 연다. 끝낼 때는 `Ctrl+C`를 누른다.
- 나뉘어 녹화된 bag은 폴더를 넘기거나 파일을 모두 적는다.
- Jetson에 있는 bag은 노트북으로 복사해서 연다.

## 필요한 토픽

없는 토픽이 있어도 나머지는 분석한다. 자동으로 고른 토픽은 화면의 "분석에 쓴 토픽"에서 바꿀 수 있다.

| 분석 | 토픽 |
|---|---|
| 이동 거리, 실제 속도 | `/odom` |
| 계획한 선과 비교, 랩 | `/global_waypoints`, `/pf/pose/odom` |
| 명령 추종 | `/drive` |
| 라이다와 지도 일치율 | `/scan`, `/map`, `/tf_static`, `/pf/pose/odom` |
| 상태 변화, 로그 | `/drive_mode`, `/state`, `/rosout` |

## 한계

- SQLite(`.db3`)만 읽는다. MCAP과 zstd 압축 bag은 변환 방법을 안내하고 멈춘다.
- 차가 실제로 달린 bag으로는 아직 확인하지 않았다. 랩과 추종 오차는 합성 bag으로만 확인했다.
- 횡가속, 가속, 제동 한계는 계획 속도에서 거꾸로 추정한 값이며 설정값이 아니다.

조향·속도 보정값처럼 제어기 튜닝이 목적이면
[컨트롤용 bag 분석기](../../app/control/f1tenth_control/tools/bag_analyzer/webapp/README.md)를 쓴다.

## 파일

| 파일 | 역할 |
|---|---|
| `run.py` | 로컬 서버를 띄우고 브라우저를 연다 |
| `index.html`, `ui.js` | 화면 |
| `bag.js` | `.db3`와 메시지 해석 |
| `analyze.js` | 분석 계산. 판정 기준값은 맨 위 `LIM`에 있다 |
| `sample.js` | 예시 bag (run_1230_223120을 줄인 것) |
