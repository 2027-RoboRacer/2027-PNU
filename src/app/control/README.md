# Control

`f1tenth_control`은 최종 경로를 조향·속도 명령으로 변환한다. `new_map_con`은 기존 호환성을
위해 패키지명을 유지하며 시뮬레이션 상대차 제어와 레거시 맵 컨트롤러를 포함한다.

`drive_calibration`은 시험 주행으로 직진 중립·거리 스케일·좌우 조향 게인을 재서 젯슨 `vesc.yaml`에
넣을 새 값을 알려 준다(파일은 고치지 않는다). `/drive`를 직접 발행하므로 `f1tenth_control`과 동시에 켜지 않는다. 사용법은
[drive_calibration_node.md](drive_calibration/docs/drive_calibration_node.md)를 참고한다.
