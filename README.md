# robost_sensors

Ro-bost 로봇 프로젝트의 센서별 드라이버, 테스트 코드 및 사용법을 관리하는 저장소입니다.

## Sensors

| 센서 | 인터페이스 | 용도 | 상태 |
| --- | --- | --- | --- |
| [EBIMU-9DOFV6](EBIMU-9DOFV6/README.md) | UART (USB-UART) | 9-DOF AHRS / IMU 수신 및 검증 | Python 진단 도구, ROS 2 연동 미구현 |

센서별 설치 및 실행 방법은 각 폴더의 `README.md`를 참고하세요. 센서별 Python 환경은 서로 분리하고, 수집 로그·가상환경·개인 설정은 저장소에 포함하지 않습니다.
