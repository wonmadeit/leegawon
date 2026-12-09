# ROS 기반 비전 차선 인식 및 I2C 차량 제어 시스템

**2023년 국제 대학생 EV 자율주행 대회(국제전기자동차엑스포 주관) 대상(1위)** 수상 코드입니다.

Jetson Nano에 연결한 CSI 카메라로 차선을 인식해 조향각을 계산하고, ROS 노드에서 I2C 통신으로 Arduino에 조향·속도 명령을 보내 자율주행 모형 EV 차량을 제어합니다. 초음파 센서와 LiDAR로 전방 장애물을 감지하면 차량을 멈춥니다.

## 담당 범위

- Jetson Nano Linux(Ubuntu) 환경 구축: ROS 설치 및 설정, 노드 구성, 통신 설정
- 비전 기반 차선 인식 알고리즘과 조향 제어 알고리즘 설계

## 구성

```
ros-vision-car-control/
├── opencv_line_detect.cpp     # 1. 차선 인식 노드 (카메라 → 조향각)
├── car_control_node.cpp       # 2. 차량 제어 노드 (조향·속도 결정, 장애물 정지, I2C 송신)
└── M_CAR2_Control_I2C.ino     # 3. Arduino 펌웨어 (서보·모터 구동, 초음파 센서 측정)
```

## 전체 파이프라인

```
CSI 카메라 (GStreamer, 640×360, 60fps)
        ▼
[1. 차선 인식 노드] 흑백 변환 → ROI 추출 → Canny 엣지 → Hough 직선 검출
        │            → 차선 중심과 화면 중심의 차이로 조향각 계산
        │  /Car_Control_cmd/SteerAngle_Int16
        ▼
[2. 차량 제어 노드] 조향각 제한 → 직진/곡선에 따라 속도 결정
        │            ← /scan (LiDAR 전방 장애물)
        │            ← 초음파 거리 (I2C 응답)
        │            장애물 감지 시 속도 0
        │  I2C (주소 0x05)
        ▼
[3. Arduino] 서보 모터 조향, DC 모터 속도 제어, 초음파 센서 2개 측정 후 응답
```

## 1. 차선 인식 노드 (`opencv_line_detect.cpp`)

| 단계 | 처리 | 설정값 |
|---|---|---|
| 1 | GStreamer 파이프라인으로 CSI 카메라 영상 수신 | 640×360, 60fps |
| 2 | 흑백 변환 후 차선이 보이는 가로 띠 영역만 ROI로 잘라냄 | 중심 y=300, 높이 ±60px |
| 3 | 블러 후 Canny 엣지 검출 | 임계값 70 / 170 |
| 4 | 확률적 Hough 변환으로 직선 검출 | 최대 20개 직선 사용 |
| 5 | 각 직선이 ROI 중앙 높이와 만나는 x 좌표를 평균해 차선 중심 계산 | |
| 6 | 차선 중심과 화면 중심의 픽셀 차이에 계수를 곱해 조향각 계산 | 계수 0.35 |
| 7 | 조향각이 바뀔 때만 토픽 발행 | 25Hz |

## 2. 차량 제어 노드 (`car_control_node.cpp`)

- **구독 토픽**
  - `/Car_Control_cmd/SteerAngle_Int16`: 차선 인식 노드의 조향각
  - `/cmd_vel`: 수동 또는 다른 노드의 조향·속도 명령
  - `/scan`: LiDAR 거리 데이터
- **조향 제어**: 중립각(85°) 기준 ±50° 범위로 제한
- **속도 제어**: 직진 구간(조향 83~87°)에서는 기본 속도의 1.5배, 곡선 구간에서는 감속
- **장애물 정지 (긴급제동)**
  - 초음파: 좌우 센서 중 하나라도 250mm 이내에 물체가 있으면 정지
  - LiDAR: 전방 ±15° 안에서 0.5m 이내 포인트가 10개 이상이면 정지
- **I2C 통신**: `/dev/i2c-0`, 슬레이브 주소 `0x05`

### I2C 통신 프로토콜

| 방향 | 길이 | 구성 |
|---|---|---|
| Jetson → Arduino | 6 byte | `'S'`, 조향각(상위), 조향각(하위), `'D'`, 속도(상위), 속도(하위) |
| Arduino → Jetson | 8 byte | 초음파 센서 1 거리(float), 초음파 센서 2 거리(float), 단위 mm |

## 3. Arduino 펌웨어 (`M_CAR2_Control_I2C.ino`)

- I2C 슬레이브(주소 5)로 조향각과 속도를 받아 바로 구동
- **조향**: RC 서보(8번 핀), 중립 90° 기준 ±30°로 한 번 더 제한
- **구동**: DC 모터 PWM(5번 핀), 방향(4번 핀). 속도 부호로 전진·후진 결정
- **초음파 센서**: 2개(트리거/에코 3·2번, 12·11번 핀), 최대 150cm 측정 후 mm 단위로 응답

## 실행 방법

1. Arduino IDE에서 `NewPing` 라이브러리를 설치하고 `M_CAR2_Control_I2C.ino`를 업로드합니다.
2. ROS 작업 공간에 패키지를 만들고 두 `.cpp` 파일을 노드로 등록합니다 (`roscpp`, `std_msgs`, `geometry_msgs`, `sensor_msgs`, OpenCV 의존성 추가).
3. 빌드 후 실행합니다.
   ```bash
   catkin_make
   roscore
   rosrun <패키지명> car_control_node
   rosrun <패키지명> opencv_line_detect
   ```
4. LiDAR 정지 기능을 쓰려면 `/scan` 토픽을 발행하는 LiDAR 드라이버를 함께 실행합니다.

## 요구 사항

- NVIDIA Jetson Nano, Ubuntu, ROS 1
- OpenCV 4 (GStreamer 지원 빌드)
- CSI 카메라, Arduino, RC 서보, DC 모터 드라이버, 초음파 센서 2개, 2D LiDAR (선택)
