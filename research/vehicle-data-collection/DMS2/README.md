# 실차 기반 멀티모달 주행 데이터 수집 시스템

실제 차량에서 **CAN 신호, 카메라 영상, GNSS(RTK), 실시간 교통정보, 기상 정보, 운전자 상태 응답(HMI)**을 동시에 수집해, 주행 데이터 분석·예측 연구에 쓰는 멀티모달 데이터셋을 구축하는 코드입니다.

연구실의 DMS(Driver Monitoring System) 수집 시스템을 바탕으로 하며, 여러 센서를 프로세스별로 병렬 수집하고 주행 회차(시작 주행거리) 단위로 데이터를 정리합니다.

> 지능형 모빌리티 연구실 공동 개발 코드입니다. 본인 담당 범위는 아래 [담당 범위](#담당-범위)를 참고해 주세요.

## 담당 범위

- [본인이 개발·수정한 모듈과 기능을 적어 주세요. 예: CAN 신호 수집 및 정의, 날씨 정보 연동, HMI 개선, 데이터 수집 운영 및 전처리 등]

## 구성

```
vehicle_data_collection/
├── main/                          # 1. 수집 메인 시스템
│   ├── main.py                    # 사전 점검 → 센서별 프로세스 실행 → 종료 처리
│   ├── config.py                  # 수집 항목 On/Off, 저장 경로, 버전 설정
│   ├── check_status.py            # 주행 상태·운전자·주행거리 사전 점검
│   ├── receive_data.py            # CAN 수신·디코딩, HMI 창, 오디오
│   ├── receive_image.py           # RealSense 카메라 (RGB, IR) 수집
│   ├── receive_external_video.py  # USB 외부 카메라 수집 (이전 버전)
│   └── receive_GNSS.py            # GNSS(RTK) 수신, 실시간 교통정보 요청
│
├── Weather/                       # 2. 기상 정보 사후 보강
│   ├── main.py
│   ├── request_estimation.py      # 기상 정보가 비어 있는 주행 회차 탐색
│   ├── request_weather.py         # 기상청 API 조회 후 GNSS 데이터에 병합
│   └── transformation.py          # 위경도 → 기상청 격자 좌표 변환
│
├── HMI/                           # 3. 운전자 상태 응답 UI 리소스
│   ├── *.ui, *.png                # PyQt5 화면 구성
│   └── *.wav                      # 응답 요청 음성 안내
│
├── CAN/
│   └── can_up.sh                  # SocketCAN 인터페이스 활성화 (500 kbps)
│
└── Audio_sync_test/               # 오디오 동기화 실험 코드 (참고용)
```

## 전체 파이프라인

```
can_up.sh 로 CAN 인터페이스 활성화
        ▼
[1. 기상 정보 보강] 이전 주행 중 기상 정보가 빠진 회차를 찾아 기상청 API로 채움
        ▼
[2. 사전 점검] 주행 사이클 확인 → 운전자 선택 → 탑승자 정보 입력 → 시작 주행거리(ODO) 기록
        ▼
[3. 병렬 수집] 센서별 멀티프로세스 동시 실행
   ├─ CAN (DBC 기반 디코딩)
   ├─ 실내 카메라 (운전자 정면, RGB+IR)
   ├─ 실외 전방 카메라 (RGB)
   ├─ GNSS(RTK) + 실시간 교통정보
   └─ HMI (주기적으로 운전자 상태 응답 요청)
        ▼
[4. 종료] Enter 입력 시 전체 프로세스 종료 → 종료 주행거리와 총 주행거리 기록
```

## 1. 수집 메인 시스템 (`main`)

- **실행 구조**: 수집 항목마다 별도 프로세스를 띄워 동시에 저장하고, 시작 시 프로세스 간 동기화를 맞춤
- **수집 항목** (`config.py`의 `DATA`에서 On/Off)

| 항목 | 장비 / 방식 | 주요 내용 |
|---|---|---|
| CAN | Kvaser USB-CAN, SocketCAN, DBC 디코딩 | 가속·브레이크 페달, 조향각, 차속, 휠속도, 기어, 종·횡방향 가속도, yaw rate, 방향지시등 등 |
| 실내 카메라 | Intel RealSense | 운전자 정면 RGB, IR (1920×1080, 30fps) |
| 실외 전방 카메라 | Intel RealSense | 차량 진행 방향 RGB (960×540, 60fps) |
| GNSS | RTK GNSS 수신기 (시리얼) | 위도, 경도, 고도, 위성 수, yaw, pitch, roll |
| 교통정보 | 실시간 교통정보 API | 현재 위치 도로 링크의 혼잡도, 통행 속도 등 (10초 주기) |
| HMI | PyQt5 + 음성 안내 | 운전자가 화면 버튼으로 응답한 상태 기록 |
| 오디오 | 실내 마이크 | 비활성 (설정으로 사용 가능) |

### 출력 구조

```
SAVE_PATH/
├── info.csv                        # 주행 회차 목록, 기상 정보 수집 여부
└── data/
    └── {시작 주행거리}/              # 주행 회차 단위
        ├── CAN/{시작시각}.csv
        ├── video/
        │   ├── internal/CENTER/{timestamp}.png, {timestamp}_ir.png
        │   └── external/FC/{timestamp}.png
        ├── GNSS/{YYYY_MM_DD_HH_MM}.csv      # 기상 정보 컬럼은 사후 보강
        ├── Traffic_info/
        ├── HMI/{시작시각}.csv               # time, driver, status
        └── START_END_TOTAL_{총거리}km.csv   # 시작·종료 주행거리
```

## 2. 기상 정보 사후 보강 (`Weather`)

주행 중에는 기상 정보를 요청하지 않고, 다음 수집을 시작할 때 이전 주행 회차를 일괄로 보강합니다.

| 단계 | 모듈 | 내용 |
|---|---|---|
| 1 | `request_estimation.py` | `info.csv`에서 기상 정보가 비어 있는 주행 회차 탐색 |
| 2 | `transformation.py` | GNSS 위경도를 기상청 격자 좌표(nx, ny)로 변환 |
| 3 | `request_weather.py` | 주행 시각·위치로 기상청 API를 조회해 GNSS 데이터에 병합 |

## 실행 방법

1. CAN 인터페이스를 활성화합니다.
   ```bash
   sh CAN/can_up.sh
   ```
2. `main/config.py`에서 저장 경로(`SAVE_PATH`), 운전자 목록, 수집 항목을 설정합니다.
3. 저장 경로의 `dbc/` 폴더에 차량 DBC 파일(`P_CAN.dbc`, `C_CAN.dbc`)을 넣습니다.
4. API 키를 설정합니다 (교통정보: `main/api_key.py`, 기상청: 환경 변수 등).
5. 실행합니다.
   ```bash
   cd main
   python main.py
   ```
6. 사전 점검 질문에 답하면 수집이 시작되고, Enter를 누르면 종료됩니다.

## 요구 사항

- Ubuntu, Python 3.8
- 장비: Kvaser USB-CAN, Intel RealSense, RTK GNSS 수신기
- 패키지: python-can, cantools, pyrealsense2, opencv-python, pyserial, pynmea2, pandas, PyQt5, playsound, pydub, pyaudio
- `sudo apt install ffmpeg`

> 차량 DBC 파일과 API 키는 보안상 포함하지 않았습니다.

## 관련 프로젝트

이 시스템으로 구축한 데이터셋은 [멀티모달 주행 데이터셋](../../datasets/multimodal-driving-dataset/README.md)에서 확인할 수 있습니다.
