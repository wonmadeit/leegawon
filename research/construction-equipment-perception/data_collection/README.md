# Vortex Studio 시뮬레이션 데이터 수집 및 전처리

건설장비(휠로더) 자율주행 인지 모델을 학습하기 위해, **CMLabs사의 Vortex Studio 시뮬레이터(https://cm-labs.com/en/vortex-studio/) 에서 멀티모달 센서 데이터와 3D 바운딩 박스 라벨을 자동으로 수집**하고 **KITTI 형식으로 변환**하는 코드입니다.

실제 건설 현장 데이터는 수집 비용이 크고, 건설장비 클래스가 부족하기 때문에, 시뮬레이션으로 라벨이 포함된 데이터를 대량 확보해 3D 인지 모델 학습에 활용했습니다.

## 구성

```
data\_collection/
├── vortex\_data\_collection/        # 1. 시뮬레이터 내 데이터 수집
│   ├── main.py                    # Vortex 시뮬레이션 스텝 진입점
│   ├── simulation\_step.py         # 센서 입력 연결, 수집 주기 제어
│   ├── data\_collector.py          # 카메라·LiDAR·Depth·속도 저장
│   ├── bounding\_box.py            # 객체 좌표 → 3D 바운딩 박스 라벨 생성
│   ├── path\_manager.py            # 날짜·회차별 저장 폴더 관리
│   └── utils/sensor\_utils.py      # 센서별 저장 함수
│
└── vortex\_data\_preprocessing/     # 2. 수집 데이터 → KITTI 형식 변환
    ├── main.py
    └── preprocess/
        ├── pointcloud\_preprocessor.py   # 포인트클라우드 기울기 보정, 거리 필터링
        ├── annotation\_preprocessor.py   # 라벨 좌표계 변환 (LiDAR → KITTI 카메라)
        └── image\_preprocessor.py        # 3D 박스를 이미지에 투영해 2D 박스 생성
```

## 전체 파이프라인

```
Vortex Studio 시뮬레이션
        │  (6프레임마다 자동 수집)
        ▼
\[1. 수집] 카메라 6대 · LiDAR 16/32/64ch · Depth · 속도 · 3D 박스(LiDAR 좌표계)
        ▼
\[2-1. 포인트클라우드] 15° 기울기 보정 → 60m 이내 필터링
        ▼
\[2-2. 라벨] 인스턴스 번호 제거 → KITTI 카메라 좌표계(label\_2) 변환 → 기울기 반영
        ▼
\[2-3. 이미지] 캘리브레이션(P2)으로 3D 박스를 투영해 2D 박스 채움
        ▼
KITTI 형식 학습 데이터
```

## 1\. 데이터 수집 (`vortex\_data\_collection`)

Vortex Studio의 Python Script Extension으로 동작하며, 시뮬레이션 매 스텝마다 `on\_simulation\_step()`이 호출됩니다.

* **수집 주기**: 시뮬레이션 안정화를 위해 50프레임 이후부터, 6프레임마다 수집
* **센서**

  * RGB 카메라 6대 (`CAM\_FRONT`, `CAM\_FRONT\_LEFT`, `CAM\_FRONT\_RIGHT`, `CAM\_BACK`, `CAM\_BACK\_LEFT`, `CAM\_BACK\_RIGHT`)
  * LiDAR 16 / 32 / 64채널
  * Depth 카메라
  * 자차 속도 (km/h)
* **3D 바운딩 박스 자동 생성**

  * 시뮬레이터 객체에 부착한 4개 모서리 좌표를 LiDAR 좌표계로 변환해 중심, 크기, yaw 계산
  * 자차 기준 60m 이내 객체만 저장
  * 트럭과 적재함(Truckbed)은 같은 인덱스끼리 묶어서, 둘 중 하나라도 범위 안에 있으면 함께 저장
* **대상 클래스 (11종)**: Truck, Truckbed, Small\_Truck, Wheel\_Loader, Excavator, Cone, Barrier, Crane, Trailer, Pipe\_small, Pipe\_large

### 출력 구조

```
Vortex\_Dataset/
└── YYYY\_MM\_DD/
    └── YYYY\_MM\_DD\_NN/          # 같은 날 여러 회차 수집 시 NN 증가
        ├── CAM\_FRONT/000000.png  ... (카메라 6대)
        ├── image\_depth/000000.png
        ├── velodyne/000000.bin       # 32ch (float32: x, y, z, 1)
        ├── velodyne\_16/000000.bin
        ├── velodyne\_64/000000.bin
        ├── velocity/000000.txt
        └── bbox\_idx/000000.txt       # 3D 박스 라벨 (LiDAR 좌표계)
```

라벨 한 줄은 KITTI와 같은 순서입니다. 수집 단계에서는 2D 박스가 0으로 채워지고, 전처리에서 계산됩니다.

```
class truncated occluded alpha xmin ymin xmax ymax h w l x y z rotation\_y
```

## 2\. 전처리 (`vortex\_data\_preprocessing`)

|단계|모듈|입력 → 출력|내용|
|-|-|-|-|
|1|`PointCloudPreprocessor`|`velodyne` → `velodyne\_tilted` → `velodyne\_60m`|15° 기울기 보정, 60m 초과 포인트 제거|
|2|`AnnotationProcessor`|`bbox\_idx` → `bbox` → `label\_2` → `label\_2\_tilted`|클래스명의 인스턴스 번호 제거, KITTI 카메라 좌표계 변환, 기울기 반영|
|3|`ImageAnnotationProcessor`|`label\_2` (덮어쓰기)|캘리브레이션 P2로 3D 박스 8개 꼭짓점을 투영해 2D 박스 계산 (1920×1080 범위로 제한)|

## 실행 방법

### 수집

1. Vortex Studio 시나리오에 Python Script Extension을 추가하고 `vortex\_data\_collection/main.py`를 등록합니다.
2. Extension 입력에 센서와 객체 좌표를 연결합니다.

   * 센서: `CAMFRONT` 등 카메라 6개, `Lidar16Extension`, `Lidar32Extension`, `Lidar64Extension`, `DepthCameraExtension2`, `LinearVelocity`, `LiDAR\_glob`
   * 객체: `{클래스}{번호}\_up`, `\_down`, `\_up\_left`, `\_down\_right` (예: `Excavator1\_up`)
3. 시뮬레이션을 실행하면 스크립트 폴더 아래 `Vortex\_Dataset/`에 자동 저장됩니다.

### 전처리

1. `vortex\_data\_preprocessing/main.py`에서 데이터 경로(`base\_dir`, `date`, `sub\_dir`)와 캘리브레이션 파일 경로를 수정합니다.
2. 실행합니다.

```bash
   python main.py
   ```

캘리브레이션 파일은 KITTI 형식(`P2`, `Tr\_velo\_to\_cam`)을 사용합니다.

## 요구 사항

* Vortex Studio (CM Labs, 상용 라이선스 필요) — 수집 코드 실행 시
* Python 3.8
* numpy, Pillow

## 관련 프로젝트

이 코드는 [주행장비 주변환경 인지기술 개발](../README.md) 프로젝트의 3D 객체 인식 모델과 주행 가능 영역 판단 모델 학습용 데이터셋 구축에 사용되었습니다.

