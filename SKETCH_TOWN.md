# Sketch Town 실행 가이드

작전차량중대(G)에서 출발해 지정한 이글루에서 각각 한 번 승하차하고 G로 돌아오는 CARLA 시뮬레이션입니다. 먼저 **스테이션 알파 2 → 델타 3**을 실행하면 북단과 남단을 모두 확인할 수 있습니다.

## 1. 최초 준비

실습 환경은 Ubuntu 24.04 x86-64, Python 3.12, Linux용 CARLA 0.9.16입니다. 그래픽 드라이버와 창을 띄울 수 있는 데스크톱 환경이 필요합니다. CARLA 서버와 ROS 배포판은 저장소에 포함되지 않습니다. [CARLA 0.9.16](https://github.com/carla-simulator/carla/releases/tag/0.9.16)을 풀고 아래 경로를 실제 설치 위치에 맞추세요.

```bash
git clone --single-branch --branch sketch-hazards-trials https://github.com/yoonhoyoonho340/CARLA-ROS2-DataAcquisition.git SketchTown
cd SketchTown
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

가상환경 생성이 안 되면 Ubuntu의 `python3-venv` 패키지를 설치하세요. 아래 독립 시연에는 ROS가 필요 없습니다. 이미 실습실에서 `bash tools/setup.sh`로 설치했다면 가상환경 대신 `source tools/env.sh`를 사용할 수 있습니다.

## 2. 첫 번째 터미널에서 서버 시작

```bash
export CARLA_ROOT="$HOME/carla_project/CARLA_0.9.16"
"$CARLA_ROOT/CarlaUE4.sh" -RenderOffScreen -quality-level=Low -nosound -ResX=640 -ResY=360
```

서버는 화면 없이 실행됩니다. 첫 터미널을 유지하고 서버가 준비되면 다음 단계로 넘어가세요. 같은 포트에서 ROS 실행 스크립트나 다른 CARLA 서버를 동시에 실행하지 마세요.

## 3. 두 번째 터미널에서 지도와 차량 실행

복제한 상위 디렉터리에서 시작합니다. **`--reset`은 localhost 2000번 서버의 현재 월드와 차량을 모두 교체**합니다. 다른 시연이 끝난 전용 서버에서만 실행하세요.

```bash
cd SketchTown
source .venv/bin/activate
export PYTHONPATH="$PWD/src/collision_avoidance_system${PYTHONPATH:+:$PYTHONPATH}"
python3 tools/load_sketch_town.py --reset
python3 tools/preview_alpha_visit.py --mode station --alpha2-delta3 --seed 2655757914
```

`Loaded sketch_town_wide.xodr`가 출력되면 지도 준비가 끝납니다. 차량 창에서 주행을 보고 터미널에서 속도와 `Hazards True/False`를 확인하세요. 승하차 시 유턴 중 한 번 약 3초 정차하며 비상등이 켜집니다. 승하차는 정차 시간으로 표현합니다. 녹화는 하지 않습니다.

## 4. 다른 시연 선택

같은 두 번째 터미널에서 한 번에 한 명령만 실행하세요. ESC로 종료하고 이전 도형이 남으면 지도를 다시 불러오세요.

| 확인할 내용 | 명령 |
|---|---|
| 스테이션 알파 1 → 알파 2 | `python3 tools/preview_alpha_visit.py --mode station --second 2` |
| 랜딩 알파 1 → 알파 4 | `python3 tools/preview_alpha_visit.py --mode landing --second 4` |
| 랜딩 알파 2 → 델타 3 | `python3 tools/preview_alpha_visit.py --mode landing --alpha2-delta3` |
| 전체 지도와 명칭 | `python3 tools/preview_sketch_grass.py --overview` |
| 이글루 배치 | `python3 tools/preview_sketch_grass.py --hangars` |
| 부대입구에서 중대 방향 신호 | `python3 tools/preview_road_drive.py --start H_gate --repeat` |
| 중대 건물과 출발 구간 | `python3 tools/preview_g.py` |
| 도로 폭과 공터 | `python3 tools/preview_road_widths.py` 또는 `python3 tools/preview_f_lots.py` |
| 이동 모형 주차 및 측면 여유 | `python3 tools/preview_sketch_taxi.py --park-f` 또는 `python3 tools/preview_sketch_taxi.py --clearance` |

**스테이션**에서는 방문 대상 모형이 출구를 향해 이글루 안에 대기하고 다른 모형은 출발 방향으로만 움직입니다. **랜딩**에서는 모형이 이글루 입구 앞에 도착해 정차하면 차량이 방문합니다. `--seed`를 생략하면 매번 다른 난수로 일정을 만듭니다. `--second 2`와 `--second 4`는 알파 1 이후 목적지를 선택합니다. `--alpha2-delta3`와 동시에 사용할 수 없습니다. 스테이션과 랜딩에서 경유지는 명령행으로 지정하며 RViz에서 임의의 경유지를 지정하는 기능은 이 시연에 포함되지 않습니다.

## 지도와 구현 범위

- [현재 지도](maps/sketch_town_wide.xodr)와 [초기 지도](maps/sketch_town.xodr)를 구분합니다. A는 위에서부터 델타 1~4, F 주변은 알파 1~4입니다. G는 작전차량중대, H는 부대입구입니다.
- 차량은 델타로 갈 때 북단(B)이나 남단(I)을 이용합니다. 중앙 전용 구간 C·D는 차량 경로망에서 제외합니다. E는 알파 쪽 연결부입니다.
- 지도 파일은 도로 형상을 담습니다. 이글루, 건물, 간판, 신호등과 노면 표시는 Python 시연 코드와 저장소의 PNG를 함께 사용합니다.
- 셔틀과 지도 미리보기에는 무광 콘크리트 질감과 노란 유도선이 자동으로 표시됩니다. 도로와 주기장의 지면 좌표에 잔골재 무늬와 6m 간격의 줄눈을 고정합니다.
- 흰색 실선은 중대(G) 출발 위치부터 알파 진입 전 정지선까지 이어집니다. 정지선은 이곳 한 곳에만 표시하며 양쪽 갓길을 포함한 포장 폭에 맞춥니다. 북단(B)·남단(I)과 중대에서 부대입구(H) 쪽으로 이어지는 구간의 기존 점선은 유지합니다. 노면 표시 변경은 신호와 정지 판단에 영향을 주지 않습니다.
- 유도선은 모형의 중심에서 전방 4.0635m 지점인 앞바퀴의 궤적을 따라 폭 24cm로 그립니다. 전체 지도에서는 가독성을 위해 최소 표시 폭을 둡니다. 셔틀 시연은 출발 여부와 관계없이 설정한 모드의 8개 경로를 모두 표시합니다. 스테이션과 랜딩은 진행 방향과 정차 위치가 달라 곡선과 끝점에 차이가 있습니다. 전체 지도 미리보기는 스테이션 기준입니다.
- 콘크리트와 유도선은 시연 창의 영상에만 적용됩니다. CARLA의 원본 도로 재질, 차량 물리, 내비게이션 경로와 인지용 RGB·LiDAR 입력은 그대로 사용합니다. `python3 tools/check_sketch_pavement.py`로 서버 없이 앞바퀴 궤적, 카메라 투영과 가림 처리를 확인할 수 있습니다.
- 잔디 바닥은 CARLA 0.9.16에 포함된 평평한 지형 모델 한 장입니다. 노면보다 8cm 낮아서 도로 밖에서도 차량을 받칩니다. 지도 로더와 셔틀·잔디 미리보기가 같은 월드에서 `sketch_town_ground` 한 개를 공유합니다. 기존 서버에서도 셔틀 실행 시 자동으로 추가되며 별도의 지도 초기화는 필요 없습니다.
- Low 설정에서는 카메라가 지형 모델 중심에서 멀어지면 지형 표시가 사라질 수 있습니다. 이때 시연 화면의 녹색 영역에만 지면 좌표로 고정한 잔디 질감을 합성합니다. 합성 영상은 인지용 RGB 카메라로 전달되지 않습니다. 주행 중 3인칭 영상이 늦으면 직전 화면을 재사용하고 새 LiDAR 프레임은 계속 처리합니다.
- 차량은 GNSS·IMU로 사전 경로를 따라가고 두 모드 모두 원시 LiDAR로 통행을 확인합니다. 이동 모형에는 LiDAR가 관측할 수 있는 CARLA 물리 도형을 배치합니다. 모형과의 겹침은 별도 기하 검사로 평가하므로 CARLA 충돌 센서만으로 판정할 수 없습니다.
- 서버 연결이 실패하면 첫 터미널의 서버 상태와 포트 2000을 확인하세요. 모듈을 찾지 못하면 두 번째 터미널에서 가상환경과 PYTHONPATH 설정을 다시 실행하세요. 종료 시 시연 창을 먼저 닫고 서버 터미널에서 Ctrl+C를 누르세요.

기존 Town05 RViz 주행은 [별도 실행 절차](README.md#실습실에서-실행하기)를 따르세요.

## 스테이션과 랜딩 경유지 직접 지정

```bash
python3 tools/preview_alpha_visit.py --mode station --via A2 A4
python3 tools/preview_alpha_visit.py --mode station --via D3 A1 A4 D2
python3 tools/preview_alpha_visit.py --mode landing --via D2 D3
```

한 줄씩 실행하세요. A1~A4와 D1~D4 중 서로 다른 1~8개를 방문 순서대로 입력합니다. 두 모드 모두 지정한 곳에서만 승하차합니다. 스테이션은 목적지의 승하차가 끝나야 해당 모형이 출발할 수 있습니다. 랜딩에서는 기본적으로 지정한 곳으로 향하는 모형만 이동합니다. 델타 중간 진입을 지정하면 방문하지 않는 곳에도 한 대가 추가로 들어옵니다.

## 같은 경로에서 정지 모형과 이글루 대조군 비교하기

CARLA 서버가 실행 중이고 다른 주행이 없을 때 프로젝트 폴더에서 실행합니다. 시험은 한 번에 하나씩 진행합니다. `--section alpha-entry`는 D2 → A2 랜딩 경로 중 알파에서 북단 B로 우회전하는 약 101m만 재현합니다. 이때 A2는 이미 주기된 상태입니다. `--section delta-entry`는 북단 끝에서 델타로 진입하는 구간입니다.

`--hangars`를 붙이면 A1~A4와 D1~D4 모두 이글루 안에 둡니다. 배경 배치만 바꾸며 셔틀에는 배치 정보를 주지 않습니다. 이 대조군에서는 시야에 모형이 거의 없을 수 있습니다. 주기장에 정지한 모형을 움직인다고 판단하는 오류는 모형이 밖에 있는 시험과 함께 비교해야 합니다.

```bash
export PYTHONPATH="$PWD/src/collision_avoidance_system${PYTHONPATH:+:$PYTHONPATH}"
samples=$(mktemp -d /tmp/sketch-sensors-XXXXXX)
python3 tools/preview_alpha_visit.py --section alpha-entry --rgb --seed 4118190373 --hangars --trace "$samples/alpha_inside.zip"
python3 tools/preview_alpha_visit.py --section alpha-entry --rgb --seed 4118190373 --trace "$samples/alpha_parked.zip"
python3 tools/preview_alpha_visit.py --section delta-entry --rgb --seed 42 --hangars --trace "$samples/delta_inside.zip"
python3 tools/preview_alpha_visit.py --section delta-entry --rgb --seed 42 --parked D2 D3 --trace "$samples/delta_parked.zip"
python3 tools/check_sketch_trace.py "$samples"/*.zip --csv "$samples/frames.csv"
```

출발점을 바꿔 반복하려면 `--section-offset 3`처럼 경로를 따라 이동할 거리를 m 단위 정수로 지정합니다. 범위는 -5부터 5까지입니다. 기록 파일은 새 이름을 사용합니다. `--trace`는 선택 사항입니다. 필터를 통과한 차량 기준 LiDAR 좌표, RGB의 어두운 픽셀 마스크, 자차 센서값과 프레임 번호, 추적 이력, 정지 판정, 장애물 제동 요청을 저장합니다. RGB 원본 영상과 배경 교통의 움직임 정보는 저장하지 않습니다.

주행 종료 후 `check_sketch_trace.py`는 같은 센서 표본을 사용해 기록 당시 구성, 전방·우측만 사용한 구성, LiDAR만 사용한 구성의 최초 제동 요청 시각을 초 단위로 비교합니다. 여기서 제동은 장애물에 대한 제동 요청입니다. 승하차 및 속도 제어는 별도입니다. `-`는 비교 시점까지 요청이 없었다는 뜻입니다. 다른 구성은 처음 판단이 달라진 프레임에서 비교를 끝냅니다. 이후의 실제 주행을 예측하지 않습니다. `mismatches`는 기록 당시와 동일한 구성으로 재생했을 때 제동 여부 또는 양보 상태가 달라진 프레임 수입니다.

## A2 출발 후 A3 방향으로 꺾는 구간만 비교하기

두 명령은 A2 출발 지점부터 약 125m를 주행합니다. 첫 번째는 D2 → A2 → A3 → A1 랜딩 중 네 대가 이미 주기된 상황을 재현합니다. 이때는 갓길로 이동하거나 정차하지 않아야 합니다. 두 번째는 스테이션 경로에서 A1이 뒤따라오도록 설정합니다. 셔틀이 갓길에서 정차하고 통과를 확인한 뒤 차로에 복귀해야 합니다. 각 시험은 센서 관측 이력 없이 시작합니다.

```bash
python3 tools/preview_alpha_visit.py --section alpha-exit --rgb --seed 1588955137
python3 tools/preview_alpha_visit.py --section alpha-exit --mode station --rgb --require-encounter --seed 1588955137
```

## 델타 진입 구간만 비교하기

아래 명령을 한 번에 하나씩 실행합니다. 중대 출발, 알파 방문, 승하차, 복귀를 생략하고 북단 B 출구 170m 전부터 출구 55m 뒤까지 재현합니다. D2와 D3에 이미 모형이 주기된 상황이 기본이고, `--encounter access`를 지정하면 진입 중 마주치도록 배경 모형이 이동 중인 상태에서 시작합니다. 전체 운행의 배경 교통 시각과는 다릅니다.

```bash
python3 tools/preview_alpha_visit.py --section delta-entry --seed 42
python3 tools/preview_alpha_visit.py --section delta-entry --seed 42 --rgb
python3 tools/preview_alpha_visit.py --section delta-entry --seed 42 --rgb --encounter access --require-encounter
```

스테이션에서 북단으로 델타에 먼저 진입하는 경우에는 원래의 방문 순서와 시드를 유지한 채 같은 구간만 실행할 수 있습니다. 아래 예시는 D1에서 나온 모형이 교차로에서 잠시 멈추는 경우입니다. 스테이션 구간 시험에서는 배경 교통의 출발 조건을 전체 주행과 똑같이 유지합니다.

```bash
python3 tools/preview_alpha_visit.py --mode station --section delta-entry --rgb --via D2 D3 D4 A2 A4 --seed 1228615361 --require-encounter
```

셔틀은 연속된 LiDAR 점군의 위치 변화로 물체의 속도와 방향을 추정합니다. 델타 바깥에서 진입 중일 때 주기장 쪽에서 공용 교차로로 향하는 움직임을 확인하면, 지도상의 공용 교차로를 기준으로 점유와 이탈을 확인합니다. 이글루 앞을 벗어난 것만으로 출발하지 않습니다. 로그의 `Audit dispatch`, `Actual movement`, `Actual gate`는 배경 교통 검증용입니다. 셔틀의 인지와 제어에는 전달하지 않습니다.

주기 위치만 바꾸려면 `--parked D1 D4`처럼 서로 다른 두 곳을 지정합니다. 셔틀은 모든 조합에서 같은 북단 진입 경로를 따릅니다. `--parked`는 이동 상황을 지정하는 `--encounter`와 함께 사용할 수 없습니다. 아래 명령은 여섯 조합을 차례로 실행합니다.

```bash
for pair in 12 13 14 23 24 34; do
    python3 tools/preview_alpha_visit.py --section delta-entry --rgb --seed 42 --parked "D${pair:0:1}" "D${pair:1:1}"
done
```

`Section complete`의 `stops`는 출발 후 정차한 횟수입니다. 주기된 경우에는 0회, 진입로 조우에서는 양보를 위한 정차와 재출발을 확인합니다. `--section`을 생략하면 기존 전체 주행입니다.

전체 주행과 구간 시험 모두 교차·진입·추월·정면 교행을 분류하기 전에 같은 주기 위치 검증을 거칩니다. 알파와 델타의 이글루에서 주기 위치로 향하는 방향을 정적 지도에서 구하고, LiDAR로 차로 쪽 끝을 계속 관측합니다. 중심이 움직여 보이더라도 주기 위치 부근에서 9회 연속 관측한 경계의 변동 폭이 0.35m 미만이면 새 경보를 보류합니다. 0.08초 간격으로 첫 관측부터 마지막까지 0.64초입니다. 경계가 사라지거나 주기 영역을 벗어나는 점이 보이면 연속 관측을 다시 시작합니다.

`--rgb`는 전방·우측·후방·좌측에 100도 화각의 RGB 카메라를 추가합니다. 촬영 프레임에 맞춘 RGB 윤곽과 LiDAR 경계가 함께 안정적이면 정지 근거로 사용합니다. 영상 근거가 오래되면 영상 확인을 해제하며 LiDAR 자체 검증은 계속합니다. 이 판정은 Sketch Town 모형의 외관과 지도에 맞춘 실험 기능입니다. 진행 중인 교차 추적과 근거리 LiDAR 제동은 유지합니다. 3인칭 카메라는 시연 화면 전용입니다.

구간 시험에서 `--rgb`를 켜면 종료 시 `Frame lag`에 센서별 지연 프레임 수 조합과 관측 횟수를 출력합니다. 순서는 LiDAR, GNSS, IMU, 3인칭, 전방, 우측, 후방, 좌측입니다. 한 프레임은 시뮬레이션 시간 0.08초입니다. 카메라는 촬영 프레임의 자차 위치와 방향에 맞춥니다. LiDAR와 같은 프레임의 GNSS·IMU가 0.1초 안에 준비되지 않으면 해당 프레임의 인지 갱신을 건너뛰고 제동하며 `Skipped unmatched pose`를 출력합니다.

### 델타 공터 가장자리 대기와 재출발

랜딩 중 델타로 진입하는 갈림길에서 첫 목적지의 주기가 이미 확인됐으면 기존 승차 경로를 따릅니다. 아직 확인되지 않았으면 D1 쪽 공터에서 먼저 유턴합니다. 비상등을 켜고 주기장 안쪽을 바라보며 기다렸다가 센서로 도착과 진로를 확인한 뒤 전진합니다. D1이 첫 목적지일 때는 승차 지점까지 선회할 공간을 확보하도록 같은 가장자리에서 더 바깥쪽에 대기합니다. 구간 내 다음 승차 지점으로 이동할 때는 이 우회 경로를 반복하지 않습니다.

```bash
python3 tools/preview_alpha_visit.py --section delta-dock --via D3 A2 A4 --rgb --seed 42 --require-encounter
```

위 시험은 북단에서 출발해 D3 승차 후 약 4m까지 진행합니다. `Delta edge approach`와 첫 `Section stop`의 좌표 및 방향각을 확인합니다. 기존 진입 커브만 고정 경로로 비교할 때는 `--section delta-entry`를 사용합니다.

### D2 승차 대기 후 재출발 확인

```bash
python3 tools/preview_alpha_visit.py --section delta-dock --rgb --seed 2 --require-encounter
```

북단에서 D2 진입 커브를 지나 D2 승차 후 약 4m까지 시험합니다. 기본 경유 순서는 D2 D3 D4 A2 A3입니다. 앞선 외곽 주행만 생략하고 배경 교통은 원래 경로상의 출발 조건을 유지합니다. 시드 2에서는 D2에 들어오는 모형이 통로를 건넌 후 그 자리에 주기됩니다. `LiDAR aisle clear`, `STOP 0`, `Section complete` 순서로 확인하세요.

## 돌발상황 선택과 확인

기본값 `--encounter auto`는 요청한 경로를 먼저 확정한 뒤 실행 가능한 배경 교통 상황 한 건을 시드로 선택합니다. 기존 갓길 양보와 델타 주기장 교차도 자동 후보입니다. 북단이나 남단을 포함한 전체 운행에서는 여기에 고라니 횡단이 한 번 추가됩니다. 예약할 수 없는 경우 운행 시작 전에 이유를 출력합니다. 경유지를 추가하거나 순서를 변경하지 않습니다.

아래는 각 유형을 직접 선택하는 예시입니다. 같은 명령에서 `--seed 42`로 후보를 재현할 수 있습니다.

| 유형 | 실행 예시 | 확인할 동작 |
|---|---|---|
| 후방 출발 | `python3 tools/preview_alpha_visit.py --mode station --via A4 --encounter rear --seed 42 --require-encounter` | A4에서 승하차한 뒤 셔틀 뒤쪽의 A3 모형이 출발해 합류로로 이동 |
| 진입로 조우 | `python3 tools/preview_alpha_visit.py --mode station --via D2 D3 --encounter access --seed 42` | 델타에 진입하기 전에 통행 대기 |
| 연속 통과 | `python3 tools/preview_alpha_visit.py --mode landing --via A2 A3 --encounter consecutive --seed 42` | 첫 모형 이탈 후 두 번째 모형까지 기다림 |
| 통과 중 정지 | `python3 tools/preview_alpha_visit.py --mode landing --via A2 --encounter pause --seed 42` | 교차 구간에서 모형이 6초간 정지했다가 진행 |
| 동시 접근 | `python3 tools/preview_alpha_visit.py --mode station --via A2 --encounter simultaneous --seed 42` | 서로 다른 방향에서 두 모형이 접근하고 순서대로 합류 |
| 출발 지연 | `python3 tools/preview_alpha_visit.py --mode station --via A2 --encounter delayed --seed 42` | 배경 교통에서 출발을 5초 지연하며 셔틀에는 통지하지 않음 |

실행 가능한 유형은 경로와 대기 모형 수에 따라 다릅니다. 후방 출발은 스테이션의 알파 구간에서만 발생합니다. 델타를 먼저 방문하는 혼합 경로에서도 알파에서 승하차한 뒤에만 발생하며, 델타 전용 경로에서는 자동으로 다른 유형을 선택합니다. 동시 접근도 스테이션 전용입니다. 랜딩에서 연속 통과를 선택하려면 첫 구역에 도착할 모형이 두 대 이상 필요합니다. 특정 유형이 불가능하면 프로그램이 가능한 선택지를 표시합니다.

### 북단과 남단에서 고라니가 갑자기 횡단하는 경우

고라니 한 마리가 풀밭에서 나와 두 차로와 갓길을 가로지른 뒤 반대편 풀밭으로 26m 이상 계속 달립니다. 중간에 멈추거나 되돌아오지 않습니다. 횡단 방향과 위치는 시드로 정합니다. 두 명령을 한 번에 하나씩 실행하면 해당 구간만 약 28초의 시뮬레이션 시간으로 확인할 수 있습니다.

```bash
# 북단 B, 오른쪽에서 왼쪽으로
python3 tools/preview_alpha_visit.py --section deer --mode station --seed 0 --section-offset 2 --require-encounter
# 남단 I, 왼쪽에서 오른쪽으로
python3 tools/preview_alpha_visit.py --section deer --south-first --rgb --seed 42 --require-encounter
```

스테이션과 랜딩 전체 운행에서 북단(B)과 남단(I)을 지나는 구간 중 하나를 시드로 선택합니다. 가는 길과 돌아오는 길을 모두 합쳐 **한 번만** 출현합니다. 같은 도로를 여러 번 지나거나 델타 대기 경로를 추가해도 다시 뽑지 않습니다. 알파만 방문하는 경로와 다른 목적의 구간 시험에는 나타나지 않습니다.

기존 배경 교통 상황을 직접 선택해도 고라니 횡단이 추가됩니다. 고라니 횡단만 지정하려면 `--encounter deer`를 사용하세요. `--require-encounter`는 운행 결과 검사용입니다. 아래 두 명령 모두 고라니가 한 번 횡단하며, 첫 번째는 델타로 갈 때, 두 번째는 복귀할 때입니다.

```bash
python3 tools/preview_alpha_visit.py --mode landing --via D2 --seed 42 --rgb
python3 tools/preview_alpha_visit.py --mode station --via D2 --seed 0
```

셔틀은 어느 구간에서든 연속 4개 LiDAR 점군에서 작은 물체의 횡이동을 측정하고 자차 경로와 도달 시간을 비교합니다. 충돌 가능성이 있으면 차로에서 제동하고 비상등을 켭니다. 차로 점유를 관측한 뒤 반대쪽 이탈과 빈 진로를 3회 연속 확인하면 다시 출발합니다. `LiDAR small crossing approach`, `occupied`, `clear` 순서와 `Deer B` 또는 `Deer I`의 `grass exit True finished True`를 확인하세요. `--require-encounter`는 이탈, 관측 완료, 무접촉과 셔틀의 횡단 지점 통과를 검사합니다.

고라니 외형과 다리 움직임은 3인칭 시연 화면에 촬영 프레임에 맞춰 그립니다. CARLA의 물리 판정과 원본 센서에는 몸통 크기의 소형 물체가 사용됩니다. 인지는 동물 종을 구별하지 않으며 `--rgb`를 켜도 이 횡단 판단에는 LiDAR만 사용합니다. 배경의 출현 위치와 시각, 실제 이동 속도는 제동이나 재출발에 전달되지 않습니다.

### 방향지시등

좌회전과 우회전 시작점까지 경로를 따라 5m 이내로 들어온 첫 제어 프레임에서 해당 방향의 차량 방향지시등을 켭니다. 회전이 끝나면 끄며, 연속 회전에서는 다음 회전의 5m 전부터 다음 방향을 표시합니다. 교차로와 주기장에서는 35도 이상 방향이 바뀌는 회전과 유턴을 포함합니다. 중대 진입로와 북단·남단 도로 자체가 휘는 구간은 제외합니다. 승하차와 양보 시에는 비상등이 우선하며, 비상등이 꺼지면 현재 경로 위치에 맞춰 다시 표시합니다. 터미널의 `Indicator left`, `right`, `hazard`, `off`에서 상태 변화를 확인할 수 있습니다.

### 알파에서 뒤따라오는 모형과 마주 오는 모형에 양보

```bash
python3 tools/preview_alpha_visit.py --mode station --via A2 A3 --encounter overtake --seed 42 --require-encounter
python3 tools/preview_alpha_visit.py --mode station --via A2 A3 --encounter head-on --seed 42 --require-encounter
```

두 상황은 직접 지정합니다. 스테이션 경로가 A2 → A3로 시작하고 A1을 방문하지 않아야 합니다. `overtake`에서는 A2를 떠난 뒤 A1 모형이 뒤에서 따라오고, `head-on`에서는 A2로 가는 중에 A1 모형이 마주 옵니다.

셔틀은 연속 LiDAR 관측에서 구한 이동 방향과 알파 공용 직선로의 주행 방향을 비교합니다. 오른쪽에 28m 이상 이어지는 빈 갓길이 있고 거리가 충분하면 비상등을 켜고 이동해 정차합니다. 모형이 옆을 거쳐 지나가고 복귀 공간이 1초 이상 비면 차로로 돌아옵니다. `--require-encounter`는 해당 방향의 모형이 옆을 지날 때 셔틀이 오른쪽으로 3.5m 넘게 이동해 정차했는지 검사합니다. 로그에서 `LiDAR edge pass`와 실제 이동량 `shift`를 확인하세요.

시드 42로 확인한 횡이동량은 후방 추월 때 3.79m, 정면 교행 때 3.82m였습니다. 두 경우 모두 비상등을 켜고 정차한 상태에서 모형이 옆을 지나갔습니다. 공용 직선로 양방향의 갓길 진입부는 돌발 여부와 관계없이 목표 속도를 최대 3.25m/s로 제한합니다.

### 델타 랜딩 중 D2 또는 D3 추가 진입

```bash
python3 tools/preview_alpha_visit.py --mode landing --via D1 D4 --encounter delta-2 --seed 42 --require-encounter
python3 tools/preview_alpha_visit.py --mode landing --via D1 D4 --encounter delta-3 --seed 42 --require-encounter
python3 tools/preview_alpha_visit.py --mode landing --via D1 D4 --encounter delta-inbound --seed 42 --require-encounter
```

랜딩 경로가 D1 → D4로 시작해야 합니다. `delta-inbound`를 직접 지정하면 시드에 따라 방문 목록에 없는 D2 또는 D3를 택합니다. 위 경로에서 시드 42는 D2, 시드 0은 D3를 선택합니다. `delta-2`와 `delta-3`는 추가로 들어올 곳을 고정합니다. 셔틀의 승하차 지점은 그대로 유지합니다.

셔틀은 서쪽으로 접근하는 LiDAR 점군을 추적해 통로 앞에서 정차합니다. 통로 점유를 관측한 뒤, 모형이 통로를 건너고 통로가 8회 연속 비어 있는지 확인합니다. 주기 위치의 점군이 1.5초 이상 안정된 뒤에만 `LiDAR aisle clear`를 기록합니다. 복귀 공간까지 확인하고 D4로 이동합니다. `--require-encounter`는 운행을 마친 뒤 관측한 주기 위치와 실제 추가 진입 위치를 대조합니다.

### 같은 방향 합류와 갓길 양보

```bash
python3 tools/preview_alpha_visit.py --mode landing --via A1 A4 D1 D4 --encounter merge-shoulder --seed 60556223 --require-encounter
```

랜딩에서 A1 → A4로 시작할 때 직접 지정할 수 있습니다. 첫 알파 모형은 셔틀과 같은 A1 방향으로 합류하고 다음 알파 모형은 A4로 이동합니다. A1 출차 후 E12 진입부에서는 갓길 이동 여유를 위해 서행합니다. 실제 양보 방식은 LiDAR 관측과 도로 여유에 따라 결정합니다. `PULL -> HOLD`의 `shift`로 실제 횡이동을 확인합니다. `--require-encounter`는 통과와 양보 완료를 검사하며 갓길 이동을 강제하지 않습니다.

중대 출구에서는 모든 미션에서 공용 교차로 직전 약 29m를 목표 속도 1.2m/s 이하로 서행합니다. 이 제한은 배경 교통 발생 여부와 무관합니다.

이 서행 구간의 출발 차로에는 길이 6m, 폭 3.6m의 FOD 셰이커를 표시합니다. 타이어의 이물질을 털어내는 금속 격자를 표현한 시설입니다. 셔틀의 앞뒤 바퀴가 격자를 지날 때 시연 화면만 최대 1.6픽셀씩 위아래로 흔들립니다. 정차 중이거나 복귀 차로를 지날 때는 흔들리지 않습니다. 실제 타이어 충격과 이물질 제거는 물리 시뮬레이션에 포함하지 않습니다.

### 인지와 배경 교통의 분리

배경 교통은 시드에 맞춰 모형을 움직입니다. `Audit dispatch`, `Actual movement`, `Actual gate`, `HOME`은 비교용 로그이며 차량은 이 값을 받지 않습니다. 배경 교통의 출발·도착 시각, 선택된 경로, 모형 위치·속도, 예정 대수는 주행 판단에 사용하지 않습니다.

셔틀은 GNSS와 IMU로 자신의 움직임을 보정한 360도 원시 LiDAR 점군을 연속으로 비교합니다. 움직임을 확인하면 고정된 교차 지점과 셔틀의 남은 경로를 대조합니다. `LiDAR motion`의 번호는 점군을 추적하면서 붙인 번호입니다. 랜딩의 승하차 진입은 지도에 있는 주기 위치에서 1.5초 이상 안정적인 점군을 확인한 뒤 허용합니다.

중대에서 공용 교차로에 접근할 때는 돌발상황 유무와 무관하게 진입부에서 서행합니다. 이동 물체와 동선이 겹치면 비상등을 켜고 양보합니다. 센서가 여러 물체를 추적하고 있으면 해당 물체들의 이탈을 모두 확인할 때까지 기다립니다. 관측하지 못한 물체의 출발 여부나 대수는 알 수 없습니다.

- `Actual gates`는 배경 모형 중심이 계획된 교차 지점에 도달한 수입니다.
- `LiDAR confirmed passages`는 관측으로 확인된 통과 횟수의 합계입니다. 두 종류의 상황이 함께 있으면 `LiDAR traffic passages`와 `small crossings`를 별도로 출력하고 검사합니다. 센서가 모형의 고유 ID를 판별하지는 않습니다.
- `LiDAR completed yields`는 셔틀의 양보 완료 횟수입니다. 연속 통과와 동시 접근은 두 대 통과에 양보 한 번이 정상입니다.
- `--require-encounter`를 추가하면 종료할 때 실제 교차 수와 관측 수가 계획과 일치하고 양보가 완료됐는지 검사합니다. 접촉은 `Model contacts`와 `physical contacts`에서 별도로 확인하세요.

서버 없이 확인하려면 위 Python 환경에서 `python3 tools/check_sketch_encounters.py`, `python3 tools/check_sketch_routes.py`, `python3 tools/check_sketch_yield.py`를 각각 실행합니다.

## 알파 1 → 2 → 4 스테이션 LiDAR 시연

서버와 지도를 위 방법으로 준비한 뒤 같은 두 번째 터미널에서 실행합니다.

```bash
python3 tools/preview_alpha_visit.py --mode station --alpha-tour --seed 2655757914
```

이 옵션에서는 모형 내부에 CARLA 물리 도형을 함께 배치합니다. 도형은 외관을 근사하므로 접촉 센서와 모형 외곽 겹침을 따로 확인합니다. 출발 후보와 시점, 이동 속도는 시드에 따라 결정합니다. 장애물 판단에는 차량의 360도 비시맨틱 LiDAR 원본 점군을 사용합니다. 자차 GNSS와 IMU로 자차 움직임을 보정하며 출발 전에 지도에서 오른쪽 갓길 폭을 계산합니다. 오른쪽 아래 LiDAR 평면도는 차량 전방이 위쪽이며, 안쪽 원은 36m, 바깥 원은 72m입니다. 차량을 중심으로 360° 전체를 표시합니다. 3인칭 카메라는 화면 표시 전용입니다.

터미널에서 LANE → PULL → HOLD → RETURN → LANE 순서, LiDAR completed yields, Model contacts와 physical contacts를 확인합니다. 승하차 정차는 STOP 0~2, 중대 복귀는 STOP 3으로 기록합니다. 센서 판정 단위 시험은 `python3 tools/check_sketch_yield.py`로 실행합니다.

### 교차 구간에 들어가기 전 양보

LiDAR로 이동을 확인한 시점에 교차 지점까지 36m 넘게 남고 오른쪽에 연속 28m의 여유 공간이 있으면 갓길 이동을 시도합니다. 조건을 만족하지 못하면 차로에서 정지합니다. 주행 방향 가까이에 장애물이 있으면 이동 여부와 무관하게 LiDAR 거리로 감속·제동합니다.

교차 구역 점유와 이탈을 관측하고 복귀 공간이 1초 이상 비었는지 확인합니다. 추적하던 물체를 놓친 경우 단순히 시간이 지났다고 출발하지 않습니다. 인식이 끊기거나 서로 가리면 대기가 길어질 수 있습니다.

### 정차 후 주기장 재확인

```bash
python3 tools/preview_alpha_visit.py --mode landing --via A1 D2 D3 --seed 42 --require-encounter
```

커브를 돌 때 주기된 모형의 일부만 보이면 LiDAR 점군의 중심이 움직일 수 있습니다. 알파와 델타에서 공통으로, 셔틀이 정지한 뒤 접근 물체의 마지막 관측 위치가 지도상의 주기 위치나 이글루 안에 있으면 `RECHECK BAY`를 표시합니다. 일반 추적은 6점 이상으로 시작합니다. 정차 후에는 같은 주기 위치에서 3점 이상이 1.6m 이상에 걸쳐 보이고 점군의 범위가 3초 이상 안정적으로 유지되는지 확인합니다. 관측이 끊기거나 다시 움직이면 확인 시간이 초기화됩니다. 이미 교차 구간을 점유했거나 델타 통로에 진입 중인 물체에는 이 해제 조건을 적용하지 않습니다.

정차가 확인되면 `CHECK CLEAR` 단계에서 1초 이상 복귀 공간을 확인합니다. 차로 안에서 멈춘 경우에는 앞쪽 32m의 실제 경로를 따라 커브 안쪽까지 확인합니다. 오인식이 해제되면 `LiDAR stationary in stand`를 기록하고 약 10m 동안 목표 속도를 2m/s 이하로 제한합니다. 이때 통과나 양보 횟수는 증가하지 않습니다. 점군이 주기 위치 안에서 계속 보이는 동안 같은 경보의 반복을 억제합니다. 점군이 주기 위치 밖으로 나오거나 관측 근거가 사라지면 다시 접근을 판별합니다. 근거리 장애물 제동은 계속 작동합니다.

### 델타 주기장 내 양보

```bash
python3 tools/preview_alpha_visit.py --mode station --via D2 D4 --seed 42
```

북단으로 들어가 델타 2에서 승하차하고 델타 4로 이동할 때, 델타 3의 출발 경로와 교차합니다. 델타 2와 4 사이는 같은 직선을 따라 이동하며 교차 지점 전에 비상등을 켜고 기다립니다. 차량 LiDAR로 이동을 확인한 뒤 지도상의 교차 구역에서 점유와 이탈, 빈 공간을 확인하고 진행합니다. 델타 4에서 승하차한 뒤 주기장 끝에서 크게 돌아 남단으로 복귀합니다. 방문 번호가 오름차순 또는 내림차순이면 이글루 사이에 유턴이 없습니다. 방문 순서가 반대로 바뀌면 주기장 끝에서 방향을 바꿉니다.

### 외곽 도로 속도와 델타 진출입

스테이션은 델타 첫 방문 지점과 마지막 방문 지점에 맞춰 회전 위치를 결정합니다. 예를 들어 `--mode station --via D2 D3`에서는 델타 1과 4 앞을 지나지 않고 2와 3 사이를 직진합니다. 경유 순서를 반대로 지정할 수도 있습니다. 돌발상황을 목적으로 경로를 연장하지 않습니다.

북단과 남단의 순항 목표는 40km/h입니다. 기본적으로 도로 양 끝 85m에서 20km/h와 40km/h 사이를 부드럽게 전환합니다. 북단 B에서 델타로 진입할 때는 출구 105m 전부터 감속합니다. 출구 45m 전부터 추가로 감속해 20m 전에는 목표 속도를 9km/h로 낮춥니다. 교차로 중심선에서 통과 폭의 절반 5.4m, 셔틀 중심부터 모서리까지 약 2.74m, 여유 3.5m를 뺀 위치까지 이 목표 속도 제한을 유지합니다. 이 위치는 서행 범위를 정하는 기준이며, 실제 정지 여부는 센서 관측에 따라 결정합니다. 곡률과 장애물에 따른 더 낮은 속도 제한이 우선합니다. 터미널의 Ring 출력에서 mean은 진출입 포함 평균, middle은 도로 양 끝 85m를 제외한 평균, exit는 출구 속도입니다.

### 남단으로 델타 진입 후 북단으로 알파 복귀

```bash
python3 tools/preview_alpha_visit.py --mode station --via D4 A2 A3 --south-first --require-encounter --seed 2652359219
```

`--south-first`는 중대에서 델타로 출발하는 첫 구간을 남단으로 지정합니다. 다음 목적지 알파 2는 북단으로 연결됩니다. `--require-encounter`는 실제 교차와 LiDAR 확인, 양보 완료를 검사합니다. 실제 양보 완료는 종료 로그의 `LiDAR completed yields`로 확인합니다.
