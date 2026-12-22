# InfraCoop-EmergencyResponse

인프라 협력 자율주행 비상조치 SW

- (사업명) 자율주행 기술개발 혁신사업
- (총괄) 자율주행 인지/판단/제어 지능 SW 개발
- (세부4) 커넥티드 자율주행 서비스 엣지 AI 요소 기술개발

![overview](docs/images/overview.png)

## 개요

도로 인프라(RSU·엣지 서버)와 자율주행 차량(OBU)이 **양방향 V2I 통신**으로 공사구간 비상 상황을 함께 처리하는 과정을 시나리오 기반으로 재현하는 SW 입니다.

- 인프라는 공사구간 정보와 인프라 카메라로 감지한 객체(차량이 보지 못하는 대향차·작업자, 등록 구간 밖으로 나온 라바콘)를 차량에 방송합니다.
- 차량이 회피를 요청하면 인프라가 **회피경로를 생성해 내려 주고**, 차량이 움직이는 동안 1초마다 현재 위치에서 다시 생성해 갱신합니다. 대향 차로 침범이 위험하면 **진입 보류(HOLD)** 를 지시합니다.
- 차량은 받은 경로를 자체 검증한 뒤 추종하고, 통과 결과를 인프라에 보고합니다.
- 응답이 없거나(통신 두절) 인프라가 경로를 취소하면 차량은 **최소위험조치(MRM)** 로 공사구간 앞 자기 차로에 정지하고, 그 사실을 인프라에 알려 인프라가 정지 차량 경보를 방송합니다.
- 인프라 정보를 하나도 받지 못한 채(인프라 서버 미실행·주소 오류 등) 공사구간에 다가가면, 차량 자체 전방 센서(45 m)가 자기 차로의 장애물을 보고 `ONBOARD_OBSTACLE` MRM 으로 정지합니다. 차량 단독으로는 회피하지 않으며, 인프라가 살아나면 재요청으로 이어갑니다.

지도·전역 경로 계획 없이 직선 2차로(편도 1차로 + 대향 1차로)와 3지 교차로(S5)에서 동작하며, Python 표준 라이브러리만 사용합니다.

## 대표 사진

| 공사구간 | 인프라 시스템과 차량 |
|---|---|
| ![field zone](docs/images/field_zone.jpg) | ![field infra](docs/images/field_infra.jpg) |

## 시나리오

| ID | 이름 | 내용 | 결과 |
|---|---|---|---|
| S1 | Basic Avoidance | 공사구간 정보 수신 → 회피 요청 → 인프라 회피경로 → 검증·추종 → 차로 복귀 | 회피 완료 |
| S2 | Oncoming Traffic Hold | 차량 시야 밖 대향차 3대를 인프라가 감지, 침범 시간대가 겹쳐 HOLD 지시 → 대향차 통과 후 경로 수신 | 대기 후 회피 완료 |
| S3 | V2I Link Loss -> MRM | 공사구간 정보 수신 뒤 통신 두절, 요청 3회 무응답 | MRM → 공사구간 앞 정지(MRC) |
| S4 | Worker Intrusion -> Cancel | 회피 시작 직후 작업자가 회피 통로에 진입, 인프라가 경로 취소 | MRM 정지 → 작업자 이탈 후 재요청 → 회피 완료 |
| S5 | Intersection Drivable Space | 공사구간이 대향 차로 일부까지 막고, 맞은편(북측)에 3지 교차로. 지도 도로 경계 안에서는 지나갈 폭이 모자람 | 인프라가 교차로 입구를 주행 가능 공간으로 인식해 **그만큼 넓어진 폭으로 우회**(오프셋 약 5 m) |

시뮬레이터는 실제 값으로 충돌을 판정해, **연석·공사구간·대향차·작업자와 부딪히면 그 순간 시뮬레이션을 멈춥니다**(화면에 `COLLISION` 표시, 차량 카드 `Crashed`). 라바콘 접촉·작업자 근접(0.5 m 미만)·횡가속도 초과는 위반으로 기록만 하고 계속 진행합니다.

## 시스템 구조

```mermaid
flowchart LR
  subgraph RSU["Infrastructure (RSU / Edge server)"]
    P[Edge perception<br/>oncoming vehicles · workers]
    H[Hazard manager<br/>work zone · alerts]
    A[Avoidance path planner<br/>candidates · fusion · verification]
    M[Path monitor<br/>cancel on new conflict]
  end
  subgraph OBU["Vehicle (OBU / on-board planner)"]
    S[Emergency state machine]
    V[Path validator]
    C[Pure-pursuit · speed control]
  end
  H -- HAZARD_NOTICE --> S
  S -- AVOID_REQUEST --> A
  A -- AVOID_RESPONSE PATH / WAIT / REJECT --> V
  V -- AVOID_ACK --> M
  M -- AVOID_CANCEL --> S
  S -- AVOID_DONE / MRM_NOTICE --> H
  S -- VEH_STATUS 10 Hz --> M
```

## 회피경로 기능 비교 (RSU PLANNER)

화면 위쪽 **RSU PLANNER** 체크박스로 인프라 회피경로 생성 기능을 하나씩 끄고 켤 수 있습니다. 바꾸면 시나리오가 처음부터 다시 돌고, 모든 기능을 켰을 때의 **기준 경로(REFERENCE, 흰 점선)** 가 함께 그려집니다. 오른쪽 **SAFETY MONITOR** 는 시뮬레이터가 실제 값으로 잰 공사구간·라바콘·작업자·대향차 간격, 도로 경계 여유, 횡가속도를 보여 주고, 위반하면 화면에 표시합니다.

| 기능 | 켜면 | 끄면 (예) |
|---|---|---|
| Map Road Boundary | 지도 도로 경계(연석) 안에서만 경로 생성 | 인프라가 인식한 도로면(경계 여유 0.3 m)으로 대신 판단. **Infra Drivable Space 까지 끄면** 경계 정보가 없어 S1 에서 오른쪽 도로 밖으로 우회 → 연석 충돌(시뮬레이션 종료) |
| Infra Drivable Space | 인프라가 인식한 주행 가능 공간 반영: 도로면·교차로 입구는 주행 가능, 라바콘·작업자는 주행 불가 | S5: 지도 경계 안에서는 폭이 모자라 `REJECT` → 차량 MRM 정지, S1: 등록 구간 밖 라바콘 접촉 |
| Oncoming Prediction | 대향차 위치를 시간축으로 예측해 겹치면 HOLD | S2: 대기 없이 진입 → 대향차 충돌(시뮬레이션 종료) |
| Dynamics Limits | 곡률·횡가속도 한계, 승차감 비용 | S1: 짧고 급한 경로(7 m/s²) → **차량이 검증에서 거절** → MRM |
| Candidate Fusion | 같은 방향 가능 후보를 비용 가중 평균 | 최저 비용 후보 하나만 사용 |

```bash
python main.py --scenario S2 --disable oncoming_prediction       # 화면에서 바로 비교
python main.py --headless --scenario S1 --disable road_boundary,drivable_space  # 결과 JSON 의 crash
```

**S5 교차로 — Infra Drivable Space 켬 / 끔**

| on: 교차로 입구 쪽 공간까지 써서 통과 | off: 지도 경계 안 폭 부족 → REJECT → MRM 정지 |
|---|---|
| ![junction on](docs/images/feature_junction_on.png) | ![junction off](docs/images/feature_junction_off.png) |

| Map Road Boundary + Infra Drivable Space off (연석 충돌) | Infra Drivable Space off (S1 라바콘) |
|---|---|
| ![road](docs/images/feature_road_boundary.png) | ![drivable](docs/images/feature_drivable_space.png) |
| **Oncoming Prediction off (S2)** | **Dynamics Limits off** |
| ![oncoming](docs/images/feature_oncoming_prediction.png) | ![dynamics](docs/images/feature_dynamics_limits.png) |

차량 상태 전이: `Cruise → Hazard Aware → Requesting Path → (Hold) → Avoiding → Returning to Lane → Cruise`, 비상 시 `→ MRM → MRC (Stopped)` 후 인프라가 살아 있으면 재요청으로 복귀합니다.

## 인프라 회피경로 생성

1. 자차 위치·속도와 공사구간 폴리곤으로 대상 구간을 정합니다.
2. 좌·우 횡방향 목표 오프셋(±1.75–5.0 m) × 진입/복귀 길이(8–30 m) × 구간 안쪽 당김(0·6 m) 조합으로 **후보 392개**를 만듭니다. 각 후보는 5차 다항식(quintic) 횡이동 곡선이고, 곡률에 맞춘 통과 속도(2.5–5.5 m/s, 횡가속도 한계 기준)를 함께 갖습니다.
3. 후보마다 검사합니다.
   - 공사구간 여유(차체를 원 3개로 근사), 곡률, 횡가속도
   - 도로 경계: 지도 차로 안이거나, 인프라가 주행 가능으로 인식한 교차로 입구 영역 안이어야 함(차체 꼭짓점·변 중점 기준)
   - 인프라가 인식한 라바콘·작업자
   - 대향 차로를 침범하는 구간에서 시간축으로 예측한 대향차와의 종방향 간격(상대속도 × 시간여유 포함)
4. 가능한 후보에 비용(오프셋·승차감·여유·길이·대향 차로 점유 거리·감속 시간)을 매기고, 같은 방향 후보들을 비용 가중 평균해 경로 하나로 합칩니다. 합친 경로를 다시 검사하고, 통과하지 못하면 최적 후보 하나를 씁니다.
5. 가능한 후보가 없는데 원인이 대향차·작업자뿐이면 `WAIT`(정지 위치·재요청 시각 포함), 기하적으로 불가능하면 `REJECT` 를 보냅니다.
6. 경로를 할당한 뒤에도 차량 상태(10 Hz)를 받을 때마다 남은 경로를 재검사하고, 차량이 진입 확정 지점 전이면 새 위험이 생겼을 때 `AVOID_CANCEL` 을 보냅니다.
7. 차량이 공사구간을 지날 때까지 1초마다 현재 위치에서 후보를 다시 만들어 `AVOID_UPDATE` 로 갱신합니다. 횡이동 중(진입·복귀)에는 갱신하지 않고, 진입 전 직진 구간과 대향 차로 위에서만 갱신해 경로가 끊기지 않게 합니다. 차량은 갱신 경로도 같은 방식으로 검증합니다.

## V2I 메시지

UDP 위 JSON (`proto: "ICER/1.0"`, `seq`, `t`, `src` 공통 필드).

| 메시지 | 방향 | 주요 필드 |
|---|---|---|
| `VEH_STATUS` | V→I, 10 Hz | `ego{x,y,yaw,v}`, `state`, `path_id` |
| `HAZARD_NOTICE` | I→V, 1 Hz | `zones[]`, `objects[]`(인프라 감지 객체), `alerts[]` |
| `AVOID_REQUEST` | V→I | `req_id`, `reason`, `ego`, `dims` |
| `AVOID_RESPONSE` | I→V | `status` PATH/WAIT/REJECT, `points[[x,y,v]]`, `hold_x`, `commit_x`, `retry_after`, `blockers`, `candidates[]` |
| `AVOID_UPDATE` | I→V, 1 Hz | `path_id`, `rev`, `points`, `candidates[]` (주행 중 재생성) |
| `AVOID_ACK` | V→I | `path_id`, `result` ACCEPTED/REJECTED, `reason` |
| `AVOID_CANCEL` | I→V | `path_id`, `reason`, `blockers` |
| `AVOID_DONE` | V→I | `path_id`, `result` |
| `MRM_NOTICE` | V→I | `reason`, `stop_x`, `ego` |

차량 쪽 시간 제한: 응답 1 s × 재요청 3회, 인프라 방송 3 s 끊김 = 통신 두절. 차량 경로 검증: 시작점 일치, 곡률 0.3 1/m, 횡가속도 3.5 m/s², 공사구간 침범.

## 실행

### 실행파일 (Windows)

[Releases](../../releases) 에서 내려받습니다.

| 파일 | 용도 |
|---|---|
| `InfraCoop-EmergencyResponse.exe` | 화면 (차량 + 내장 인프라, 한 PC) |
| `InfraCoop-CLI.exe` | 인프라 서버 단독 실행, 화면 없는 시험 |

### Python

Python 3.8 이상, 추가 패키지 없음.

```bash
python main.py                        # 화면, S1
python main.py --scenario S2 --autostart --speed 4
python main.py --list                 # 시나리오 목록
python main.py --headless --all       # 화면 없이 4개 시나리오 실행, 결과 JSON 출력
python -m unittest discover -s tests  # 시험
```

### 두 PC 로 나눠 실행 (인프라 / 차량)

```bash
# 인프라 PC
python main.py --role infra --scenario S2 --bind 0.0.0.0:47100
# 차량 PC
python main.py --role vehicle --infra <인프라 PC IP>:47100 --scenario S2
```

두 PC 는 같은 시나리오를 선택합니다. 끌 기능은 인프라 쪽에 `--disable` 로 줍니다. 차량 쪽 배속은 4× 이하를 권장합니다(응답 대기 1 s 가 배속만큼 짧아집니다). 인프라는 차량이 보내는 시각(`t`)으로 시나리오 객체를 갱신합니다. 방화벽에서 UDP 47100(인프라)과 차량 수신 포트를 열어 둡니다.

### 화면

- **SCENARIO**: S1–S5 선택. **Run / Pause / Reset**, **SPEED** 1×–8×, **Candidates**(인프라 후보 경로 표시)
- **RSU PLANNER**: 회피경로 생성 기능 켜기/끄기 (위 "회피경로 기능 비교")
- 주행 화면: 공사구간, 등록 구간 밖 라바콘, 도로 밖(OFF-ROAD), 3지 교차로와 인프라 주행 가능 공간(초록), RSU 감지 범위, 인프라 회피경로(청록)와 후보(초록 가능 / 붉은색 불가), 기준 경로(흰 점선), 차량이 거절한 경로(붉은 점선), MRM 경로(보라 점선), 정지선, 인프라가 감지한 대향차·작업자, 안전 위반 지점(✕), 충돌 시 `COLLISION` 표시, 오가는 메시지
- **V2I MESSAGE SEQUENCE**: 최근 20 s 동안 차량↔RSU 메시지 화살표(손실은 ✕)
- **VEHICLE STATE TIMELINE**: 차량 상태와 요청·응답·취소·MRM·완료 시점
- 오른쪽 카드: 차량 / 인프라(통신 포함) / SAFETY MONITOR, 이벤트 기록

### 빌드

```bash
tools\build_exe.bat      # Windows → dist\*.exe
./tools/build_exe.sh     # Linux   → dist/*
```

## 폴더 구조

```
main.py                    실행 진입점 (CLI 옵션)
infracoop/
  geometry.py              곡선·폴리곤·차체 근사·경로
  scenario.py              도로·교차로·공사구간·시나리오 S1–S5, 시나리오 객체 갱신
  link.py                  UDP JSON 메시지 송수신, 통신 두절 모사
  infra/planner.py         인프라 회피경로 생성 (후보 생성·검사·가중 융합·재검사)
  infra/edge.py            인프라 엣지 노드 (방송, 요청 처리, 경로 감시·취소, MRM 지원)
  vehicle/agent.py         차량 비상조치 상태기계, 경로 검증, MRM
  vehicle/control.py       자전거 모델, Pure Pursuit, 속도 제어
  sim.py                   시뮬레이션 진행·안전 지표·충돌 판정
  ui.py                    화면 (tkinter)
tests/                     시나리오·플래너 시험
tools/                     실행파일 빌드
```

## 사용자 시나리오

`--scenario-file my.json` 으로 기본값(`infracoop/scenario.py` 의 `BASE`)을 덮어쓴 시나리오를 실행할 수 있습니다 (`--headless`, `--role infra`).

```json
{
  "name": "custom",
  "vehicles": [{"id": 1, "x": 260, "y": 3.5, "vx": -9, "length": 4.8, "width": 1.9}],
  "workers": [],
  "network": {"loss_after": null, "loss_until": null},
  "duration": 60
}
```

## License

MIT License — [LICENSE](LICENSE)

## Acknowledgement

이 SW 는 과학기술정보통신부 자율주행 기술개발 혁신사업의 지원을 받아 개발되었습니다.
