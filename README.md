# HearSafe (구 DOA Sensor Node)

<p align="center"><img src="docs/images/hearsafe-glasses-frame.jpg" width="420" alt="HearSafe prototype: four INMP441 microphones on a glasses frame with the ESP32-S3 on the temple"></p>

*안경 프레임 십자 배열 프로토타입 — 마이크 4개(INMP441)와 ESP32-S3 / Glasses-frame prototype: four INMP441 mics in a cross with the ESP32-S3.*

청각장애인 위험 소리 방향 감지 웨어러블. ESP32-S3와 INMP441 마이크 4개를 안경 프레임에
십자 배열로 장착해 소리 방향을 360° 추정(TDOA + GCC-PHAT)하고, IMU로 착용자가 고개를
돌려도 방향을 세계좌표로 유지하며, YAMNet으로 소리 종류(화재경보·경적·사이렌 등)를
분류해 방향과 함께 대시보드에 표시합니다. 배경·원리·실측 성과·개발 과정의 상세 기록은
[`docs/factsheet.md`](docs/factsheet.md)를 참고하세요.

2026년 7월에 개인 프로젝트로 혼자 개발했습니다. 아래 협업 규칙과 온보딩 자료는 이후 합류를 준비하던 팀원들을 위해 마련한 것입니다.

## 주요 동작 영상

썸네일을 누르면 YouTube에서 재생됩니다. 왼쪽은 안경을 쓴 모습, 오른쪽은 대시보드 화면입니다.

### 1. 소리 분류와 방향 표시

<a href="https://www.youtube.com/watch?v=MEecb43ZA3k"><img src="https://img.youtube.com/vi/MEecb43ZA3k/maxresdefault.jpg" width="560" alt="시연 영상 1: 자동차 경적을 분류하고 방향을 표시하는 장면"></a>

▶ [DOA & YAMNet-based Hazardous Sound Detection Demo](https://www.youtube.com/watch?v=MEecb43ZA3k) (0:20)

| ① 소리 감지와 종류 분류 | ② 방향 표시 | ③ 화면 초기화 |
| --- | --- | --- |
| <img src="docs/images/demo/horn-1-classify.jpg" alt="오른쪽에서 난 자동차 경적이 빨간 칸으로 표시된 대시보드"> | <img src="docs/images/demo/horn-2-direction.jpg" alt="고개를 돌린 뒤 표시 칸이 오른쪽 위로 옮겨간 대시보드"> | <img src="docs/images/demo/horn-3-idle.jpg" alt="소리 대기 상태로 돌아간 대시보드"> |
| 오른쪽에서 난 경적을 감지하고 AI가 종류를 "자동차 경적"으로 분류합니다. | 고개를 돌리면 IMU가 회전량을 재고, 표시 칸이 소리가 난 방향을 따라 움직입니다(기기 방향 167° → 141°). | 표시는 기본값 3초에 걸쳐 사라지고 대기 상태로 돌아갑니다. |

### 2. 커스텀 소리 등록

<a href="https://www.youtube.com/watch?v=w3OF8hbEamE"><img src="https://img.youtube.com/vi/w3OF8hbEamE/maxresdefault.jpg" width="560" alt="시연 영상 2: 밥솥 취사 완료음을 등록하고 인식하는 장면"></a>

▶ [Registering a Custom Sound (Rice Cooker)](https://www.youtube.com/watch?v=w3OF8hbEamE) (1:07)

| ① 소리 등록 | ② 소리 녹음 | ③ 등록한 소리와 방향 표시 |
| --- | --- | --- |
| <img src="docs/images/demo/custom-1-name.jpg" alt="등록할 소리 이름에 쿠쿠를 입력하는 창"> | <img src="docs/images/demo/custom-2-record.jpg" alt="쿠쿠 소리를 녹음 중인 대시보드"> | <img src="docs/images/demo/custom-3-recognize.jpg" alt="쿠쿠 소리를 인식해 방향과 함께 알리는 대시보드"> |
| "소리 등록"을 누르고 이름과 위험 여부를 정합니다. | 밥솥(쿠쿠) 취사 완료음을 6초 동안 들려줍니다. 그중 에너지가 가장 큰 1초만 지문으로 저장하며 재학습은 하지 않습니다. | 같은 소리가 다시 나면 등록한 이름과 방향을 함께 표시합니다. |

> 영상 자막에 나오는 벨트 진동 알림은 계획 중인 기능이며, 이 저장소의 코드에는 아직 들어 있지 않습니다([로드맵](docs/factsheet.md#8-확장-로드맵)).

## 시스템 구성과 동작 원리

### 시스템 구조

```mermaid
flowchart LR
    subgraph NODE["안경 노드 (ESP32-S3)"]
        MIC["INMP441 ×4<br/>48kHz I2S 수신"] --> DOA["온셋 정렬 + GCC-PHAT<br/>TDOA → 방향각 φ"]
        IMU["MPU-9250 계열 IMU<br/>yaw 적분"] --> EVT["방향 이벤트<br/>φ + 발생 시점 yaw"]
        DOA --> EVT
        MIC --> AUD["16kHz 오디오"]
    end
    subgraph PC["PC (serve.py 중계 서버)"]
        YAM["YAMNet 분류<br/>521클래스 + 커스텀 지문"] --> FUSE["방향 × 종류 융합<br/>최근 2초 이내 이벤트"]
    end
    subgraph UI["브라우저 대시보드"]
        DASH["doa-compass.html<br/>PC · 태블릿 · 폰 동시 시청"]
    end
    EVT -->|"WiFi TCP 9000 · JSON"| FUSE
    AUD -->|"같은 연결 · 약 46KB/s"| YAM
    FUSE -->|SSE| DASH
```

WiFi를 쓸 수 없을 때는 같은 JSON을 USB 시리얼(921600bps)로 내보냅니다.

하나의 소리 입력이 **방향(DOA)** 과 **종류(AI 분류)** 로 나뉘어 병렬로 처리된 뒤 하나의 결과로 합쳐집니다. 마이크로초 단위 시간차를 다루는 방향 계산은 기기에서, 연산량이 큰 AI 분류는 PC에서 맡습니다.

### 1. TDOA (도착 시간 차이)

![TDOA 원리: 마이크 쌍의 시간차를 축 성분으로 바꾸고 atan2로 방향각을 합성](docs/images/principle/tdoa.svg)

마이크가 십자(+)로 놓여 있어 X쌍과 Y쌍에서 각각 1축 시간차를 구하고, 두 축의 벡터를 `atan2`로 합성해 360° 평면각을 얻습니다. 17cm 간격, 48kHz에서 물리적으로 가능한 최대 시간차는 ±23.8샘플입니다. 시간차는 0.125샘플(2.6µs) 격자로 찾은 뒤 포물선 보간으로 더 세밀하게 구합니다.

<details>
<summary>코드: 축별 시간차 → 2D 방향각</summary>

[`src/main.cpp` 844–861행](https://github.com/changhoon-yoon/hearsafe/blob/ce9cac9b443937fa70bcd24b217a72a8a37ba7ed/src/main.cpp#L844-L861) 요약

```cpp
// 성분: sin(theta) = tau * c / d.   +sx = 왼쪽 성분,  +sy = 위 성분
float sx = 0, sy = 0;
if (hX) sx = (evLagX / (float)SAMPLE_RATE) * SOUND_SPEED / MIC_SPACING_M;
if (hY) sy = (evLagY / (float)SAMPLE_RATE) * SOUND_SPEED / MIC_SPACING_Y;

if (hX && hY) {
  float vectorNorm = sqrtf(sx * sx + sy * sy);
  if (vectorNorm >= VECTOR_MIN_NORM && vectorNorm <= VECTOR_MAX_NORM) {
    // 0°=오른쪽, 90°=위, 반시계 → x축에 -sx. wrapPhi()가 장착 회전을 보정
    float phi = wrapPhi(atan2f(sy, -sx) * 180.0f / PI);
    ...
```

</details>

### 2. GCC-PHAT + 온셋 정렬

![일반 상관, GCC-PHAT, 온셋 정렬 비교 개념도](docs/images/principle/gcc-phat-onset.svg)

*개념도이며 실측 파형이 아닙니다.*

- **GCC-PHAT**: 실내에서는 반사음이 직접음보다 커질 수 있어, 에너지가 큰 쪽을 고르는 일반 상관은 방향을 잘못 잡습니다. 주파수별 크기를 1로 맞추고 위상만 쓰면 시간차가 일관된 직접음 쪽에 피크가 생깁니다. 대역은 550~2600Hz로 제한합니다.
- **온셋 정렬**: 직접음은 반사음보다 먼저 도착합니다. 1.33ms 블록 에너지로 소리가 시작된 지점을 찾고, 그 직후 5.3ms 창만 상관 계산에 씁니다.

<details>
<summary>코드: 온셋(직접음) 탐지</summary>

[`src/main.cpp` 459–477행](https://github.com/changhoon-yoon/hearsafe/blob/ce9cac9b443937fa70bcd24b217a72a8a37ba7ed/src/main.cpp#L459-L477)

```cpp
int s0 = 0, wlen = n;
if (st.blockFloor > 0) {
  float th = ONSET_RATIO * st.blockFloor;
  for (int b = 0; b < nb; b++) {
    if (be[b] >= th) {
      if (b > 0 || wasQuiet) {
        int start = b * ONSET_BLK - ONSET_PRE;
        if (start < 0) start = 0;
        int len = ONSET_WIN;
        if (start + len > n) len = n - start;
        if (len >= 160) { s0 = start; wlen = len; out_onset = true; }
      }
      break;
    }
  }
}
```

</details>

<details>
<summary>코드: GCC-PHAT 위상 정규화</summary>

[`src/main.cpp` 479–540행](https://github.com/changhoon-yoon/hearsafe/blob/ce9cac9b443937fa70bcd24b217a72a8a37ba7ed/src/main.cpp#L479-L540) 중 일부

```cpp
// L→실수부, R→허수부로 채워 복소 FFT 1회로 두 채널 스펙트럼을 동시에 얻는다.
for (int i = 0; i < wlen; i++) { fftRe[i] = L[s0 + i]; fftIm[i] = R[s0 + i]; }
for (int i = wlen; i < FFT_N; i++) { fftRe[i] = 0; fftIm[i] = 0; }
fft(fftRe, fftIm);

for (int k = PHAT_K_LO; k <= PHAT_K_HI; k++) {
  float ar = fftRe[k],         ai = fftIm[k];
  float br = fftRe[FFT_N - k], bi = fftIm[FFT_N - k];
  float XLr = 0.5f * (ar + br), XLi = 0.5f * (ai - bi);
  float XRr = 0.5f * (ai + bi), XRi = 0.5f * (br - ar);
  float Gr = XLr * XRr + XLi * XRi;
  float Gi = XLr * XRi - XLi * XRr;
  float mag = sqrtf(Gr * Gr + Gi * Gi);
  if (mag < 1e-6f) continue;
  phatUr[used] = Gr / mag;   // 크기를 버리고 위상만 남긴다
  phatUi[used] = Gi / mag;
  phatK[used] = k;
  used++;
}
```

</details>

### 3. 방향 + IMU + AI 분류 융합

```mermaid
flowchart LR
    S["소리 입력<br/>마이크 4개"] --> D["방향 추정<br/>TDOA · GCC-PHAT"]
    S --> C["종류 분류<br/>YAMNet"]
    D --> I["IMU 보정<br/>고개 회전 반영"]
    I --> R["결과<br/>예: 자동차 경적 · 오른쪽"]
    C --> R
```

- **IMU 보정**: 마이크가 안경에 붙어 있어 고개를 돌리면 측정 기준도 함께 돌아갑니다. 자이로 Z축을 적분한 yaw를 방향 이벤트에 함께 실어 보내고, 대시보드는 `φ + 발생 시점 yaw − 현재 yaw`로 표시 위치를 계산합니다. 그래서 고개를 돌려도 표시가 소리 난 쪽을 계속 가리킵니다.
- **드리프트 대응**: 자이로만 쓰므로 오차가 쌓일 수 있습니다. 약 2초 동안 변동 폭이 1dps 미만이면 정지로 보고 바이어스를 갱신하며, 대시보드의 영점 버튼으로 정면을 다시 잡을 수 있습니다.
- **분류 융합**: YAMNet이 0.975초 창을 0.5초마다 분류하고, 서버가 최근 2초 안의 방향 이벤트와 묶어 위험 소리는 `alert`, 일반 소리는 `sound`로 보냅니다.

## 제작 부품과 완제품

### 기구 부품

| ① 마이크 지지대 (Mic Supporter) | ② 3D 프린트 안경 프레임 |
| --- | --- |
| <img src="docs/images/hardware/cad-mic-supporter.jpg" height="220" alt="ㄷ자 모양 마이크 지지대 CAD"> | <img src="docs/images/hardware/cad-glasses-frame.jpg" height="220" alt="안경 프레임 CAD"> |
| 마이크를 프레임에 고정하는 ㄷ자 부품 | 사용자 착용용 프레임 |

### 전자 부품

| 구분 | 부품 | 수량 | 역할 | 연결 |
| --- | --- | --- | --- | --- |
| MCU | ESP32-S3-WROOM-1 N16R8 | 1 | 방향 계산, WiFi 스트리밍 | USB 5V |
| 마이크 | INMP441 (I2S MEMS) | 4 | X쌍·Y쌍 소리 수신 | X쌍 GPIO4/5/6, Y쌍 GPIO15/16/17 |
| IMU | MPU-9250 계열 | 1 | 고개 회전(yaw) 측정 | I2C GPIO8(SDA)/9(SCL) |

핀 설정은 [`include/pins.h`](include/pins.h), 배선표는 [`docs/wiring.html`](docs/wiring.html)에 있습니다.

### 완제품

<img src="docs/images/hardware/assembled-labeled.jpg" width="640" alt="조립을 마친 안경: 마이크 4개, 지지대, 프레임, IMU, ESP32-S3 위치 표시">

## 개발 고충

### 1. 왜 상용품을 사지 않고 직접 만들었나

상용 마이크 배열 모듈은 SDK 호출 한 줄로 방향값을 줍니다. 직접 만들면서는 I2S 2포트 4채널 수신 → 1024점 FFT 자체 구현 → GCC-PHAT 상관 → 서브샘플 보간까지 모두 저수준에서 설계해야 했습니다. 대신 얻은 것은 다음과 같습니다.

| | 상용 모듈 | 직접 제작 |
| --- | --- | --- |
| 비용 | 약 11만 원 (비교한 제품, VAT 포함 115,500원) | 약 2만 원 (마이크 4개 + ESP32-S3) |
| 기능 확장 | 방향값을 받아 쓰는 구조라 내부를 바꾸기 어려움 | 온셋 정렬, few-shot 커스텀 소리 등록, IMU 융합을 직접 추가 |
| 마이크 배치 | 기판에 고정 | 안경 형태에 맞춰 배치 |

### 2. 배선 길이

<img src="docs/images/hardware/mic-pairs.jpg" width="420" alt="대각선으로 마주 보는 마이크 두 쌍을 표시한 안경 사진">

시간차를 재는 두 마이크는 샘플 시각이 같아야 하므로 한 쌍이 같은 I2S 버스(클럭)를 공유해야 합니다. 그런데 한 쌍은 안경의 대각선 끝에 떨어져 있어, 클럭선과 데이터선이 프레임을 돌아가며 길어졌습니다. 양산 단계에서는 PCB로 옮겨 해결하는 것이 목표입니다.

### 3. 실측으로 찾은 문제들

잔향 때문에 무너진 원거리 방향, 책상 진동이 만든 가짜 방향, 3.3V와 데이터선의 간헐 쇼트 같은 문제는 증상·원인·해결을 [`docs/factsheet.md` 6장](docs/factsheet.md#6-개발-여정--문제-발견과-해결-발표-차별화-포인트)에 정리했습니다.

## 팀 협업

- 이슈/작업은 [GitHub Issues](../../issues), 진행 현황은 [Project 보드](../../projects)에서 트래킹합니다.
- 브랜치 전략·PR 규칙·역할별 작업 가이드는 [`CONTRIBUTING.md`](CONTRIBUTING.md)를 참고하세요.
- `main`은 보호 브랜치입니다. 항상 새 브랜치 + PR로 작업하세요 (직접 push 금지).

## 구성

- `src/main.cpp`: 48kHz 오디오 수집, 축별 TDOA(GCC-PHAT+온셋 정렬)와 2D 방위 계산, IMU(yaw) 융합, WiFi/USB 오디오·이벤트 스트리밍
- `include/pins.h`: I2S 핀, 마이크 간격, 축별 지연·게인 보정값, 장착 회전 보정
- `include/wifi_secrets.h.example`: WiFi 접속정보 템플릿 (`wifi_secrets.h`로 복사해 사용, 저장소에는 미포함)
- `dashboard/serve.py`: 시리얼(USB) 또는 WiFi(TCP)로 들어오는 이벤트를 여러 브라우저에 SSE로 중계, YAMNet 분류·커스텀 소리 지문 매칭 관리. `--record`/`--replay`로 세션 캡처·재생 지원(하드웨어 없이 실행 확인용)
- `dashboard/classifier.py`: YAMNet 기반 소리 분류 + 사용자 커스텀 소리 등록(few-shot 임베딩 매칭)
- `dashboard/doa-compass.html`: 대시보드 화면 (나침반/링/4방향 패널 3가지 뷰, 소리 등록 UI)
- `dashboard/tutorial_yamnet.ipynb`: 하드웨어 없이 소리 분류(YAMNet)만 랩탑으로 배우는 학습 노트북 (아래 참고)
- `대시보드시작.bat`: 무선(WiFi) 모드로 대시보드 서버를 바로 실행하는 단축 스크립트

## 빌드와 업로드

1. `include/wifi_secrets.h.example`을 같은 폴더에 `wifi_secrets.h`로 복사하고 실제 WiFi SSID/비밀번호를 입력합니다.
   (이 파일은 `.gitignore`에 등록되어 저장소에는 올라가지 않습니다. ESP32는 2.4GHz 대역만 지원합니다.)

```powershell
pio run
pio run --target upload
```

기본 업로드 포트는 `COM3`입니다. 실제 보드는 ESP32-S3-WROOM-1 N16R8로 설정되어
16MB 플래시와 8MB OPI PSRAM 구성을 사용합니다.

## 대시보드

```powershell
python -m pip install -r requirements.txt
python dashboard\serve.py --com COM3 --port 8765
```

`DOA_COM`, `DOA_BAUD`, `DOA_PORT` 환경변수로도 기본값을 지정할 수 있습니다.
서버가 출력한 PC 주소를 같은 네트워크의 태블릿이나 휴대폰에서 열면 됩니다.

### 무선(WiFi) 모드

기기가 WiFi에 연결되어 있으면(펌웨어 `ENABLE_WIFI 1`, 기본값) USB 없이도 동작합니다.

```powershell
python dashboard\serve.py --net doa-node.local
```

또는 `대시보드시작.bat`을 그대로 실행하면 됩니다. WiFi 연결이 끊기면 자동으로 USB
시리얼 경로로 폴백합니다. YAMNet 분류를 끄려면 `--no-classify` 옵션을 추가하세요
(최초 실행 시 YAMNet 모델을 인터넷에서 내려받아 캐시합니다).

### 재현(replay) 모드 — 하드웨어 없이 실행 확인

본 제품은 안경형 IoT 센서(ESP32+마이크 4개)가 있어야 방향 감지가 되는 임베디드
시스템이라, 실물 없이는 심사자가 직접 기기를 켤 수 없습니다. 이를 보완하기 위해
실제 기기로 수신한 세션을 그대로 저장했다가 재생하는 모드를 제공합니다 — 시뮬레이션이
아니라 **실제 하드웨어에서 캡처된 데이터**를 서버의 동일한 처리 경로(방향 판정 →
소리 분류 → 경보 융합 → 대시보드 SSE)로 다시 흘려보내는 방식입니다.

```powershell
# 기기 연결 상태에서 세션 캡처 (USB 또는 --net과 함께 사용)
python dashboard\serve.py --net doa-node.local --record demo_session.jsonl

# 하드웨어 없이 캡처된 세션 재생 (심사용)
python dashboard\serve.py --replay demo_session.jsonl
```

`--replay`는 `--com`/`--net` 대신 사용하며, 저장된 원본 이벤트를 캡처 당시와 같은
시간 간격으로 재생합니다. 브라우저에서 `http://localhost:8765`를 열면 실제 방향
화살표·소리 분류·경보가 그대로 재현됩니다.

### 하드웨어 없이 YAMNet만 배우기 (팀 온보딩용)

위 재현 모드가 "완성된 시스템을 심사자에게 보여주는" 용도라면, 이건 "아직 하드웨어가
없는 팀원이 소리 분류(YAMNet) 부분을 본인 랩탑만으로 직접 만져보며 이해하는" 용도입니다.

```powershell
python -m pip install -r requirements.txt
jupyter notebook dashboard/tutorial_yamnet.ipynb
```

테스트 사운드(`tools/`)나 랩탑 마이크 녹음으로 YAMNet 분류를 직접 돌려보고, 왜 그
소리로 판별됐는지(점수 근거), YAMNet이 내부적으로 파형을 어떻게 처리하는지(멜
스펙트로그램 시각화), 그리고 지금 이 프로젝트의 임계값·도메인 불일치 등 실제 튜닝
이슈를 어떻게 개선할지 순서대로 다룹니다.

## 캘리브레이션

1. `src/main.cpp`의 `DEBUG_FRAMES`를 잠시 `1`로 바꿉니다.
2. 배열 중앙선에서 여러 번 소리를 내고 축별 `lag` 평균을 구합니다.
3. 그 평균을 `include/pins.h`의 `LAG_OFFSET_X`, `LAG_OFFSET_Y`에 입력합니다.
4. 좌우 또는 상하가 반대로 표시되면 해당 `LAG_SIGN_*`의 부호를 바꿉니다.
5. 운영 시에는 시리얼 출력이 DMA 처리를 방해하지 않도록 `DEBUG_FRAMES`를 다시 `0`으로 둡니다.

펌웨어는 이벤트를 한 줄 JSON으로 출력합니다. `mode=2d` 레코드에는 `phi`, 축별
`lag`, 정규화 상관 피크, 신뢰도, 벡터 크기가 포함됩니다. 한 축만 검출되면 방위를
단정하지 않고 가능한 두 각도 후보를 출력합니다. 대시보드는 이전 텍스트 형식도
계속 읽을 수 있습니다.

## 오픈소스 사용 내역

- **YAMNet** (Google, [Apache License 2.0](https://github.com/tensorflow/models/blob/master/research/audioset/yamnet/LICENSE)) — AudioSet 521클래스로 사전학습된 오디오 분류 모델. `dashboard/classifier.py`에서 TensorFlow Hub를 통해 사용, 재학습 없이 그대로 활용하며 커스텀 소리 등록에는 임베딩 출력만 이용합니다.
