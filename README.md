# Smart Health Glove

건양대학교 의료IT공학과 2학년 2학기 6조 프로젝트. ESP32가 글러브의 PPG와 MPU6050 신호를 읽고 심박·활동 지표를 집계해 Firestore에 기록하는 연구·교육용 시제품입니다. 지표의 정확도와 임상 사용 적합성은 검증 범위 밖입니다.

~~~mermaid
flowchart LR
    A["PPG · ADC"] --> C["센서 루프 · 약 50 Hz"]
    B["MPU6050 · I²C"] --> C
    C --> D["30초 스냅샷 · 뮤텍스"]
    D --> E["Core 0 업로드 태스크"]
    E --> F["Firestore 기록"]
~~~

| 처리 | 펌웨어 동작 |
| --- | --- |
| PPG | EMA로 기준선을 추정하고 IMU를 참조하는 NLMS 처리 후 피크 간격으로 BPM과 RMSSD를 계산합니다. `ppg_valid`는 집계 구간의 검출 여부입니다. |
| IMU | 가속도 크기의 변화로 걸음을 감지합니다. 가속도·각속도 규칙을 기본 활동 분류로 쓰고, 신뢰도 0.6 초과인 Edge Impulse 결과를 반영합니다. |
| 전송 | 센서 루프가 30초마다 공유 슬롯을 갱신합니다. FreeRTOS Core 0 업로드 태스크가 슬롯을 읽고 타임스탬프별 기록을 생성합니다. 업로드 실패의 영속적 재시도나 오프라인 버퍼는 구현되어 있지 않습니다. |

## 하드웨어와 빌드

| 연결 | 소스 기준 |
| --- | --- |
| 아날로그 PPG 출력 | GPIO 32 |
| MPU6050 | ESP32 I²C 기본 SDA/SCL(`Wire.begin()`). 핀 번호와 전원은 사용 보드·센서 모듈의 핀맵과 전압을 확인합니다. |

1. Arduino IDE에 듀얼코어 ESP32 보드 패키지와 `Firebase_ESP_Client`, `Adafruit_MPU6050`, `Adafruit Unified Sensor`를 설치합니다.
2. 활동 분류 모델의 Arduino 내보내기를 라이브러리로 추가합니다. 프로젝트 코드가 요구하는 헤더는 `imu_inferencing.h`입니다.
3. [secrets_example.h](22615042/secrets_example.h)를 같은 폴더의 `secrets.h`로 복사합니다. 테스트용 Wi-Fi·Firebase 설정을 입력하고 Firestore 규칙과 펌웨어에 지정된 이력 문서 경로를 맞춥니다.
4. [스케치](22615042/22615042.ino)를 올린 뒤 시리얼 모니터를 115200 baud로 엽니다.

활동 분류 라이브러리와 보드 패키지의 원본 빌드 버전은 확인되지 않았습니다. 하드웨어와 원본 Edge Impulse 내보내기가 필요한 펌웨어 빌드·센서 측정·Firestore 전송은 실행 검증하지 않았습니다.

[팀 프로젝트 매뉴얼](docs/6조_조민수_스마트_헬스_글러브.pdf)
