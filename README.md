# 스마트 헬스 글러브 (Smart Health Glove)

## 개요
2학년 2학기 팀 프로젝트 (6조). ESP32 기반 웨어러블 헬스케어 디바이스 — PPG(광용적맥파) 센서와 IMU(MPU6050) 센서로 심박수, HRV, 걸음 수, 활동 상태를 측정하고 Firebase Firestore에 실시간 업로드.

## 사용 기술
- ESP32 (Arduino 프레임워크)
- Firebase Firestore (Firebase_ESP_Client)
- MPU6050 (가속도/자이로 센서)
- Edge Impulse (활동 분류 - IMU 기반 sit_rest/walk/sun 분류)
- FreeRTOS 멀티태스킹 (Core 0: 업로드 전용, Core 1: 센서 처리 전용)

## 폴더 구조
- `22615042/22615042.ino` : 메인 펌웨어 코드
- `22615042/secrets_example.h` : WiFi/Firebase 인증정보 템플릿
- `docs/` :  최종 메뉴얼(pdf)

## 실행 방법
1. `secrets_example.h`를 복사해 `secrets.h`로 이름 변경
2. 본인의 WiFi 정보, Firebase API Key, 프로젝트 ID 등을 채워넣기
3. Arduino IDE에서 `22615042.ino` 열기
4. 필요 라이브러리 설치: Firebase_ESP_Client, Adafruit_MPU6050, Adafruit_Sensor, Edge Impulse SDK
5. ESP32 보드로 업로드

## 주요 기능
- PPG 신호 기반 심박수(BPM), 심박변이도(HRV/RMSSD) 계산
- IMU 기반 걸음 수 카운트 및 활동 강도(REST/LIGHT/INTENSE) 분류
- Edge Impulse 모델로 활동 유형 분류 보정
- 30초 주기로 Firebase Firestore에 센서 데이터 업로드 (멀티코어로 센서 처리와 분리)

## 참고
- WiFi/Firebase 인증정보는 `secrets.h`로 분리 관리되며 저장소에는 포함되지 않습니다.
