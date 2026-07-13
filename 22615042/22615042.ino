#include <WiFi.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>
#include <time.h>
#include "esp_sntp.h"
#include <imu_inferencing.h> //Edge Impulse 라이브러리
#include "secrets.h" // WiFi/Firebase 인증정보 - 이 파일은 Git에 커밋되지 않음 (secrets_example.h 참고)

// ======================================================
// 설정값 (사용자 정보) - secrets.h로 분리됨
// ======================================================
#define FIRESTORE_SENSOR_LATEST   "users/esp32@device.com/health/sensor_latest"
#define FIRESTORE_SENSOR_HISTORY  "users/esp32@device.com/health/sensor_history"

#define PPG_PIN 32
#define SAMPLE_INTERVAL 20       // 센서 샘플링 주기 (ms)
#define FIREBASE_SEND_INTERVAL 30000 // 업로드 주기 (30초)
#define ACT_CONFIRM_MS 30000

// ======================================================
// 전역 객체
// ======================================================
FirebaseConfig config;
FirebaseAuth auth;
FirebaseData fbdo;
Adafruit_MPU6050 mpu;

// ======================================================
// 멀티태스킹 관련 변수 (동기화)
// ======================================================
TaskHandle_t TaskUpload;       // 업로드 태스크 핸들
SemaphoreHandle_t dataMutex;   // 데이터 보호용 뮤텍스

enum AType { REST, LIGHT, INTENSE };

// 코어 간 데이터 전달을 위한 구조체
struct SharedData {
  float avg_bpm;
  float avg_hrv;
  bool hasPPG;
  unsigned long steps;
  float ax, ay, az;
  float gx, gy, gz;
  AType activity;
  unsigned long timestamp;
  bool ready; // 데이터가 준비되었는지 표시
};

SharedData sharedSensorData; // 공유 데이터 객체

// ======================================================
// 센서 알고리즘 변수
// ======================================================
unsigned long last_sample_ms = 0;
unsigned long last_upload_check = 0;

// NLMS 필터
float nlms_w[2] = {0, 0};

// PPG
float dyn_thr = 0;
bool above_pk = false;
unsigned long last_beat = 0;
float rr_buf[20];
int rr_i = 0;
bool rr_full = false;
float bpm_sum = 0, hrv_sum = 0;
int beat_count = 0;

// Steps
unsigned long step_count = 0, last_step = 0;
bool step_flag = false;

// Activity
AType act_now = REST, act_pending = REST;
unsigned long act_ms = 0;

// Edge Impulse
static float ei_buf[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];
size_t ei_ix = 0;
AType ei_act = REST;
float ei_conf = 0;

// IMU Last Values
float last_ax = 0, last_ay = 0, last_az = 0;
float last_gx = 0, last_gy = 0, last_gz = 0;

// ======================================================
// 유틸리티 함수
// ======================================================
float rms(float x, float y, float z){ return sqrt(x*x + y*y + z*z); }

float RMSSD(){
  int n = rr_full ? 20 : rr_i;
  if (n < 2) return 0;
  float s = 0;
  for(int i=1;i<n;i++){
    float d = rr_buf[i] - rr_buf[i-1];
    s += d*d;
  }
  return sqrt(s / (n-1));
}

void pushRR(float v){
  rr_buf[rr_i++] = v;
  if(rr_i >= 20){ rr_i = 0; rr_full = true; }
}

const char* activityToString(AType a){
  switch(a){
    case REST: return "rest";
    case LIGHT: return "light";
    case INTENSE: return "intense";
  }
  return "unknown";
}

AType mapEI(const char* label){
  if(!strcmp(label,"sit_rest")) return REST;
  if(!strcmp(label,"walk")) return LIGHT;
  if(!strcmp(label,"sun")) return INTENSE;
  return LIGHT;
}

void makeDateTimeStrings(unsigned long ts, String &dateStr, String &timeStr, String &tsPretty){
  time_t t = (time_t)ts;
  struct tm *tm_info = localtime(&t);
  char d[16], ti[16];
  sprintf(d, "%04d-%02d-%02d", tm_info->tm_year+1900, tm_info->tm_mon+1, tm_info->tm_mday);
  sprintf(ti, "%02d:%02d:%02d", tm_info->tm_hour, tm_info->tm_min, tm_info->tm_sec);
  dateStr = String(d);
  timeStr = String(ti);
  tsPretty = dateStr + " " + timeStr;
}

// NLMS Filter
float NLMS(float d,float ax,float ay,float az,float gx,float gy,float gz){
  float am = rms(ax,ay,az);
  float gm = rms(gx,gy,gz);
  float x0 = fabs(am - 9.81);
  float x1 = gm;
  float nrm = x0*x0 + x1*x1 + 1e-3;
  float y = nlms_w[0]*x0 + nlms_w[1]*x1;
  float e = d - y;
  float motion = constrain(nrm/50.0,0,1);
  float mu = 0.001 + (0.05 - 0.001)*motion;
  nlms_w[0] += mu*e*x0/nrm;
  nlms_w[1] += mu*e*x1/nrm;
  return e;
}

void processPPG(float v, unsigned long ms){
  dyn_thr = 0.99*dyn_thr + 0.01*fabs(v);
  float hi = dyn_thr;
  float lo = dyn_thr*0.5;

  if(v > hi){
    if(!above_pk){
      above_pk = true;
      if(last_beat > 0){
        float rr = ms - last_beat;
        if(rr>300 && rr<2000){
          static float last_rr = rr;
          float rr_s = 0.8*last_rr + 0.2*rr;
          last_rr = rr_s;
          float bpm = 60000.0 / rr_s;
          float hrv = RMSSD();
          pushRR(rr_s);
          bpm_sum += bpm;
          hrv_sum += hrv;
          beat_count++;
        }
      }
      last_beat = ms;
    }
  } else if(v < lo){ above_pk = false; }
}

void updateStep(float dynA, unsigned long ms){
  if(dynA > 1.2 && !step_flag){
    if(ms - last_step > 250){
      step_count++;
      last_step = ms;
    }
    step_flag = true;
  } else if(dynA < 0.6){ step_flag = false; }
}

void updateActivity(AType det, unsigned long ms){
  if(det != act_pending){
    act_pending = det;
    act_ms = ms;
  } else {
    if(det != act_now && ms - act_ms >= ACT_CONFIRM_MS)
      act_now = det;
  }
}

// ======================================================
// [Core 0] 업로드 전용 태스크
// ======================================================
// ======================================================
// [Core 0] 업로드 전용 태스크 (수정됨)
// ======================================================
void uploadSensorTask(void * pvParameters) {
  // 1초마다 깨어나서 "데이터 왔나?" 확인하는 방식으로 변경
  const TickType_t xDelay = pdMS_TO_TICKS(1000); // 1초 대기

  for (;;) {
    // 30초를 통째로 쉬지 않고, 1초마다 루프를 돌며 확인합니다.
    vTaskDelay(xDelay); 

    if (Firebase.ready()) {
      SharedData dataToSend;
      bool hasData = false;

      // [Mutex] 데이터가 준비되었는지("ready" 깃발) 확인
      if (xSemaphoreTake(dataMutex, (TickType_t)10) == pdTRUE) {
        if (sharedSensorData.ready) { 
          // 깃발이 true일 때만 데이터를 가져옴
          dataToSend = sharedSensorData; 
          sharedSensorData.ready = false; // 깃발 내리기 (처리 완료)
          hasData = true;
        }
        xSemaphoreGive(dataMutex);
      }

      // 데이터가 준비된 경우에만 업로드 수행
      if (hasData) {
        Serial.println(">>> [Core 0] New Data Detected! Uploading...");
        
        String dateStr, timeStr, tsPretty;
        makeDateTimeStrings(dataToSend.timestamp, dateStr, timeStr, tsPretty);

        String path = String(FIRESTORE_SENSOR_HISTORY) + "/" + dateStr + "/" + timeStr;
        
        FirebaseJson j;
        // ... (JSON 설정 코드는 기존과 동일) ...
        j.set("fields/ppg_valid/booleanValue", dataToSend.hasPPG);
        j.set("fields/avg_bpm/doubleValue", dataToSend.avg_bpm);
        j.set("fields/avg_hrv/doubleValue", dataToSend.avg_hrv);
        j.set("fields/steps/integerValue", String(dataToSend.steps));
        
        // IMU 데이터 확인용 로그 출력
        Serial.printf("IMU Data: ax=%.2f, ay=%.2f, az=%.2f\n", dataToSend.ax, dataToSend.ay, dataToSend.az);

        j.set("fields/ax/doubleValue", dataToSend.ax);
        j.set("fields/ay/doubleValue", dataToSend.ay);
        j.set("fields/az/doubleValue", dataToSend.az);
        j.set("fields/gx/doubleValue", dataToSend.gx);
        j.set("fields/gy/doubleValue", dataToSend.gy);
        j.set("fields/gz/doubleValue", dataToSend.gz);

        j.set("fields/activity_state/stringValue", activityToString(dataToSend.activity));
        j.set("fields/date/stringValue", dateStr);
        j.set("fields/time/stringValue", timeStr);
        j.set("fields/timestamp/stringValue", tsPretty);

        if (Firebase.Firestore.createDocument(&fbdo, FIREBASE_PROJECT_ID, "", path.c_str(), j.raw())) {
           Serial.println(">>> Upload Success!");
        } else {
           Serial.print(">>> Upload Fail: ");
           Serial.println(fbdo.errorReason());
        }
      }
    }
  }
}

// ======================================================
// SETUP
// ======================================================
void setup(){
  Serial.begin(115200);
  delay(200);

  Wire.begin();
  pinMode(PPG_PIN, INPUT);

  // 뮤텍스 생성 (데이터 충돌 방지)
  dataMutex = xSemaphoreCreateMutex();

  Serial.print("WiFi connecting");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while(WiFi.status() != WL_CONNECTED){
    Serial.print(".");
    delay(300);
  }
  Serial.println("\nWiFi OK");

  configTime(9 * 3600, 0, "pool.ntp.org", "time.google.com");
  Serial.println("Syncing time...");
  while(time(nullptr) < 100000){ delay(100); }
  Serial.println("Time synced!");

  config.api_key = API_KEY;
  auth.user.email = USER_EMAIL;
  auth.user.password = USER_PASSWORD;
  
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);

  if(!mpu.begin()){
    Serial.println("MPU FAIL");
    while(1) delay(1000);
  }
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  // ⭐ [중요] 업로드 태스크 생성 (Core 0에 할당) ⭐
  xTaskCreatePinnedToCore(
    uploadSensorTask,   // 태스크 함수
    "UploadTask",       // 이름
    12000,              // 스택 크기 (Firebase는 메모리를 많이 씀)
    NULL,               // 파라미터
    1,                  // 우선순위
    &TaskUpload,        // 핸들
    0                   // Core 0번에서 실행 (센서는 Core 1번)
  );

  Serial.println("System Ready (Multi-Tasking Mode)");
}

// ======================================================
// LOOP (Core 1 - 센서 처리 전용)
// ======================================================
void loop(){
  unsigned long ms = millis();

  // 1. 센서 데이터 처리 (20ms) - 절대 멈추지 않음
  if(ms - last_sample_ms >= SAMPLE_INTERVAL){
    last_sample_ms = ms;

    sensors_event_t a,g,t;
    mpu.getEvent(&a,&g,&t);

    float ax=a.acceleration.x, ay=a.acceleration.y, az=a.acceleration.z;
    float gx=g.gyro.x, gy=g.gyro.y, gz=g.gyro.z;
    
    last_ax=ax; last_ay=ay; last_az=az;
    last_gx=gx; last_gy=gy; last_gz=gz;

    float dynA = fabs(rms(ax,ay,az) - 9.81);
    float gyro = rms(gx,gy,gz);

    static float ema = 0;
    int raw = analogRead(PPG_PIN);
    ema = 0.99*ema + 0.01*raw;
    float filtered = NLMS(raw-ema, ax,ay,az, gx,gy,gz);

    processPPG(filtered, ms);
    updateStep(dynA, ms);

    // Edge Impulse
    if(ei_ix + 6 <= EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE){
      ei_buf[ei_ix++] = ax; ei_buf[ei_ix++] = ay; ei_buf[ei_ix++] = az;
      ei_buf[ei_ix++] = gx; ei_buf[ei_ix++] = gy; ei_buf[ei_ix++] = gz;
    }
    if(ei_ix >= EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE){
       signal_t sig;
       sig.total_length = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
       sig.get_data = [](size_t off,size_t len,float*out){
         memcpy(out, &ei_buf[off], len*sizeof(float));
         return 0;
       };
       ei_impulse_result_t r;
       if(run_classifier(&sig,&r,false)==EI_IMPULSE_OK){
         const char* best = "sit_rest";
         float bv = 0;
         for(int i=0;i<EI_CLASSIFIER_LABEL_COUNT;i++){
           if(r.classification[i].value > bv){
             bv = r.classification[i].value;
             best = r.classification[i].label;
           }
         }
         ei_act = mapEI(best);
         ei_conf = bv;
       }
       ei_ix = 0;
    }

    AType det = (dynA<=1.0 && gyro<=0.5) ? REST : (dynA>2.5) ? INTENSE : LIGHT;
    if(ei_conf > 0.6) det = ei_act;
    updateActivity(det, ms);
  }

  // 2. 데이터 전송 준비 (직접 보내지 않고 패키징만 함)
  if(ms - last_upload_check >= FIREBASE_SEND_INTERVAL){
    last_upload_check = ms;

    bool hasPPG = (beat_count > 0);
    float avg_bpm = hasPPG ? (bpm_sum / beat_count) : 0.0;
    float avg_hrv = hasPPG ? (hrv_sum / beat_count) : 0.0;
    unsigned long ts = time(nullptr);

    // [Mutex] 데이터 공유 (Core 0에게 전달)
    if (xSemaphoreTake(dataMutex, (TickType_t)10) == pdTRUE) {
      sharedSensorData.avg_bpm = avg_bpm;
      sharedSensorData.avg_hrv = avg_hrv;
      sharedSensorData.hasPPG = hasPPG;
      sharedSensorData.steps = step_count;
      sharedSensorData.ax = last_ax; sharedSensorData.ay = last_ay; sharedSensorData.az = last_az;
      sharedSensorData.gx = last_gx; sharedSensorData.gy = last_gy; sharedSensorData.gz = last_gz;
      sharedSensorData.activity = act_now;
      sharedSensorData.timestamp = ts;
      sharedSensorData.ready = true; // "준비 완료" 깃발
      
      xSemaphoreGive(dataMutex);
    }
    
    // 초기화
    bpm_sum = 0; hrv_sum = 0; beat_count = 0;
  }
}