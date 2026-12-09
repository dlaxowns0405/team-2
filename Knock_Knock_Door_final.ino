#include <SoftwareSerial.h>
#include <stdlib.h>
#include <stdio.h>

// ========================================
// 똑똑 도어 최종 통합 코드
// MASTER / SLAVE 공통
// ========================================

// 블루투스 (RX, TX)
SoftwareSerial BT_RX(2,5,true);
SoftwareSerial BT_TX(4,3,false);

#define IS_MASTER true
bool replyingPending = false;
unsigned long replyTime = 0;

// 초음파 센서
const int trigPin = 13;
const int echoPin = 7;

// 터치 센서
const int touchPin = 6;

// 리드 스위치
//const int reedPin = 10;

// 신호등 LED
const int redPin = 12;
const int yellowPin = 8;
const int greenPin = 11;

// LED 스트립 트랜지스터
const int ledPin = 9;

// 배터리 전압 측정
const int batteryPin = A0;

// ========================================
// 설정값
// ========================================

const int maxDistance = 150;
const int minDistance = 20;

const float lowBattery = 7.5;
const float referenceVoltage = 5.0;
const float dividerRatio = 3.0;
const float diodeDrop = 0.7;

// 통신 주기
const unsigned long sendInterval = 200;

// 통신 끊김 판단 시간
const unsigned long timeout = 2000;

unsigned long lastSend = 0;
unsigned long lastReceive = 0;
unsigned long lastPrint = 0;

// 자신의 센서값
int myDistance = -1;
bool myTouch = false;
bool myDoorClosed = false;
float batteryVoltage = 0;

// 상대방 센서값
int remoteDistance = -1;
bool remoteTouch = false;
bool remoteDoorClosed = false;

// 통신 상태
bool receivedOnce = false;
bool connected = false;

// 수신 버퍼
char receiveBuffer[32];
byte bufferIndex = 0;
bool bufferOverflow = false;

// ========================================
// 초기 설정
// ========================================

void setup() {

  Serial.begin(9600);
  BT_TX.begin(9600);
  BT_RX.begin(9600);
  BT_RX.listen();

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  pinMode(touchPin, INPUT);
  //pinMode(reedPin, INPUT_PULLUP);

  pinMode(redPin, OUTPUT);
  pinMode(yellowPin, OUTPUT);
  pinMode(greenPin, OUTPUT);

  pinMode(ledPin, OUTPUT);
  pinMode(batteryPin, INPUT);

  analogWrite(ledPin, 0);

  digitalWrite(redPin, LOW);
  digitalWrite(yellowPin, LOW);
  digitalWrite(greenPin, LOW);

  Serial.println("Smart Door Started");
  Serial.println("Bluetooth: 9600");
}

// ========================================
// 초음파 거리 측정
// ========================================

int readDistance() {

  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);

  digitalWrite(trigPin, LOW);

  unsigned long duration =
    pulseIn(echoPin, HIGH, 12000);

  if (duration == 0) {
    return -1;
  }

  int distance = duration * 0.0343 / 2.0;

  if (distance < 2) {
    return -1;
  }

  return distance;
}

// ========================================
// 배터리 전압 측정
// ========================================

float readBattery() {

  long total = 0;

  for (int i = 0; i < 10; i++) {
    total += analogRead(batteryPin);
  }

  float average = total / 10.0;

  float voltage =
    average * referenceVoltage / 1023.0;

  return voltage * dividerRatio + diodeDrop;
}

// ========================================
// 자신의 센서값 읽기
// ========================================

void readSensors() {

  myTouch = digitalRead(touchPin) == HIGH;

  myDoorClosed = true;
  
  batteryVoltage = readBattery();

  myDistance = readDistance();
}

// ========================================
// 블루투스 데이터 전송
// ========================================

void sendData() {

  // 전송 형식: 거리,터치,문상태
  // 예시: 65,0,1

  BT_TX.print(myDistance);
  BT_TX.print(",");

  BT_TX.print(myTouch ? 1 : 0);
  BT_TX.print(",");

  BT_TX.println(myDoorClosed ? 1 : 0);
}

// ========================================
// 수신 데이터 분석
// ========================================

void parseData(char* data) {

  int distance;
  int touch;
  int door;
  char extra;

  int result = sscanf(
    data,
    "%d,%d,%d%c",
    &distance,
    &touch,
    &door,
    &extra
  );

  if (result != 3) {
    return;
  }

  // 비정상 데이터 무시
  if (distance != -1 &&
      (distance < 2 || distance > 400)) {
    return;
  }

  if (touch != 0 && touch != 1) {
    return;
  }

  if (door != 0 && door != 1) {
    return;
  }

  remoteDistance = distance;
  remoteTouch = touch == 1;
  remoteDoorClosed = door == 1;

  lastReceive = millis();
  receivedOnce = true;
}

// ========================================
// 블루투스 데이터 수신
// ========================================

void receiveData() {

  while (BT_RX.available()) {

    char c = BT_RX.read();

    if (c == '\n') {

      if (!bufferOverflow) {
        receiveBuffer[bufferIndex] = '\0';
        parseData(receiveBuffer);
      }

      bufferIndex = 0;
      bufferOverflow = false;

    } else if (c != '\r') {

      if (bufferIndex <
          sizeof(receiveBuffer) - 1) {

        receiveBuffer[bufferIndex++] = c;

      } else {

        bufferOverflow = true;
      }
    }
  }
}

// ========================================
// 블루투스 연결 상태 확인
// ========================================

void checkConnection() {

  connected =
    receivedOnce &&
    millis() - lastReceive < timeout;
}

// ========================================
// 거리별 LED 밝기 계산
// ========================================

int calculateBrightness(int distance) {

  if (distance < 0 ||
      distance > maxDistance) {

    return 0;
  }

  if (distance <= minDistance) {

    return 255;
  }

  int brightness = map(
    distance,
    minDistance,
    maxDistance,
    255,
    50
  );

  return constrain(brightness, 0, 255);
}

// ========================================
// 경고 LED 제어
// ========================================

int updateWarningLED() {

  int brightness = 0;

  if (!myDoorClosed) {

    // 자신의 문이 열려 있음
    brightness = 0;

  } else if (!connected) {

    // 블루투스 통신 끊김
    brightness = 0;

  } else if (!remoteDoorClosed) {

    // 상대방 문 열림
    brightness = 0;

  } else if (remoteTouch) {

    // 상대방 손잡이 터치
    brightness = 255;

  } else {

    // 상대방 사람과의 거리
    brightness =
      calculateBrightness(remoteDistance);
  }

  brightness = map(brightness, 0, 255, 0, 30);

  digitalWrite(ledPin, brightness > 0 ? HIGH : LOW);

  return brightness;
}

// ========================================
// 신호등 상태 LED 제어
// ========================================

void updateStatusLED() {

  bool low = batteryVoltage < lowBattery;

  // 빨간색: 블루투스 통신 끊김
  if (!connected) {

    digitalWrite(
      redPin,
      (millis() / 500) % 2
    );

  } else {

    digitalWrite(redPin, LOW);
  }

  // 노란색: 배터리 부족
  digitalWrite(
    yellowPin,
    low ? HIGH : LOW
  );
}

// ========================================
// 시리얼 모니터 출력
// ========================================

void printStatus(int brightness) {

  Serial.println("========================");

  Serial.print("Bluetooth: ");
  Serial.println(
    connected ? "CONNECTED" : "DISCONNECTED"
  );

  Serial.println("[MY SENSOR]");

  Serial.print("Distance: ");
  Serial.print(myDistance);
  Serial.println(" cm");

  Serial.print("Touch: ");
  Serial.println(myTouch ? "YES" : "NO");

  Serial.print("Door: ");
  Serial.println(
    myDoorClosed ? "CLOSED" : "OPEN"
  );

  Serial.print("Battery: ");
  Serial.print(batteryVoltage, 2);
  Serial.println(" V");

  Serial.println("[REMOTE SENSOR]");

  if (connected) {

    Serial.print("Distance: ");
    Serial.print(remoteDistance);
    Serial.println(" cm");

    Serial.print("Touch: ");
    Serial.println(
      remoteTouch ? "YES" : "NO"
    );

    Serial.print("Door: ");
    Serial.println(
      remoteDoorClosed ? "CLOSED" : "OPEN"
    );

  } else {

    Serial.println("No valid data");
  }

  Serial.print("LED PWM: ");
  Serial.println(brightness);

  Serial.print("LED Brightness: ");
  Serial.print(brightness * 100.0 / 255.0);
  Serial.println(" %");

  Serial.println("========================");
}

// ========================================
// 메인 반복 실행
// ========================================

void loop() {

  receiveData();

  unsigned long now = millis();

  // 리드 스위치 상태 즉시 확인
  myDoorClosed = true;

  // 200ms마다 센서 측정 및 전송
  if (now - lastSend >= sendInterval) {

    lastSend = now;

    readSensors();
    sendData();
  }

  receiveData();

  checkConnection();

  int brightness = updateWarningLED();

  updateStatusLED();

  // 1초마다 시리얼 모니터 출력
  if (millis() - lastPrint >= 1000) {

    lastPrint = millis();

    printStatus(brightness);
  }
}
