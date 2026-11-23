#include <LiquidCrystal.h>

// LCD 연결: RS, E, DB4, DB5, DB6, DB7
LiquidCrystal lcd(12, 11, 5, 4, 3, 2);

const int trig = 9;
const int echo = 8;
const int buz = 7;

void setup() {
  lcd.begin(16, 2);

  pinMode(trig, OUTPUT);
  pinMode(echo, INPUT);
  pinMode(buz, OUTPUT);
}

void loop() {
  // 초음파 보내기
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  // 최대 30ms 동안 반사파 기다리기
  unsigned long duration = pulseIn(echo, HIGH, 30000);
  int distance = duration / 58;  // cm로 변환

  // 첫째 줄의 이전 글자를 지우고 거리 표시
  lcd.setCursor(0, 0);
  lcd.print("                ");
  lcd.setCursor(0, 0);

  if (duration == 0) {
    lcd.print("Dist: --- cm");
  } else {
    lcd.print("Dist: ");
    lcd.print(distance);
    lcd.print(" cm");
  }

  // 둘째 줄: 상태 표시
  // 문자열을 16칸으로 맞춰 이전 글자가 남지 않게 함
  lcd.setCursor(0, 1);

  if (duration == 0) {
    lcd.print("STATUS: NO ECHO ");
    noTone(buz);
  } else if (distance < 15) {
    lcd.print("STATUS: DANGER! ");
    tone(buz, 1500, 100);
  } else {
    lcd.print("STATUS: SAFE    ");
    noTone(buz);
  }

  delay(150);
}
