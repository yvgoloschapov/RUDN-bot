#include <SPI.h>
const byte START_BYTE = 0xAF;
volatile byte data[7];
volatile byte pos = 0;
volatile bool processData = false;
const short ENA = 9;
const short IN1 = 8;
const short IN2 = 7;
const short ENB = 3;
const short IN3 = 5;
const short IN4 = 4;
unsigned long stopTime = 0;
bool motorsActive = false;
void setup() {
  Serial.begin(9600);
  pinMode(MISO, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  SPCR |= _BV(SPE);
  SPI.attachInterrupt();
}
ISR (SPI_STC_vect) {
  byte c = SPDR;
  if (pos == 0 && c != START_BYTE) return;
  data[pos++] = c;
  if (pos == 7) {
    processData = true;
    pos = 0;
  }
}
void setMotor(short en, short i1, short i2, byte dir, byte speed) {
  if (dir == 0) {
    digitalWrite(i1, HIGH);
    digitalWrite(i2, LOW);
  }
  else {
    digitalWrite(i1, LOW);
    digitalWrite(i2, HIGH);
  }
  analogWrite(en, speed);
}
void stopMotor(short en, short i1, short i2) {
  digitalWrite(i1, HIGH);
  digitalWrite(i2, HIGH);
  analogWrite(en, 0);
}
bool started = false;
void loop() {
  if (processData) {
    Serial.print("Recieved: ");
    for (uint8_t i = 0; i < 7; ++i) {
      Serial.print(data[i]);
      Serial.print(" ");
    }
    Serial.println();
  }
  if (processData) {
    unsigned long durationMs = (unsigned long)(data[5] * 100);
    setMotor(ENA, IN1, IN2, data[1], data[2]);
    setMotor(ENB, IN3, IN4, data[3], data[4]);
    stopTime = millis() + durationMs;
    motorsActive = true;
    processData = false;
  }
  if (motorsActive && millis() >= stopTime) {
    stopMotor(ENA, IN1, IN2);
    stopMotor(ENB, IN3, IN4);
    motorsActive = false;
  }
}
