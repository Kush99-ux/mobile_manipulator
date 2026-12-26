/*
 * Robo-Reach: Bluetooth drive reference implementation, 2026-12-26.
 * NEW reconstruction based on the final ECE357 report's documented L298N
 * pin mapping. NOT the recovered historical flashed car sketch.
 * I/O, polarity, Bluetooth wiring, speed and behavior remain unvalidated on hardware.
 * Assumption: HC-05 on Uno hardware serial (D0/D1), 9600 baud.
 * Start with wheels raised and verify power isolation, polarity and emergency stop.
 */
#include <Arduino.h>
constexpr uint8_t ENA=9, IN1=4, IN2=5, IN3=6, IN4=7, ENB=10;
constexpr uint8_t DRIVE_PWM=125;
constexpr unsigned long COMMAND_TIMEOUT_MS=500;
unsigned long lastCommand=0;
bool moving=false;
void side(uint8_t en,uint8_t a,uint8_t b,int8_t dir){
  analogWrite(en,0);
  digitalWrite(a,dir>0?HIGH:LOW);
  digitalWrite(b,dir<0?HIGH:LOW);
  if(dir) analogWrite(en,DRIVE_PWM);
}
void stopCar(){
  side(ENA,IN1,IN2,0); side(ENB,IN3,IN4,0); moving=false;
}
void setup(){
  const uint8_t pins[]={ENA,IN1,IN2,IN3,IN4,ENB}; for(uint8_t pin:pins) pinMode(pin,OUTPUT);
  stopCar(); Serial.begin(9600);
}
void loop(){
  while(Serial.available()){
    char cmd=Serial.read();
    if(cmd>='a'&&cmd<='z')cmd-=32;
    if(cmd=='\r'||cmd=='\n'||cmd==' ') continue;
    int8_t l=0,r=0;
    switch(cmd){
      case 'F': l=1;r=1;break;
      case 'B': l=-1;r=-1;break;
      case 'L': l=-1;r=1;break;
      case 'R': l=1;r=-1;break;
      case 'S': stopCar();continue;
      default: stopCar();continue;
    }
    side(ENA,IN1,IN2,l);side(ENB,IN3,IN4,r);
    lastCommand=millis();moving=true;
  }
  if(moving && (millis()-lastCommand>=COMMAND_TIMEOUT_MS)) stopCar();
}

