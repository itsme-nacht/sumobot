#include <Arduino.h>
#include <MeMegaPi.h>
// put function declarations here:
int16_t before_Attack_speed = 100;
int16_t attack_speed = 255;

const int Echo_pin = PIN_A10;
const int Trig_pin = PIN_A11;

const unsigned long TIMEOUT_US = 6000;

const int attack_distance = 40; // distance in cm to start attack
MeMegaPiDCMotor motor1(PORT2A);
MeMegaPiDCMotor motor2(PORT2B); 


void forward(int16_t speed){
  motor1.run(speed);
  motor2.run(speed);
}

void backward(int16_t speed){
  motor1.run(-speed);
  motor2.run(-speed);
}

void stop(){
  motor1.run(0);
  motor2.run(0);
}

void left(int16_t speed){
  motor1.run(-speed);
  motor2.run(speed);
}

void right(int16_t speed){
  motor1.run(speed);
  motor2.run(-speed);
}

void rotate_90_degrees_left(int16_t speed){
  motor1.run(-speed);
  motor2.run(speed);
  delay(1000);
  stop();
}

float getDistanceCm() {
  digitalWrite(Trig_pin, LOW);
  delayMicroseconds(2);
  digitalWrite(Trig_pin, HIGH);
  delayMicroseconds(10);
  digitalWrite(Trig_pin, LOW);

  unsigned long duration = pulseIn(Echo_pin, HIGH, TIMEOUT_US);
  if (duration == 0) return 999.0;

  return (duration * 0.0343) / 2.0;
}



void setup() {
  pinMode(Trig_pin, OUTPUT);
  pinMode(Echo_pin, INPUT);
  // put your setup code here, to run once:
 
}

void loop() {
   static unsigned long lastCheck = 0;
   if (millis() - lastCheck >= 40) {
    lastCheck = millis();
    float distance = getDistanceCm();

  if (distance < attack_distance) {
    forward(attack_speed);
  } else {

    forward(before_Attack_speed);
  }
   }
  
  // put your main code here, to run repeatedly:
}

// put function definitions here:
