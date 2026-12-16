#include <Arduino.h>
#include <MeMegaPi.h>
// put function declarations here:
int16_t before_Attack_speed = 100;
int16_t attack_speed = 255;

const int Echo_pin_front = PIN_A10;
const int Trig_pin_front = PIN_A11;

const int Echo_pin_left = PIN_A12;
const int Trig_pin_left = PIN_A13;

const int Echo_pin_right = PIN_A14;
const int Trig_pin_right = PIN_A15;

const unsigned long TIMEOUT_US = 6000;

const int attack_distance = 40; 
MeMegaPiDCMotor motor1(PORT2A);
MeMegaPiDCMotor motor2(PORT2B); 


bool turning = false;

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
} /* kini na function ba di pani sure jud kay di ko ka imagine insaon like pag turn niya 90 degress to the left gud */

float getDistanceCm_front() {
  digitalWrite(Trig_pin_front, LOW);
  delayMicroseconds(2);
  digitalWrite(Trig_pin_front, HIGH);
  delayMicroseconds(10);
  digitalWrite(Trig_pin_front, LOW);

  unsigned long duration = pulseIn(Echo_pin_front, HIGH, TIMEOUT_US);
  if (duration == 0) return 999.0;

  return (duration * 0.0343) / 2.0;
}

float getDistanceCm_left() {
  digitalWrite(Trig_pin_left, LOW);
  delayMicroseconds(2);
  digitalWrite(Trig_pin_left, HIGH);
  delayMicroseconds(10);
  digitalWrite(Trig_pin_left, LOW);

  unsigned long duration = pulseIn(Echo_pin_left, HIGH, TIMEOUT_US);
  if (duration == 0) return 999.0;

  return (duration * 0.0343) / 2.0;
}


float getDistanceCm_right() {
  digitalWrite(Trig_pin_right, LOW);
  delayMicroseconds(2);
  digitalWrite(Trig_pin_right , HIGH);
  delayMicroseconds(10);
  digitalWrite(Trig_pin_right, LOW);

  unsigned long duration = pulseIn(Echo_pin_right, HIGH, TIMEOUT_US);
  if (duration == 0) return 999.0;

  return (duration * 0.0343) / 2.0;
}



void setup() {
  pinMode(Trig_pin_front, OUTPUT);
  pinMode(Echo_pin_front, INPUT);

  pinMode(Trig_pin_left, OUTPUT);
  pinMode(Echo_pin_left, INPUT);

  pinMode(Trig_pin_right, OUTPUT);
  pinMode(Echo_pin_right, INPUT);
  // put your setup code here, to run once:
 
}

void loop() {
   static unsigned long lastCheck = 0;
   if (millis() - lastCheck >= 40) {
    lastCheck = millis();
    float distance_front = getDistanceCm_front();
    float distance_left = getDistanceCm_left();
    float distance_right = getDistanceCm_right();

  if (distance_front < attack_distance) {
    forward(attack_speed);
  } 
  else {

    forward(before_Attack_speed);
  }
  
  if (distance_left < attack_distance) {
      rotate_90_degrees_left(before_Attack_speed);

   }
  


  // put your main code here, to run repeatedly:
}

// put function definitions here:
