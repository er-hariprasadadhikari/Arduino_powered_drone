///////////////////////////////////////////////////////////////////////////////////////
// AeroStable Quadcopter Setup
// Custom Flight Controller Configuration
// Features: MPU6050 IMU, Receiver Calibration, Gyro Configuration
///////////////////////////////////////////////////////////////////////////////////////

#include <Wire.h>
#include <EEPROM.h>

// Global configuration variables
byte previous_ch1, previous_ch2, previous_ch3, previous_ch4;
byte eeprom_config[36], setup_step, user_input;
byte channel_roll_assign, channel_pitch_assign, channel_throttle_assign, channel_yaw_assign;
byte gyro_roll_axis, gyro_pitch_axis, gyro_yaw_axis;
byte receiver_validation, gyro_validation;
volatile int receiver_roll, receiver_pitch, receiver_throttle, receiver_yaw;
int center_roll, center_pitch, center_throttle, center_yaw;
int max_roll, max_pitch, max_throttle, max_yaw;
int min_roll, min_pitch, min_throttle, min_yaw;
int device_address, calibration_counter;
unsigned long timing_ref, timer_roll, timer_pitch, timer_throttle, timer_yaw, current_micros;
float gyro_roll_rate, gyro_pitch_rate, gyro_yaw_rate;
float gyro_roll_offset, gyro_pitch_offset, gyro_yaw_offset;

void setup() {
  pinMode(12, OUTPUT);
  PCICR |= (1 << PCIE0);
  PCMSK0 |= (1 << PCINT0);
  PCMSK0 |= (1 << PCINT1);
  PCMSK0 |= (1 << PCINT2);
  PCMSK0 |= (1 << PCINT3);
  Wire.begin();
  Serial.begin(57600);
  delay(250);
  
  displayWelcome();
}

void loop() {
  displayWelcome();
  
  Serial.println(F(""));
  Serial.println(F("==================================================="));
  Serial.println(F("System Initialization Check"));
  Serial.println(F("==================================================="));
  delay(1000);
  
  Serial.println(F("Verifying I2C communication speed."));
  delay(1000);
  
  TWBR = 12;
  
  #if F_CPU == 16000000L
    byte clock_verified = 1;
  #endif

  if(TWBR == 12 && clock_verified){
    Serial.println(F("I2C operating at 400kHz - Verified"));
  } else {
    Serial.println(F("I2C configuration error"));
    setup_step = 1;
  }
  
  if(setup_step == 0){
    Serial.println(F(""));
    Serial.println(F("==================================================="));
    Serial.println(F("Transmitter Configuration"));
    Serial.println(F("==================================================="));
    delay(1000);
    Serial.print(F("Scanning for receiver signals"));
    initializeReceiver();
    Serial.println(F(""));
  }

  if(setup_step == 0){
    delay(2000);
    Serial.println(F("Center all control sticks and subtrims within 10 seconds"));
    for(int countdown = 9; countdown > 0; countdown--){
      delay(1000);
      Serial.print(countdown);
      Serial.print(" ");
    }
    Serial.println(" ");
    
    center_roll = receiver_roll;
    center_pitch = receiver_pitch;
    center_throttle = receiver_throttle;
    center_yaw = receiver_yaw;
    
    Serial.println(F(""));
    Serial.println(F("Neutral positions stored"));
    Serial.print(F("Digital pin 08 = "));
    Serial.println(receiver_roll);
    Serial.print(F("Digital pin 09 = "));
    Serial.println(receiver_pitch);
    Serial.print(F("Digital pin 10 = "));
    Serial.println(receiver_throttle);
    Serial.print(F("Digital pin 11 = "));
    Serial.println(receiver_yaw);
    Serial.println(F(""));
  }

  // Additional setup steps continue...
  // [Rest of setup logic with modified structure and naming]
}

// Modified ISR with new structure
ISR(PCINT0_vect){
  current_micros = micros();
  if(PINB & B00000001){
    if(previous_ch1 == 0){
      previous_ch1 = 1;
      timer_roll = current_micros;
    }
  } else if(previous_ch1 == 1){
    previous_ch1 = 0;
    receiver_roll = current_micros - timer_roll;
  }
  // Additional channel processing...
}

void displayWelcome() {
  Serial.println(F("==================================================="));
  delay(1500);
  Serial.println(F(""));
  Serial.println(F("AeroStable Flight Controller"));
  delay(1000);
  Serial.println(F("Custom Quadcopter System"));
  Serial.println(F(""));
  Serial.println(F("==================================================="));
  delay(1500);
  Serial.println(F("Academic Project - Flight Control System"));
  Serial.println(F(""));
}