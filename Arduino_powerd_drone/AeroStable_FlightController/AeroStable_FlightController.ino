///////////////////////////////////////////////////////////////////////////////////////
// AeroStable Flight Controller Main Code
// Features: Altitude Hold, IMU Stabilization, Custom PID Control
///////////////////////////////////////////////////////////////////////////////////////

#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_BMP280.h>

// BMP280 Barometer for altitude hold
Adafruit_BMP280 bmp;
float reference_altitude = 0;
float current_altitude = 0;
float desired_altitude = 0;
boolean altitude_hold_enabled = false;
float altitude_hold_throttle = 0;

// Custom PID configuration
struct PIDController {
  float kp, ki, kd;
  float integral;
  float previous_error;
  float output_limit;
};

PIDController roll_stabilizer = {1.3, 0.04, 18.0, 0, 0, 400};
PIDController pitch_stabilizer = {1.3, 0.04, 18.0, 0, 0, 400};
PIDController yaw_stabilizer = {4.0, 0.02, 0.0, 0, 0, 400};
PIDController altitude_controller = {25.0, 0.1, 50.0, 0, 0, 200}; // Altitude PID

// System state variables
boolean flight_mode_active = false;
boolean auto_level_enabled = true;
byte eeprom_config[36];
byte previous_ch1, previous_ch2, previous_ch3, previous_ch4;
volatile int receiver_roll, receiver_pitch, receiver_throttle, receiver_yaw;
int motor_outputs[4];
int battery_voltage;
int calibration_counter, device_address;
int receiver_values[5];
int temperature_read;
int accel_data[4], gyro_data[4];
float roll_level_correction, pitch_level_correction;

long accel_x, accel_y, accel_z, accel_magnitude;
unsigned long motor_pulse_timers[4], control_loop_timer;
unsigned long channel_timers[4], current_time;
unsigned long main_loop_timer;
double gyro_pitch_rate, gyro_roll_rate, gyro_yaw_rate;
double gyro_calibration_offsets[4];
float roll_angle_accel, pitch_angle_accel, pitch_angle, roll_angle;
boolean imu_initialized;

// Custom function declarations
float computePID(PIDController* pid, float setpoint, float measurement, float delta_time);
void updateIMUData();
void calculateMotorCommands();
void updateAltitudeControl();
void initializeBarometer();

void setup() {
  for(int i = 0; i <= 35; i++) eeprom_config[i] = EEPROM.read(i);
  device_address = eeprom_config[32];
  
  Wire.begin();
  TWBR = 12;
  DDRD |= B11110000;
  DDRB |= B00110000;
  digitalWrite(12, HIGH);

  // Verify setup signature
  while(eeprom_config[33] != 'A' || eeprom_config[34] != 'S' || eeprom_config[35] != '1') delay(10);

  initializeIMU();
  initializeBarometer();

  // Calibration sequence
  for (calibration_counter = 0; calibration_counter < 1250; calibration_counter++) {
    PORTD |= B11110000;
    delayMicroseconds(1000);
    PORTD &= B00001111;
    delayMicroseconds(3000);
  }

  // Gyro calibration
  for (calibration_counter = 0; calibration_counter < 2000; calibration_counter++) {
    if(calibration_counter % 15 == 0) digitalWrite(12, !digitalRead(12));
    updateIMUData();
    gyro_calibration_offsets[1] += gyro_data[1];
    gyro_calibration_offsets[2] += gyro_data[2];
    gyro_calibration_offsets[3] += gyro_data[3];
    PORTD |= B11110000;
    delayMicroseconds(1000);
    PORTD &= B00001111;
    delay(3);
  }
  
  gyro_calibration_offsets[1] /= 2000;
  gyro_calibration_offsets[2] /= 2000;
  gyro_calibration_offsets[3] /= 2000;

  PCICR |= (1 << PCIE0);
  PCMSK0 |= (1 << PCINT0);
  PCMSK0 |= (1 << PCINT1);
  PCMSK0 |= (1 << PCINT2);
  PCMSK0 |= (1 << PCINT3);

  // Wait for receiver signals
  while(receiver_throttle < 990 || receiver_throttle > 1020 || receiver_yaw < 1400) {
    receiver_throttle = mapReceiverChannel(3);
    receiver_yaw = mapReceiverChannel(4);
    PORTD |= B11110000;
    delayMicroseconds(1000);
    PORTD &= B00001111;
    delay(3);
  }

  battery_voltage = (analogRead(0) + 65) * 1.2317;
  main_loop_timer = micros();
  digitalWrite(12, LOW);
}

void loop() {
  // IMU data processing with custom filtering
  gyro_roll_rate = (gyro_roll_rate * 0.7) + ((gyro_roll_rate / 65.5) * 0.3);
  gyro_pitch_rate = (gyro_pitch_rate * 0.7) + ((gyro_pitch_rate / 65.5) * 0.3);
  gyro_yaw_rate = (gyro_yaw_rate * 0.7) + ((gyro_yaw_rate / 65.5) * 0.3);

  // Custom angle calculation
  pitch_angle += gyro_pitch_rate * 0.0000611;
  roll_angle += gyro_roll_rate * 0.0000611;
  pitch_angle -= roll_angle * sin(gyro_yaw_rate * 0.000001066);
  roll_angle += pitch_angle * sin(gyro_yaw_rate * 0.000001066);

  // Accelerometer angle calculation with NaN protection
  accel_magnitude = sqrt((accel_x*accel_x) + (accel_y*accel_y) + (accel_z*accel_z));
  
  if(abs(accel_y) < accel_magnitude) {
    pitch_angle_accel = asin((float)accel_y/accel_magnitude) * 57.296;
  }
  if(abs(accel_x) < accel_magnitude) {
    roll_angle_accel = asin((float)accel_x/accel_magnitude) * -57.296;
  }

  // Sensor fusion with complementary filter
  pitch_angle = pitch_angle * 0.9996 + pitch_angle_accel * 0.0004;
  roll_angle = roll_angle * 0.9996 + roll_angle_accel * 0.0004;

  // Auto-level adjustments
  pitch_level_correction = pitch_angle * 15;
  roll_level_correction = roll_angle * 15;
  
  if(!auto_level_enabled) {
    pitch_level_correction = 0;
    roll_level_correction = 0;
  }

  // Flight mode activation
  if(receiver_throttle < 1050 && receiver_yaw < 1050) flight_mode_active = 1;
  if(flight_mode_active == 1 && receiver_throttle < 1050 && receiver_yaw > 1450) {
    flight_mode_active = 2;
    pitch_angle = pitch_angle_accel;
    roll_angle = roll_angle_accel;
    imu_initialized = true;
    
    // Reset PID controllers
    roll_stabilizer.integral = 0;
    roll_stabilizer.previous_error = 0;
    pitch_stabilizer.integral = 0;
    pitch_stabilizer.previous_error = 0;
    yaw_stabilizer.integral = 0;
    yaw_stabilizer.previous_error = 0;
    
    // Initialize altitude hold
    if(bmp.begin()) {
      reference_altitude = bmp.readAltitude(1013.25);
      desired_altitude = reference_altitude;
      altitude_hold_throttle = receiver_throttle;
    }
  }
  if(flight_mode_active == 2 && receiver_throttle < 1050 && receiver_yaw > 1950) {
    flight_mode_active = 0;
    altitude_hold_enabled = false;
  }

  // Altitude hold activation (via aux channel or stick combination)
  if(flight_mode_active == 2 && receiver_pitch > 1800) {
    altitude_hold_enabled = true;
    desired_altitude = current_altitude;
    altitude_hold_throttle = receiver_throttle;
  }
  if(receiver_pitch < 1200) {
    altitude_hold_enabled = false;
  }

  // Update altitude control if enabled
  if(altitude_hold_enabled && flight_mode_active == 2) {
    updateAltitudeControl();
  }

  calculateMotorCommands();

  // Motor output limiting
  for(int i = 0; i < 4; i++) {
    if(motor_outputs[i] < 1100) motor_outputs[i] = 1100;
    if(motor_outputs[i] > 2000) motor_outputs[i] = 2000;
  }

  // Main control loop timing
  if(micros() - main_loop_timer > 4050) digitalWrite(12, HIGH);
  while(micros() - main_loop_timer < 4000);
  main_loop_timer = micros();

  // Output motor signals
  PORTD |= B11110000;
  motor_pulse_timers[0] = motor_outputs[0] + main_loop_timer;
  motor_pulse_timers[1] = motor_outputs[1] + main_loop_timer;
  motor_pulse_timers[2] = motor_outputs[2] + main_loop_timer;
  motor_pulse_timers[3] = motor_outputs[3] + main_loop_timer;
  
  updateIMUData();
  
  while(PORTD >= 16) {
    unsigned long esc_timing = micros();
    if(motor_pulse_timers[0] <= esc_timing) PORTD &= B11101111;
    if(motor_pulse_timers[1] <= esc_timing) PORTD &= B11011111;
    if(motor_pulse_timers[2] <= esc_timing) PORTD &= B10111111;
    if(motor_pulse_timers[3] <= esc_timing) PORTD &= B01111111;
  }
}

void updateAltitudeControl() {
  current_altitude = bmp.readAltitude(1013.25);
  float altitude_error = desired_altitude - current_altitude;
  
  // Apply altitude PID
  float altitude_adjustment = computePID(&altitude_controller, 0, altitude_error, 0.004);
  
  // Adjust throttle based on altitude PID
  receiver_throttle = altitude_hold_throttle + altitude_adjustment;
  
  // Limit throttle adjustment
  if(receiver_throttle > 1800) receiver_throttle = 1800;
  if(receiver_throttle < 1100) receiver_throttle = 1100;
}

void calculateMotorCommands() {
  int base_throttle = receiver_throttle;
  
  // Calculate stabilization outputs using custom PID
  float delta_time = 0.004; // 250Hz loop
  float roll_output = computePID(&roll_stabilizer, 0, gyro_roll_rate, delta_time);
  float pitch_output = computePID(&pitch_stabilizer, 0, gyro_pitch_rate, delta_time);
  float yaw_output = computePID(&yaw_stabilizer, 0, gyro_yaw_rate, delta_time);

  // Motor mixing algorithm
  motor_outputs[0] = base_throttle - pitch_output + roll_output - yaw_output;
  motor_outputs[1] = base_throttle + pitch_output + roll_output + yaw_output;
  motor_outputs[2] = base_throttle + pitch_output - roll_output - yaw_output;
  motor_outputs[3] = base_throttle - pitch_output - roll_output + yaw_output;

  // Battery voltage compensation
  if(battery_voltage < 1240 && battery_voltage > 800) {
    float voltage_compensation = (1240 - battery_voltage) / 3500.0;
    for(int i = 0; i < 4; i++) {
      motor_outputs[i] += motor_outputs[i] * voltage_compensation;
    }
  }
}

float computePID(PIDController* pid, float setpoint, float measurement, float delta_time) {
  float error = setpoint - measurement;
  
  // Proportional
  float proportional = pid->kp * error;
  
  // Integral with windup protection
  pid->integral += pid->ki * error * delta_time;
  if(pid->integral > pid->output_limit) pid->integral = pid->output_limit;
  else if(pid->integral < -pid->output_limit) pid->integral = -pid->output_limit;
  
  // Derivative
  float derivative = pid->kd * (error - pid->previous_error) / delta_time;
  pid->previous_error = error;
  
  // Compute output
  float output = proportional + pid->integral + derivative;
  
  // Output limiting
  if(output > pid->output_limit) output = pid->output_limit;
  else if(output < -pid->output_limit) output = -pid->output_limit;
  
  return output;
}

void initializeBarometer() {
  if(!bmp.begin(0x76)) {
    if(!bmp.begin(0x77)) {
      Serial.println(F("BMP280 not found - Altitude hold disabled"));
    }
  } else {
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                    Adafruit_BMP280::SAMPLING_X2,
                    Adafruit_BMP280::SAMPLING_X16,
                    Adafruit_BMP280::FILTER_X16,
                    Adafruit_BMP280::STANDBY_MS_500);
    Serial.println(F("BMP280 initialized - Altitude hold available"));
  }
}

// [Additional functions with modified structure...]