#include <Wire.h>
#include <ESP32Servo.h>
#include <esp_now.h>
#include <WiFi.h>

// ==========================================
// 1. ESP-NOW CONFIGURATION
// ==========================================
typedef struct struct_message {
  int throttle;   // 1000 - 2000
  int yaw;        // 1000 - 2000
  int pitch;      // 1000 - 2000
  int roll;       // 1000 - 2000
  bool armStatus; // true/false
  int flightMode; 
} struct_message;

struct_message incomingData;
volatile bool is_armed = false;
volatile int ReceiverValue[4] = {1500, 1500, 1000, 1500}; // Roll, Pitch, Throttle, Yaw

// ==========================================
// 2. FLIGHT CONTROLLER VARIABLES (From Video)
// ==========================================
volatile float RatePitch, RateRoll, RateYaw;
float RateCalibrationPitch, RateCalibrationRoll, RateCalibrationYaw, AccXCalibration, AccYCalibration, AccZCalibration;

int ESCfreq=500;
float PAngleRoll=2; float PAnglePitch=PAngleRoll;
float IAngleRoll=0; float IAnglePitch=IAngleRoll;
float DAngleRoll=0; float DAnglePitch=DAngleRoll;

float PRateRoll = 0.625; float IRateRoll = 2.1; float DRateRoll = 0.0088;
float PRatePitch = PRateRoll; float IRatePitch = IRateRoll; float DRatePitch = DRateRoll;
float PRateYaw = 4; float IRateYaw = 3; float DRateYaw = 0;

uint32_t LoopTimer;
float t=0.004;      // time cycle (250Hz)

Servo mot1; Servo mot2; Servo mot3; Servo mot4;
const int mot1_pin = 13; // Front Right
const int mot2_pin = 25; // Rear Right
const int mot3_pin = 14; // Rear Left
const int mot4_pin = 27; // Front Left

volatile float PtermRoll, ItermRoll, DtermRoll, PIDOutputRoll;
volatile float PtermPitch, ItermPitch, DtermPitch, PIDOutputPitch;
volatile float PtermYaw, ItermYaw, DtermYaw, PIDOutputYaw;

int ThrottleIdle = 1170;
int ThrottleCutOff = 1000;

volatile float DesiredRateRoll, DesiredRatePitch, DesiredRateYaw;
volatile float ErrorRateRoll, ErrorRatePitch, ErrorRateYaw;
volatile float InputRoll, InputThrottle, InputPitch, InputYaw;
volatile float PrevErrorRateRoll, PrevErrorRatePitch, PrevErrorRateYaw;
volatile float PrevItermRateRoll, PrevItermRatePitch, PrevItermRateYaw;

volatile float AccX, AccY, AccZ;
volatile float AngleRoll, AnglePitch;
volatile float DesiredAngleRoll, DesiredAnglePitch;
volatile float ErrorAngleRoll, ErrorAnglePitch;
volatile float PrevErrorAngleRoll, PrevErrorAnglePitch;
volatile float PrevItermAngleRoll, PrevItermAnglePitch;

float complementaryAngleRoll = 0.0f;
float complementaryAnglePitch = 0.0f;
volatile float MotorInput1, MotorInput2, MotorInput3, MotorInput4;

// ==========================================
// 3. ESP-NOW CALLBACK (Replaces Radio RX)
// ==========================================
void OnDataRecv(const esp_now_recv_info_t * info, const uint8_t *incomingDataBytes, int len) {
  memcpy(&incomingData, incomingDataBytes, sizeof(incomingData));
  
  // Feed ESP-NOW data directly into his ReceiverValue array
  ReceiverValue[0] = incomingData.roll;
  ReceiverValue[1] = incomingData.pitch;
  ReceiverValue[2] = incomingData.throttle;
  ReceiverValue[3] = incomingData.yaw;
  is_armed = incomingData.armStatus;
}

// ==========================================
// 4. MPU6050 FUNCTIONS
// ==========================================
void gyro_signals(void) {
  Wire.beginTransmission(0x68);
  Wire.write(0x1A); Wire.write(0x05);
  Wire.endTransmission();
  Wire.beginTransmission(0x68);
  Wire.write(0x1C); Wire.write(0x10);
  Wire.endTransmission();
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  Wire.endTransmission(); 
  Wire.requestFrom(0x68,6);
  int16_t AccXLSB = Wire.read() << 8 | Wire.read();
  int16_t AccYLSB = Wire.read() << 8 | Wire.read();
  int16_t AccZLSB = Wire.read() << 8 | Wire.read();
  Wire.beginTransmission(0x68);
  Wire.write(0x1B); Wire.write(0x8);
  Wire.endTransmission();                                        
  Wire.beginTransmission(0x68);
  Wire.write(0x43);
  Wire.endTransmission();
  Wire.requestFrom(0x68,6);
  int16_t GyroX=Wire.read()<<8 | Wire.read();
  int16_t GyroY=Wire.read()<<8 | Wire.read();
  int16_t GyroZ=Wire.read()<<8 | Wire.read();
  
  RateRoll=(float)GyroX/65.5;
  RatePitch=(float)GyroY/65.5;
  RateYaw=(float)GyroZ/65.5;
  AccX=(float)AccXLSB/4096;
  AccY=(float)AccYLSB/4096;
  AccZ=(float)AccZLSB/4096;
}

// ==========================================
// SETUP
// ==========================================
void setup(void) {
  Serial.begin(115200);

  // Initialize I2C (Force Pins 21 and 22)
  Wire.begin(21, 22);
  Wire.setClock(400000);
  delay(250);
  Wire.beginTransmission(0x68);
  Wire.write(0x6B); Wire.write(0x00);
  Wire.endTransmission();

  // Initialize ESP-NOW
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }
  esp_now_register_recv_cb(OnDataRecv);

  // Initialize Motors
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  mot1.attach(mot1_pin,1000,2000); mot1.setPeriodHertz(ESCfreq);
  mot2.attach(mot2_pin,1000,2000); mot2.setPeriodHertz(ESCfreq);
  mot3.attach(mot3_pin,1000,2000); mot3.setPeriodHertz(ESCfreq);
  mot4.attach(mot4_pin,1000,2000); mot4.setPeriodHertz(ESCfreq);

  mot1.writeMicroseconds(1000);
  mot2.writeMicroseconds(1000);
  mot3.writeMicroseconds(1000);
  mot4.writeMicroseconds(1000);
  delay(1500);

  // NOTE: These are HIS calibration offsets. You will need to run the Calibration 
  // script later to find YOUR offsets and replace these!
 RateCalibrationRoll=-0.02; RateCalibrationPitch=-0.02; RateCalibrationYaw=-0.02;
  AccXCalibration=-0.00; AccYCalibration=-0.00; AccZCalibration=-1.00;

  LoopTimer = micros();
  Serial.println("Drone Ready. Waiting for Controller...");
}

// ==========================================
// MAIN LOOP
// ==========================================
void loop(void) {
  gyro_signals();

  RateRoll -= RateCalibrationRoll;
  RatePitch -= RateCalibrationPitch;
  RateYaw -= RateCalibrationYaw;
  AccX -= AccXCalibration;
  AccY -= AccYCalibration;
  AccZ -= AccZCalibration;

  AngleRoll=atan(AccY/sqrt(AccX*AccX+AccZ*AccZ))*57.29;
  AnglePitch=-atan(AccX/sqrt(AccY*AccY+AccZ*AccZ))*57.29;

  complementaryAngleRoll=0.991*(complementaryAngleRoll+RateRoll*t) + 0.009*AngleRoll;
  complementaryAnglePitch=0.991*(complementaryAnglePitch+RatePitch*t) + 0.009*AnglePitch;
  complementaryAngleRoll = constrain(complementaryAngleRoll, -20, 20);
  complementaryAnglePitch = constrain(complementaryAnglePitch, -20, 20);

  // Map Receiver Values to Angles
  DesiredAngleRoll=0.1*(ReceiverValue[0]-1500);
  DesiredAnglePitch=0.1*(ReceiverValue[1]-1500);
  InputThrottle=ReceiverValue[2];
  DesiredRateYaw=0.15*(ReceiverValue[3]-1500);

  // --- PID ROLL ---
  ErrorAngleRoll = DesiredAngleRoll - complementaryAngleRoll;
  PtermRoll = PAngleRoll * ErrorAngleRoll;
  ItermRoll = constrain(PrevItermAngleRoll + (IAngleRoll * (ErrorAngleRoll + PrevErrorAngleRoll) * (t / 2)), -400, 400);
  DtermRoll = DAngleRoll * ((ErrorAngleRoll - PrevErrorAngleRoll) / t);
  DesiredRateRoll = constrain(PtermRoll + ItermRoll + DtermRoll, -400, 400);
  PrevErrorAngleRoll = ErrorAngleRoll; PrevItermAngleRoll = ItermRoll;

  ErrorRateRoll = DesiredRateRoll - RateRoll;
  PtermRoll = PRateRoll * ErrorRateRoll;
  ItermRoll = constrain(PrevItermRateRoll + (IRateRoll * (ErrorRateRoll + PrevErrorRateRoll) * (t / 2)), -400, 400);
  DtermRoll = DRateRoll * ((ErrorRateRoll - PrevErrorRateRoll) / t);
  InputRoll = constrain(PtermRoll + ItermRoll + DtermRoll, -400, 400);
  PrevErrorRateRoll = ErrorRateRoll; PrevItermRateRoll = ItermRoll;

  // --- PID PITCH ---
  ErrorAnglePitch = DesiredAnglePitch - complementaryAnglePitch;
  PtermPitch = PAnglePitch * ErrorAnglePitch;
  ItermPitch = constrain(PrevItermAnglePitch + (IAnglePitch * (ErrorAnglePitch + PrevErrorAnglePitch) * (t / 2)), -400, 400);
  DtermPitch = DAnglePitch * ((ErrorAnglePitch - PrevErrorAnglePitch) / t);
  DesiredRatePitch = constrain(PtermPitch + ItermPitch + DtermPitch, -400, 400);
  PrevErrorAnglePitch = ErrorAnglePitch; PrevItermAnglePitch = ItermPitch;

  ErrorRatePitch = DesiredRatePitch - RatePitch;
  PtermPitch = PRatePitch * ErrorRatePitch;
  ItermPitch = constrain(PrevItermRatePitch + (IRatePitch * (ErrorRatePitch + PrevErrorRatePitch) * (t / 2)), -400, 400);
  DtermPitch = DRatePitch * ((ErrorRatePitch - PrevErrorRatePitch) / t);
  InputPitch = constrain(PtermPitch + ItermPitch + DtermPitch, -400, 400);
  PrevErrorRatePitch = ErrorRatePitch; PrevItermRatePitch = ItermPitch;

  // --- PID YAW ---
  ErrorRateYaw = DesiredRateYaw - RateYaw;
  PtermYaw = PRateYaw * ErrorRateYaw;
  ItermYaw = constrain(PrevItermRateYaw + (IRateYaw * (ErrorRateYaw + PrevErrorRateYaw) * (t / 2)), -400, 400);
  DtermYaw = DRateYaw * ((ErrorRateYaw - PrevErrorRateYaw) / t);
  InputYaw = constrain(PtermYaw + ItermYaw + DtermYaw, -400, 400);
  PrevErrorRateYaw = ErrorRateYaw; PrevItermRateYaw = ItermYaw;

 // --- MIXER ---
  InputThrottle = constrain(InputThrottle, 1000, 1800);
  
  // Pitch is correct, Roll signs inverted to fix the left/right leaning issue
  MotorInput1 = constrain((InputThrottle - InputRoll + InputPitch - InputYaw), ThrottleIdle, 1999); // Front Right
  MotorInput2 = constrain((InputThrottle - InputRoll - InputPitch + InputYaw), ThrottleIdle, 1999); // Rear Right
  MotorInput3 = constrain((InputThrottle + InputRoll - InputPitch - InputYaw), ThrottleIdle, 1999); // Rear Left
  MotorInput4 = constrain((InputThrottle + InputRoll + InputPitch + InputYaw), ThrottleIdle, 1999); // Front Left
  // Using YOUR Red button (is_armed) OR his safety threshold
  if (!is_armed || ReceiverValue[2] < 1030) { 
    MotorInput1 = ThrottleCutOff;
    MotorInput2 = ThrottleCutOff;
    MotorInput3 = ThrottleCutOff;
    MotorInput4 = ThrottleCutOff;

    // Reset PID integrals so it doesn't flip out when armed
    PrevErrorRateRoll=0; PrevErrorRatePitch=0; PrevErrorRateYaw=0;
    PrevItermRateRoll=0; PrevItermRatePitch=0; PrevItermRateYaw=0;
    PrevErrorAngleRoll=0; PrevErrorAnglePitch=0;    
    PrevItermAngleRoll=0; PrevItermAnglePitch=0;
  }

  // --- WRITE TO MOTORS ---
  mot1.writeMicroseconds(MotorInput1);
  mot2.writeMicroseconds(MotorInput2);
  mot3.writeMicroseconds(MotorInput3);
  mot4.writeMicroseconds(MotorInput4);

  // Loop Timing Control (250Hz)
  while (micros() - LoopTimer < (t*1000000)) {
    // Wait
  }
  LoopTimer = micros();
}