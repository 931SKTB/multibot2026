#include <PS2X_lib.h>

// ================= PS2 =================
#define PS2_DAT 5
#define PS2_CMD 17
#define PS2_SEL 16
#define PS2_CLK 12

PS2X ps2x;

// Motor driver inputs
// Logical order throughout this sketch: FL, FR, BL, BR
#define FL_IN1 23
#define FL_IN2 22
#define BL_IN1 18
#define BL_IN2 21
#define FR_IN1 25
#define FR_IN2 26
#define BR_IN1 32
#define BR_IN2 33

// Encoder channels
#define FL1 4
#define FL2 15
#define BL1 2
#define BL2 0
#define FR1 14
#define FR2 27
#define BR1 35
#define BR2 34


// ================= ENCODERS =================
volatile long encoderFL = 0;
volatile long encoderFR = 0;
volatile long encoderBL = 0;
volatile long encoderBR = 0;

#define ENC_COUNTS_PER_360 5500

// ================= SETTINGS =================
#define DEADZONE 15

int M1,M2,M3,M4; // скорость для каждого колеса
 
// ================= PID COEFFICIENTS =================
float Kp1=1.2, Ki1=0.01, Kd1=0.15;// FL
float Kp2=Kp1, Ki2=Ki1, Kd2=Kd1;// FR
float Kp3=Kp1, Ki3=Ki1, Kd3=Kd1;// BL
float Kp4=Kp1, Ki4=Ki1, Kd4=Kd1;// BR

// ================= PID VARIABLES =================
float integral1=0, integral2=0, integral3=0, integral4=0; //накопление ошибки
float lastError1=0, lastError2=0, lastError3=0, lastError4=0; //ошибки с прошлого цикла

int pidOut1=0, pidOut2=0, pidOut3=0, pidOut4=0;//текущая скорость

// ================= SMOOTHING =================
float smoothedM1=0, smoothedM2=0, smoothedM3=0, smoothedM4=0; //филльтр сглаж знач (убирает рывки)
float alpha = 0.3;  // сглаживание скорости стика


int maxDelta = 10; // максимальное изменение PID за один цикл 0 10 20 30 и тд. Огранич ускорение

// ================= SETUP =================
void setup(){

  pinMode(FL_IN1,OUTPUT); // все пины моторов выходы
  pinMode(FL_IN2,OUTPUT);

  pinMode(FR_IN1,OUTPUT);
  pinMode(FR_IN2,OUTPUT);

  pinMode(BL_IN1,OUTPUT);
  pinMode(BL_IN2,OUTPUT);

  pinMode(BR_IN1,OUTPUT);
  pinMode(BR_IN2,OUTPUT);

  stopAllMotors();

  // ===== ENCODERS =====
  pinMode(FL1,INPUT_PULLUP);
  pinMode(FL2,INPUT_PULLUP);
  pinMode(FR1,INPUT_PULLUP);
  pinMode(FR2,INPUT_PULLUP);
  pinMode(BL1,INPUT_PULLUP);
  pinMode(BL2,INPUT_PULLUP);
  pinMode(BR1,INPUT_PULLUP);
  pinMode(BR2,INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(FL1),readEncoderFL,CHANGE);
  attachInterrupt(digitalPinToInterrupt(FR1),readEncoderFR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(BL1),readEncoderBL,CHANGE);
  attachInterrupt(digitalPinToInterrupt(BR1),readEncoderBR,CHANGE);

  while(ps2x.config_gamepad(PS2_CLK,PS2_CMD,PS2_SEL,PS2_DAT,true,false)!=0){  //если гемпад не найден ждать
    delay(1000);
  }
}

// ================= LOOP =================
void loop(){

  ps2x.read_gamepad(false,0);  //обнов данных стиков

  // ===== ROTATION BUTTONS =====
  if(ps2x.ButtonPressed(PSB_TRIANGLE)) rotateAngle(90);
  if(ps2x.ButtonPressed(PSB_SQUARE)) rotateAngle(180);
  if(ps2x.ButtonPressed(PSB_CIRCLE)) rotateAngle(360);

  int LX = ps2x.Analog(PSS_LX) - 128; // 0 центр
  int LY = 128 - ps2x.Analog(PSS_RX);
  int RX = ps2x.Analog(PSS_LY) - 128;

  if(abs(LX)<DEADZONE) LX=0;  
  if(abs(LY)<DEADZONE) LY=0;
  if(abs(RX)<DEADZONE) RX=0;

  float Vx = LX/128.0; // -1-1
  float Vy = LY/128.0;
  float W  = RX/128.0;

  // ===== OMNI KINEMATICS =====
  M1 = (Vy + Vx + W) * 255; //пл
  M2 = (Vy - Vx - W) * 255; //пп
  M3 = (Vy - Vx + W) * 255; //зл
  M4 = (Vy + Vx - W) * 255; //зп

  normalizeMotors(); //нормализция колес

  // ===== SMOOTHING =====
  smoothedM1 = smoothedM1 + (M1 - smoothedM1) * alpha; //сглаживние
  smoothedM2 = smoothedM2 + (M2 - smoothedM2) * alpha;
  smoothedM3 = smoothedM3 + (M3 - smoothedM3) * alpha;
  smoothedM4 = smoothedM4 + (M4 - smoothedM4) * alpha;

  // ===== PID =====
  pidOut1 = PID1(smoothedM1);  //новая скорость мотора
  pidOut2 = PID2(smoothedM2);
  pidOut3 = PID3(smoothedM3);
  pidOut4 = PID4(smoothedM4);

  setMotor(FL_IN1,FL_IN2,pidOut1);  //сигнал драйверу мотора
  setMotor(FR_IN1,FR_IN2,pidOut2);
  setMotor(BL_IN1,BL_IN2,pidOut3);
  setMotor(BR_IN1,BR_IN2,pidOut4);

  delay(10);
}

// ================= PID =================
int PID1(int target){
  float error = target - pidOut1;  //ошибка желаемая скорость и текущая скорость
  integral1 += error;  //интеграл. накопление ошибки
  float derivative = error - lastError1;  //дифферинциал . изменение ошибки

  float output = Kp1*error + Ki1*integral1 + Kd1*derivative;  //пид формула выход засчет пид

  lastError1 = error;   //сохр нов ошибки для D в нов цикл

  // Ограничение изменения PID
  int delta = constrain(output,-maxDelta,maxDelta);  //ограничение скорости 
  pidOut1 += delta; //изменение скорости
  pidOut1 = constrain(pidOut1,-255,255); //огранич скорость

  if(target==0) integral1=0;

  return pidOut1;
}
int PID2(int target){
  float error = target - pidOut2;
  integral2 += error;
  float derivative = error - lastError2;

  float output = Kp2*error + Ki2*integral2 + Kd2*derivative;

  lastError2 = error;

  int delta = constrain(output,-maxDelta,maxDelta);
  pidOut2 += delta;
  pidOut2 = constrain(pidOut2,-255,255);

  if(target==0) integral2=0;

  return pidOut2;
}

int PID3(int target){
  float error = target - pidOut3;
  integral3 += error;
  float derivative = error - lastError3;

  float output = Kp3*error + Ki3*integral3 + Kd3*derivative;

  lastError3 = error;

  int delta = constrain(output,-maxDelta,maxDelta);
  pidOut3 += delta;
  pidOut3 = constrain(pidOut3,-255,255);

  if(target==0) integral3=0;

  return pidOut3;
}

int PID4(int target){
  float error = target - pidOut4;
  integral4 += error;
  float derivative = error - lastError4;

  float output = Kp4*error + Ki4*integral4 + Kd4*derivative;

  lastError4 = error;

  int delta = constrain(output,-maxDelta,maxDelta);
  pidOut4 += delta;
  pidOut4 = constrain(pidOut4,-255,255);

  if(target==0) integral4=0;

  return pidOut4;
}

// ================= NORMALIZE =================
void normalizeMotors(){

  int maxVal = max(abs(M1),abs(M2)); //макс скорость
  maxVal = max(maxVal,abs(M3));
  maxVal = max(maxVal,abs(M4));

  if(maxVal>255){

    M1 = M1*255/maxVal; //если больше уменьшение 
    M2 = M2*255/maxVal;
    M3 = M3*255/maxVal;
    M4 = M4*255/maxVal;

  }  
}

// ================= MOTOR CONTROL =================
void setMotor(int pin1,int pin2,int speed){

  speed = constrain(speed,-255,255);   //огранич скорость

  if(speed>0){
    analogWrite(pin1,speed); //если скорость+ мотор вперед
    analogWrite(pin2,0);
  }
  else if(speed<0){
    analogWrite(pin1,0);
    analogWrite(pin2,-speed); //если - назад
  }
  else{
    analogWrite(pin1,0);
    analogWrite(pin2,0);
  }
}

// ================= STOP =================
void stopAllMotors(){

  analogWrite(FL_IN1,0);
  analogWrite(FL_IN2,0);

  analogWrite(FR_IN1,0);
  analogWrite(FR_IN2,0);

  analogWrite(BL_IN1,0);
  analogWrite(BL_IN2,0);

  analogWrite(BR_IN1,0);
  analogWrite(BR_IN2,0);
}

// ================= ENCODER INTERRUPTS =================
void readEncoderFL(){ int s1=digitalRead(FL1),s2=digitalRead(FL2); encoderFL += (s1!=s2?1:-1);}
void readEncoderFR(){ int s1=digitalRead(FR1),s2=digitalRead(FR2); encoderFR += (s1!=s2?1:-1);}
void readEncoderBL(){ int s1=digitalRead(BL1),s2=digitalRead(BL2); encoderBL += (s1!=s2?1:-1);}
void readEncoderBR(){ int s1=digitalRead(BR1),s2=digitalRead(BR2); encoderBR += (s1!=s2?1:-1);}

// ================= ROTATE FUNCTION =================
void rotateAngle(int angle){

  long targetCounts = (ENC_COUNTS_PER_360 * angle) / 360;

  long startFL = encoderFL;
  long startFR = encoderFR;
  long startBL = encoderBL;
  long startBR = encoderBR;

  int speed = 90;

  while(true){

    long diffFL = abs(encoderFL - startFL);
    long diffFR = abs(encoderFR - startFR);
    long diffBL = abs(encoderBL - startBL);
    long diffBR = abs(encoderBR - startBR);

    if(diffFL >= targetCounts &&
       diffFR >= targetCounts &&
       diffBL >= targetCounts &&
       diffBR >= targetCounts) break;

    setMotor(FL_IN1,FL_IN2,-speed);
    setMotor(FR_IN1,FR_IN2,-speed);
    setMotor(BL_IN1,BL_IN2,-speed);
    setMotor(BR_IN1,BR_IN2,-speed);

    delay(10);
  }

  stopAllMotors();
}