#include <PS2X_lib.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// ============================================================
//  РАСПИНОВКА (плата ESP32 38 pin)
//  Сторона TX/RX  = ЛЕВАЯ часть робота  (FL, BL)
//  Сторона 5V/3V3 = ПРАВАЯ часть робота (FR, BR)
//  На плате: SP = GPIO36, SN = GPIO39.
//  Не использовать: CMD, SD0-SD3, CLK (GPIO6-11, это флеш), EN.
//  Пары пинов каждого мотора и каждого энкодера стоят рядом.
// ============================================================

// ================= PS2 =================
#define PS2_DAT 36   // SP, сторона 5V/3V3, только вход (у модуля PS2 есть своя подтяжка)
#define PS2_CMD 2    // сторона TX/RX
#define PS2_SEL 15   // сторона TX/RX
#define PS2_CLK 21   // сторона TX/RX

constexpr unsigned int PS2_BUTTON_MASK = 0xFFFFu;
PS2X ps2x;

// ================= ДАТЧИК РАССТОЯНИЯ (HC-SR04, питание 3.3 В) =================
#define US_TRIG 13   // сторона 5V/3V3 (выход)
#define US_ECHO 39   // SN, сторона 5V/3V3, только вход. Питание 3.3 В -> Echo 3.3 В, делитель не нужен

#define STOP_DIST 20   // см: ближе - вперёд ехать нельзя
#define SLOW_DIST 60   // см: между STOP и SLOW плавно снижаем скорость вперёд

constexpr int64_t DISTANCE_PERIOD_US = 60000;
constexpr int64_t ECHO_TIMEOUT_US = 25000;

struct DistanceReading {
  int64_t triggeredAtUs;
  uint32_t durationUs;

  float centimeters() const {
    return durationUs == 0 ? 999.0f : durationUs / 58.0f; // 999 = препятствий нет
  }
};

// Блокировка защищает состояние замера при доступе из задач и прерывания.
portMUX_TYPE distanceMux = portMUX_INITIALIZER_UNLOCKED;
DistanceReading latestDistance{-1, 0};
int64_t lastTrigUs = -DISTANCE_PERIOD_US;
int64_t echoStartUs = 0;
uint32_t echoDurationUs = 0;
bool waitingForEcho = false;

// Motor driver inputs
// Logical order throughout this sketch: FL, FR, BL, BR
// ЛЕВАЯ часть (сторона TX/RX)
#define FL_IN1 22
#define FL_IN2 23
#define BL_IN1 19
#define BL_IN2 18
// ПРАВАЯ часть (сторона 5V/3V3)
#define FR_IN1 26
#define FR_IN2 25
#define BR_IN1 33
#define BR_IN2 32

// Encoder channels (1 = канал A на прерывании, 2 = канал B)
// ЛЕВАЯ часть (сторона TX/RX)
#define FL1 5
#define FL2 17
#define BL1 16
#define BL2 4
// ПРАВАЯ часть (сторона 5V/3V3)
#define FR1 14
#define FR2 27
#define BR1 34   // только вход, БЕЗ внутренней подтяжки (см. setup)
#define BR2 35   // только вход, БЕЗ внутренней подтяжки (см. setup)


// ================= ENCODERS =================
volatile long encoderFL = 0;
volatile long encoderFR = 0;
volatile long encoderBL = 0;
volatile long encoderBR = 0;

#define ENC_COUNTS_PER_360 5500
constexpr int TURN_PWM = 90;                    // ШИМ при повороте
constexpr unsigned long TURN_TIMEOUT_MS = 4000; // таймер для защиты от зависания, мс

// ================= AUTONOMOUS SETTINGS =================
constexpr int AUTO_FORWARD_PWM = 50; // ШИМ при движении вперёд
constexpr int AUTO_TURN_ANGLE = 90;   // угол поворота у препятствия, градусы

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

void resetMotorControl(){
  pidOut1 = pidOut2 = pidOut3 = pidOut4 = 0;
  smoothedM1 = smoothedM2 = smoothedM3 = smoothedM4 = 0;
  integral1 = integral2 = integral3 = integral4 = 0;
  lastError1 = lastError2 = lastError3 = lastError4 = 0;
}

// ================= ENCODER INTERRUPTS =================
// IRAM_ATTR: обработчики прерываний на ESP32 должны лежать в IRAM
void IRAM_ATTR readEncoderFL(){ int s1=digitalRead(FL1),s2=digitalRead(FL2); encoderFL += (s1!=s2?1:-1);}
void IRAM_ATTR readEncoderFR(){ int s1=digitalRead(FR1),s2=digitalRead(FR2); encoderFR += (s1!=s2?1:-1);}
void IRAM_ATTR readEncoderBL(){ int s1=digitalRead(BL1),s2=digitalRead(BL2); encoderBL += (s1!=s2?1:-1);}
void IRAM_ATTR readEncoderBR(){ int s1=digitalRead(BR1),s2=digitalRead(BR2); encoderBR += (s1!=s2?1:-1);}

// ================= DISTANCE SENSOR =================
void IRAM_ATTR readEcho(){
  portENTER_CRITICAL_ISR(&distanceMux);
  const int64_t now = esp_timer_get_time();
  if(waitingForEcho && echoDurationUs == 0 && now - lastTrigUs < ECHO_TIMEOUT_US){
    if(digitalRead(US_ECHO)){
      echoStartUs = now; // фронт - начало импульса
    } else if(echoStartUs != 0){
      echoDurationUs = now - echoStartUs; // спад - конец импульса
    }
  }
  portEXIT_CRITICAL_ISR(&distanceMux);
}

// Неблокирующий опрос: раз в 60 мс запускаем замер, результат ловим по прерыванию
void updateDistance(){
  const int64_t now = esp_timer_get_time();
  const bool trigger = now - lastTrigUs >= DISTANCE_PERIOD_US;

  portENTER_CRITICAL(&distanceMux);
  if(waitingForEcho && (echoDurationUs != 0 || now - lastTrigUs >= ECHO_TIMEOUT_US)){
    latestDistance = {lastTrigUs, echoDurationUs};
    waitingForEcho = false;
  }
  if(trigger){
    lastTrigUs = now;
    echoStartUs = 0;
    echoDurationUs = 0;
    waitingForEcho = true;
  }
  portEXIT_CRITICAL(&distanceMux);

  if(trigger){
    digitalWrite(US_TRIG,HIGH);
    delayMicroseconds(10);
    digitalWrite(US_TRIG,LOW);
  }
}

// Фоновая задача поддерживает свой интервал замеров независимо от опроса геймпада.
void distanceTask(void *){
  while(true){
    updateDistance();
    delay(1);
  }
}

DistanceReading readDistance(){
  portENTER_CRITICAL(&distanceMux);
  const DistanceReading reading = latestDistance;
  portEXIT_CRITICAL(&distanceMux);
  return reading;
}

void logDistance(){
  static unsigned long lastLogTime = 0;
  const unsigned long now = millis();
  if(now - lastLogTime < 200) return;

  lastLogTime = now;
  const DistanceReading reading = readDistance();
  if(reading.triggeredAtUs < 0) return;

  if(reading.durationUs == 0){
    Serial.println("[Дальномер] Отражение не получено.");
  } else {
    Serial.printf("[Дальномер] Расстояние до объекта %.1f см.\n", reading.centimeters());
  }
}

// ================= ROTATE FUNCTION =================
struct Rotation {
  bool active = false;
  long targetCounts = 0;
  unsigned long startedAt = 0;
  long startFL = 0;
  long startFR = 0;
  long startBL = 0;
  long startBR = 0;
};

Rotation rotation;
bool autonomous = false;
int64_t lastAutonomousReadingUs = 0;

void setSideSpeeds(int left,int right){
  setMotor(FL_IN1,FL_IN2,left);
  setMotor(FR_IN1,FR_IN2,right);
  setMotor(BL_IN1,BL_IN2,left);
  setMotor(BR_IN1,BR_IN2,right);
}

// Поворот выполняется по шагам, чтобы опрос геймпада продолжался.
void startRotation(int angle){
  Serial.printf("[Поворот] Поворот на %d° начался.\n", angle);
  rotation.targetCounts = (ENC_COUNTS_PER_360 * static_cast<long>(angle)) / 360;
  rotation.startedAt = millis();
  rotation.startFL = encoderFL;
  rotation.startFR = encoderFR;
  rotation.startBL = encoderBL;
  rotation.startBR = encoderBR;
  rotation.active = true;
  setSideSpeeds(TURN_PWM,-TURN_PWM);
}

void finishRotation(){
  rotation.active = false;
  stopAllMotors();

  // Сбрасываем переменные PID, чтобы после поворота робот не дернулся
  resetMotorControl();
  Serial.println("[Поворот] Поворот завершён.");
}

void updateRotation(){
  const long diffFL = abs(encoderFL - rotation.startFL);
  const long diffFR = abs(encoderFR - rotation.startFR);
  const long diffBL = abs(encoderBL - rotation.startBL);
  const long diffBR = abs(encoderBR - rotation.startBR);

  // Считаем средний путь по всем 4 колесам
  const long avgDiff = (diffFL + diffFR + diffBL + diffBR) / 4;
  if(avgDiff >= rotation.targetCounts || millis() - rotation.startedAt > TURN_TIMEOUT_MS){
    finishRotation();
    lastAutonomousReadingUs = esp_timer_get_time();
  }
}

// ================= AUTONOMOUS MOVE =================
void stopMotion(){
  if(rotation.active){
    finishRotation();
  } else {
    stopAllMotors();
    resetMotorControl();
  }

  if(autonomous){
    autonomous = false;
    Serial.println("[Автономный режим] Движение завершено.");
  }
}

void updateAutonomousDrive(){
  // Для нового направления используем только замер, запущенный после поворота
  const DistanceReading reading = readDistance();
  if(reading.triggeredAtUs <= lastAutonomousReadingUs) return;
  lastAutonomousReadingUs = reading.triggeredAtUs;

  if(reading.centimeters() <= STOP_DIST){
    stopAllMotors();
    startRotation(AUTO_TURN_ANGLE);
  } else {
    setSideSpeeds(AUTO_FORWARD_PWM,AUTO_FORWARD_PWM);
  }
}

// ================= SETUP =================
void setup(){

  Serial.begin(115200);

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
  pinMode(BR1,INPUT);          // GPIO34/35: внутренней подтяжки нет. Если сигнал дребезжит -
  pinMode(BR2,INPUT);          // поставить 10к к 3.3V на каждый канал энкодера BR

  attachInterrupt(digitalPinToInterrupt(FL1),readEncoderFL,CHANGE);
  attachInterrupt(digitalPinToInterrupt(FR1),readEncoderFR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(BL1),readEncoderBL,CHANGE);
  attachInterrupt(digitalPinToInterrupt(BR1),readEncoderBR,CHANGE);

  // ===== DISTANCE SENSOR =====
  pinMode(US_TRIG,OUTPUT);
  digitalWrite(US_TRIG,LOW);
  pinMode(US_ECHO,INPUT);
  attachInterrupt(digitalPinToInterrupt(US_ECHO),readEcho,CHANGE);
  xTaskCreate(distanceTask,"distance",2048,nullptr,2,nullptr);

  while(ps2x.config_gamepad(PS2_CLK,PS2_CMD,PS2_SEL,PS2_DAT,true,false)!=0){  //если гемпад не найден ждать
    delay(1000);
  }
}

// ================= MANUAL DRIVE =================
void driveManually(){

  int LX = ps2x.Analog(PSS_LX) - 128; // 0 центр
  int LY = 128 - ps2x.Analog(PSS_LY);
  int RX = ps2x.Analog(PSS_RX) - 128;

  if(abs(LX)<DEADZONE) LX=0;  
  if(abs(LY)<DEADZONE) LY=0;
  if(abs(RX)<DEADZONE) RX=0;

  float Vx = LX/128.0; // -1-1
  float Vy = LY/128.0;
  float W  = RX/128.0;

  // ===== ЗАЩИТА ПО ДАТЧИКУ РАССТОЯНИЯ (датчик смотрит вперёд) =====
  if(Vy > 0){
    const DistanceReading reading = readDistance();
    const float distanceCm = reading.centimeters();
    if(reading.triggeredAtUs < 0 || distanceCm < STOP_DIST) Vy = 0;                                         // слишком близко - стоп
    else if(distanceCm < SLOW_DIST)
      Vy *= (distanceCm - STOP_DIST) / (float)(SLOW_DIST - STOP_DIST);         // плавное замедление
  }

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

}

// ================= LOOP =================
void loop(){
  const bool gamepadOk = ps2x.read_gamepad(false,0);  //обновление данных стиков
  const unsigned int buttons = ps2x.ButtonDataByte() & PS2_BUTTON_MASK;

  // Отбрасываем ложные срабатывания кнопок геймпада
  if(!gamepadOk || buttons == PS2_BUTTON_MASK){
    stopMotion();
  } else {
    // Новые нажатия определяем по двум последним принятым пакетам
    static unsigned int lastValidButtons = 0;
    const unsigned int pressed = buttons & ~lastValidButtons;
    lastValidButtons = buttons;

    // ===== ROTATION AND AUTONOMOUS MOVEMENT =====
    if(pressed & PSB_CROSS){
      const bool startAutonomous = !autonomous;
      stopMotion();
      if(startAutonomous){
        autonomous = true;
        lastAutonomousReadingUs = esp_timer_get_time();
        Serial.println("[Автономный режим] Движение началось.");
      }
    } else if(rotation.active){
      updateRotation();
    } else if(autonomous){
      updateAutonomousDrive();
    } else if(pressed & PSB_TRIANGLE){
      startRotation(90);
    } else if(pressed & PSB_SQUARE){
      startRotation(180);
    } else if(pressed & PSB_CIRCLE){
      startRotation(360);
    } else {
      driveManually();
    }
  }

  logDistance();
  delay(10);
}
