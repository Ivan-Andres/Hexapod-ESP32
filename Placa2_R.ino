#include <driver/ledc.h>
#include <driver/mcpwm.h>
#include <soc/mcpwm_periph.h>

const int M1_CA = 5;  // Pin GPIO donde está conectado el botón
const int M1_CB = 4;  // Pin GPIO donde está conectado el botón

const int M2_CA = 10;   // Pin GPIO donde está conectado el botón
const int M2_CB = 9;  // Pin GPIO donde está conectado el botón

const int M3_CA = 14;  // Pin GPIO donde está conectado el botón
const int M3_CB = 15;  // Pin GPIO donde está conectado el botón

const int M4_CA = 21;  // Pin GPIO donde está conectado el botón
const int M4_CB = 26;  // Pin GPIO donde está conectado el botón

const int M5_CA = 36;  // Pin GPIO donde está conectado el botón
const int M5_CB = 37;  // Pin GPIO donde está conectado el botón

const uint8_t HOME1_PIN = 6;
const uint8_t HOME2_PIN = 11;
const uint8_t HOME3_PIN = 16;
const uint8_t HOME4_PIN = 33;
const uint8_t HOME5_PIN = 38;

volatile bool homeDone1 = false;
volatile bool homeDone2 = false;
volatile bool homeDone3 = false;
volatile bool homeDone4 = false;
volatile bool homeDone5 = false;

float angulo1 = 0;
float angulo2 = 0;
float angulo3 = 0;
float angulo4 = 0;
float angulo5 = 0;

volatile int32_t contador1 = 0;
volatile int32_t contador2 = 0;
volatile int32_t contador3 = 0;
volatile int32_t contador4 = 0;
volatile int32_t contador5 = 0;

unsigned long lastTime = 0;
float lastAng1 = 0;
float lastAng2 = 0;
float lastAng3 = 0;
float lastAng4 = 0;
float lastAng5 = 0;
float vel1 = 0;
float vel2 = 0;
float vel3 = 0;
float vel4 = 0;
float vel5 = 0;

enum SystemState { HOMING,
                   RUNNING };
SystemState state = HOMING;

class MotorControl {
private:
  int APin;            // Pin para dirección
  int BPin;            // Pin para PWM (velocidad)
  int pwmChannel2;     // Canal LEDC para PWM
  int pwmChannel1;     // Canal LEDC para PWM
  int freq = 5000;     // Frecuencia PWM en Hz
  int resolution = 8;  // Resolución PWM en bits (0-255)

public:
  MotorControl(int A, int B, int channel1, int channel2)
    : APin(A), BPin(B), pwmChannel1(channel1), pwmChannel2(channel2) {}

  void setup() {

    ledcAttachChannel(APin, freq, resolution, pwmChannel1);
    ledcAttachChannel(BPin, freq, resolution, pwmChannel2);
  }

  void setSpeed(int speed) {
    int pwmValue = constrain(abs(speed), 0, 255);

    if (speed > 0) {
      ledcWriteChannel(pwmChannel1, pwmValue);
      ledcWriteChannel(pwmChannel2, 0);
    } else if (speed < 0) {
      ledcWriteChannel(pwmChannel1, 0);
      ledcWriteChannel(pwmChannel2, pwmValue);
    } else {
      ledcWriteChannel(pwmChannel1, 0);  // Detener motor
      ledcWriteChannel(pwmChannel2, 0);  // Detener motor
    }
  }
};

class MotorMCPWM {
private:
  mcpwm_unit_t unit;
  mcpwm_timer_t timer;
  gpio_num_t pinA;
  gpio_num_t pinB;

public:
  MotorMCPWM(mcpwm_unit_t _unit, mcpwm_timer_t _timer, gpio_num_t _pinA, gpio_num_t _pinB)
    : unit(_unit), timer(_timer), pinA(_pinA), pinB(_pinB) {}

  void setup() {
    mcpwm_gpio_init(unit, MCPWM0A, pinA);
    mcpwm_gpio_init(unit, MCPWM0B, pinB);

    mcpwm_config_t pwm_config;
    pwm_config.frequency = 5000;
    pwm_config.cmpr_a = 0;
    pwm_config.cmpr_b = 0;
    pwm_config.counter_mode = MCPWM_UP_COUNTER;
    pwm_config.duty_mode = MCPWM_DUTY_MODE_0;

    mcpwm_init(unit, timer, &pwm_config);
  }

  void setSpeed(int speed) {
    float duty = abs(speed) * 100.0 / 255.0;
    if (speed > 0) {
      mcpwm_set_duty(unit, timer, MCPWM_OPR_A, duty);
      mcpwm_set_duty(unit, timer, MCPWM_OPR_B, 0);
    } else if (speed < 0) {
      mcpwm_set_duty(unit, timer, MCPWM_OPR_A, 0);
      mcpwm_set_duty(unit, timer, MCPWM_OPR_B, duty);
    } else {
      mcpwm_set_duty(unit, timer, MCPWM_OPR_A, 0);
      mcpwm_set_duty(unit, timer, MCPWM_OPR_B, 0);
    }
  }
};

void IRAM_ATTR isrEncoder1() {
  static uint8_t ultimo = 0;
  uint8_t a = digitalRead(M1_CA);
  uint8_t b = digitalRead(M1_CB);
  uint8_t ahora = (a << 1) | b;
  // tabla de transición para cuadratura
  const int8_t tabla[16] = {
    0, -1, +1, 0,
    +1, 0, 0, -1,
    -1, 0, 0, +1,
    0, +1, -1, 0
  };
  uint8_t idx = (ultimo << 2) | ahora;
  contador1 += tabla[idx];
  ultimo = ahora;
}
void IRAM_ATTR isrEncoder2() {
  static uint8_t ultimo = 0;
  uint8_t a = digitalRead(M2_CA);
  uint8_t b = digitalRead(M2_CB);
  uint8_t ahora = (a << 1) | b;
  // tabla de transición para cuadratura
  const int8_t tabla[16] = {
    0, -1, +1, 0,
    +1, 0, 0, -1,
    -1, 0, 0, +1,
    0, +1, -1, 0
  };
  uint8_t idx = (ultimo << 2) | ahora;
  contador2 += tabla[idx];
  ultimo = ahora;
}
void IRAM_ATTR isrEncoder3() {
  static uint8_t ultimo = 0;
  uint8_t a = digitalRead(M3_CA);
  uint8_t b = digitalRead(M3_CB);
  uint8_t ahora = (a << 1) | b;
  // tabla de transición para cuadratura
  const int8_t tabla[16] = {
    0, -1, +1, 0,
    +1, 0, 0, -1,
    -1, 0, 0, +1,
    0, +1, -1, 0
  };
  uint8_t idx = (ultimo << 2) | ahora;
  contador3 += tabla[idx];
  ultimo = ahora;
}
void IRAM_ATTR isrEncoder4() {
  static uint8_t ultimo = 0;
  uint8_t a = digitalRead(M4_CA);
  uint8_t b = digitalRead(M4_CB);
  uint8_t ahora = (a << 1) | b;
  // tabla de transición para cuadratura
  const int8_t tabla[16] = {
    0, -1, +1, 0,
    +1, 0, 0, -1,
    -1, 0, 0, +1,
    0, +1, -1, 0
  };
  uint8_t idx = (ultimo << 2) | ahora;
  contador4 += tabla[idx];
  ultimo = ahora;
}
void IRAM_ATTR isrEncoder5() {
  static uint8_t ultimo = 0;
  uint8_t a = digitalRead(M5_CA);
  uint8_t b = digitalRead(M5_CB);
  uint8_t ahora = (a << 1) | b;
  // tabla de transición para cuadratura
  const int8_t tabla[16] = {
    0, -1, +1, 0,
    +1, 0, 0, -1,
    -1, 0, 0, +1,
    0, +1, -1, 0
  };
  uint8_t idx = (ultimo << 2) | ahora;
  contador5 += tabla[idx];
  ultimo = ahora;
}

struct PID {
  float kp, ki, kd;
  float integral = 0, prev_error = 0;
  unsigned long prev_time = 0;

  PID(float _kp, float _ki, float _kd)
    : kp(_kp), ki(_ki), kd(_kd) {}

  float compute(float setpoint, float measurement) {
    unsigned long now = millis();
    float dt = (now - prev_time) / 1000.0f;  // segundos
    if (dt <= 0.0f) dt = 1e-3;

    float error = setpoint - measurement;
    integral += error * dt;
    float derivative = (error - prev_error) / dt;
    prev_error = error;
    prev_time = now;

    return kp * error + ki * integral + kd * derivative;
  }
};

void IRAM_ATTR isrHome1() {
  contador1 = 1984;     // Reinicia el encoder
  homeDone1 = true;  // Señala que el home está hecho
}
void IRAM_ATTR isrHome2() {
  contador2 = 1984;
  homeDone2 = true;
}
void IRAM_ATTR isrHome3() {
  contador3 = 1984;
  homeDone3 = true;
}
void IRAM_ATTR isrHome4() {
  contador4 = 1984;
  homeDone4 = true;
}
void IRAM_ATTR isrHome5() {
  contador5 = 1984;
  homeDone5 = true;
}

// Declara motores con pin de dirección, pin PWM y canal LEDC
MotorControl motor1(2, 1, 0, 1);
MotorControl motor2(8, 7, 2, 3);
MotorControl motor3(12, 13, 4, 5);
MotorControl motor4(43, 44, 6, 7);
MotorMCPWM motor5(MCPWM_UNIT_0, MCPWM_TIMER_0, GPIO_NUM_35, GPIO_NUM_34);

// Cinco controladores PID (ajusta ganacias según tu sistema)
PID pid1(570.0, 0.0, 24.0);
PID pid2(570.0, 0.0, 24.0);
PID pid3(570.0, 0.0, 24.0);
PID pid4(570.0, 0.0, 24.0);
PID pid5(570.0, 0.0, 24.0);

// Setpoints recibidos vía Twist
float sp[5];  // setpoints

void setup() {
  // Serial para debugging
  Serial.begin(115200);

  // Configurar pines del encoder
  pinMode(M1_CA, INPUT_PULLUP);
  pinMode(M1_CB, INPUT_PULLUP);
  pinMode(M2_CA, INPUT_PULLUP);
  pinMode(M2_CB, INPUT_PULLUP);
  pinMode(M3_CA, INPUT_PULLUP);
  pinMode(M3_CB, INPUT_PULLUP);
  pinMode(M4_CA, INPUT_PULLUP);
  pinMode(M4_CB, INPUT_PULLUP);
  pinMode(M5_CA, INPUT_PULLUP);
  pinMode(M5_CB, INPUT_PULLUP);

  // Adjuntar interrupciones a ambos pines del encoder
  attachInterrupt(digitalPinToInterrupt(M1_CA), isrEncoder1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M1_CB), isrEncoder1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M2_CA), isrEncoder2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M2_CB), isrEncoder2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M3_CA), isrEncoder3, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M3_CB), isrEncoder3, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M4_CA), isrEncoder4, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M4_CB), isrEncoder4, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M5_CA), isrEncoder5, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M5_CB), isrEncoder5, CHANGE);

  pinMode(HOME1_PIN, INPUT_PULLUP);
  pinMode(HOME2_PIN, INPUT_PULLUP);
  pinMode(HOME3_PIN, INPUT_PULLUP);
  pinMode(HOME4_PIN, INPUT_PULLUP);
  pinMode(HOME5_PIN, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(HOME1_PIN), isrHome1, FALLING);
  attachInterrupt(digitalPinToInterrupt(HOME2_PIN), isrHome2, FALLING);
  attachInterrupt(digitalPinToInterrupt(HOME3_PIN), isrHome3, FALLING);
  attachInterrupt(digitalPinToInterrupt(HOME4_PIN), isrHome4, FALLING);
  attachInterrupt(digitalPinToInterrupt(HOME5_PIN), isrHome5, FALLING);

  // Setup motores
  motor1.setup();
  motor2.setup();
  motor3.setup();
  motor4.setup();
  motor5.setup();

  motor1.setSpeed(50);
  motor2.setSpeed(50);
  motor3.setSpeed(50);
  motor4.setSpeed(50);
  motor5.setSpeed(50);
}

void loop() {
  if (Serial.available()) {
    String msg = Serial.readStringUntil('\n');
    if (msg.startsWith("CMD:")) {
      msg.remove(0, 4);  // quitar "CMD:"
      int idx = 0;
      char *token = strtok((char *)msg.c_str(), ",");
      while (token != NULL && idx < 5) {
        sp[idx] = atof(token);  // convertir a float
        idx++;
        token = strtok(NULL, ",");
      }
    }
  }

  // // Debug
  // Serial.print("Nuevos SP: ");
  // for (int i = 0; i < 5; i++) {
  //   Serial.print(sp[i]);
  //   Serial.print(" ");
  // }
  // Serial.println();

  switch (state) {
    case HOMING:
      if (homeDone1 == true) {
        motor1.setSpeed(0);
        contador1 = 1984;
        Serial.println("HOME1");
      }
      if (homeDone2 == true) {
        motor2.setSpeed(0);
        contador2 = 1984;
        Serial.println("HOME2");
      }
      if (homeDone3 == true) {
        motor3.setSpeed(0);
        contador3 = 1984;
        Serial.println("HOME3");
      }
      if (homeDone4 == true) {
        motor4.setSpeed(0);
        contador4 = 1984;
        Serial.println("HOME4");
      }
      if (homeDone5 == true) {
        motor5.setSpeed(0);
        contador5 = 1984;
        Serial.println("HOME5");
      }

      if (homeDone1 && homeDone2 && homeDone3 && homeDone4 && homeDone5) {
        state = RUNNING;
        sp[0] = 10.0;
        sp[1] = 10.0;
        sp[2] = 10.0;
        sp[3] = 10.0;
        sp[4] = 10.0;
      }
      break;

    case RUNNING:

      unsigned long now = millis();
      float dt = (now - lastTime) / 1e3;  // segundos

      const float ENC_TO_DEG1 = 360.0f / (64.0f * 131.25f);
      const float ENC_TO_DEG2 = 360.0f / (64.0f * 131.25f * 1.8);

      angulo1 = (contador1 * ENC_TO_DEG1);
      angulo2 = (contador2 * ENC_TO_DEG1);
      angulo3 = (contador3 * ENC_TO_DEG1);
      angulo4 = (contador4 * ENC_TO_DEG1);
      angulo5 = (contador5 * ENC_TO_DEG1);

      if (dt > 0.0f) {
        vel1 = ((angulo1 - lastAng1) / dt) / 6;
        vel2 = ((angulo2 - lastAng2) / dt) / 6;
        vel3 = ((angulo3 - lastAng3) / dt) / 6;
        vel4 = ((angulo4 - lastAng4) / dt) / 6;
        vel5 = ((angulo5 - lastAng5) / dt) / 6;
      }
      lastAng1 = angulo1;
      lastAng2 = angulo2;
      lastAng3 = angulo3;
      lastAng4 = angulo4;
      lastAng5 = angulo5;
      lastTime = now;

      // 3) Calcula señal de control con cada PID
      float u1 = pid1.compute(sp[0], angulo1);
      float u2 = pid2.compute(sp[1], angulo2);
      float u3 = pid3.compute(sp[2], angulo3);
      float u4 = pid4.compute(sp[3], angulo4);
      float u5 = pid5.compute(sp[4], angulo5);

      // 4) Aplica la señal a cada motor (constrain a ±255)
      motor1.setSpeed(constrain((int)u1, -100, 100));
      motor2.setSpeed(constrain((int)u2, -100, 100));
      motor3.setSpeed(constrain((int)u3, -100, 100));
      motor4.setSpeed(constrain((int)u4, -100, 100));
      motor5.setSpeed(constrain((int)u5, -100, 100));

      // 5) Aplicar setpoint como PWM directo
      // motor1.setSpeed(constrain((int)sp[0], -255, 255));
      // motor2.setSpeed(constrain((int)sp[1], -255, 255));
      // motor3.setSpeed(constrain((int)sp[2], -255, 255));
      // motor4.setSpeed(constrain((int)sp[3], -255, 255));
      // motor5.setSpeed(constrain((int)sp[4], -255, 255));

      float vel[5] = { vel1, vel2, vel3, vel4, vel5 };
      float pos[5] = { angulo1, angulo2, angulo3, angulo4, angulo5 };

      // Enviar velocidad al PC
      Serial.print("POS:");
      for (int i = 0; i < 5; i++) {
        Serial.print(pos[i], 3);  // 3 decimales
        if (i < 4) Serial.print(",");
      }
      Serial.println();
      break;
  }

  delay(5);  // pequeña pausa para estabilidad
}
