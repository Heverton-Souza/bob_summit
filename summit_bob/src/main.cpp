#include <Arduino.h>
#include <Motor_TB6612FNG.h>
#include <MPU6050_YAW_Goytaborgs.h>
#include <pid_controller.h>
#include <ESP32Encoder.h> 
#include <BluetoothSerial.h>

BluetoothSerial BT;

// Estados de movimento
bool roboLigado = false;

// ------------ Motors Instaces and Definitions ----------------//
Motor motor_r;
Motor motor_l;

uint8_t motor_l_front = 13;
uint8_t motor_l_back  = 12;
uint8_t motor_l_pwm   = 14;
uint8_t motor_l_channel = 0; //PWM channel for left motor

uint8_t motor_r_front = 32;
uint8_t motor_r_back  = 33;
uint8_t motor_r_pwm   = 27;
uint8_t motor_r_channel = 1; //PWM channel for right motor

//  ------------ PID Instaces and Definitions ---------------- //
pid_controller pid(7.0f, 0.01f, 0.05f);

const int16_t  MIN_SPEED   = 0;
const uint16_t MAX_SPEED   = 255;
const int16_t  MOTOR_BIAS  = 230;

float setpoint = 0.0f;
float feedback = 0.0f;
unsigned long last_time = 0;

// ------------ Encoder Definitions ---------------- //
#define ENCODER_ESQ_A_PIN 34 
#define ENCODER_ESQ_B_PIN 35 
#define ENCODER_DIR_A_PIN 25 
#define ENCODER_DIR_B_PIN 26 

const long PULSOS_POR_REVOLUCAO = 1966;
const float DIAMETRO_RODA_CM = 10.0; 
const float LARGURA_ROBO_CM = 26.0; 
const float CIRCUNFERENCIA_RODA_CM = DIAMETRO_RODA_CM * PI;
const float DIST_POR_PULSO_CM = CIRCUNFERENCIA_RODA_CM / PULSOS_POR_REVOLUCAO; 

const double FATOR_DIR = 1 + (1 - 320.0 / 330.0);

long pulsos_esq_ant = 0.00; 
long pulsos_dir_ant = 0.00; 
double delta_dist_esq = 0.00;
double delta_dist_dir = 0.00;
double delta_U = 0.00;

ESP32Encoder encoderEsq; 
ESP32Encoder encoderDir; 

void get_distance();
void run();
void lerBluetooth();

// LED
uint8_t led_pin = 19;

// ======================== SETUP ========================== //
void setup() {

  Serial.begin(115200);
  BT.begin("ROBO_ESP32");
  Serial.println("Bluetooth iniciado!");


  // Motores
  motor_l.configure(motor_l_front, motor_l_back , motor_l_pwm, motor_l_channel);
  motor_r.configure(motor_r_front, motor_r_back , motor_r_pwm, motor_r_channel);

  // IMU
  MPU6050_Config();

  // PID
  pid.set_parameters(7.0f, 0.01f, 0.05f);

  // Encoders
  encoderEsq.attachFullQuad(ENCODER_ESQ_A_PIN, ENCODER_ESQ_B_PIN); 
  encoderDir.attachFullQuad(ENCODER_DIR_A_PIN, ENCODER_DIR_B_PIN); 
  encoderEsq.clearCount(); 
  encoderDir.clearCount(); 

  //led
  pinMode(led_pin, OUTPUT);
  digitalWrite(led_pin, LOW);
}

// ======================== LOOP ========================== //
void loop() {
  lerBluetooth();
  Serial.println(yaw);
  if (roboLigado){
    run();
  }
  
  delay(10);
}

void lerBluetooth() {
  if (BT.available()) {
    char comando = BT.read();
    Serial.println(comando);
    if (comando == '1') {     // Start
      roboLigado = true;
      MPU6050_Config();
      delta_dist_esq = 0;
      delta_dist_dir = 0;
      delta_U = 0;
      Serial.println("COMANDO: START");
    }

    if (comando == '0') {     // Stop
      roboLigado = false;
      motor_r.stop();
      motor_l.stop();
      Serial.println("COMANDO: STOP");
    }
  }
}


void run(){

  unsigned long current_time = millis();
  float delta_time = (current_time - last_time) / 1000.0f;

  // IMU
  MPU6050_Read();

  // Encoder / odometria
  get_distance();

  if (delta_U < 900){
    setpoint = 35.0;
  }
  else if (delta_U < 1450){
    setpoint = -5.0;
    if (delta_U > 1400){
      digitalWrite(led_pin, HIGH);
    }
    else{
      digitalWrite(led_pin, LOW);
    }
  }
  else if (delta_U < 2252){
    setpoint = -150.0;
    if (delta_U > 2220){
      digitalWrite(led_pin, HIGH);
    }
    else{
      digitalWrite(led_pin, LOW);
    }
  }
  else if(delta_U < 2672){
    setpoint = 65.0;
    digitalWrite(led_pin, LOW);
  }
  else if (delta_U < 2982){
    setpoint = 100.0;
  }
  else{
    motor_l.stop();
    motor_r.stop();
    digitalWrite(led_pin, HIGH);
    delay(3000);
    digitalWrite(led_pin, LOW);
    
    return;
  }

  // PID
  int control = pid.pid_calculation(setpoint, yaw, delta_time);
  int16_t right_speed = pid.right_motor_speed(MIN_SPEED, MAX_SPEED, MOTOR_BIAS, control);
  int16_t left_speed  = pid.left_motor_speed (MIN_SPEED, MAX_SPEED, MOTOR_BIAS, control);

  motor_r.run(left_speed);
  motor_l.run(right_speed);
  last_time = current_time;

}

void get_distance(){
  long pulsos_esq_atuais = encoderEsq.getCount();
  long pulsos_dir_atuais = -encoderDir.getCount();
  long delta_pulsos_esq = pulsos_esq_atuais - pulsos_esq_ant;
  long delta_pulsos_dir = pulsos_dir_atuais - pulsos_dir_ant;
  //Serial.print("Esquerdo: ");
  //Serial.println(pulsos_esq_atuais);
  //Serial.print("Direito: ");
  //Serial.println(pulsos_dir_atuais);

  double delta_pulsos_esq_corr = (double)delta_pulsos_esq * FATOR_DIR;

  pulsos_esq_ant = pulsos_esq_atuais;
  pulsos_dir_ant = pulsos_dir_atuais;

  delta_dist_esq += delta_pulsos_esq_corr * DIST_POR_PULSO_CM;
  delta_dist_dir += delta_pulsos_dir * DIST_POR_PULSO_CM;

  delta_U = (delta_dist_esq + delta_dist_dir)/2.0;
  //Serial.println(delta_U);
}
