/*
 * PROYECTO: ROBOT AUTO-BALANCEADO (Péndulo Invertido)
 * PLATAFORMA: Arduino Uno + MPU6050 + L298N
 * INTEGRANTES: Kevin Tamay, Pedro Vinueza, Edgar García.
 */

#include <Wire.h>

// --- 1. DEFINICIÓN DE PINES (CONEXIONES) ---
// Driver L298N
const int ENA = 3;  // Velocidad Motor A (PWM)
const int IN1 = 4;  // Dirección A1
const int IN2 = 5;  // Dirección A2
const int IN3 = 6;  // Dirección B1
const int IN4 = 7;  // Dirección B2
const int ENB = 9;  // Velocidad Motor B (PWM)

// --- 2. VARIABLES DE CONTROL (Sintonización DOE) ---
// Estos valores salieron del Tratamiento 4 (el mejor del experimento)
double Kp = 35.0; 
double Kd = 2.0;
double Ki = 0.0;  // No usamos integral por ahora

double setpoint = -1.5; // Pequeño ajuste si el robot no está perfectamente equilibrado mecánicamente
double angulo_actual, error, error_anterior;
double salida_pwm;

// --- 3. VARIABLES DEL SENSOR MPU6050 ---
int16_t accX, accZ, gyroY;
float angulo_acc, velocidad_gyro;
unsigned long tiempo_anterior;
float dt = 0.005; // Tiempo de muestreo objetivo (5ms)

void setup() {
  Serial.begin(115200); // Velocidad rápida para ver datos en el monitor
  Wire.begin();
  
  // Despertar el sensor MPU6050 (por defecto viene dormido)
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  // Configurar pines de los motores como SALIDA
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  
  tiempo_anterior = millis();
}

void loop() {
  // --- A. LECTURA DEL SENSOR ---
  // Pedimos los datos al MPU6050
  Wire.beginTransmission(0x68);
  Wire.write(0x3B); // Registro donde empiezan los datos de aceleración
  Wire.endTransmission(false);
  Wire.requestFrom(0x68, 14, true);
  
  // Leemos los bytes altos y bajos
  accX = Wire.read()<<8|Wire.read();
  // Saltamos Y, Z, Temp... vamos directo a lo que importa
  Wire.read(); Wire.read(); Wire.read(); Wire.read(); Wire.read(); Wire.read(); 
  accZ = Wire.read()<<8|Wire.read();
  Wire.read(); Wire.read(); // Saltar Temp
  gyroY = Wire.read()<<8|Wire.read();

  // Cálculo del tiempo real transcurrido (dt)
  unsigned long tiempo_actual = millis();
  dt = (tiempo_actual - tiempo_anterior) / 1000.0;
  tiempo_anterior = tiempo_actual;

  // Conversión física básica
  angulo_acc = atan2(accX, accZ) * 57.296; // Convertir radianes a grados
  velocidad_gyro = gyroY / 131.0;          // Sensibilidad estándar

  // --- B. FILTRO COMPLEMENTARIO (Fusión de datos) ---
  // Confiamos 98% en el giroscopio y corregimos 2% con el acelerómetro
  angulo_actual = 0.98 * (angulo_actual + velocidad_gyro * dt) + 0.02 * angulo_acc;

  // --- C. CÁLCULO PID ---
  error = setpoint - angulo_actual;
  
  // La derivada es qué tan rápido cambia el error (velocidad de caída)
  double derivada = (error - error_anterior) / dt;
  
  // Fórmula del PID: Suma de la corrección proporcional y la frenada derivativa
  salida_pwm = (Kp * error) + (Kd * derivada);
  
  error_anterior = error;

  // --- D. ACTUACIÓN (MOTORES) ---
  moverMotores(salida_pwm);
  
  // Pequeña pausa para estabilizar el ciclo
  delay(2); 
}

// Función auxiliar para mover los motores
void moverMotores(double pwm_input) {
  // 1. Limitar el valor (El Arduino solo acepta de -255 a 255)
  if (pwm_input > 255) pwm_input = 255;
  if (pwm_input < -255) pwm_input = -255;

  // 2. Compensación de Zona Muerta (Si es muy poco voltaje, el motor no se mueve)
  // Si el PWM calculado es muy bajo (ej: 10), lo subimos a 40 para que las ruedas giren
  if (abs(pwm_input) < 5) {
    pwm_input = 0; // Si el error es mínimo, relajarse
  } else if (abs(pwm_input) < 40) {
    pwm_input = (pwm_input > 0) ? 40 : -40;
  }

  // 3. Decidir dirección de giro
  if (pwm_input > 0) {
    // Hacia adelante (Para corregir caída hacia atrás)
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  } else {
    // Hacia atrás (Para corregir caída hacia adelante)
    digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
    digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
  }

  // 4. Enviar potencia
  analogWrite(ENA, abs(pwm_input));
  analogWrite(ENB, abs(pwm_input));
}