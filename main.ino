
#include <math.h>

// =========================================================================
// SEGUIDOR DE LINHA
// Arduino Mega 2560 + L298N + 3 sensores + HC-SR04
// Controle PD + recuperação de linha + ultrassônico
// =========================================================================

// 1. PINAGEM

const int SENSOR_ESQ = 13;
const int SENSOR_CEN = 11;
const int SENSOR_DIR = 12;

const int LINHA = HIGH;

// L298N
const int ENA = 2;
const int IN1 = 4;
const int IN2 = 5;
const int IN3 = 6;
const int IN4 = 7;
const int ENB = 3;

// HC-SR04
const int TRIG = 30;
const int ECHO = 31;

// =========================================================================
// 2. CONFIGURAÇÕES
// =========================================================================

// Inversão dos motores para avançar
const bool INVERTER_MOTOR_ESQ = true;
const bool INVERTER_MOTOR_DIR = true;

// Velocidades
const int VEL_BASE = 115;
const int VEL_GIRO = 140;

// Controle PD
const float KP = 110.0;
const float KD = 30.0;
const unsigned long PERIODO_PD = 5;

// Linha perdida
const unsigned long TEMPO_LACUNA = 120;
const unsigned long TEMPO_MAX_PERDIDO = 2500;

// Ultrassônico
const int DISTANCIA_PARADA = 15;
const unsigned long INTERVALO_ULTRASSOM = 50;

// Depuração
const bool DEBUG = true;

// =========================================================================
// 3. VARIÁVEIS
// =========================================================================

int ultimoLado = 0;

float erroAnterior = 0;
float correcao = 0;

unsigned long ultimoControle = 0;

bool perdido = false;
unsigned long inicioPerdida = 0;

bool obstaculo = false;
bool paradoPorObstaculo = false;

int leiturasPerto = 0;
unsigned long ultimaMedicao = 0;

// =========================================================================
// 4. SETUP
// =========================================================================

void setup() {

  Serial.begin(9600);

  pinMode(SENSOR_ESQ, INPUT);
  pinMode(SENSOR_CEN, INPUT);
  pinMode(SENSOR_DIR, INPUT);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  digitalWrite(TRIG, LOW);

  desligarMotores();

  delay(2000);
}

// =========================================================================
// 5. LOOP PRINCIPAL
// =========================================================================

void loop() {

  // Verificação de obstáculos
  atualizarObstaculo();

  if (obstaculo) {

    if (!paradoPorObstaculo) {
      frearMotores();
      paradoPorObstaculo = true;
    }

    return;
  }

  paradoPorObstaculo = false;

  // Leitura dos sensores
  int esq = (digitalRead(SENSOR_ESQ) == LINHA) ? 1 : 0;
  int cen = (digitalRead(SENSOR_CEN) == LINHA) ? 1 : 0;
  int dir = (digitalRead(SENSOR_DIR) == LINHA) ? 1 : 0;

  int qtd = esq + cen + dir;

  // Monitor serial
  if (DEBUG) {

    static unsigned long ultimoPrint = 0;

    if (millis() - ultimoPrint > 100) {

      ultimoPrint = millis();

      Serial.print(esq);
      Serial.print(" ");

      Serial.print(cen);
      Serial.print(" ");

      Serial.println(dir);
    }
  }

  // Linha perdida
  if (qtd == 0) {
    tratarLinhaPerdida();
    return;
  }

  perdido = false;

  // =========================================================================
  // CURVAS FECHADAS - SENTIDO CORRIGIDO
  // =========================================================================

  // Linha detectada somente à esquerda
  if (esq && !cen && !dir) {

    ultimoLado = -1;
    erroAnterior = -1;

    moverMotores(VEL_GIRO, -VEL_GIRO);

    return;
  }

  // Linha detectada somente à direita
  if (!esq && !cen && dir) {

    ultimoLado = 1;
    erroAnterior = 1;

    moverMotores(-VEL_GIRO, VEL_GIRO);

    return;
  }

  // =========================================================================
  // CONTROLE PD
  // =========================================================================

  float erro = (float)(dir - esq) / qtd;

  if (erro < 0) {
    ultimoLado = -1;
  }
  else if (erro > 0) {
    ultimoLado = 1;
  }

  unsigned long agora = millis();

  if (agora - ultimoControle >= PERIODO_PD) {

    float derivada = erro - erroAnterior;

    correcao = KP * erro + KD * derivada;

    erroAnterior = erro;

    ultimoControle = agora;
  }

  // Correção invertida
  int velEsq = (int)(VEL_BASE - correcao);
  int velDir = (int)(VEL_BASE + correcao);

  velEsq = constrain(velEsq, 0, 255);
  velDir = constrain(velDir, 0, 255);

  moverMotores(velEsq, velDir);
}

// =========================================================================
// 6. RECUPERAÇÃO DA LINHA
// =========================================================================

void tratarLinhaPerdida() {

  unsigned long agora = millis();

  if (!perdido) {

    perdido = true;
    inicioPerdida = agora;
  }

  unsigned long tempo = agora - inicioPerdida;

  if (tempo > TEMPO_MAX_PERDIDO) {

    desligarMotores();

    return;
  }

  // Pequena falha na linha: avança
  if (fabs(erroAnterior) < 0.1 &&
      tempo < TEMPO_LACUNA) {

    moverMotores(VEL_BASE, VEL_BASE);

    return;
  }

  // Procura a linha à esquerda
  if (ultimoLado < 0) {

    moverMotores(VEL_GIRO, -VEL_GIRO);
  }

  // Procura a linha à direita
  else if (ultimoLado > 0) {

    moverMotores(-VEL_GIRO, VEL_GIRO);
  }

  else {

    moverMotores(VEL_BASE, VEL_BASE);
  }
}

// =========================================================================
// 7. ULTRASSÔNICO
// =========================================================================

void atualizarObstaculo() {

  unsigned long agora = millis();

  if (agora - ultimaMedicao < INTERVALO_ULTRASSOM) {
    return;
  }

  ultimaMedicao = agora;

  long d = medirDistancia();

  if (d > 0 && d <= DISTANCIA_PARADA) {

    if (leiturasPerto < 2) {
      leiturasPerto++;
    }

  }
  else {

    leiturasPerto = 0;
  }

  obstaculo = (leiturasPerto >= 2);
}

long medirDistancia() {

  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG, LOW);

  long duracao = pulseIn(ECHO, HIGH, 3000);

  if (duracao == 0) {
    return 999;
  }

  return (duracao * 0.034) / 2;
}

// =========================================================================
// 8. CONTROLE DOS MOTORES
// =========================================================================

void moverMotores(int velEsq, int velDir) {

  if (INVERTER_MOTOR_ESQ) {
    velEsq = -velEsq;
  }

  if (INVERTER_MOTOR_DIR) {
    velDir = -velDir;
  }

  // Motor esquerdo
  if (velEsq > 0) {

    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);

    analogWrite(ENA, constrain(velEsq, 0, 255));

  }
  else if (velEsq < 0) {

    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);

    analogWrite(ENA, constrain(-velEsq, 0, 255));

  }
  else {

    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, HIGH);

    analogWrite(ENA, 255);
  }

  // Motor direito
  if (velDir > 0) {

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);

    analogWrite(ENB, constrain(velDir, 0, 255));

  }
  else if (velDir < 0) {

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);

    analogWrite(ENB, constrain(-velDir, 0, 255));

  }
  else {

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, HIGH);

    analogWrite(ENB, 255);
  }
}

// =========================================================================
// 9. FREIO
// =========================================================================

void frearMotores() {

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, HIGH);

  analogWrite(ENA, 255);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, HIGH);

  analogWrite(ENB, 255);

  delay(60);

  desligarMotores();
}

// =========================================================================
// 10. DESLIGAR MOTORES
// =========================================================================

void desligarMotores() {

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  analogWrite(ENA, 0);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  analogWrite(ENB, 0);
}
