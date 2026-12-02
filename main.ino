// =========================================================================
// 1. PINAGEM VALIDADA (Arduino Mega 2560)
// =========================================================================

const int SENSOR_ESQ = 13; // Esquerda
const int SENSOR_CEN = 11; // Centro
const int SENSOR_DIR = 12; // Direita

const int LINHA = HIGH; // Preto = 1 | Branco = 0

// Ponte H L298N
const int ENA = 2; // Motor Esquerdo (PWM)
const int IN1 = 4;
const int IN2 = 5;
const int IN3 = 6;
const int IN4 = 7;
const int ENB = 3; // Motor Direito (PWM)

// Sensor Ultrassônico (HC-SR04)
const int TRIG = 22;
const int ECHO = 24;

// =========================================================================
// 2. CALIBRAÇÃO DE VELOCIDADE E SENTIDO DOS MOTORES
// =========================================================================

// Sentido corrigido para ambos andarem PARA FRENTE no sensor do meio:
const bool INVERTER_MOTOR_ESQ = false;
const bool INVERTER_MOTOR_DIR = false;

const int VEL_RETA         = 145; // Velocidade na reta
const int VEL_CURVA_SUAVE  = 0;   // Para a esteira interna na curva leve
const int VEL_GIRO_FECHADO = 180; // Velocidade de giro no eixo em curva fechada
const int DISTANCIA_PARADA = 15;  // Distância em cm para frear diante de obstáculo

int ultimaDirecao = 0;
bool paradoPorObstaculo = false;

// =========================================================================
// 3. SETUP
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

  desligarMotores();
  delay(2000);
}

// =========================================================================
// 4. LOOP PRINCIPAL
// =========================================================================

void loop() {
  // 1. Verifica obstáculo
  long distancia = medirDistancia();
  if (distancia > 0 && distancia <= DISTANCIA_PARADA) {
    if (!paradoPorObstaculo) {
      frearMotores();
      paradoPorObstaculo = true;
    }
    return;
  } else {
    paradoPorObstaculo = false;
  }

  // 2. Lê os 3 sensores
  bool esq = (digitalRead(SENSOR_ESQ) == LINHA);
  bool cen = (digitalRead(SENSOR_CEN) == LINHA);
  bool dir = (digitalRead(SENSOR_DIR) == LINHA);

  // 3. Decisão de movimento
  if (!esq && cen && !dir) {
    // Apenas meio (0 1 0) -> Segue reto para frente
    ultimaDirecao = 0;
    moverMotores(VEL_RETA, VEL_RETA);
  }
  else if (esq && cen && !dir) {
    // Esquerda + Meio (1 1 0) -> Curva suave à esquerda
    ultimaDirecao = -1;
    moverMotores(VEL_CURVA_SUAVE, VEL_RETA);
  }
  else if (esq && !cen && !dir) {
    // Apenas Esquerda (1 0 0) -> Gira no eixo para esquerda
    ultimaDirecao = -1;
    moverMotores(-VEL_GIRO_FECHADO, VEL_GIRO_FECHADO);
  }
  else if (!esq && cen && dir) {
    // Meio + Direita (0 1 1) -> Curva suave à direita
    ultimaDirecao = 1;
    moverMotores(VEL_RETA, VEL_CURVA_SUAVE);
  }
  else if (!esq && !cen && dir) {
    // Apenas Direita (0 0 1) -> Gira no eixo para direita
    ultimaDirecao = 1;
    moverMotores(VEL_GIRO_FECHADO, -VEL_GIRO_FECHADO);
  }
  else if (esq && cen && dir) {
    // Cruzamento (1 1 1) -> Segue reto
    moverMotores(VEL_RETA, VEL_RETA);
  }
  else {
    // Nenhum sensor detecta a linha (0 0 0):
    // Segue reto em vez de ficar rodando sem controle
    moverMotores(VEL_RETA, VEL_RETA);
  }
}

// =========================================================================
// 5. CONTROLE DE MOTORES E SENSORES
// =========================================================================

void moverMotores(int velEsq, int velDir) {
  if (INVERTER_MOTOR_ESQ) velEsq = -velEsq;
  if (INVERTER_MOTOR_DIR) velDir = -velDir;

  // Motor Esquerdo (Canal A)
  if (velEsq > 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, constrain(velEsq, 0, 255));
  } else if (velEsq < 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, constrain(-velEsq, 0, 255));
  } else {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, 255);
  }

  // Motor Direito (Canal B)
  if (velDir > 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, constrain(velDir, 0, 255));
  } else if (velDir < 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, constrain(-velDir, 0, 255));
  } else {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, 255);
  }
}

long medirDistancia() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  long duracao = pulseIn(ECHO, HIGH, 12000);
  if (duracao == 0) return 999;
  return (duracao * 0.034) / 2;
}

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

void desligarMotores() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 0);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, 0);
}
