// =========================================================================
// SEGUIDOR DE LINHA - Arduino Mega 2560 + L298N + 3 sensores + HC-SR04
// Controle PD + recuperação de linha perdida + ultrassom não bloqueante
// =========================================================================

// =========================================================================
// 1. PINAGEM VALIDADA (igual à sua)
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
// 2. AJUSTES (é aqui que você calibra o robô)
// =========================================================================

const bool INVERTER_MOTOR_ESQ = false;
const bool INVERTER_MOTOR_DIR = false;

// --- Velocidades (0 a 255) ---
const int VEL_BASE = 140;  // Velocidade nas retas e base das correções
const int VEL_GIRO = 170;  // Giro no eixo (curva fechada / procurando a linha)

// --- Controle PD ---
// KP: quanto mais alto, mais forte ele corrige o desvio.
// KD: amortece oscilações (aumente se ele ficar "balançando").
const float KP = 110.0;
const float KD = 30.0;
const unsigned long PERIODO_PD = 5; // ms entre cálculos do PD

// --- Linha perdida ---
const unsigned long TEMPO_LACUNA = 120;      // ms seguindo reto se perdeu no centro (falha na linha)
const unsigned long TEMPO_MAX_PERDIDO = 2500; // ms procurando; depois disso para os motores

// --- Obstáculo ---
const int DISTANCIA_PARADA = 15;              // cm
const unsigned long INTERVALO_ULTRASSOM = 50; // ms entre medições

// --- Depuração pela Serial (9600) ---
const bool DEBUG = true;

// =========================================================================
// 3. VARIÁVEIS DE ESTADO
// =========================================================================

int ultimoLado = 0;            // -1 = linha vista à esquerda | +1 = à direita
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

  desligarMotores();
  delay(2000);
}

// =========================================================================
// 5. LOOP PRINCIPAL
// =========================================================================

void loop() {
  // 1. Obstáculo (medição rápida, só a cada INTERVALO_ULTRASSOM)
  atualizarObstaculo();
  if (obstaculo) {
    if (!paradoPorObstaculo) {
      frearMotores();
      paradoPorObstaculo = true;
    }
    return;
  }
  paradoPorObstaculo = false;

  // 2. Lê os 3 sensores
  int esq = (digitalRead(SENSOR_ESQ) == LINHA) ? 1 : 0;
  int cen = (digitalRead(SENSOR_CEN) == LINHA) ? 1 : 0;
  int dir = (digitalRead(SENSOR_DIR) == LINHA) ? 1 : 0;
  int qtd = esq + cen + dir;

  if (DEBUG) {
    static unsigned long ultimoPrint = 0;
    if (millis() - ultimoPrint > 100) {
      ultimoPrint = millis();
      Serial.print(esq); Serial.print(' ');
      Serial.print(cen); Serial.print(' ');
      Serial.println(dir);
    }
  }

  // 3. Perdeu a linha (0 0 0): procura no último lado visto
  if (qtd == 0) {
    tratarLinhaPerdida();
    return;
  }
  perdido = false;

  // 4. Só o sensor externo vê a linha: curva fechada, gira no eixo
  if (esq && !cen && !dir) {
    ultimoLado = -1;
    erroAnterior = -1;
    moverMotores(-VEL_GIRO, VEL_GIRO);
    return;
  }
  if (!esq && !cen && dir) {
    ultimoLado = 1;
    erroAnterior = 1;
    moverMotores(VEL_GIRO, -VEL_GIRO);
    return;
  }

  // 5. Demais casos: controle PD
  // erro: -0.5 (1 1 0) | 0 (0 1 0, 1 1 1, 1 0 1) | +0.5 (0 1 1)
  float erro = (float)(dir - esq) / qtd;
  if (erro < 0) ultimoLado = -1;
  else if (erro > 0) ultimoLado = 1;

  unsigned long agora = millis();
  if (agora - ultimoControle >= PERIODO_PD) {
    float derivada = erro - erroAnterior;
    correcao = KP * erro + KD * derivada;
    erroAnterior = erro;
    ultimoControle = agora;
  }

  // erro negativo (linha à esquerda) => motor esquerdo mais lento => vira à esquerda
  int velEsq = (int)(VEL_BASE + correcao);
  int velDir = (int)(VEL_BASE - correcao);
  moverMotores(constrain(velEsq, 0, 255), constrain(velDir, 0, 255));
}

// =========================================================================
// 6. LINHA PERDIDA
// =========================================================================

void tratarLinhaPerdida() {
  unsigned long agora = millis();
  if (!perdido) {
    perdido = true;
    inicioPerdida = agora;
  }
  unsigned long tempo = agora - inicioPerdida;

  // Procurou demais: para (ele retoma sozinho se achar a linha de novo)
  if (tempo > TEMPO_MAX_PERDIDO) {
    desligarMotores();
    return;
  }

  // Perdeu estando no centro: provável falha na linha, segue reto um instante
  if (fabs(erroAnterior) < 0.1 && tempo < TEMPO_LACUNA) {
    moverMotores(VEL_BASE, VEL_BASE);
    return;
  }

  // Caso contrário, gira para o lado onde a linha foi vista por último
  if (ultimoLado < 0) {
    moverMotores(-VEL_GIRO, VEL_GIRO);
  } else if (ultimoLado > 0) {
    moverMotores(VEL_GIRO, -VEL_GIRO);
  } else {
    moverMotores(VEL_BASE, VEL_BASE); // ainda sem histórico (início)
  }
}

// =========================================================================
// 7. ULTRASSOM
// =========================================================================

void atualizarObstaculo() {
  unsigned long agora = millis();
  if (agora - ultimaMedicao < INTERVALO_ULTRASSOM) return;
  ultimaMedicao = agora;

  long d = medirDistancia();
  if (d > 0 && d <= DISTANCIA_PARADA) {
    if (leiturasPerto < 2) leiturasPerto++;
  } else {
    leiturasPerto = 0;
  }
  // Exige 2 leituras seguidas para evitar parada por ruído
  obstaculo = (leiturasPerto >= 2);
}

long medirDistancia() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  // Timeout de 3 ms (~50 cm): suficiente e não trava o loop
  long duracao = pulseIn(ECHO, HIGH, 3000);
  if (duracao == 0) return 999;
  return (duracao * 0.034) / 2;
}

// =========================================================================
// 8. CONTROLE DE MOTORES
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

// =========================================================================
// COMO CALIBRAR (nesta ordem)
// =========================================================================
// 1. Deixe DEBUG = true, abra o Monitor Serial (9600) e passe o robô pela
//    linha na mão. Deve aparecer 0 1 0 no centro, 1 1 0 / 0 1 1 nos lados.
//    Se, numa curva, ele só mostra 0 0 0, o problema é de hardware: altura
//    dos sensores (3 a 8 mm do chão), potenciômetro de sensibilidade ou
//    espaçamento (deve ser parecido com a largura da linha).
// 2. Começo ruim, não faz curva fechada: aumente VEL_GIRO (ex.: 190) ou
//    reduza VEL_BASE (ex.: 120).
// 3. Balança demais nas retas: reduza KP (ex.: 80) e/ou aumente KD (ex.: 45).
// 4. Reage devagar nas curvas suaves: aumente KP (ex.: 140).
// 5. Só depois que estiver seguindo bem, vá subindo VEL_BASE de 10 em 10.
