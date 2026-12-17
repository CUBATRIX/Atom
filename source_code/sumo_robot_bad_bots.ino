#include <IRremote.hpp>
#include <SharpIR.h>
#include <MPU6050.h>
#include <Wire.h>

// ==== Configuração do Controle IR ====
#define IR_RECEIVE_PIN 2
#define LED_PIN 12

// ==== LOCOMOCAO (DRV8833) ====
#define MOT_ESQ_IN1 10
#define MOT_ESQ_IN2 9
#define MOT_DIR_IN1 6
#define MOT_DIR_IN2 5

// ==== PUSH (TB6612FNG) ====
#define PUSH_A_IN1 7
#define PUSH_A_IN2 4
#define PUSH_A_PWM 11
#define PUSH_B_IN1 8
#define PUSH_B_IN2 13
#define PUSH_B_PWM 3

// ==== Velocidades ====
const uint8_t VEL_PATRULHA    = 180;
const uint8_t VEL_PERSECUCAO  = 200;
const uint8_t VEL_ATAQUE_MAX  = 255;
const uint8_t VEL_PUSH        = 255;
const uint8_t VEL_ALINHAMENTO = 100;

// ==== Soft Start ====
const uint8_t SOFT_START_INICIAL = 150;
const uint8_t SOFT_START_FINAL   = 255;
const uint8_t SOFT_START_PASSO   = 15;

// ==== SENSORES ====
#define REFL_ESQ A6
#define REFL_DIR A0
#define IR_ESQ   A5
#define IR_CEN   A3
#define IR_DIR   A1
#define model    430

SharpIR sensorEsq = SharpIR(IR_ESQ, model);
SharpIR sensorCen = SharpIR(IR_CEN, model);
SharpIR sensorDir = SharpIR(IR_DIR, model);

// ==== Constantes ====
const uint8_t  DISTANCIA_ATAQUE      = 15;
const uint8_t  DISTANCIA_PERSEGUICAO = 30;
const uint16_t TEMPO_ATAQUE          = 50;
const uint16_t TEMPO_LOCK_ON_MS      = 150;

// ==== LIMIARES BORDA ====
const uint16_t LIMIAR_BORDA_ESQ = 300;
const uint16_t LIMIAR_BORDA_DIR = 300;

// ==== [MELHORIA 1] Parâmetros do controlador PD de alinhamento ====
// Kp: agressividade do giro. Aumente se o robô demorar a apontar para o alvo.
// Kd: amortecimento. Aumente se o robô "rebolar" (oscilar de lado a lado).
float Kp_alinhar  = 3.0;
float Kd_alinhar  = 1.8;
int   erroAnterior = 0;

// ==== [MELHORIA 3] Modo de Largada ====
enum ModoLargada { ARCO_FLANCO, BOTE_INICIAL };
ModoLargada   modoAtual       = ARCO_FLANCO;
bool          largadaConcluida = false;
unsigned long tempoStart       = 0;

// ==== Estados do Robô ====
enum Estado        { PARADO, READY, EXECUTANDO, STOP };
enum EstadoAtaque  { ATAQUE_BUSCA, ATAQUE_ALINHANDO, ATAQUE_ATACANDO };
enum EstadoEvasao  { EVASAO_INATIVA, EVASAO_PARAR, EVASAO_RECUAR, EVASAO_GIRAR, EVASAO_FINALIZAR };

Estado        estadoAtual  = PARADO;
EstadoAtaque  estadoAtaque = ATAQUE_BUSCA;
EstadoEvasao  estadoEvasao = EVASAO_INATIVA;

unsigned long tempoInicioEvasao = 0;
int           direcaoEvasao     = 0;

int distancia_esq;
int distancia_cen;
int distancia_dir;

uint8_t       contadorAtaque           = 0;
int           direcaoBusca             = 0;
bool          centralizacaoConfirmada  = false;
unsigned long tempoUltimaCentralizacao = 0;

unsigned long tempoUltimoLockOn = 0;
bool          lockOnAtivo       = false;

uint8_t pwmAtualSoftStart = SOFT_START_INICIAL;

// [MELHORIA 2] Tempo de início da busca — usado para expansão da espiral
unsigned long tempoInicioBusca = 0;

// ==== Debug condicional ====
#define DEBUG_SERIAL  // Comente para desativar prints em competição
#ifdef DEBUG_SERIAL
  #define LOG(msg)  Serial.println(F(msg))
  #define LOGV(msg) Serial.print(F(msg))
#else
  #define LOG(msg)
  #define LOGV(msg)
#endif

// ==================================================================
// LOCOMOCAO
// ==================================================================
void setMotores(int velEsq, int velDir) {
  // Garante que PWM nunca ultrapasse 255 nem -255
  velEsq = constrain(velEsq, -255, 255);
  velDir = constrain(velDir, -255, 255);

  if (velEsq >= 0) { analogWrite(MOT_ESQ_IN1, velEsq);  digitalWrite(MOT_ESQ_IN2, LOW); }
  else             { digitalWrite(MOT_ESQ_IN1, LOW);     analogWrite(MOT_ESQ_IN2, -velEsq); }

  if (velDir >= 0) { analogWrite(MOT_DIR_IN1, velDir);  digitalWrite(MOT_DIR_IN2, LOW); }
  else             { digitalWrite(MOT_DIR_IN1, LOW);     analogWrite(MOT_DIR_IN2, -velDir); }
}

void moverFrente(uint8_t v = VEL_PERSECUCAO) { setMotores(v, v); }
void moverTras()                              { setMotores(-VEL_PERSECUCAO, -VEL_PERSECUCAO); }
void girarEsquerda(uint8_t v = VEL_PERSECUCAO){ setMotores(-v, v); }
void girarDireita(uint8_t v = VEL_PERSECUCAO) { setMotores(v, -v); }
void pararMotores() {
  setMotores(0, 0);
  pwmAtualSoftStart = SOFT_START_INICIAL; // reseta soft start ao parar
}

// Soft Start: sobe PWM de SOFT_START_INICIAL até 255 ao longo dos ciclos de loop
void moverFrenteSoftStart() {
  if (pwmAtualSoftStart < SOFT_START_FINAL) {
    pwmAtualSoftStart += SOFT_START_PASSO;
    if (pwmAtualSoftStart > SOFT_START_FINAL) pwmAtualSoftStart = SOFT_START_FINAL;
  }
  setMotores(pwmAtualSoftStart, pwmAtualSoftStart);
}

// ==================================================================
// PUSH
// ==================================================================
void ativarPush() {
  digitalWrite(PUSH_A_IN1, HIGH); digitalWrite(PUSH_A_IN2, LOW); analogWrite(PUSH_A_PWM, VEL_PUSH);
  digitalWrite(PUSH_B_IN1, HIGH); digitalWrite(PUSH_B_IN2, LOW); analogWrite(PUSH_B_PWM, VEL_PUSH);
}
void desativarPush() {
  digitalWrite(PUSH_A_IN1, LOW); digitalWrite(PUSH_A_IN2, LOW); analogWrite(PUSH_A_PWM, 0);
  digitalWrite(PUSH_B_IN1, LOW); digitalWrite(PUSH_B_IN2, LOW); analogWrite(PUSH_B_PWM, 0);
}

// ==================================================================
// SENSORES
// ==================================================================
inline int mediana3(int a, int b, int c) {
  return (a > b) ? ((b > c) ? b : ((a > c) ? c : a))
                 : ((a > c) ? a : ((b > c) ? c : b));
}

void lerSensoresSharp() {
  distancia_esq = mediana3(sensorEsq.distance(), sensorEsq.distance(), sensorEsq.distance());
  distancia_cen = mediana3(sensorCen.distance(), sensorCen.distance(), sensorCen.distance());
  distancia_dir = mediana3(sensorDir.distance(), sensorDir.distance(), sensorDir.distance());
}

bool detectarBordaEsq() { return analogRead(REFL_ESQ) < LIMIAR_BORDA_ESQ; }
bool detectarBordaDir() { return analogRead(REFL_DIR) < LIMIAR_BORDA_DIR; }
bool detectarBorda()    { return detectarBordaEsq() || detectarBordaDir(); }

bool inimigoDetectado() {
  return (distancia_esq < DISTANCIA_PERSEGUICAO ||
          distancia_cen < DISTANCIA_PERSEGUICAO ||
          distancia_dir < DISTANCIA_PERSEGUICAO);
}

bool condicaoAtaqueFrontal() { return distancia_cen < DISTANCIA_ATAQUE; }

bool condicaoVirarEsquerda() { return distancia_esq < DISTANCIA_PERSEGUICAO && distancia_cen >= DISTANCIA_PERSEGUICAO; }
bool condicaoVirarDireita()  { return distancia_dir < DISTANCIA_PERSEGUICAO && distancia_cen >= DISTANCIA_PERSEGUICAO; }
bool condicaoAlvoCentralizado() { return distancia_cen < DISTANCIA_PERSEGUICAO; }

// Lock-on: mantém ataque por TEMPO_LOCK_ON_MS mesmo se o sensor falhar 1 frame
bool condicaoAtaqueLockOn() {
  if (condicaoAtaqueFrontal()) {
    tempoUltimoLockOn = millis();
    lockOnAtivo       = true;
    return true;
  }
  if (lockOnAtivo && (millis() - tempoUltimoLockOn < TEMPO_LOCK_ON_MS)) return true;
  lockOnAtivo = false;
  return false;
}

void resetarLockOn() { lockOnAtivo = false; tempoUltimoLockOn = 0; }

// ==================================================================
// [MELHORIA 1] CONTROLADOR PD DE ALINHAMENTO
// Calcula a correção de velocidade baseada na diferença entre sensores laterais.
// Erro positivo = inimigo mais à direita  → corrige girando para direita.
// Erro negativo = inimigo mais à esquerda → corrige girando para esquerda.
// A derivativa amortece oscilações (efeito "rebolar").
// ==================================================================
int calcularPD() {
  // Usa distância 30 como teto para sensores que não detectam nada (fora do range)
  int leitEsq = (distancia_esq < DISTANCIA_PERSEGUICAO) ? distancia_esq : DISTANCIA_PERSEGUICAO;
  int leitDir = (distancia_dir < DISTANCIA_PERSEGUICAO) ? distancia_dir : DISTANCIA_PERSEGUICAO;

  int erro     = leitDir - leitEsq;             // positivo = inimigo à direita
  erro         = constrain(erro, -25, 25);       // limita para evitar picos de ruído
  int derivativa = erro - erroAnterior;
  erroAnterior   = erro;

  return (int)((erro * Kp_alinhar) + (derivativa * Kd_alinhar));
}

// ==================================================================
// [MELHORIA 2] PATRULHA EM ESPIRAL EXPANSIVA
// A cada segundo sem ver o inimigo, o arco abre mais,
// varrendo uma área crescente na arena.
// ==================================================================
void executarPatrulhaArco() {
  unsigned long tempoSemVer = millis() - tempoInicioBusca;

  // Expansão: a cada 1s sem alvo, aumenta o diferencial de velocidade em 15
  int expansao = (tempoSemVer / 1000) * 15;
  expansao     = constrain(expansao, 0, 70); // máximo de 70 para não virar no eixo

  if (direcaoBusca == 0) {
    // Arco para esquerda: roda esquerda mais devagar
    setMotores(VEL_PATRULHA - 30 - expansao, VEL_PATRULHA + 20);
  } else {
    // Arco para direita: roda direita mais devagar
    setMotores(VEL_PATRULHA + 20, VEL_PATRULHA - 30 - expansao);
  }
}

// ==================================================================
// EVASÃO DE BORDA — Máquina de estados (sem delay)
// ==================================================================
bool executarEvacaoBorda() {
  unsigned long agora = millis();

  if (estadoEvasao == EVASAO_INATIVA) {
    direcaoEvasao     = detectarBordaEsq() ? 1 : 0;
    direcaoBusca      = direcaoEvasao;
    pararMotores();
    estadoEvasao      = EVASAO_PARAR;
    tempoInicioEvasao = agora;
    LOG("EVASAO BORDA INICIADA");
    return false;
  }

  switch (estadoEvasao) {
    case EVASAO_PARAR:
      if (agora - tempoInicioEvasao >= 50) {
        moverTras();
        estadoEvasao = EVASAO_RECUAR; tempoInicioEvasao = agora;
      }
      break;
    case EVASAO_RECUAR:
      if (agora - tempoInicioEvasao >= 150) {
        (direcaoEvasao == 1) ? girarDireita(VEL_PATRULHA) : girarEsquerda(VEL_PATRULHA);
        estadoEvasao = EVASAO_GIRAR; tempoInicioEvasao = agora;
      }
      break;
    case EVASAO_GIRAR:
      if (agora - tempoInicioEvasao >= 300) {
        pararMotores();
        estadoEvasao = EVASAO_FINALIZAR; tempoInicioEvasao = agora;
      }
      break;
    case EVASAO_FINALIZAR:
      if (agora - tempoInicioEvasao >= 50) {
        estadoEvasao = EVASAO_INATIVA;
        LOG("EVASAO CONCLUIDA");
        return true;
      }
      break;
    default: break;
  }
  return false;
}

// ==================================================================
// [MELHORIA 3] LARGADA ESTRATÉGICA
// Chamada uma única vez no início do EXECUTANDO.
// ARCO_FLANCO: curva rápida para atacar de lado (padrão).
// BOTE_INICIAL: disparo reto direto ao centro (ativado pelo botão 4).
// Retorna true enquanto a largada ainda está em andamento.
// ==================================================================
bool executarLargada() {
  if (largadaConcluida) return false;

  unsigned long t = millis() - tempoStart;

  if (modoAtual == BOTE_INICIAL) {
    if (t < 500) {
      moverFrente(VEL_ATAQUE_MAX);
      LOG("LARGADA: Bote Inicial");
    } else {
      largadaConcluida = true;
      LOG("LARGADA: Bote concluido");
    }
  } else { // ARCO_FLANCO (padrão)
    if (t < 700) {
      setMotores(140, 255); // curva rápida para o flanco
      LOG("LARGADA: Arco de Flanco");
    } else {
      largadaConcluida = true;
      LOG("LARGADA: Arco concluido");
    }
  }
  return !largadaConcluida;
}

// ==================================================================
// PERSEGUIÇÃO COM PD
// Usa calcularPD() para alinhar suavemente quando o inimigo está
// nas laterais, e lock-on + soft start para o bote frontal.
// ==================================================================
void executarPerseguicaoComPD() {
  // Prioridade 1: frontal confirmado → ataque total com soft start
  if (condicaoAtaqueLockOn()) {
    moverFrenteSoftStart();
    ativarPush();
    LOG("ATAQUE FRONTAL");
    return;
  }

  // Prioridade 2: inimigo nas laterais → correção PD suave
  if (inimigoDetectado()) {
    int correcao = calcularPD();
    // correcao > 0: inimigo mais à direita → motor esq mais rápido, dir mais lento
    setMotores(
      constrain(VEL_PERSECUCAO + correcao, 0, 255),
      constrain(VEL_PERSECUCAO - correcao, 0, 255)
    );
    desativarPush();
    LOG("PD: Alinhando...");
    return;
  }

  // Prioridade 3: nenhum sinal → avança na esperança de recontato
  moverFrente(VEL_PERSECUCAO);
}

void executarAtaque() {
  if (condicaoAtaqueLockOn()) {
    moverFrenteSoftStart();
    ativarPush();
  } else {
    moverFrente(VEL_PERSECUCAO);
    desativarPush();
  }

  contadorAtaque--;
  if (contadorAtaque == 0) {
    estadoAtaque = ATAQUE_BUSCA;
    desativarPush();
    centralizacaoConfirmada = false;
    resetarLockOn();
    LOG("ATAQUE CONCLUIDO");
  }
}

// ==================================================================
// ESTRATÉGIA PRINCIPAL
// Borda > Largada > Combate (Ataque/Alinhamento PD/Patrulha Espiral)
// ==================================================================
void executarEstrategiaAtaque() {
  // 1. Borda interrompe tudo
  if (estadoEvasao != EVASAO_INATIVA || detectarBorda()) {
    if (executarEvacaoBorda()) {
      estadoAtaque = ATAQUE_BUSCA;
      centralizacaoConfirmada = false;
      resetarLockOn();
      tempoInicioBusca = millis(); // reinicia espiral após evasão
    }
    return;
  }

  // 2. Largada estratégica (apenas nos primeiros instantes)
  if (executarLargada()) return;

  // 3. Debug periódico (1x por segundo)
  static unsigned long ultimoDebug = 0;
  if (millis() - ultimoDebug > 1000) {
    Serial.print(F("E:")); Serial.print(distancia_esq);
    Serial.print(F(" C:")); Serial.print(distancia_cen);
    Serial.print(F(" D:")); Serial.print(distancia_dir);
    Serial.print(F(" LK:")); Serial.println(lockOnAtivo ? F("ON") : F("off"));
    ultimoDebug = millis();
  }

  // 4. Combate principal
  if (inimigoDetectado()) {
    tempoInicioBusca = millis(); // reseta espiral sempre que vê o inimigo

    if (condicaoAtaqueLockOn()) {
      // Bote total
      moverFrenteSoftStart();
      ativarPush();
      estadoAtaque = ATAQUE_ATACANDO;
      if (contadorAtaque == 0) contadorAtaque = TEMPO_ATAQUE;
    } else {
      // Alinhamento suave com PD
      executarPerseguicaoComPD();
      estadoAtaque = ATAQUE_ALINHANDO;
    }
  } else {
    // Ninguém detectado → patrulha em espiral expansiva
    desativarPush();
    executarPatrulhaArco();
    estadoAtaque = ATAQUE_BUSCA;
  }
}

// ==================================================================
// ROTINA INICIAL
// ==================================================================
void executarRotinaInicial() {
  LOG("AGUARDANDO START...");
  while (estadoAtual != EXECUTANDO) {
    digitalWrite(LED_PIN, HIGH);
    verificarComandoIR();
    delay(50);
  }
  digitalWrite(LED_PIN, LOW);
  LOG("PRONTO EM 500ms");
  delay(500);
}

// ==================================================================
// CONTROLE IR
// ==================================================================
void verificarComandoIR() {
  if (!IrReceiver.decode()) return;

  uint8_t cmd = IrReceiver.decodedIRData.command;

  switch (cmd) {
    // Botão READY (0, CH, EQ)
    case 0x0: case 0x45: case 0x16:
      if (estadoAtual == PARADO || estadoAtual == STOP) {
        estadoAtual = READY;
        LOG("READY");
      }
      break;

    // Botão START (1, CH+, PREV)
    case 0x1: case 0x46: case 0x19:
      if (estadoAtual == READY) {
        estadoAtual      = EXECUTANDO;
        largadaConcluida = false;
        tempoStart       = millis();
        pwmAtualSoftStart = SOFT_START_INICIAL;
        tempoInicioBusca  = millis();
        LOG("EXECUTANDO");
      }
      break;

    // Botão STOP (2, NEXT, -)
    case 0x2: case 0x47: case 0xD:
      estadoAtual      = STOP;
      estadoEvasao     = EVASAO_INATIVA;
      largadaConcluida = false;
      pararMotores();
      desativarPush();
      centralizacaoConfirmada = false;
      resetarLockOn();
      LOG("STOP");
      break;

    // [MELHORIA 3] Botão 4: alterna modo de largada
    // 0x8 é o código típico do botão "4" em controles NEC genéricos.
    // Se não funcionar, abra o Serial Monitor e aperte o botão 4 para ver o código real.
    case 0x8:
      if (estadoAtual == READY || estadoAtual == PARADO) {
        modoAtual = (modoAtual == ARCO_FLANCO) ? BOTE_INICIAL : ARCO_FLANCO;
        // Pisca LED 3x para confirmar a troca
        for (uint8_t i = 0; i < 3; i++) {
          digitalWrite(LED_PIN, HIGH); delay(80);
          digitalWrite(LED_PIN, LOW);  delay(80);
        }
        Serial.print(F("MODO LARGADA: "));
        Serial.println(modoAtual == BOTE_INICIAL ? F("BOTE INICIAL") : F("ARCO FLANCO"));
      }
      break;
  }

  IrReceiver.resume();
}

// ==================================================================
// LED
// ==================================================================
void atualizarLED() {
  static uint32_t t = 0;
  switch (estadoAtual) {
    case PARADO:     digitalWrite(LED_PIN, LOW);  break;
    case EXECUTANDO: digitalWrite(LED_PIN, HIGH); break;
    case READY:
      if (millis() - t >= 500) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); t = millis(); }
      break;
    case STOP:
      if (millis() - t >= 250) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); t = millis(); }
      break;
  }
}

// ==================================================================
// SETUP
// ==================================================================
void setup() {
  Serial.begin(115200);

  pinMode(LED_PIN, OUTPUT);
  pinMode(MOT_ESQ_IN1, OUTPUT); pinMode(MOT_ESQ_IN2, OUTPUT);
  pinMode(MOT_DIR_IN1, OUTPUT); pinMode(MOT_DIR_IN2, OUTPUT);
  pinMode(PUSH_A_IN1, OUTPUT);  pinMode(PUSH_A_IN2, OUTPUT); pinMode(PUSH_A_PWM, OUTPUT);
  pinMode(PUSH_B_IN1, OUTPUT);  pinMode(PUSH_B_IN2, OUTPUT); pinMode(PUSH_B_PWM, OUTPUT);

  pararMotores();
  desativarPush();
  digitalWrite(LED_PIN, LOW);
  IrReceiver.begin(IR_RECEIVE_PIN, ENABLE_LED_FEEDBACK);

  Serial.println(F("=== SUMO ROBOT - BAD BOTS EDITION ==="));
  Serial.println(F("[1] PD de alinhamento (Kp=3.0 Kd=1.8)"));
  Serial.println(F("[2] Patrulha espiral expansiva"));
  Serial.println(F("[3] Largada estrategica (bot.4 alterna modo)"));
  Serial.println(F("Modo padrao: ARCO DE FLANCO"));
  Serial.println(F("Bot.4 em READY: troca para BOTE INICIAL"));
  Serial.println(F("Para competicao: comente #define DEBUG_SERIAL"));
  Serial.println(F("====================================="));
}

// ==================================================================
// LOOP PRINCIPAL
// ==================================================================
void loop() {
  lerSensoresSharp();
  verificarComandoIR();
  atualizarLED();

  switch (estadoAtual) {
    case PARADO:
    case STOP:
      pararMotores();
      desativarPush();
      break;
    case READY:
      pararMotores();
      desativarPush();
      executarRotinaInicial();
      break;
    case EXECUTANDO:
      executarEstrategiaAtaque();
      break;
  }

  delay(10);
}
