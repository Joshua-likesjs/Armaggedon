#include <Wire.h>
#include "Adafruit_TCS34725.h"

// Macros pra acelerar o analogRead (muda o prescaler do ADC)
#define sbi(sfr, bit) (_SFR_BYTE(sfr) |= _BV(bit))
#define cbi(sfr, bit) (_SFR_BYTE(sfr) &= ~_BV(bit))


// ════════════════════════════════════════════════════════════════════
//  1) PINOS E CALIBRAÇÃO — MOTORES E PONTE H TB6612
// ════════════════════════════════════════════════════════════════════
#define EPWMA 5
#define EPWMB 3
#define EAIN2 22
#define EAIN1 24
#define EBIN1 26
#define EBIN2 28
#define DPWMA 7
#define DPWMB 12
#define DAIN2 30
#define DAIN1 32
#define DBIN1 34
#define DBIN2 36

#define PA_EAIN1 2
#define PA_EAIN2 0
#define PA_EBIN1 4
#define PA_EBIN2 6

#define PC_DAIN1 5
#define PC_DAIN2 7
#define PC_DBIN1 3
#define PC_DBIN2 1

const int reto       = 100;
const int giro       = 63;
const int lateral    = 120;
const int irFrente   = 60;
const int tempoFrente = 800;

const int CalE = 3;  
const int CalD = 5;  

int ultimaVel = -1;


// ════════════════════════════════════════════════════════════════════
//  2) DEFINIÇÕES — SENSOR ULTRASSÔNICO (HC-SR04)
// ════════════════════════════════════════════════════════════════════
const bool DEBUG_ULTRASSONICO = false;

#define PINO_TRIG 49
#define PINO_ECHO 48

const float DISTANCIA_LIMITE_CM = 12.0;
const unsigned long TIMEOUT_ECHO_US = 4000UL;

const uint8_t LEITURAS_CONFIRMACAO_OBSTACULO = 20;
const uint8_t MIN_LEITURAS_OBSTACULO_CONFIRMADO = 15;
const unsigned long INTERVALO_CONFIRMACAO_OBSTACULO_MS = 17;

const unsigned long INTERVALO_LEITURA_ULTRASSONICO_MS = 250;

const int LadoObstaculo = 2000;
const int FrenteObstaculo = 2700;

float distanciaUltrassonico = -1.0; 
unsigned long tempoAnteriorUltrassonico = 0;


// ════════════════════════════════════════════════════════════════════
//  3) DEFINIÇÕES — SENSORES DE LINHA (IR)
// ════════════════════════════════════════════════════════════════════
#define s1 A1
#define s2 A2
#define s3 A3
#define s4 A4
#define s5 A5

const int LIMIAR_LINHA = 200;   
const int LIMIAR_FUNDO = 700;   

int TopEs, Es, Centro, Dr, TopDr;


// ════════════════════════════════════════════════════════════════════
//  4) DEFINIÇÕES — SENSORES DE COR (TCS34725)
// ════════════════════════════════════════════════════════════════════
const bool DEBUG_COR = false;

const uint8_t ATIME_10MS = 0xFC;

Adafruit_TCS34725 tcsEsquerdo = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_24MS, TCS34725_GAIN_4X);
Adafruit_TCS34725 tcsDireito  = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_24MS, TCS34725_GAIN_4X);

const uint16_t SATURACAO_MAXIMA = 4096;
const float LIMIAR_SATURACAO = 0.90;

const float HUE_VERDE_MIN     = 79.0;
const float HUE_VERDE_MAX     = 165.0;
const float HUE_VERMELHO_MIN  = 5.0;
const float HUE_VERMELHO_MAX  = 15.0;

const unsigned long TEMPO_ASSENTAMENTO_MS          = 500;
const uint8_t        LEITURAS_PARA_CONFIRMAR        = 20;
const unsigned long  INTERVALO_ENTRE_CONFIRMACOES_MS = 10;
const unsigned long INTERVALO_VERIFICACAO_COR_MS = 24;

const unsigned long TEMPO_FRENTE_VERDE_MS = 900;
const unsigned long TEMPO_GIRO_VERDE_MS   = 1000;
const unsigned long TEMPO_GIRO_VERDE_DUPLO_MS = 2400;

const uint8_t LEITURAS_VERDE_DUPLO = 20;
const uint8_t MIN_LEITURAS_VERDE_DUPLO_CONFIRMADO = 15;
const unsigned long INTERVALO_LEITURA_VERDE_DUPLO_MS = 10;

// NOVO: tempo do "peek" lateral pra checar se o outro lado também tem verde
const unsigned long TEMPO_CHECAGEM_VERDE_DUPLO_MS = 150;

unsigned long tempoAnteriorCor = 0;




enum CorDetectada { COR_PRETO, COR_BRANCO_CINZA, COR_VERDE, COR_VERMELHO, COR_INDEFINIDO, COR_SATURADO };
enum EventoCor { EVENTO_NENHUM, EVENTO_VERDE_ESQUERDO, EVENTO_VERDE_DIREITO, EVENTO_VERDE_DUPLO, EVENTO_VERMELHO };

const char* corParaTexto(CorDetectada cor) {
  switch (cor) {
    case COR_PRETO:         return "PRETO";
    case COR_BRANCO_CINZA:  return "BRANCO/CINZA";
    case COR_VERDE:         return "VERDE";
    case COR_VERMELHO:      return "VERMELHO";
    case COR_SATURADO:      return "SATURADO";
    default:                return "INDEFINIDO";
  }
}

const char* eventoParaTexto(EventoCor evento) {
  switch (evento) {
    case EVENTO_VERDE_ESQUERDO: return "VERDE ESQUERDO";
    case EVENTO_VERDE_DIREITO:  return "VERDE DIREITO";
    case EVENTO_VERDE_DUPLO:    return "VERDE DUPLO (os dois sensores)";
    case EVENTO_VERMELHO:       return "VERMELHO";
    default:                    return "NENHUM";
  }
}


// ════════════════════════════════════════════════════════════════════
//  5) DEFINIÇÕES — MPU6050 (RAMPA)
// ════════════════════════════════════════════════════════════════════
const bool DEBUG_MPU = false;

#define MPU6050_ADDR         0x68
#define MPU6050_PWR_MGMT_1   0x6B
#define MPU6050_ACCEL_XOUT_H 0x3B

const uint8_t CANAL_PCA_MPU = 7;

const int INVERTER_AY = 1;
const int INVERTER_AZ = -1;  
const int INVERTER_GX = -1;  

const float MPU_ACCEL_SENS = 16384.0;
const float MPU_GYRO_SENS  = 131.0;

const float MPU_FILTRO_COMPLEMENTAR = 0.98;

const float DT_MAXIMO_CONFIAVEL = 0.1;

float anguloOffsetCalibracao = 0.0;
const uint8_t AMOSTRAS_CALIBRACAO_ANGULO = 100;

const float ANGULO_RAMPA_SUBIDA_ENTRA  = 8.0;
const float ANGULO_RAMPA_SUBIDA_SAI    = 3.0;
const float ANGULO_RAMPA_DESCIDA_ENTRA = -8.0;
const float ANGULO_RAMPA_DESCIDA_SAI   = -3.0;

const int COMPENSACAO_RAMPA_SUBIDA  = 40;
const int COMPENSACAO_RAMPA_DESCIDA = 0;
const int PWM_RAMPA_SUBIDA = 120;

float anguloPitch = 0.0;
unsigned long tempoAnteriorMPU = 0;

enum EstadoRampa { RAMPA_PLANO, RAMPA_SUBINDO, RAMPA_DESCENDO };
EstadoRampa estadoRampaAtual = RAMPA_PLANO;


// ════════════════════════════════════════════════════════════════════
//  PROTÓTIPOS MANUAIS (evita bug do Arduino IDE com auto-prototype
//  sendo inserido antes da definição dos enums acima)
// ════════════════════════════════════════════════════════════════════
EstadoRampa DetectarEstadoRampa();
CorDetectada ClassificarCor(Adafruit_TCS34725 &sensor, uint8_t canalPCA, const char* rotulo);
EventoCor DetectarEventoCor();
bool ConfirmarEvento(EventoCor eventoAlvo);
bool VerificarVerdeDuplo(bool eventoEhEsquerdo);


// ════════════════════════════════════════════════════════════════════
//  6) FUNÇÕES — MPU6050 (LEITURA, FILTRO E RAMPA)
// ════════════════════════════════════════════════════════════════════
void MPU6050_EscreverRegistro(uint8_t reg, uint8_t valor) {
  selecionarCanalTCA(CANAL_PCA_MPU);
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(valor);
  Wire.endTransmission();
}

void IniciarMPU6050() {
  MPU6050_EscreverRegistro(MPU6050_PWR_MGMT_1, 0x00);
  tempoAnteriorMPU = millis();
}

void CalibrarAnguloZero() {
  float soma = 0;
  for (uint8_t i = 0; i < AMOSTRAS_CALIBRACAO_ANGULO; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    LerMPU6050(ax, ay, az, gx, gy, gz);
    float ayComp = INVERTER_AY * -ay;
    float azComp = INVERTER_AZ * az;
    soma += atan2(-ayComp, azComp) * 180.0 / PI;
    delay(5);
  }
  anguloOffsetCalibracao = soma / AMOSTRAS_CALIBRACAO_ANGULO;
  anguloPitch = 0.0;
  tempoAnteriorMPU = millis();

  if (DEBUG_MPU) {
    Serial.print("[MPU] Calibracao de zero concluida. Offset medido: ");
    Serial.print(anguloOffsetCalibracao, 1);
    Serial.println(" graus");
  }
}

void LerMPU6050(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  selecionarCanalTCA(CANAL_PCA_MPU);
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, 14, true);

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
}

void AtualizarAnguloPitch() {
  int16_t ax, ay, az, gx, gy, gz;
  LerMPU6050(ax, ay, az, gx, gy, gz);

  float ayComp = INVERTER_AY * -ay;
  float azComp = INVERTER_AZ * az;
  float gxComp = INVERTER_GX * -gx;

  float anguloAcel = (atan2(-ayComp, azComp) * 180.0 / PI) - anguloOffsetCalibracao;
  float velocidadeAngular = gxComp / MPU_GYRO_SENS;

  unsigned long agora = millis();
  float dt = (agora - tempoAnteriorMPU) / 1000.0;
  tempoAnteriorMPU = agora;

  if (dt > DT_MAXIMO_CONFIAVEL) {
    anguloPitch = anguloAcel;
    if (DEBUG_MPU) {
      Serial.print("[MPU] dt de "); Serial.print(dt, 3);
      Serial.println("s (loop ficou bloqueado) -> usando acelerometro puro nesse ciclo");
    }
  } else {
    anguloPitch = MPU_FILTRO_COMPLEMENTAR * (anguloPitch + velocidadeAngular * dt)
                + (1.0 - MPU_FILTRO_COMPLEMENTAR) * anguloAcel;
  }

  if (DEBUG_MPU) {
    EstadoRampa estado = DetectarEstadoRampa();
    Serial.print("[RAMPA] Angulo:"); Serial.print(anguloPitch, 1);
    Serial.print(" | Estado: ");
    switch (estado) {
      case RAMPA_SUBINDO:  Serial.println("SUBINDO");  break;
      case RAMPA_DESCENDO: Serial.println("DESCENDO"); break;
      default:              Serial.println("PLANO");    break;
    }
  }
}

const uint8_t CICLOS_CONFIRMACAO_RAMPA = 3; // ajuste conforme necessário
uint8_t contadorRampaSubida = 0;
uint8_t contadorRampaDescida = 0;

EstadoRampa DetectarEstadoRampa() {
  switch (estadoRampaAtual) {
    case RAMPA_SUBINDO:
      if (anguloPitch < ANGULO_RAMPA_SUBIDA_SAI) estadoRampaAtual = RAMPA_PLANO;
      contadorRampaSubida = 0;
      contadorRampaDescida = 0;
      break;
    case RAMPA_DESCENDO:
      if (anguloPitch > ANGULO_RAMPA_DESCIDA_SAI) estadoRampaAtual = RAMPA_PLANO;
      contadorRampaSubida = 0;
      contadorRampaDescida = 0;
      break;
    case RAMPA_PLANO:
    default:
      if (anguloPitch >= ANGULO_RAMPA_SUBIDA_ENTRA) {
        contadorRampaSubida++;
        contadorRampaDescida = 0;
        if (contadorRampaSubida >= CICLOS_CONFIRMACAO_RAMPA) {
          estadoRampaAtual = RAMPA_SUBINDO;
        }
      } else if (anguloPitch <= ANGULO_RAMPA_DESCIDA_ENTRA) {
        contadorRampaDescida++;
        contadorRampaSubida = 0;
        if (contadorRampaDescida >= CICLOS_CONFIRMACAO_RAMPA) {
          estadoRampaAtual = RAMPA_DESCENDO;
        }
      } else {
        contadorRampaSubida = 0;
        contadorRampaDescida = 0;
      }
      break;
  }
  return estadoRampaAtual;
}

int VelocidadeComReto() {
  switch (DetectarEstadoRampa()) {
    case RAMPA_SUBINDO:  return PWM_RAMPA_SUBIDA;
    case RAMPA_DESCENDO: return constrain(reto - COMPENSACAO_RAMPA_DESCIDA, 0, 255);
    default:              return reto;
  }
}


// ════════════════════════════════════════════════════════════════════
//  7) FUNÇÕES — SENSOR ULTRASSÔNICO (HC-SR04)
// ════════════════════════════════════════════════════════════════════
float LerDistanciaUltrassonico() {
  digitalWrite(PINO_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PINO_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PINO_TRIG, LOW);

  unsigned long duracaoUs = pulseIn(PINO_ECHO, HIGH, TIMEOUT_ECHO_US);

  float distancia;
  if (duracaoUs == 0) {
    distancia = -1.0;
  } else {
    distancia = (duracaoUs * 0.0343) / 2.0;
  }

  if (DEBUG_ULTRASSONICO) {
    Serial.print("[ULTRASSONICO] distancia:");
    if (distancia < 0) Serial.println("sem eco");
    else { Serial.print(distancia, 1); Serial.println(" cm"); }
  }

  return distancia;
}

bool LeituraIndicaObstaculo(float distancia) {
  return (distancia > 0 && distancia <= DISTANCIA_LIMITE_CM);
}

bool ObstaculoDetectado() {
  return LeituraIndicaObstaculo(distanciaUltrassonico);
}

bool ConfirmarObstaculoFreado() {
  uint8_t leiturasConfirmadas = 0;
  for (uint8_t i = 0; i < LEITURAS_CONFIRMACAO_OBSTACULO; i++) {
    distanciaUltrassonico = LerDistanciaUltrassonico();
    if (LeituraIndicaObstaculo(distanciaUltrassonico)) {
      leiturasConfirmadas++;
    }
    delay(INTERVALO_CONFIRMACAO_OBSTACULO_MS);
  }
  if (DEBUG_ULTRASSONICO) {
    Serial.print("[ULTRASSONICO] Confirmacoes: ");
    Serial.print(leiturasConfirmadas);
    Serial.print("/");
    Serial.println(LEITURAS_CONFIRMACAO_OBSTACULO);
  }
  return leiturasConfirmadas >= MIN_LEITURAS_OBSTACULO_CONFIRMADO;
}


// ════════════════════════════════════════════════════════════════════
//  8) FUNÇÕES — MOTORES E DIREÇÃO
// ════════════════════════════════════════════════════════════════════
void AtivarPWMs(int vel) {
  if (vel == ultimaVel) return;
  ultimaVel = vel;

  analogWrite(EPWMA, constrain(vel - CalD, 0, 255));
  analogWrite(EPWMB, constrain(vel - CalE, 0, 255));
  analogWrite(DPWMA, constrain(vel - CalE, 0, 255));
  analogWrite(DPWMB, constrain(vel - CalD, 0, 255));
}

void Esquerdos(bool formaT, bool formaD) {
  uint8_t p = PORTA;
  if (formaT)  p |= _BV(PA_EAIN1); else p &= ~_BV(PA_EAIN1);
  if (!formaT) p |= _BV(PA_EAIN2); else p &= ~_BV(PA_EAIN2);
  if (formaD)  p |= _BV(PA_EBIN1); else p &= ~_BV(PA_EBIN1);
  if (!formaD) p |= _BV(PA_EBIN2); else p &= ~_BV(PA_EBIN2);
  PORTA = p;
}

void Direitos(bool formaT, bool formaD) {
  uint8_t p = PORTC;
  if (formaT)  p |= _BV(PC_DAIN1); else p &= ~_BV(PC_DAIN1);
  if (!formaT) p |= _BV(PC_DAIN2); else p &= ~_BV(PC_DAIN2);
  if (formaD)  p |= _BV(PC_DBIN1); else p &= ~_BV(PC_DBIN1);
  if (!formaD) p |= _BV(PC_DBIN2); else p &= ~_BV(PC_DBIN2);
  PORTC = p;
}

void FrenteAtras(bool forma, int vel) {
  Direitos(forma, forma);
  Esquerdos(forma, forma);
  AtivarPWMs(vel);
}

void GirarDireitaEsquerda(bool forma, int vel) {
  if (forma) {
    Direitos(false, false);
    Esquerdos(true, true);
  } else {
    Direitos(true, true);
    Esquerdos(false, false);
  }
  analogWrite(EPWMA, vel);
  analogWrite(DPWMA, vel);
  analogWrite(EPWMB, vel);
  analogWrite(DPWMB, vel);
  ultimaVel = -1;
}

void IrDireitaEsquerda(bool forma, int vel) {
  if (forma) {
    Direitos(true, false);
    Esquerdos(true, false);
  } else {
    Direitos(false, true);
    Esquerdos(false, true);
  }
  AtivarPWMs(vel);
}

void Frear() {
  analogWrite(EPWMA, 255);
  analogWrite(EPWMB, 255);
  analogWrite(DPWMA, 255);
  analogWrite(DPWMB, 255);
  PORTA |= _BV(PA_EAIN1) | _BV(PA_EAIN2) | _BV(PA_EBIN1) | _BV(PA_EBIN2);
  PORTC |= _BV(PC_DAIN1) | _BV(PC_DAIN2) | _BV(PC_DBIN1) | _BV(PC_DBIN2);
  ultimaVel = -1;
}


// ════════════════════════════════════════════════════════════════════
//  9) FUNÇÕES — SENSORES DE LINHA (IR)
// ════════════════════════════════════════════════════════════════════
void LerSensores() {
  TopEs  = analogRead(s1);
  Es     = analogRead(s2);
  Centro = analogRead(s3);
  Dr     = analogRead(s4);
  TopDr  = analogRead(s5);
}

bool verificaLinhaT() {
  if (Es <= LIMIAR_LINHA && Centro <= LIMIAR_LINHA && Dr <= LIMIAR_LINHA) {
    FrenteAtras(true, VelocidadeComReto());
    delay(500);
    return true;
  }
  return false;
}

void seguirlinha() {
  bool vTopEs  = TopEs  > LIMIAR_LINHA;
  bool vEs     = Es     > LIMIAR_LINHA;
  bool vCentro = Centro > LIMIAR_LINHA;
  bool vDr     = Dr     > LIMIAR_LINHA;
  bool vTopDr  = TopDr  > LIMIAR_LINHA;

  if (verificaLinhaT()) return;

  if ((vTopEs && vEs && vCentro && vDr && vTopDr) || (vTopEs && vEs && !vCentro && vDr && vTopDr)) {
    FrenteAtras(true, VelocidadeComReto());
  }
  else if (!vTopEs) {
    FrenteAtras(true, irFrente);
    delay(tempoFrente);
    LerSensores();

    while (Centro > LIMIAR_LINHA) {
      Centro = analogRead(s3);
      Es     = analogRead(s2);
      Dr     = analogRead(s4);
      TopDr  = analogRead(s5);
      if (Dr <= LIMIAR_LINHA || TopDr <= LIMIAR_LINHA) {
        while (Centro > LIMIAR_LINHA) {
          GirarDireitaEsquerda(true, lateral);
          Centro = analogRead(s3);
          Es     = analogRead(s2);
          TopEs  = analogRead(s1);
          if (verificaLinhaT()) return;
        }
        FrenteAtras(true, VelocidadeComReto());
        delay(500);
        return;
      }
      if (verificaLinhaT()) return;
      GirarDireitaEsquerda(false, lateral);
    }
  }
  else if (!vTopDr) {
    FrenteAtras(true, irFrente);
    delay(tempoFrente);
    LerSensores();

    while (Centro > LIMIAR_LINHA) {
      Centro = analogRead(s3);
      Es     = analogRead(s2);
      Dr     = analogRead(s4);
      TopEs  = analogRead(s1);
      if (Es <= LIMIAR_LINHA || TopEs <= LIMIAR_LINHA) {
        while (Centro > LIMIAR_LINHA) {
          GirarDireitaEsquerda(false, lateral);
          Centro = analogRead(s3);
          Dr     = analogRead(s4);
          TopDr  = analogRead(s5);
          if (verificaLinhaT()) return;
        }
        FrenteAtras(true, VelocidadeComReto());
        delay(500);
        return;
      }
      if (verificaLinhaT()) return;
      GirarDireitaEsquerda(true, lateral);
    }
  }
  else if (!vEs) {
    while (Centro > LIMIAR_LINHA) {
      Centro = analogRead(s3);
      Es     = analogRead(s2);
      Dr     = analogRead(s4);
      TopDr  = analogRead(s5);
      if (Dr <= LIMIAR_LINHA || TopDr <= LIMIAR_LINHA) {
        while (Centro > LIMIAR_LINHA) {
          GirarDireitaEsquerda(true, giro);
          Centro = analogRead(s3);
          Es     = analogRead(s2);
          TopEs  = analogRead(s1);
          if (verificaLinhaT()) return;
        }
        FrenteAtras(true, VelocidadeComReto());
        delay(500);
        return;
      }
      if (verificaLinhaT()) return;
      GirarDireitaEsquerda(false, giro);
    }
  }
  else if (!vDr) {
    while (Centro > LIMIAR_LINHA) {
      Centro = analogRead(s3);
      Es     = analogRead(s2);
      Dr     = analogRead(s4);
      TopEs  = analogRead(s1);
      if (Es <= LIMIAR_LINHA || TopEs <= LIMIAR_LINHA) {
        while (Centro > LIMIAR_LINHA) {
          GirarDireitaEsquerda(false, giro);
          Centro = analogRead(s3);
          Dr     = analogRead(s4);
          TopDr  = analogRead(s5);
          if (verificaLinhaT()) return;
        }
        FrenteAtras(true, VelocidadeComReto());
        delay(500);
        return;
      }
      if (verificaLinhaT()) return;
      GirarDireitaEsquerda(true, giro);
    }
  }
}


// ════════════════════════════════════════════════════════════════════
//  10) FUNÇÕES — SENSORES DE COR E MANOBRAS
// ════════════════════════════════════════════════════════════════════
void selecionarCanalTCA(uint8_t canal) {
  if (canal > 7) return;
  Wire.beginTransmission(0x70);
  Wire.write(1 << canal);
  Wire.endTransmission();
}

CorDetectada ClassificarCor(Adafruit_TCS34725 &sensor, uint8_t canalPCA, const char* rotulo) {
  selecionarCanalTCA(canalPCA);

  uint16_t rRaw, gRaw, bRaw, cRaw;
  sensor.getRawData(&rRaw, &gRaw, &bRaw, &cRaw);
  if (cRaw == 0) cRaw = 1;

  float r = (float)rRaw / cRaw * 255.0;
  float g = (float)gRaw / cRaw * 255.0;
  float b = (float)bRaw / cRaw * 255.0;

  bool saturado = cRaw >= (SATURACAO_MAXIMA * LIMIAR_SATURACAO);

  float maxVal = max(r, max(g, b));
  float minVal = min(r, min(g, b));
  float delta = maxVal - minVal;

  float hue = 0;
  if (delta > 0) {
    if (maxVal == r) {
      hue = 60.0 * ((g - b) / delta);
    } else if (maxVal == g) {
      hue = 60.0 * (((b - r) / delta) + 2.0);
    } else if (maxVal == b) {
      hue = 60.0 * (((r - g) / delta) + 4.0);
    }
    if (hue < 0) hue += 360.0;
  }

  CorDetectada cor;
  if (saturado) {
    cor = COR_SATURADO;
  } else if (delta < 15.0) {
    cor = (maxVal < 40) ? COR_PRETO : COR_BRANCO_CINZA;
  } else if (hue >= HUE_VERDE_MIN && hue <= HUE_VERDE_MAX) {
    cor = COR_VERDE;
  } else if (hue >= HUE_VERMELHO_MIN && hue <= HUE_VERMELHO_MAX) {
    cor = COR_VERMELHO;
  } else {
    cor = COR_INDEFINIDO;
  }

  if (DEBUG_COR) {
    Serial.print("["); Serial.print(rotulo); Serial.print("] Hue:");
    Serial.print(hue, 1);
    Serial.print(" -> ");
    Serial.println(corParaTexto(cor));
  }

  return cor;
}

EventoCor DetectarEventoCor() {
  CorDetectada corEsq = ClassificarCor(tcsEsquerdo, 0, "COR-ESQ");
  CorDetectada corDir = ClassificarCor(tcsDireito, 1, "COR-DIR");

  if (corEsq == COR_VERMELHO || corDir == COR_VERMELHO) return EVENTO_VERMELHO;
  if (corEsq == COR_VERDE && corDir == COR_VERDE) return EVENTO_VERDE_DUPLO;
  if (corEsq == COR_VERDE) return EVENTO_VERDE_ESQUERDO;
  if (corDir == COR_VERDE) return EVENTO_VERDE_DIREITO;

  return EVENTO_NENHUM;
}

bool ConfirmarEvento(EventoCor eventoAlvo) {
  Frear();
  delay(TEMPO_ASSENTAMENTO_MS);

  for (uint8_t i = 0; i < LEITURAS_PARA_CONFIRMAR; i++) {
    EventoCor leitura = DetectarEventoCor();
    if (leitura != eventoAlvo) {
      if (DEBUG_COR) Serial.println(">>> Confirmação falhou, retomando linha <<<");
      return false;
    }
    delay(INTERVALO_ENTRE_CONFIRMACOES_MS);
  }

  if (DEBUG_COR) {
    Serial.print(">>> Evento CONFIRMADO: ");
    Serial.println(eventoParaTexto(eventoAlvo));
  }
  return true;
}

// NOVO: depois de confirmar um verde de um lado só, dá uma deslocada
// pro lado OPOSTO e relê o sensor de lá. Se também achar verde, é duplo.
// Se não achar, volta pra posição original antes de seguir com a manobra lateral normal.
bool VerificarVerdeDuplo(bool eventoEhEsquerdo) {
  // eventoEhEsquerdo=true (evento foi VERDE ESQUERDO) -> desloca pra DIREITA pra checar o sensor direito
  // eventoEhEsquerdo=false (evento foi VERDE DIREITO) -> desloca pra ESQUERDA pra checar o sensor esquerdo
  bool moverParaDireita = eventoEhEsquerdo;

  if (DEBUG_COR) {
    Serial.print(">>> Checando lado oposto (");
    Serial.print(moverParaDireita ? "indo pra DIREITA" : "indo pra ESQUERDA");
    Serial.println(") pra ver se e verde duplo...");
  }

  IrDireitaEsquerda(!moverParaDireita, lateral);
  delay(TEMPO_CHECAGEM_VERDE_DUPLO_MS);
  GirarDireitaEsquerda(moverParaDireita, lateral);
  delay(70);
  Frear();
  delay(800);

  uint8_t leiturasVerde = 0;
  for (uint8_t i = 0; i < LEITURAS_VERDE_DUPLO; i++) {
    CorDetectada corOposta;
    if (eventoEhEsquerdo) {
      corOposta = ClassificarCor(tcsDireito, 1, "COR-DIR");
    } else {
      corOposta = ClassificarCor(tcsEsquerdo, 0, "COR-ESQ");
    }
    if (corOposta == COR_VERDE) {
      leiturasVerde++;
    }
    delay(INTERVALO_LEITURA_VERDE_DUPLO_MS);
  }

  if (DEBUG_COR) {
    Serial.print("[VERDE-DUPLO] Confirmacoes: ");
    Serial.print(leiturasVerde);
    Serial.print("/");
    Serial.println(LEITURAS_VERDE_DUPLO);
  }

  bool duplo = (leiturasVerde >= MIN_LEITURAS_VERDE_DUPLO_CONFIRMADO);

  if (!duplo) {
    // Não era duplo, volta pra posição original antes de seguir com a manobra normal
    IrDireitaEsquerda(moverParaDireita, lateral);
    delay(120);
    FrenteAtras(true, 50);
    delay(100);
    Frear();
  }

  if (DEBUG_COR) {
    Serial.print(">>> Resultado da checagem: ");
    Serial.println(duplo ? "VERDE DUPLO confirmado!" : "so tinha verde de um lado mesmo");
  }

  return duplo;
}

void AcaoVerdeLateral(bool ladoEsquerdo) {
  if (DEBUG_COR) {
    Serial.print(">>> AÇÃO: VERDE ");
    Serial.println(ladoEsquerdo ? "ESQUERDO <<<" : "DIREITO <<<");
  }

  FrenteAtras(true, irFrente);
  delay(TEMPO_FRENTE_VERDE_MS);

  GirarDireitaEsquerda(!ladoEsquerdo, lateral);
  delay(TEMPO_GIRO_VERDE_MS);

  Frear();
}

void AcaoVerdeDuplo() {
  if (DEBUG_COR) Serial.println(">>> AÇÃO: VERDE DUPLO - girando a esquerda <<<");

 GirarDireitaEsquerda(false, lateral);
  delay(TEMPO_GIRO_VERDE_DUPLO_MS);

  Frear();
}

void AcaoVermelho() {
  if (DEBUG_COR) Serial.println(">>> AÇÃO: VERMELHO - ROBO DESLIGADO <<<");
  Frear();
  while (true) {
    // Trava aqui de propósito
  }
}


// ════════════════════════════════════════════════════════════════════
//  11) SETUP
// ════════════════════════════════════════════════════════════════════
void setup() {
  pinMode(EAIN1, OUTPUT); pinMode(EAIN2, OUTPUT); pinMode(EPWMA, OUTPUT);
  pinMode(EBIN1, OUTPUT); pinMode(EBIN2, OUTPUT); pinMode(EPWMB, OUTPUT);
  pinMode(DAIN1, OUTPUT); pinMode(DAIN2, OUTPUT); pinMode(DPWMA, OUTPUT);
  pinMode(DBIN1, OUTPUT); pinMode(DBIN2, OUTPUT); pinMode(DPWMB, OUTPUT);

  pinMode(PINO_TRIG, OUTPUT);
  pinMode(PINO_ECHO, INPUT);
  digitalWrite(PINO_TRIG, LOW);

  Serial.begin(115200);

  sbi(ADCSRA, ADPS2);
  cbi(ADCSRA, ADPS1);
  cbi(ADCSRA, ADPS0);

  Wire.begin();

  selecionarCanalTCA(0);
  if (!tcsEsquerdo.begin()) {
    Serial.println("Erro: Sensor de COR ESQUERDO nao encontrado");
  } else {
    tcsEsquerdo.setIntegrationTime(ATIME_10MS);
    Serial.println("Sensor de COR ESQUERDO OK");
  }

  selecionarCanalTCA(1);
  if (!tcsDireito.begin()) {
    Serial.println("Erro: Sensor de COR DIREITO nao encontrado");
  } else {
    tcsDireito.setIntegrationTime(ATIME_10MS);
    Serial.println("Sensor de COR DIREITO OK");
  }

  IniciarMPU6050();
  Serial.println("Calibrando angulo zero do MPU... mantenha o robo parado e nivelado.");
  CalibrarAnguloZero();
}


// ════════════════════════════════════════════════════════════════════
//  12) LOOP
// ════════════════════════════════════════════════════════════════════
void loop() {
  AtualizarAnguloPitch();
  LerSensores();

  unsigned long agoraUltrassonico = millis();
  if (agoraUltrassonico - tempoAnteriorUltrassonico >= INTERVALO_LEITURA_ULTRASSONICO_MS) {
    tempoAnteriorUltrassonico = agoraUltrassonico;
    distanciaUltrassonico = LerDistanciaUltrassonico();
  }

if (DetectarEstadoRampa() == RAMPA_SUBINDO) {
  seguirlinha();   // deixa ele seguir a linha normalmente,
  return;          // mas via VelocidadeComReto() ele já ganha o PWM_RAMPA_SUBIDA
}

  if (ObstaculoDetectado()) {
    if (!ConfirmarObstaculoFreado()) {
      distanciaUltrassonico = -1;
      return;
    }
    
    IrDireitaEsquerda(true, reto);
    delay(LadoObstaculo);
    FrenteAtras(true, reto);
    delay(FrenteObstaculo);
    IrDireitaEsquerda(false, reto);
    delay(LadoObstaculo - 500);
  }
  else {
    unsigned long agora = millis();
    if (agora - tempoAnteriorCor >= INTERVALO_VERIFICACAO_COR_MS) {
      tempoAnteriorCor = agora;

      EventoCor evento = DetectarEventoCor();

      if (evento != EVENTO_NENHUM) {
        FrenteAtras(false, irFrente);
        delay(140);

        if (ConfirmarEvento(evento)) {
          // NOVO: se foi verde de um lado só, checa o lado oposto antes de decidir
          if (evento == EVENTO_VERDE_ESQUERDO || evento == EVENTO_VERDE_DIREITO) {
            bool eventoEhEsquerdo = (evento == EVENTO_VERDE_ESQUERDO);
            if (VerificarVerdeDuplo(eventoEhEsquerdo)) {
              evento = EVENTO_VERDE_DUPLO;
            }
          }

          switch (evento) {
            case EVENTO_VERDE_ESQUERDO: AcaoVerdeLateral(false); break;
            case EVENTO_VERDE_DIREITO:  AcaoVerdeLateral(true);  break;
            case EVENTO_VERDE_DUPLO:    AcaoVerdeDuplo();        break;
            case EVENTO_VERMELHO:       AcaoVermelho();          break;
            default: break;
          }
        }
        return;
      }
    }

    seguirlinha();
  }
}
