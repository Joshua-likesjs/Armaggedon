# Armaggedon

**Robô seguidor de linha autônomo com desvio de obstáculos, detecção de rampa e navegação por cor** — desenvolvido em C++/Arduino para a plataforma **Arduino Mega 2560**, para competições de **OBR** (Olimpíada Brasileira de Robótica).

O código está em [`Armaggedon/Armaggedon.ino`](Armaggedon/Armaggedon.ino).

## 📋 Sumário

1. [Visão geral](#visão-geral)
2. [Hardware](#hardware)
3. [Arquitetura do software](#arquitetura-do-software)
4. [Mapa de pinos](#mapa-de-pinos)
5. [Lógica de navegação](#lógica-de-navegação)
6. [Detecção e classificação de cor](#detecção-e-classificação-de-cor)
7. [Detecção de rampa (MPU6050)](#detecção-de-rampa-mpu6050)
8. [Desvio de obstáculos (HC-SR04)](#desvio-de-obstáculos-hc-sr04)
9. [Calibração e tuning](#calibração-e-tuning)
10. [Como compilar e gravar](#como-compilar-e-gravar)
11. [Protocolo de debug](#protocolo-de-debug)
12. [Estrutura do código](#estrutura-do-código)

## 🔭 Visão geral

O **Armaggedon** opera totalmente autônomo, sem controle remoto. O laço principal (`loop()`) integra cinco subsistemas em tempo real:

```
                    ┌─────────────────────────────┐
                    │          loop()             │
                    └─────────────┬───────────────┘
                                  │
     ┌────────────┬───────────────┼────────────────┬─────────────┐
     ▼            ▼               ▼                ▼             ▼
 MPU6050      IR analógico   HC-SR04        TCS34725 ×2     Lógica de
 (rampa)      (linha)        (obstáculo)    (cor)           decisão
     │            │               │                │             │
     └────────────┴───────┬───────┴────────────────┴─────────────┘
                          ▼
              TB6612 ×2 → 4 motores DC
```

**Decisões críticas de projeto:**

- **Estratégia de curva própria** (sem PID, sem bang-bang puro) — detalhada em [Lógica de navegação](#lógica-de-navegação).
- **Manipulação direta de portas** (`PORTA`, `PORTC`) em vez de `digitalWrite()` para as pontes H — troca de direção dos motores em 1 ciclo de clock, essencial para curvas reativas.
- **Prescaler do ADC reduzido** (macros `sbi`/`cbi`) — `analogRead()` fica ~8× mais rápido, permitindo ler 5 sensores IR sem travar o laço principal.
- **Multiplexação I²C (TCA9548A)** — dois TCS34725 e o MPU6050 compartilham o mesmo barramento sem conflito de endereço.
- **Máquina de estados com histerese e contadores de confirmação** para rampa, obstáculo e cor — elimina falsos positivos por leituras isoladas.

## 🔧 Hardware

| Subsistema | Componente | Função |
|---|---|---|
| Controlador | Arduino Mega 2560 | 16 MHz ATmega2560, 54 I/O |
| Acionamento | 2× TB6612FNG | 4 motores DC (2 por lado, tração diferencial) |
| Sensores de linha | 5× IR analógico | Detecção de linha + cruzamentos em T |
| Sensores de cor | 2× Adafruit TCS34725 | Verde/vermelho no piso (um por lado) |
| IMU | MPU6050 | Pitch por filtro complementar → rampa |
| Distância | HC-SR04 | Detecção de obstáculos frontais |
| Barramento | TCA9548A (0x70) | Multiplexador I²C de 8 canais |
| Comunicação | USB Serial @ 115200 | Telemetria de debug |

### Árvore do barramento I²C

```
Arduino Mega (SDA/SCL)
 └── TCA9548A (0x70)
      ├── Canal 0 → TCS34725 esquerdo
      ├── Canal 1 → TCS34725 direito
      └── Canal 7 → MPU6050 (0x68)
```

## 🧠 Arquitetura do software

O código é organizado em 12 seções numeradas, em ordem de dependência:

1. **Macros** — prescaler do ADC (leitura analógica acelerada)
2. **Pinos e calibração** — TB6612 e velocidades base
3. **Ultrassônico** — constantes do HC-SR04
4. **Linha** — limiares dos sensores IR
5. **Cor** — hue, saturação e tempos de manobra
6. **MPU6050** — filtro complementar e máquina de estados da rampa
7. **Funções ultrassônico**
8. **Motores e direção** — acesso direto a `PORTA`/`PORTC`
9. **Sensores de linha** — seguimento com curvas em dois níveis
10. **Cor e manobras** — classificação por hue + sequências de manobra
11. **`setup()`** — inicialização de periféricos e calibração do zero do IMU
12. **`loop()`** — laço principal com prioridade de eventos

### Máquina de estados da rampa

```
            pitch ≥ 8° (3 leituras)
 PLANO ─────────────────────────▶ SUBINDO   (PWM = 120)
   ▲                                 │
   │  pitch < 3°                     │
   ├─────────────────────────────────┘
   │  pitch ≤ −8° (3 leituras)
   └──────────────▶ DESCENDO (PWM = reto − compensação)
                        │ pitch > −3°
                        └──▶ PLANO
```

**Prioridade de eventos no `loop()`:** rampa subindo → segue linha com PWM reforçado. Em plano: obstáculo confirmado → manobra de desvio; senão, verificação de cor a cada 24 ms; senão, seguir linha.

## 📍 Mapa de pinos

### Motores / TB6612

| Pino Arduino | Sinal | Descrição |
|---|---|---|
| 5 / 3 | `EPWMA` / `EPWMB` | PWM ponte H esquerda (M1/M2) |
| 7 / 12 | `DPWMA` / `DPWMB` | PWM ponte H direita (M1/M2) |
| 24 / 22 | `EAIN1` / `EAIN2` | Direção, motor A esquerdo |
| 26 / 28 | `EBIN1` / `EBIN2` | Direção, motor B esquerdo |
| 32 / 30 | `DAIN1` / `DAIN2` | Direção, motor A direito |
| 34 / 36 | `DBIN1` / `DBIN2` | Direção, motor B direito |

> As direções são escritas por manipulação **direta de bits de `PORTA`/`PORTC`** (`Esquerdos()`/`Direitos()`), muito mais rápido que `digitalWrite()`.

### Sensores

| Pino | Sinal |
|---|---|
| A1–A5 | Sensores IR (`TopEs`, `Es`, `Centro`, `Dr`, `TopDr`) |
| 49 / 48 | `TRIG` / `ECHO` do HC-SR04 |
| 20/21 (SDA/SCL) | Barramento I²C (TCA9548A) |

## 🧭 Lógica de navegação

### Estratégia de curva (sem PID)

O seguidor usa uma abordagem própria, meio-termo entre a complexidade do PID e a simplicidade limitadora do bang-bang:

1. Ao perder a linha num sensor lateral, o robô **avança um pouco pra frente** primeiro — isso resolve o conflito de curvas fechadas e abertas e garante que a curva seguinte saia sempre pro lado certo;
2. Em seguida, gira no sentido da perda até o **sensor central reencontrar a linha**, quando a curva para na hora exata.

O resultado é qualidade de correção próxima ao PID com um código muito mais simples e previsível.

### Níveis de velocidade

As curvas usam dois níveis: `giro` (63, rotação no eixo) para correções finas e `lateral` (120) para manobras amplas; em linha reta, `VelocidadeComReto()` aplica o PWM conforme o estado da rampa.

### Cruzamento em T

Detectado quando os três sensores centrais (`Es`, `Centro`, `Dr`) veem a linha simultaneamente: o robô segue em linha reta por alguns segundos e retoma o seguimento.

### Ajuste por rampa

`VelocidadeComReto()` devolve `PWM_RAMPA_SUBIDA` (120) subindo, `reto − COMPENSACAO_RAMPA_DESCIDA` descendo e `reto` (100) no plano — o seguidor funciona igual nos três estados, só o PWM muda.

## 🎨 Detecção e classificação de cor

Cada TCS34725 é lido via canal do TCA9548A e os valores RGB brutos são normalizados pelo canal `clear`. A partir do **hue**, a cor é classificada:

| Cor | Condição |
|---|---|
| Saturado | `clear ≥ 90%` de 4096 |
| Preto | Δ(RGB) < 15 e max < 40 |
| Branco/cinza | Δ(RGB) < 15 e max ≥ 40 |
| Verde | hue 79°–165° |
| Vermelho | hue 5°–15° |
| Indefinido | demais casos |

### Fluxo de confirmação e manobras

1. **Detecção inicial** a cada 24 ms de loop.
2. **Assentamento** (500 ms) + 20 leituras consecutivas iguais → evento confirmado.
3. Se verde de um lado, o robô desliza e **verifica o lado oposto**: se também houver verde, é **verde duplo**.
4. **Execução:**

| Evento | Manobra |
|---|---|
| Verde esquerdo | Avança 900 ms → curva à esquerda (1000 ms) |
| Verde direito | Avança 900 ms → curva à direita (1000 ms) |
| Verde duplo | 180° à esquerda (2400 ms) |
| Vermelho | **Freia e desliga** (loop infinito — parada obrigatória) |

## ⛰️ Detecção de rampa (MPU6050)

O ângulo de pitch é estimado por **filtro complementar** (α = 0,98):

```
pitch = 0,98 · (pitch + gx·dt) + 0,02 · pitch_acelerômetro
```

- Leitura bruta: 14 bytes via I²C no canal 7 do multiplexador.
- **Calibração de zero no `setup()`:** média de 100 amostras em repouso (mantenha o robô parado e nivelado!).
- Se o laço travar por mais de 100 ms (ex.: durante manobras), o ângulo do giroscópio é descartado e o acelerômetro é usado puro naquele ciclo — evita drift acumulado.

## 🚧 Desvio de obstáculos (HC-SR04)

```
Leitura a cada 250 ms → distância ≤ 12 cm?
   └── sim → CONFIRMAÇÃO: 20 leituras, ≥ 15 válidas (freado ativo)
              └── confirmado → lateral 2 s → frente 2,7 s → volta 1,5 s → retomar linha
```

O `pulseIn()` usa timeout de 4 ms — leitura sem eco não bloqueia o robô.

## ⚙️ Calibração e tuning

Todas as constantes ficam agrupadas por seção no topo do arquivo.

| Grupo | Constante | Valor | Efeito |
|---|---|---|---|
| Motores | `CalE` / `CalD` | 3 / 5 | Compensação de potência entre as pontes H |
| Velocidades | `reto`, `giro`, `lateral`, `irFrente` | 100, 63, 120, 60 | PWM de cada tipo de movimento |
| Linha | `LIMIAR_LINHA` / `LIMIAR_FUNDO` | 200 / 700 | Limiares dos sensores IR (linha/fundo) |
| Obstáculo | `DISTANCIA_LIMITE_CM` | 12 | Gatilho do desvio |
| Cor | `HUE_VERDE_*` / `HUE_VERMELHO_*` | 79–165 / 5–15 | Faixas de hue |
| Cor | `TEMPO_GIRO_VERDE_DUPLO_MS` | 2400 | Duração do 180° |
| Rampa | `ANGULO_RAMPA_*` | ±8° / ±3° | Entrada/saída dos estados (histerese) |
| Rampa | `PWM_RAMPA_SUBIDA` | 120 | Potência subindo rampa |

> **Importante:** tempos de manobra dependem de bateria e piso — valide na arena antes da competição.

## 🔨 Como compilar e gravar

1. Abra `Armaggedon/Armaggedon.ino` na **Arduino IDE 2.x**.
2. Instale a biblioteca **Adafruit TCS34725** (*Gerenciador de Bibliotecas* → buscar "TCS34725").
3. Placa: **Arduino Mega or Mega 2560**; porta serial correta.
4. **Upload** e aguarde: no `setup()` o robô calibra o MPU6050 (≈1 s parado e nivelado).
5. Monitor Serial em **115200 baud** para telemetria.

## 🖥️ Protocolo de debug

As flags `DEBUG_COR`, `DEBUG_ULTRASSONICO` e `DEBUG_MPU` (todas `false` por padrão) ativam saídas prefixadas:

| Prefixo | Conteúdo |
|---|---|
| `[COR-ESQ]` / `[COR-DIR]` | Hue lido e classificação por leitura |
| `[ULTRASSONICO]` | Distância em cm ou "sem eco" |
| `[RAMPA]` | Ângulo de pitch e estado da máquina |
| `>>>` | Eventos confirmados e manobras iniciadas |

## 🗂️ Estrutura do código

```
Armaggedon/
└── Armaggedon.ino    # Sketch completo (12 seções numeradas)
```

**Dependências:** `Wire` (nativa), `Adafruit_TCS34725`.

> Protótipos manuais no topo do arquivo contornam o bug da Arduino IDE que injeta auto-protótipos antes da definição dos `enum` — não remova.
