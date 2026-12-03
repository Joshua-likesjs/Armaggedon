# 🤖 Armaggedon — Robô Seguidor de Linha (OBR)

Robô seguidor de linha autônomo desenvolvido pela equipe para a **OBR (Olimpíada Brasileira de Robótica)** 2026, categoria seguidor de linha, baseado no **Arduino Mega 2560**.

O robô é capaz de: seguir linha com 5 sensores IR, detectar e contornar obstáculos, detectar curvas de verde (simples e dupla), parar no vermelho, e subir/descer rampas com compensação automática de velocidade.

---

## 👥 Equipe

- **Josué**
- **Yuri**
- **Suelen**
- **Caio**

---

## 📖 História do Projeto

- **25/02/2026** — Criação do grupo do WhatsApp para o projeto de robótica da escola. Começou como "PMCC", depois virou **Armageddom Creater Club**.
- **Março/2026** — Início da montagem: primeiro chassi (emprestado), organização dos materiais e primeiras compras divididas entre a equipe (jumpers, parafusos etc.).
- **Maio/2026** — Inventário da equipe: 4 motores, 4 pontes H, módulo de 5 sensores IR, multiplexador, 4 sensores de cor, Arduino uno e chassi. Migração planejada para o **Arduino Mega 2560**. Aquisição do par de rodas omnidirecionais.
- **Junho/2026** — Primeiro robô montado e rodando na pista. Decisão de trocar as pilhas **18650** (uma queimou e outra parou de funcionar) por uma bateria **LiPo 7,4V**.
- **Julho/2026** — Remontagem da fiação seguindo o mapeamento de pinos definitivo do código; fixação do sensor ultrassônico no centro do robô. **27/07** — chegada da bateria LiPo 7,4V.
- **Agosto/2026** — Sintonia fina: robô testado por ~13 horas seguidas com a LiPo sem sinal de falha; implementação e ajuste de sensor de cor e desvio de obstáculo.
- **28/08/2026** — **Competição regional da OBR 2026 (SESI)**. A equipe competiu com tudo pronto, mas o planejamento precário (pistas atrasadas, irregulares e sobre o sol do meio dia em Manaus) do evento cobrou o preço e o ouro não veio. Como resumiu o Caio: *"tínhamos todo o potencial para o ouro"* — o legado do Armaggedon ficou registrado para as próximas gerações.

---

## 🔋 Alimentação

- **Bateria LiPo 7,4V** alimentando os motores via pontes H.
- Escolhida após as pilhas **18650** da fase inicial apresentarem falhas (uma queimou, outra morreu). A LiPo se mostrou mais forte, mais resistente, mais segura, mais leve e de menor manutenção.
- Durante os testes de rotina, sustentou 13 horas+ de uso contínuo **sem recarga e sem sinal de falha**.

---

## 🧰 Materiais e Componentes

| Componente | Função no robô |
|---|---|
| **Arduino Mega 2560** | Microcontrolador principal |
| **Ponte H TB6612FNG × 2** (esquerda e direita) | Controle de 4 motores DC com PWM |
| **4 motores DC** (2 por lado) | Tração e manobras |
| **2 Pares de rodas omnidirecionais** | Manobras laterais |
| **5 sensores IR reflexivos** (A1–A5) | Seguimento de linha (2 externos, 2 médios, 1 central) |
| **2 sensores de cor TCS34725** (Adafruit) | Detecção de verde e vermelho nas laterais da pista |
| **MPU6050** (acelerômetro + giroscópio) | Detecção de rampa (subida/descida) via ângulo de pitch |
| **HC-SR04** (ultrassônico) | Detecção de obstáculos a até 12 cm, montado no centro do robô |
| **Multiplexador I2C TCA9548A** (0x70) | Compartilha o barramento I2C entre 2 TCS34725 e MPU6050 |
| **Bateria LiPo 7,4V** | Alimentação dos motores |

---

## 🧠 Decisões Técnicas

### 1. Controle de motores com manipulação direta de portas
Em vez de usar `digitalWrite()` a cada mudança de direção, o código escreve direto nos registradores `PORTA` e `PORTC` do Mega, reduzindo drasticamente o tempo de resposta nas manobras.

### 2. Leitura analógica acelerada
O **prescaler do ADC** é reduzido no `setup()` (ADCSRA), fazendo o `analogRead()` rodar muito mais rápido — essencial porque os 5 sensores IR são lidos continuamente.

### 3. Não usa PID: lógica de decisão por sensor
O seguimento de linha usa **máquina de decisão com prioridade por sensor** (externos > médios > central), com pausa/frente (`irFrente`) e giros calibrados por tempo, além de detecção de **cruzamento em T** (3 sensores na linha).

### 4. Rampas com filtro complementar (MPU6050)
O ângulo de pitch combina acelerômetro e giroscópio com **filtro complementar (98%/2%)**. A entrada em rampa só é confirmada após **3 leituras consecutivas acima de 8 graus** (anti-falso-positivo). Na subida o PWM sobe para 120; na descida há compensação de frenagem. Se o loop travar por mais de 100 ms, o sistema recupera usando o acelerômetro puro.

### 5. Detecção de cor robusta com HSV
Os TCS34725 não classificam por RGB cru, e sim por **matiz (hue) normalizado**: verde entre 79° e 165°, vermelho entre 5° e 15°. Isso elimina o efeito da iluminação variando. Sensores saturados são descartados, e todo evento precisa ser **confirmado com 20 leituras seguidas** antes de qualquer manobra.

### 6. Verde duplo com "peek" lateral
Após confirmar verde de um lado, o robô **se desloca fisicamente para o lado oposto e relê o sensor de cor de lá** para decidir se é verde duplo (180°) ou verde simples (90°), evitando manobras erradas.

### 7. Obstáculos com confirmação estatística
O HC-SR04 detecta obstáculo a ≤ 12 cm, mas só age após **15 de 20 leituras confirmadas** (a cada 17 ms). O contorno é fixo: desloca lateral, passa à frente e retorna à linha.

### 8. Calibração de velocidade por motor
Cada lado tem sua **compensação individual de PWM** (`CalE = 3`, `CalD = 5`) para corrigir diferença mecânica entre os motores. O PWM só é reescrito quando muda de valor (cache de velocidade), evitando gargalo no barramento.

---

## ⚙️ Comportamento na Pista

| Situação | Ação do robô |
|---|---|
| Linha reta / cruzamento em T | Segue em frente (PWM 100) |
| Perda de linha nas bordas | Avança a 60 PWM por 800 ms e procura linha girando |
| Verde à esquerda | Gira 90° para a esquerda |
| Verde à direita | Gira 90° para a direita |
| Verde duplo (os dois lados) | Giro de 180° para a esquerda |
| Vermelho | **Para definitivamente** (trava o loop) |
| Obstáculo a ≤ 12 cm | Confirma, contorna e retoma a linha |
| Rampa acima de 8° | Aumenta PWM para 120 na subida |
| Descida de rampa | Compensa velocidade para não acelerar |

---

## 📁 Estrutura do Projeto

```
Armaggedon/
└── Armaggedon.ino    # Código-fonte completo (Arduino)
```

## 🚀 Como Usar

1. Abra o `Armaggedon/Armaggedon.ino` na Arduino IDE (ou PlatformIO).
2. Instale as bibliotecas: `Adafruit TCS34725` e `Wire`.
3. Carregue no Arduino Mega 2560.
4. Na inicialização, o robô **calibra o zero do MPU6050 (100 amostras)** — mantenha-o parado e nivelado.
5. Posicione na pista e ligue os motores.

## 🔧 Parâmetros de Ajuste Rápido

| Constante | Valor | Função |
|---|---|---|
| `reto` | 100 | PWM de cruzeiro |
| `giro` | 63 | PWM de giro |
| `lateral` | 120 | PWM de deslocamento lateral |
| `CalE / CalD` | 3 / 5 | Compensação mecânica esquerda/direita |
| `LIMIAR_LINHA` | 200 | Limiar de detecção de linha (IR) |
| `DISTANCIA_LIMITE_CM` | 12.0 | Distância de detecção de obstáculo |
| `ANGULO_RAMPA_SUBIDA_ENTRA` | 8.0° | Inclinação para considerar rampa |

---

*Projeto da equipe Armaggedon — OBR 2026. O robô estava pronto; a pista é que decide.*
