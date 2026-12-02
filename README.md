# Armaggedon 🤖

Código de um robô **seguidor de linha** para Arduino Mega, feito para OBR, com desvio de obstáculos, detecção de rampa e manobras por cor (verde e vermelho).

O código está em [`Armaggedon/Armaggedon.ino`](Armaggedon/Armaggedon.ino).

## Hardware

| Componente | Modelo / Papel |
| --- | --- |
| Microcontrolador | Arduino Mega 2560 |
| Ponte H (motores) | 2× TB6612FNG (esquerda e direita) |
| Sensores de linha | 5 sensores IR analógicos (A1–A5) |
| Sensores de cor | 2× TCS34725 (esquerdo e direito), via multiplexador I²C |
| Giroscópio/acelerômetro | MPU6050 (detecção de rampa), no canal 7 do multiplexador |
| Multiplexador I²C | TCA9548A (endereço 0x70) |
| Sensor de obstáculo | HC-SR04 (TRIG 49, ECHO 48) |

## Funcionamento

- **Seguir linha:** 5 sensores IR leem a linha; o robô ajusta motores conforme a posição, com curvas suaves depois de ir um pouco pra frente para evitar conflitos com curvas (fechadas ou não), assim sempre indo pro lado certo, parando quando o sensor central detectar a linha, assim evitando uma complexidade muito alta com PID (ou uma simplicidade limitadora com o sistema bang-bang) e mantendo um resultado de qualidade.
- **Rampa:** o MPU6050 calcula o ângulo de pitch (filtro complementar). Subindo rampa, o PWM sobe para `PWM_RAMPA_SUBIDA` (120); descendo, é reduzido.
- **Obstáculo:** o HC-SR04 mede a distância. Abaixo de 12 cm, confirma com 20 leituras (mínimo 15 válidas) e desvia: vai pra lateral, passa reto pela frente e volta à linha.
- **Cores:**
  - **Verde à esquerda/direita:** o robô avança um pouco e faz a curva para o lado correspondente.
  - **Verde duplo:** depois de detectar verde de um lado, e o lado oposto também houver verde, gira 180° para a esquerda.
  - **Vermelho:** o robô freia e **desliga** (trava em loop infinito).
- **Cruzamento em T:** detectado quando os três sensores centrais veem a linha ao mesmo tempo, o robô segue em linha reta por alguns segundos.

## Calibração

Todas as constantes ficam no topo do arquivo, organizadas por seção:

| Constante | O que faz |
| --- | --- |
| `CalE` / `CalD` | Compensação de potência entre as pontes H (esquerda/direita) |
| `LIMIAR_LINHA` / `LIMIAR_FUNDO` | Limiares dos sensores IR (linha/fundo) |
| `DISTANCIA_LIMITE_CM` | Distância para considerar obstáculo (12 cm) |
| `HUE_VERDE_*` / `HUE_VERMELHO_*` | Faixas de hue para classificar cores |
| `ANGULO_RAMPA_*` | Ângulos para entrar/sair do estado de rampa |
| `reto`, `giro`, `lateral`, `irFrente` | Velocidades (PWM) das manobras |

Flags de debug (`DEBUG_COR`, `DEBUG_ULTRASSONICO`, `DEBUG_MPU`) imprimem telemetria no Monitor Serial (115200 baud).

## Como usar

1. Abra `Armaggedon/Armaggedon.ino` na Arduino IDE.
2. Instale a biblioteca **Adafruit TCS34725** (Gerenciador de Bibliotecas).
3. Selecione a placa **Arduino Mega 2560** e faça o upload.
4. Na inicialização, mantenha o robô **parado e nivelado** — o MPU6050 é calibrado automaticamente no `setup()`.

## Aviso

Os tempos de manobra (`LadoObstaculo`, `TEMPO_GIRO_VERDE_MS`, etc.) e as compensações de motor são ajustados para a arena/bateria específica do robô — provavelmente vai precisar de tuning no seu hardware.
