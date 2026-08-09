# Fusão Sensorial e Estimação de Pose com Filtro de Kalman

Trabalho prático desenvolvido para a disciplina **Estatística para Análise de Dados**, do Programa de Pós-Graduação em Engenharia de Sistemas Eletrônicos (PPGESE/UFSC).

O projeto implementa um **Filtro de Kalman Linear** para realizar fusão sensorial entre dados de acelerômetro e giroscópio, com o objetivo de estimar o ângulo de inclinação de um sistema.

O trabalho é dividido em três etapas:

- **Parte A:** implementação genérica do Filtro de Kalman em Python;
- **Parte B:** validação do filtro utilizando trajetória e sensores sintéticos;
- **Parte C:** aplicação do mesmo filtro utilizando dados de um MPU6050 simulado no Wokwi e enviados em tempo real para o Python.

---

## Integrantes

| Nome | Matrícula |
|---|---|
| Julián de Almeida Nunes | `202404686` |
| Guilherme Bego Zatarin | `202404656` |

**Professora:** Anelize Zombowski Salvi

---

## Estrutura do projeto

```text
projeto/
│
├── src/
│   ├── kalman.py
│   ├── simulation.py
│   └── main_pratica.py
│
├── firmware/
│   ├── src/
│   │   └── main.cpp
│   ├── diagram.json
│   ├── platformio.ini
│   └── wokwi.toml
|
├── docs/
│   ├── video.mp4
|   └── relatorio.pdf
│
├── kalman_simulation.ipynb
├── requirements.txt
└── README.md
```

### Principais arquivos

- `kalman.py`: implementação genérica da classe `KalmanFilter`;
- `simulation.py`: geração dos dados sintéticos e execução do filtro na Parte B;
- `main_pratica.py`: aquisição dos dados do Wokwi e aplicação do filtro em tempo real;
- `main.cpp`: firmware utilizado pelo Arduino Uno simulado;
- `diagram.json`: circuito Arduino Uno + MPU6050 no Wokwi.

---

# Partes A e B - Simulação em Python

## Instalação

Clone o repositório:

```bash
git clone https://github.com/NunesJulian/Filtro-de-Kalman
cd Filtro-de-Kalman
```

Opcionalmente, crie um ambiente virtual.

### Windows

```bash
python -m venv .venv
.venv\Scripts\activate
```

Instale as dependências:

```bash
python -m pip install -r requirements.txt
```

## Execução

A implementação genérica do Filtro de Kalman encontra-se em:

```text
src/kalman.py
```

A Parte B utiliza o módulo:

```text
src/simulation.py
```

para gerar a trajetória sintética, simular as medições do acelerômetro e giroscópio e executar o filtro.

Com o notebook da simulação incluído no repositório, abra o arquivo:

```text
kalman_simulation.ipynb
```

utilizando Jupyter Notebook ou Visual Studio Code e execute as células em sequência.

A simulação realiza a comparação entre:

- movimento verdadeiro;
- medição do acelerômetro;
- medição do giroscópio;
- estimativa do Filtro de Kalman.

Também são calculadas métricas como **MAE, MSE/EQM e RMSE**.

---

# Parte C - Aplicação com Wokwi

Na Parte C, os dados sintéticos são substituídos pelas medições de um **MPU6050 simulado no Wokwi**.

O fluxo utilizado é:

```text
MPU6050
   ↓
Arduino Uno
   ↓
Comunicação Serial
   ↓
Python
   ↓
Filtro de Kalman
   ↓
Estimativa de inclinação
```

O Arduino realiza apenas a leitura da IMU e o envio dos dados. O Filtro de Kalman continua sendo executado em Python, reutilizando a implementação das Partes A e B.

## Requisitos

Para executar a Parte C são necessários:

- Visual Studio Code;
- extensão **PlatformIO IDE**;
- extensão **Wokwi Simulator**;
- Python e as dependências do `requirements.txt`.

## Circuito

O MPU6050 é conectado ao Arduino Uno por I²C:

| MPU6050 | Arduino Uno |
|---|---|
| VCC | 5V |
| GND | GND |
| SDA | A4 |
| SCL | A5 |

O circuito completo está definido em:

```text
firmware/diagram.json
```

## Executando o Wokwi

Abra a pasta:

```text
firmware/
```

no Visual Studio Code.

Compile o firmware utilizando:

```text
PlatformIO → Build
```

ou:

```text
Ctrl + Alt + B
```

Após a compilação, pressione `F1` e execute:

```text
Wokwi: Start Simulator
```

O Wokwi iniciará o Arduino Uno conectado ao MPU6050.

A comunicação serial virtual é disponibilizada em:

```text
rfc2217://localhost:4000
```

## Executando o Python

Com o Wokwi em execução, abra um terminal na pasta raiz do projeto e execute:

```bash
python src/main_pratica.py
```

O programa recebe continuamente os valores:

```text
tempo, ay, az, gx
```

e calcula o ângulo fornecido pelo acelerômetro a partir de:

```text
theta_acc = atan2(ay, az)
```

A velocidade angular é obtida diretamente do giroscópio:

```text
omega_gyro = gx
```

Essas duas medições são processadas pelo mesmo Filtro de Kalman utilizado na Parte B.

---

## Teste da aplicação

Durante a execução, clique no MPU6050 dentro do Wokwi e altere principalmente:

- `Acceleration Y`;
- `Acceleration Z`;
- `Rotation X`.

Por exemplo, uma orientação próxima de **30°** pode ser simulada aproximadamente com:

```text
Acceleration Y = 0.500 g
Acceleration Z = 0.850 g
```

Durante a rotação, utilize um valor diferente de zero em `Rotation X`. Quando o movimento terminar, retorne a velocidade angular para `0 °/s`.

O programa Python apresenta um gráfico em tempo real contendo a medição angular do acelerômetro e a estimativa produzida pelo Filtro de Kalman.

---

## Dependências principais

O projeto utiliza principalmente:

```text
NumPy
SciPy
Matplotlib
PySerial
```

Todas as dependências podem ser instaladas utilizando:

```bash
python -m pip install -r requirements.txt
```

---

## Resumo

O projeto demonstra a evolução da implementação em três etapas:

```text
Filtro de Kalman genérico
          ↓
Validação com dados sintéticos
          ↓
Aplicação com MPU6050 simulado
          ↓
Estimação de inclinação em tempo real
```

A implementação modular permite utilizar o mesmo algoritmo desenvolvido inicialmente tanto com dados simulados quanto com dados provenientes de uma IMU.
