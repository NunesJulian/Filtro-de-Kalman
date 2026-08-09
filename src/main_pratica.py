"""
main_pratica.py
--------------------------------------------------------------------------
Aplicação prática do Filtro de Kalman com dados do MPU6050 simulado no Wokwi.

Fluxo da aplicação:

MPU6050
    ↓
Arduino Uno
    ↓
Comunicação Serial
    ↓
Filtro de Kalman
    ↓
Gráfico em tempo real
"""

import math
import time
import serial
import numpy as np
import matplotlib.pyplot as plt

from collections import deque
from kalman import KalmanFilter
from simulation import executar_kalman


# ----------------------------------------------------------
# Configuração do filtro:
# Utiliza os mesmos parâmetros definidos na Parte B.
# ----------------------------------------------------------
DT = 0.01

# Estado: x = [theta, omega]
F = np.array([
    [1.0, DT],
    [0.0, 1.0]
])

# Não existe entrada de controle.
B = np.array([
    [0.0],
    [0.0]
])

# Medições: z = [theta_acc, omega_gyro]
H = np.eye(2)

# Covariância do processo.
Q = np.array([
    [0.01, 0.00],
    [0.00, 0.01]
])

# Covariância das medições.
R = np.array([
    [4.00, 0.00],
    [0.00, 0.09]
])

P0 = np.eye(2)

# Estado inicial: theta = 0 e omega = 0.
x0 = np.array([
    [0.0],
    [0.0]
])


# ----------------------------------------------------------
# Inicialização do Filtro de Kalman.
# ----------------------------------------------------------
filtro = KalmanFilter(
    F=F,
    B=B,
    H=H,
    Q=Q,
    R=R,
    P0=P0,
    x0=x0
)


# ----------------------------------------------------------
# Comunicação serial com o Wokwi.
# ----------------------------------------------------------
ser = serial.serial_for_url(
    "rfc2217://localhost:4000",
    baudrate=115200,
    timeout=1
)

print("Conectado ao Wokwi!")
print("Filtro de Kalman inicializado.")
print("Abrindo gráfico em tempo real...\n")


# ----------------------------------------------------------
# Configuração do gráfico.
# ----------------------------------------------------------
plt.ion()

fig, ax = plt.subplots(figsize=(11, 6))

fig.canvas.manager.set_window_title(
    "Fusão Sensorial - Filtro de Kalman"
)

JANELA_TEMPO = 10.0
MAX_AMOSTRAS = int(JANELA_TEMPO / DT)

tempo_hist = deque(maxlen=MAX_AMOSTRAS)
acc_hist = deque(maxlen=MAX_AMOSTRAS)
kalman_hist = deque(maxlen=MAX_AMOSTRAS)

linha_acc, = ax.plot(
    [],
    [],
    label="Acelerômetro",
    linewidth=1.2
)

linha_kalman, = ax.plot(
    [],
    [],
    label="Filtro de Kalman",
    linewidth=2.5
)

ax.set_title(
    "Estimação de Inclinação com Fusão Sensorial"
)

ax.set_xlabel(
    "Tempo [s]"
)

ax.set_ylabel(
    "Ângulo [graus]"
)

ax.set_ylim(
    -50,
    50
)

ax.set_xlim(
    0,
    JANELA_TEMPO
)

ax.grid(
    True,
    alpha=0.3
)

ax.legend(
    loc="upper right"
)

# Exibe os valores instantâneos da IMU e do filtro.
texto_status = ax.text(
    0.02,
    0.95,
    "",
    transform=ax.transAxes,
    verticalalignment="top"
)


# ----------------------------------------------------------
# Variáveis de controle da aquisição e do gráfico.
# ----------------------------------------------------------
tempo_inicial = None
ultimo_refresh = time.time()

# Atualização visual em aproximadamente 20 Hz.
INTERVALO_GRAFICO = 0.05


# ----------------------------------------------------------
# Loop principal de aquisição e filtragem.
# ----------------------------------------------------------
try:

    while True:

        # Leitura de uma amostra da Serial.
        linha = ser.readline().decode(
            "utf-8",
            errors="ignore"
        ).strip()

        if not linha:
            continue

        try:

            # Formato: tempo_ms, ay, az, gx
            dados = linha.split(",")

            if len(dados) != 4:
                continue

            tempo_ms = float(dados[0])
            ay = float(dados[1])
            az = float(dados[2])
            gx = float(dados[3])

            # Tempo relativo ao início da aquisição.
            if tempo_inicial is None:
                tempo_inicial = tempo_ms

            tempo = (
                tempo_ms - tempo_inicial
            ) / 1000.0

            # Ângulo estimado pelo acelerômetro.
            theta_acc = math.degrees(
                math.atan2(
                    ay,
                    az
                )
            )

            # Velocidade angular medida pelo giroscópio.
            omega_gyro = gx

            # Processa uma nova amostra com a rotina da Parte B.
            theta_est, omega_est = executar_kalman(
                filtro,
                np.array([
                    theta_acc
                ]),
                np.array([
                    omega_gyro
                ])
            )

            theta_kalman = theta_est[0]
            omega_kalman = omega_est[0]

            # Armazena os dados da janela temporal.
            tempo_hist.append(
                tempo
            )

            acc_hist.append(
                theta_acc
            )

            kalman_hist.append(
                theta_kalman
            )

            # Atualiza apenas a visualização; o filtro roda a cada amostra.
            agora = time.time()

            if agora - ultimo_refresh >= INTERVALO_GRAFICO:

                linha_acc.set_data(
                    tempo_hist,
                    acc_hist
                )

                linha_kalman.set_data(
                    tempo_hist,
                    kalman_hist
                )

                # Janela deslizante de 10 segundos.
                if tempo <= JANELA_TEMPO:

                    ax.set_xlim(
                        0,
                        JANELA_TEMPO
                    )

                else:

                    ax.set_xlim(
                        tempo - JANELA_TEMPO,
                        tempo
                    )

                texto_status.set_text(
                    f"Acelerômetro: {theta_acc:6.2f}°\n"
                    f"Giroscópio:   {omega_gyro:6.2f}°/s\n"
                    f"Kalman:       {theta_kalman:6.2f}°"
                )

                fig.canvas.draw_idle()
                fig.canvas.flush_events()

                ultimo_refresh = agora

        except ValueError:
            continue


# ----------------------------------------------------------
# Encerramento da aplicação.
# ----------------------------------------------------------
except KeyboardInterrupt:

    print(
        "\nAquisição encerrada pelo usuário."
    )

finally:

    ser.close()
    plt.ioff()
    plt.show()
