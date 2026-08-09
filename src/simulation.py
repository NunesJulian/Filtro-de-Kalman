"""
simulacao.py
--------------------------------------------------------------------------
Funções auxiliares para geração de dados sintéticos ...
utilizados na validação do Filtro de Kalman.

Fluxo da simulação:

Movimento verdadeiro
        ↓
Velocidade angular verdadeira
        ↓
Simulação do acelerômetro
Simulação do giroscópio
"""

import numpy as np
from scipy.interpolate import CubicSpline



def gerar_movimento(waypoints, dt=0.01):
    """
    Gera um movimento angular sintético a partir de uma lista de pontos de controle (waypoints).
    O movimento é obtido por interpolação linear entre os waypoints fornecidos pelo usuário.

    Inputs
    ---------------------------------------------------------------
    waypoints : list[tuple]     | Lista contendo pares (tempo [s], ângulo [graus]).
    dt : float                  | Passo de tempo da simulação [s].

    Outputs
    ---------------------------------------------------------------
    t : ndarray                 | Vetor de tempo.
    theta_real : ndarray        | Ângulo verdadeiro (graus).
    omega_real : ndarray        | Velocidade angular verdadeira (graus/s).
    """

# ----------------------------------------------------------
# Validação dos dados de entrada.
# São necessários pelo menos dois pontos para definir um movimento.
# ----------------------------------------------------------
    if len(waypoints) < 2:
        raise ValueError(
            "É necessário informar pelo menos dois waypoints."
        )

    tempo_wp = np.array([p[0] for p in waypoints], dtype=float)
    angulo_wp = np.array([p[1] for p in waypoints], dtype=float)


# ----------------------------------------------------------
# Os instantes de tempo devem estar em ordem crescente.
# Exemplo correto: 0 → 4 → 8 → 15 → ...
# ----------------------------------------------------------
    if np.any(np.diff(tempo_wp) <= 0):
        raise ValueError(
            "Os tempos dos waypoints devem estar em ordem crescente."
        )


# ----------------------------------------------------------
# O tempo total da simulação é definido automaticamente pelo último waypoint
# Dessa forma evita-se inconsistência entre a duração da simulação e os pontos de controle
# ----------------------------------------------------------
    duracao = tempo_wp[-1]


# ----------------------------------------------------------
# Vetor de tempo:
# endpoint=False produz exatamente duracao/dt amostras, sem repetir o último instante.
# ----------------------------------------------------------
    t = np.arange(0.0, duracao, dt)


# ----------------------------------------------------------
# Interpolação linear:
# A trajetória verdadeira é construída ligando linearmente todos os waypoints
# O resultado representa o movimento ideal do sistema, ainda sem qualquer efeito de ruído.
# ----------------------------------------------------------
    theta_real = np.interp(t, tempo_wp, angulo_wp)


# ----------------------------------------------------------
# Velocidade angular verdadeira:
# O giroscópio mede velocidade angular
# Assim, calcula-se a derivada numérica do ângulo verdadeiro utilizando diferenças centrais
# ----------------------------------------------------------
    omega_real = np.gradient(theta_real, dt)


    return t, theta_real, omega_real



def simular_sensores(theta_real, omega_real, sigma_acc=2.0, sigma_gyro=0.30, seed=42):
    """
    Simula as leituras de um acelerômetro e de um giroscópio.
    O ruído dos sensores é modelado como uma variável aleatória Gaussiana de média zero.

    Inputs
    ---------------------------------------------------------------
    waypoints : list[tuple]     | Lista contendo pares (tempo [s], ângulo [graus]).
    ----------
    theta_real : ndarray        | Ângulo verdadeiro.
    omega_real : ndarray        | Velocidade angular verdadeira.
    sigma_acc : float           | Desvio padrão do ruído do acelerômetro.
    sigma_gyro : float          | Desvio padrão do ruído do giroscópio.
    seed : int                  | Semente utilizada pelo gerador aleatório.

    Outputs
    ---------------------------------------------------------------
    theta_acc : ndarray         | Medição simulada do acelerômetro.
    omega_gyro : ndarray        | Medição simulada do giroscópio.
    """

# ----------------------------------------------------------
# Inicialização do gerador de dados aleatórios:
# A utilização de uma semente fixa garante que todos os resultados possam ser ...
# reproduzidos posteriormente, característica importante em experimentos científicos
# ----------------------------------------------------------
    rng = np.random.default_rng(seed)


# ----------------------------------------------------------
# Simulação do acelerômetro:
# O acelerômetro mede diretamente o ângulo
# Assume-se que esse sensor apresenta maior variância, produzindo medições ...
# mais dispersas em torno do valor verdadeiro
# theta_medida = theta_real + ruido
# ----------------------------------------------------------
    ruido_acc = rng.normal(
        loc=0.0,
        scale=sigma_acc,
        size=theta_real.shape
    )

    theta_acc = theta_real + ruido_acc


# ----------------------------------------------------------
# Simulação do giroscópio:
# O giroscópio mede velocidade angular
# Neste trabalho considera-se um sensor mais preciso, portanto seu desvio padrão é menor
# omega_medida = omega_real + ruido
# ----------------------------------------------------------

    ruido_gyro = rng.normal(
        loc=0.0,
        scale=sigma_gyro,
        size=omega_real.shape
    )

    omega_gyro = omega_real + ruido_gyro


    return theta_acc, omega_gyro



def gerar_movimento_spline(waypoints, dt=0.01):
    """
    Gera um movimento angular sintético utilizando uma interpolação por Spline Cúbica.

    Diferentemente da interpolação linear, a spline produz uma trajetória continuamente ...
    diferenciável, resultando em velocidades angulares mais suaves e mais próximas do ...
    comportamento esperado de um sistema físico.

    Inputs
    ---------------------------------------------------------------
    waypoints : list[tuple]     | Lista contendo pares (tempo [s], ângulo [graus]).
    dt : float                  | Passo de tempo da simulação [s].

    Outputs
    ---------------------------------------------------------------
    t : ndarray                 | Vetor de tempo.
    theta_real : ndarray        | Ângulo verdadeiro (graus).
    omega_real : ndarray        | Velocidade angular verdadeira (graus/s).
    """

# ----------------------------------------------------------
# Validação dos dados de entrada:
# Uma spline necessita de pelo menos dois pontos para ser construída.
# ----------------------------------------------------------
    if len(waypoints) < 2:
        raise ValueError(
            "É necessário informar pelo menos dois waypoints."
        )

    tempo_wp = np.array([p[0] for p in waypoints], dtype=float)
    angulo_wp = np.array([p[1] for p in waypoints], dtype=float)


# ----------------------------------------------------------
# Os instantes devem estar em ordem crescente.
# ----------------------------------------------------------

    if np.any(np.diff(tempo_wp) <= 0):
        raise ValueError(
            "Os tempos dos waypoints devem estar em ordem crescente."
        )


# ----------------------------------------------------------
# O tempo total da simulação é determinado automaticamente pelo último waypoint.
# ----------------------------------------------------------
    duracao = tempo_wp[-1]
    t = np.arange(0.0, duracao, dt)


# ----------------------------------------------------------
# Construção da Spline Cúbica:
# Condições de contorno:
# A derivada é definida como zero nas duas extremidades,
# fazendo o movimento iniciar e terminar com velocidade angular nula.
# produzindo uma trajetória mais suave e reduzindo oscilações próximas às bordas.
# ----------------------------------------------------------
    spline = CubicSpline(
        tempo_wp,
        angulo_wp,
        bc_type=((1, 0.0), (1, 0.0))            # "natural"
    )


# ----------------------------------------------------------
# Avaliação da spline:
# O resultado representa o movimento angular verdadeiro, livre de ruído.
# ----------------------------------------------------------
    theta_real = spline(t)


# ----------------------------------------------------------
# Velocidade angular verdadeira:
# Uma vantagem da spline é permitir calcular a derivada analítica da curva, ...
# produzindo uma estimativa mais suave da velocidade angular do que diferenças finitas.
# ω(t) = dθ(t)/dt
# ----------------------------------------------------------
    omega_real = spline.derivative()(t)


    return t, theta_real, omega_real



def executar_kalman(filtro, theta_acc, omega_gyro):
    """
    Executa o Filtro de Kalman ao longo de toda a simulação.
    Para cada instante de tempo são realizadas duas etapas:
        1) Predição (modelo dinâmico + entrada de controle)
        2) Atualização (medições do acelerômetro e giroscópio)

    O estado estimado é armazenado a cada iteração para posterior comparação com o movimento verdadeiro.

    Inputs
    ---------------------------------------------------------------
    filtro : KalmanFilter       | Instância da classe KalmanFilter já inicializada
    theta_acc : ndarray         | Medições do acelerômetro (ângulo)
    omega_gyro : ndarray        | Medições do giroscópio (velocidade angular)

    Outputs
    ---------------------------------------------------------------
    theta_est : ndarray         | Ângulo estimado pelo filtro
    omega_est : ndarray         | Velocidade angular estimada pelo filtro
    """

# ----------------------------------------------------------
# Validação das entradas:
# O acelerômetro e o giroscópio devem possuir exatamente o mesmo número de amostras.
# ----------------------------------------------------------
    if len(theta_acc) != len(omega_gyro):
        raise ValueError(
            "Os vetores dos sensores devem possuir o mesmo tamanho."
        )


# ----------------------------------------------------------
# Vetores onde serão armazenadas as estimativas do filtro
# Os resultados são separados em ângulo e velocidade angular para facilitar os gráficos e os cálculos ...
# das métricas estatísticas posteriormente.
# ----------------------------------------------------------
    n = len(theta_acc)              # Número total de amostras da simulação.
    theta_est = np.empty(n)
    omega_est = np.empty(n)

# ----------------------------------------------------------
# Loop principal do Filtro de Kalman:
# Para cada instante de tempo:
# 1) O modelo dinâmico gera uma estimativa A Priori através da etapa de Predição.
# 2) As medições do acelerômetro e do giroscópio são utilizadas para corrigir essa estimativa, ...
#   produzindo a distribuição A Posteriori.
# O estado corrigido é armazenado ao final de cada ciclo
# ----------------------------------------------------------
    for i in range(len(theta_acc)):
        # ----------------------------------------------
        # Vetor de medições:
        # z = [ângulo medido prlo acelerômetro] e [velocidade angular medida pelo giroscópio]
        # ----------------------------------------------
        z = np.array([
            [theta_acc[i]],
            [omega_gyro[i]]
        ])

        # ----------------------------------------------
        # Entrada de controle do sistema (u).
        # Neste trabalho não existe uma entrada de controle (torque, força, aceleração aplicada, comando de motor, etc.).
        # Como a IMU apenas fornece medições do sistema, considera-se uma entrada de controle nula: u = [0]
        # Caso o filtro seja aplicado futuramente a um robô, veículo ou outro sistema controlado, basta substituir ...
        # este vetor pelos valores da entrada correspondente no instante atual.
        # ----------------------------------------------
        u = np.array([[0.0]])

        # ----------------------------------------------
        # Etapa de Predição:
        # Utiliza apenas o modelo matemático para prever o próximo estado do sistema.
        # Calcula a estimativa A Priori utilizando o modelo dinâmico do sistema e a entrada de controle u.
        # Neste exemplo: u = 0 ,pois não existe nenhuma atuação externa.
        # ----------------------------------------------
        filtro.predict(u)

        # ----------------------------------------------
        # Etapa de Atualização:
        # Combina a predição com as medições dos sensores, reduzindo a incerteza da estimativa.
        # ----------------------------------------------
        filtro.update(z)

        # ----------------------------------------------
        # Recupera o estado atualizado.
        # flatten() converte o vetor coluna [[θ] [ω]] para [θ, ω]
        # ----------------------------------------------
        estado_estimado  = filtro.get_state().flatten()

        # Armazena o estado estimado correspondente ao instante atual da simulação.
        theta_est[i] = estado_estimado[0]
        omega_est[i] = estado_estimado[1]


    return theta_est, omega_est
