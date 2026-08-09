"""
Implementação genérica do Filtro de Kalman Linear.

A classe é independente da aplicação e pode ser utilizada para qualquer sistema linear discreto descrito por:
    x(k+1) = F x(k) + B u(k) + w(k)
    z(k)   = H x(k) + v(k)

onde:
-> x : vetor de estado
-> z : vetor de medições
-> u : vetor de entrada de controle
-> F : matriz de transição de estado
-> B : matriz de controle
-> H : matriz de observação
-> Q : covariância do ruído do processo
-> R : covariância do ruído das medições
"""

import numpy as np


# Implementação genérica do Filtro de Kalman Linear.
class KalmanFilter:

    # Inicializa o filtro
    def __init__(self, F, B, H, Q, R, P0, x0):
        """
        Parâmetros:
        ----------------------------------------
        F : ndarray
            Matriz de transição de estado.
        B : ndarray
            Matriz de controle.
        H : ndarray
            Matriz de observação.
        Q : ndarray
            Covariância do ruído do processo.
        R : ndarray
            Covariância do ruído das medições.
        P0 : ndarray
            Covariância inicial.
        x0 : ndarray
            Estimativa inicial do estado.
        """

        # Matrizes do modelo
        self.F = np.asarray(F, dtype=float)
        self.B = np.asarray(B, dtype=float)
        self.H = np.asarray(H, dtype=float)
        self.Q = np.asarray(Q, dtype=float)
        self.R = np.asarray(R, dtype=float)

        # Estado estimado
        self.x = np.asarray(x0, dtype=float)

        # Covariância do estado
        self.P = np.asarray(P0, dtype=float)

        # Dimensão do vetor de estados
        self.n = self.F.shape[0]

        # Matriz identidade
        self.I = np.eye(self.n)

    # Etapa de predição
    def predict(self, u):
        """
        Prediz o próximo estado utilizando o modelo dinâmico e a entrada de controle do sistema.
        u : ndarray     | Vetor de entrada de controle.
        Equações:
            x = F x + B u
            P = F P Fᵀ + Q
        """

        u = np.asarray(u, dtype=float)

        # ----------------------------------------------------------
        # Predição do estado
        # ----------------------------------------------------------

        # Propaga o estado utilizando o modelo dinâmico do sistema e, quando disponível, ...
        # incorpora a entrada de controle u através da matriz B.
        # Nesta etapa ainda NÃO utilizamos nenhuma medição.
        # Estatisticamente, esta operação produz a distribuição A Priori do estado.
        # x(k|k-1) = F x(k-1|k-1) + B u(k)
        self.x = self.F @ self.x + self.B @ u
        # ----------------------------------------------------------

        # ----------------------------------------------------------
        # Predição da covariância
        # ----------------------------------------------------------
        # Atualização da covariância.
        # A incerteza aumenta devido ao ruído do processo representado por Q.
        # Quanto maior Q, maior será a incerteza da predição.
        # P(k|k-1)=F P(k-1|k-1) Fᵀ + Q
        self.P = self.F @ self.P @ self.F.T + self.Q
        # ----------------------------------------------------------

        return self.x

    #  Etapa de atualização
    def update(self, z):
        """
        Corrige a estimativa utilizando uma nova medição.
        Parâmetros:
        z : ndarray
            Vetor de medições.
        """

        z = np.asarray(z, dtype=float)

        # -----------------------------
        # 1) Inovação (erro da medição)
        # -----------------------------
        # Nesta etapa a estimativa A Priori é corrigida utilizando as medições disponíveis, ...
        # produzindo a distribuição A Posteriori.
        # Mede a diferença entre:
        # medição real/recebida e a medição prevista pelo modelo
        # Também conhecida como residual.
        y = z - self.H @ self.x

        # -----------------------------------------
        # 2) Covariância da inovação
        # -----------------------------------------
        # Mede a incerteza total da inovação.
        S = self.H @ self.P @ self.H.T + self.R

        # --------------------------
        # 3) Ganho de Kalman
        # --------------------------
        # Define quanto confiar:
        # modelo x medição
        # Determina o peso atribuído ao modelo e às medições
        # Se R for grande: o filtro confiará mais no modelo.
        # Se P for grande: o filtro confiará mais na medição.
        K = self.P @ self.H.T @ np.linalg.inv(S)

        # -----------------------------
        # 4) Atualização do estado
        # -----------------------------
        # Estado previsto + ganho × inovação
        self.x = self.x + K @ y

        # ------------------------------------
        # 5) Atualização da covariância
        # ------------------------------------
        self.P = (self.I - K @ self.H) @ self.P

        return self.x

    def get_state(self):
        # Retorna o estado estimado.
        return self.x.copy()

    def get_covariance(self):
        # Retorna a matriz de covariância.
        return self.P.copy()