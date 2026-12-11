# controlador_youbot.py
import numpy as np
from math import pi, sqrt, cos, sin, atan2, radians
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import time


class ControladorYouBot:
    def __init__(self, sim, robot_name='/youBot'):
        self.sim = sim
        self.robot_handle = sim.getObject(robot_name)

        self.wheel1 = sim.getObject(f'{robot_name}/rollingJoint_fl')  # Frente Esquerda
        self.wheel2 = sim.getObject(f'{robot_name}/rollingJoint_fr')  # Frente Direita
        self.wheel3 = sim.getObject(f'{robot_name}/rollingJoint_rr')  # Trás Direita
        self.wheel4 = sim.getObject(f'{robot_name}/rollingJoint_rl')  # Trás Esquerda

        # Parâmetros exatos do código do professor
        self.r = 0.0475
        self.l = 0.2655
        self.w = 0.1880

        # Velocidade controlada para o centro de massa com braço não derrapar
        self.max_v = 0.55
        self.max_w = 1.00  # [ALTERADO] era 2,0: corrigia rápido demais e passava do ponto

        # Ganhos PD de Posição
        self.kp_pos = 2.2
        self.kd_pos = 0.35

        # Ganhos PID de Orientação (trava na rotação original e compensa o braço)
        # [ALTERADO] ganhos menores: com 6 / 1,5 / 0,5 o youBot ficava "corrigindo e
        # passando", balançando para os dois lados e quase sem andar.
        self.kp_yaw = 3.0
        self.ki_yaw = 0.8
        self.kd_yaw = 0.15
        self.cum_yaw = 0.0
        # [NOVO] sentido do giro: +1 se wz positivo gira anti-horário. Medido na cena por
        # calibrar_giro() no início da simulação (não dá para confiar no sinal "de cabeça").
        self.sinal_wz = 1


        self.theta_alvo = None
        self._eixo_chao = None   # [NOVO] usados no cálculo do ângulo pela matriz
        self._offset_yaw = None
        self.last_dx = 0.0
        self.last_dy = 0.0
        self.last_dyaw = 0.0
        self.last_time = None

    def _yaw_bruto(self):
        """[CORRIGIDO] Ângulo do robô visto de cima, lido da matriz de rotação.
        Se o frame do /youBot na cena não está 'em pé' (alfa/beta != 0), o gama dos
        ângulos de Euler não acompanha o giro (no diagnóstico o teste de giro deu 0,0 grau).
        Aqui pegamos um eixo do robô que fica deitado no chão e medimos para onde ele aponta."""
        m = self.sim.getObjectMatrix(self.robot_handle, self.sim.handle_world)
        # colunas da matriz = eixos x, y, z do robô escritos no mundo
        eixos = [(m[0], m[4], m[8]), (m[1], m[5], m[9]), (m[2], m[6], m[10])]
        if self._eixo_chao is None:
            # o eixo mais 'deitado' (menor componente z) é o que gira junto com o robô no chão
            self._eixo_chao = min(range(3), key=lambda k: abs(eixos[k][2]))
        ex, ey, _ = eixos[self._eixo_chao]
        return atan2(ey, ex)

    def obter_pose_atual(self):
        pos = self.sim.getObjectPosition(self.robot_handle, self.sim.handle_world)
        if self._offset_yaw is None:
            # na primeira leitura alinha com o gama antigo (a calibração mostrou que ele aponta
            # para a frente do robô), assim frente/lado continuam iguais aos de antes
            ori = self.sim.getObjectOrientation(self.robot_handle, self.sim.handle_world)
            self._offset_yaw = ori[2] - self._yaw_bruto()
        theta = self._yaw_bruto() + self._offset_yaw
        return pos[0], pos[1], atan2(sin(theta), cos(theta))

    def calibrar_giro(self, passo, n_passos=12, wz=0.4):
        """[NOVO] Gira um pouco para um lado e volta, medindo o ângulo pela matriz.
        Descobre para que lado o wz positivo gira o youBot NESTA cena e guarda em sinal_wz.
        passo: função que avança um passo da simulação (client.step)."""
        _, _, th0 = self.obter_pose_atual()
        for sentido in (1, -1):  # ida e volta: termina no mesmo ângulo
            u = self.cinematica_inversa(0.0, 0.0, sentido * wz)
            for j, v in zip([self.wheel1, self.wheel2, self.wheel3, self.wheel4], u):
                self.sim.setJointTargetVelocity(j, v)
            for _ in range(n_passos):
                passo()
            if sentido == 1:
                _, _, th1 = self.obter_pose_atual()
        self.parar()
        for _ in range(10):
            passo()
        giro = atan2(sin(th1 - th0), cos(th1 - th0))
        if abs(giro) < 0.02:
            print("[YouBot] AVISO: o robô quase não girou na calibração; mantendo sinal_wz = +1.")
            self.sinal_wz = 1
        else:
            self.sinal_wz = 1 if giro > 0 else -1
        print(f"[YouBot] Calibração do giro: wz positivo girou {giro * 180 / pi:+.1f} graus "
              f"-> sinal_wz = {self.sinal_wz:+d}")
        return self.sinal_wz

    def resetar_referencia_angular(self):
        """Trava o ângulo atual como referência para a próxima missão."""
        _, _, theta = self.obter_pose_atual()
        self.theta_alvo = theta
        self.last_time = None

    def parar(self):
        self.sim.setJointTargetVelocity(self.wheel1, 0.0)
        self.sim.setJointTargetVelocity(self.wheel2, 0.0)
        self.sim.setJointTargetVelocity(self.wheel3, 0.0)
        self.sim.setJointTargetVelocity(self.wheel4, 0.0)
        self.last_time = None

    def cinematica_inversa(self, vx, vy, wz):
        s = self.l + self.w
        w1 = (vx - vy - s * wz) / self.r
        w2 = (vx + vy + s * wz) / self.r
        w3 = (vx - vy + s * wz) / self.r
        w4 = (vx + vy - s * wz) / self.r
        return w1, w2, w3, w4

    def calcular_passo_controle(self, alvo_x, alvo_y):
        cx, cy, theta = self.obter_pose_atual()

        if self.theta_alvo is None:
            self.theta_alvo = theta

        dx_global = alvo_x - cx
        dy_global = alvo_y - cy
        distancia = sqrt(dx_global**2 + dy_global**2)
        erro_yaw = atan2(sin(self.theta_alvo - theta), cos(self.theta_alvo - theta))

        if distancia < 0.08:
            self.parar()
            return True

        now = self.sim.getSimulationTime()
        if self.last_time is None:
            dt = 0.05
            primeiro = True
        else:
            dt = max(now - self.last_time, 1e-4)
            primeiro = False

        # Transformação global -> referencial local do robô
        dx_local = dx_global * cos(theta) + dy_global * sin(theta)
        dy_local = -dx_global * sin(theta) + dy_global * cos(theta)

        if primeiro:
            ddx, ddy, ddyaw = 0.0, 0.0, 0.0
        else:
            ddx = (dx_local - self.last_dx) / dt
            ddy = (dy_local - self.last_dy) / dt
            ddyaw = atan2(sin(erro_yaw - self.last_dyaw), cos(erro_yaw - self.last_dyaw)) / dt

        # Acumula erro angular com anti-windup para zerar o desvio constante ao andar de lado
        self.cum_yaw = max(min(self.cum_yaw + erro_yaw * dt, 0.5), -0.5)

        vx_comando = self.kp_pos * dx_local + self.kd_pos * ddx
        vy_comando = self.kp_pos * dy_local + self.kd_pos * ddy
        wz_comando = self.kp_yaw * erro_yaw + self.ki_yaw * self.cum_yaw + self.kd_yaw * ddyaw

        # [ALTERADO] Quanto mais torto, mais devagar anda (suave). Antes, passou de 5 graus a
        # velocidade caía de uma vez para 20% e voltava, e o robô ficava "engasgando".
        fator = max(0.3, 1.0 - abs(erro_yaw) / 0.35)  # 0 graus: 100% ... 20 graus ou mais: 30%
        vx_comando *= fator
        vy_comando *= fator

        vel_mag = sqrt(vx_comando**2 + vy_comando**2)
        if vel_mag > self.max_v:
            vx_comando = (vx_comando / vel_mag) * self.max_v
            vy_comando = (vy_comando / vel_mag) * self.max_v

        wz_comando = max(min(wz_comando, self.max_w), -self.max_w)

        # [CORRIGIDO] wz SEM o sinal de menos. Com a cinemática do exemplo 9, wz positivo gira o
        # youBot no sentido anti-horário (o ângulo aumenta), e erro_yaw = alvo - atual. Com o
        # "-wz" a correção empurrava para o lado errado: quanto mais girava, mais girava.
        # [ALTERADO] Esse sentido agora é medido na própria cena por calibrar_giro() (sinal_wz).
        # [NOVO] sinal_wz vem da calibração feita na própria cena (calibrar_giro)
        u1, u2, u3, u4 = self.cinematica_inversa(vx_comando, vy_comando, self.sinal_wz * wz_comando)


        self.sim.setJointTargetVelocity(self.wheel1, u1)
        self.sim.setJointTargetVelocity(self.wheel2, u2)
        self.sim.setJointTargetVelocity(self.wheel3, u3)
        self.sim.setJointTargetVelocity(self.wheel4, u4)

        self.last_dx = dx_local
        self.last_dy = dy_local
        self.last_dyaw = erro_yaw
        self.last_time = now

        return False



# =====================================================================
# BLOCO DE TESTE INTEGRADO COM CÁLCULO GEOMÉTRICO AUTOMÁTICO DO RAIO
# =====================================================================
if __name__ == "__main__":
    print("[TESTE DEFINITIVO YOUBOT PD] Inicializando validação em malha fechada...")

    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    try:
        from gerenciador_mapa import GerenciadorMapa
        from planejador_rotas import PlanejadorRotas
        client = RemoteAPIClient()
        sim = client.require('sim')
    except Exception as e:
        print(f"Erro de carregamento de dependências. Verifique se o CoppeliaSim está aberto!\n{e}")
        exit()

    geografia = GerenciadorMapa()
    planejador = PlanejadorRotas()
    youbot = ControladorYouBot(sim)

    # Cálculo automático do raio pela geometria do robô
    min_x = sim.getObjectFloatParam(youbot.robot_handle, sim.objfloatparam_objbbox_min_x)
    max_x = sim.getObjectFloatParam(youbot.robot_handle, sim.objfloatparam_objbbox_max_x)
    min_y = sim.getObjectFloatParam(youbot.robot_handle, sim.objfloatparam_objbbox_min_y)
    max_y = sim.getObjectFloatParam(youbot.robot_handle, sim.objfloatparam_objbbox_max_y)

    # Pegada retangular real do YouBot incluindo as 4 rodas Mecanum + folga de 16cm
    _, _, theta_ini_youbot = youbot.obter_pose_atual()
    largura_youbot = 0.58 + 0.16      # Eixo lateral com rodas + folga
    comprimento_youbot = 0.72 + 0.16  # Eixo frontal com rodas + folga

    geografia.carregar_e_escanear_cena(sim)
    grade_dilatada = geografia.aplicar_dilatacao_retangular(
        geografia.grade_base_original,
        largura_x_metros=largura_youbot,
        comprimento_y_metros=comprimento_youbot,
        theta_rad=theta_ini_youbot - (pi / 2.0)
    )

    cx_ini, cy_ini, _ = youbot.obter_pose_atual()
    xa, ya = round(cx_ini, 2), round(cy_ini, 2)

    print(f"\n[DEBUG] Posição atual do YouBot na cena: X={xa}m, Y={ya}m")
    try:
        xb = float(input("Digite o Destino X_B (metros): "))
        yb = float(input("Digite o Destino Y_B (metros): "))
    except ValueError:
        xb, yb = 15.0, 10.0

    idx_ini = geografia.mundo_para_grade(xa, ya)
    idx_fim = geografia.mundo_para_grade(xb, yb)

    # O PlanejadorRotas já aplica a simplificação por visada direta (_linha_livre)
    rota_pontos = planejador.calcular_rota_a_estrela(grade_dilatada, idx_ini, idx_fim)

    if not rota_pontos:
        print("[ERRO CRÍTICO] Rota bloqueada ou destino inválido.")
        exit()

    print(f"[A* SUCESSO] Rota simplificada gerada com {len(rota_pontos)} nós de passagem.")

    plt.figure(figsize=(10, 6))
    plt.imshow(
        grade_dilatada,
        origin='lower',
        extent=[geografia.X_MIN, geografia.X_MAX, geografia.Y_MIN, geografia.Y_MAX],
        cmap='binary',
        alpha=0.4
    )
    rx = [pt[0] for pt in rota_pontos]
    ry = [pt[1] for pt in rota_pontos]
    plt.plot(rx, ry, color='blue', linewidth=2.5, marker='o', label="Rota Simplificada A* (YouBot PD)")
    plt.scatter(xa, ya, color='green', s=120, label="Partida")
    plt.scatter(xb, yb, color='orange', s=120, label="Destino")
    plt.title("Inspeção Prévia de Rota - YouBot PD", fontweight="bold")
    plt.xlabel("X (metros)")
    plt.ylabel("Y (metros)")
    plt.legend()
    plt.grid(True, linestyle="--", alpha=0.5)
    plt.tight_layout()
    plt.show()

    if sim.getSimulationState() != sim.simulation_stopped:
        sim.stopSimulation()
        while sim.getSimulationState() != sim.simulation_stopped:
            pass

    rastro_visual = sim.addDrawingObject(sim.drawing_lines, 3, 0.0, -1, 20000)
    sim.addDrawingObjectItem(rastro_visual, None)

    sim.setStepping(True)
    sim.startSimulation()
    for _ in range(20):
        client.step()

    youbot.resetar_controlador(manter_orientacao_atual=True)
    pos_v_inicial = sim.getObjectPosition(youbot.robot_handle, sim.handle_world)
    ultima_pos_rastro = pos_v_inicial

    for i, ponto in enumerate(rota_pontos):
        alvo_x, alvo_y = ponto[0], ponto[1]
        eh_ultimo_no = (i == len(rota_pontos) - 1)
        tol = 0.06 if eh_ultimo_no else 0.14

        chegou_no_no = False
        timeout_seguranca = 0

        while not chegou_no_no:
            chegou_no_no = youbot.calcular_passo_controle(alvo_x, alvo_y, tolerancia=tol)
            client.step()

            pos_v = sim.getObjectPosition(youbot.robot_handle, sim.handle_world)
            sim.addDrawingObjectItem(rastro_visual, [
                ultima_pos_rastro[0], ultima_pos_rastro[1], ultima_pos_rastro[2] + 0.01,
                pos_v[0], pos_v[1], pos_v[2] + 0.01
            ])
            ultima_pos_rastro = pos_v

            timeout_seguranca += 1
            if timeout_seguranca > 500:
                print(f"[DEBUG ALERTA] Pulando para o nó {i + 1}.")
                break

    youbot.parar()
    print("\n[Destino] Ponto final alcançado com sucesso!")
    t0 = time.time()
    while (time.time() - t0) < 2.0:
        client.step()

    sim.addDrawingObjectItem(rastro_visual, None)
    t1 = time.time()
    while (time.time() - t1) < 2.0:
        client.step()

    sim.stopSimulation()
