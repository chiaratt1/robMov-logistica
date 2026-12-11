# controlador_pioneer.py
import numpy as np
from math import pi, atan2, sqrt, radians, cos  # [ALTERADO] adicionado radians e cos
import matplotlib

matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import time


class ControladorPioneer:
    def __init__(self, sim, robot_name='/PioneerP3DX'):
        """
        Inicializa o controlador do Pioneer coletando os handles do CoppeliaSim
        e definindo os parâmetros geométricos e ganhos do robô.
        """
        self.sim = sim
        self.robot_name = robot_name
        self.robot_handle = sim.getObject(robot_name)

        # Conexão com os motores internos usando a barra física (/) conforme a hierarquia real
        self.left_motor = sim.getObject(f'{robot_name}/leftMotor')
        self.right_motor = sim.getObject(f'{robot_name}/rightMotor')

        # Parâmetros físicos baseados no código original do professor
        self.L = 0.331  # Distância entre rodas (m)
        self.r = 0.09751  # Raio da roda (m)
        # [ALTERADO] Ganhos mais calmos. Antes: kr = 20 e ka = 24 (100x e 60x os do exemplo
        # Pioneer_Control, que usa kr = 0,2 e ka = 0,4). Com kr = 20 o robô andava SEMPRE a
        # 1 m/s até 15 cm do ponto e freava de uma vez: passava do ponto e raspava nas paredes.
        # Com ka = 24 o volante ficava "liga-desliga" e ele andava ziguezagueando.
        # Agora: v = 0,8·rho (desacelera nos últimos ~0,75 m) limitado a 0,6 m/s; w = 2·alpha.
        self.max_v = 0.6  # Velocidade linear máxima (m/s)
        self.max_w = 1.0  # Velocidade angular máxima (rad/s) ~ 57 graus/s

        # Ganhos do controlador de postura clássico (rho, alpha, beta)
        self.kr = 0.8
        self.ka = 2.0
        self.kb = 0.0  # [ALTERADO] Zerado para não desviar da trajetória
        self.girando = True  # [NOVO] Estado da histerese de giro no próprio eixo

    def _normalizar_angulo(self, angulo):
        """Mantém o ângulo estritamente entre -pi e +pi."""
        while angulo >= pi:
            angulo -= 2 * pi
        while angulo < -pi:
            angulo += 2 * pi
        return angulo

    def obter_pose_atual(self):
        """Lê a posição (x, y) e orientação (yaw) atual do robô no mundo."""
        pos = self.sim.getObjectPosition(self.robot_handle, self.sim.handle_world)
        ori = self.sim.getObjectOrientation(self.robot_handle, self.sim.handle_world)
        return pos[0], pos[1], ori[2]

    def parar(self):
        """Corta imediatamente a potência dos motores esquerdo e direito."""
        self.sim.setJointTargetVelocity(self.right_motor, 0.0)
        self.sim.setJointTargetVelocity(self.left_motor, 0.0)

    def calcular_passo_controle(self, alvo_x, alvo_y):
        """
        Executa um passo do controlador de postura (frame atual).
        Retorna True se chegou ao nó alvo, False caso contrário.
        """
        cx, cy, theta = self.obter_pose_atual()

        # 1. Calcular erros de distância e angulares
        dx = alvo_x - cx
        dy = alvo_y - cy
        rho = sqrt(dx ** 2 + dy ** 2)

        # Critério de parada: tolerância de 15 centímetros conforme Pioneer_Control
        if rho < 0.15:  # [ALTERADO]
            self.girando = True  # [NOVO] Reinicia histerese para o próximo nó
            self.parar()
            return True

        alpha = self._normalizar_angulo(-theta + atan2(dy, dx))
        beta = self._normalizar_angulo(-theta - alpha)

        # 2. [ALTERADO] Histerese do giro no próprio eixo (substitui a marcha ré)
        if abs(alpha) > radians(45):
            self.girando = True
        elif abs(alpha) < radians(10):
            self.girando = False

        # 3. Lei de controle para velocidades da base (v, w)
        if self.girando:
            v = 0.0
            w = self.ka * alpha
        else:
            # [ALTERADO] cos(alpha): se ainda está um pouco torto, anda mais devagar enquanto alinha
            v = self.kr * rho * cos(alpha)
            w = self.ka * alpha + self.kb * beta

        # Saturação de segurança para evitar instabilidades físicas
        v = max(min(v, self.max_v), -self.max_v)
        w = max(min(w, self.max_w), -self.max_w)

        # 4. Cinemática Inversa: Transforma (v, w) em velocidade para cada roda
        wr = ((2.0 * v) + (w * self.L)) / (2.0 * self.r)
        wl = ((2.0 * v) - (w * self.L)) / (2.0 * self.r)

        # 5. Envia os comandos para o CoppeliaSim
        self.sim.setJointTargetVelocity(self.right_motor, wr)
        self.sim.setJointTargetVelocity(self.left_motor, wl)

        return False


# =====================================================================
# BLOCO DE TESTE INTEGRADO E DEFINITIVO COM PLOT DE INSPEÇÃO PRÉVIA
# =====================================================================
if __name__ == "__main__":
    print("[TESTE DEFINITIVO PIONEER] Inicializando validação em malha fechada...")

    from coppeliasim_zmqremoteapi_client import RemoteAPIClient

    try:
        from gerenciador_mapa import GerenciadorMapa
        from planejador_rotas import PlanejadorRotas

        client = RemoteAPIClient()
        sim = client.require('sim')
    except Exception as e:
        print(f"Erro de carregamento de dependências. Verifique se o CoppeliaSim está aberto com a cena!\n{e}")
        exit()

    geografia = GerenciadorMapa()
    planejador = PlanejadorRotas()
    pioneer = ControladorPioneer(sim, robot_name='/PioneerP3DX')

    # 1. Escaneamento inicial do armazém real de vocês
    geografia.carregar_e_escanear_cena(sim)

    # [ALTERADO] Raio ajustado para a dimensão real do Pioneer (~0.34m + margem)
    grade_dilatada = geografia.aplicar_dilatacao_circular(geografia.grade_base_original, raio_robo_metros=0.39)

    # 2. Captura automática da posição inicial física do robô na cena
    cx_ini, cy_ini, _ = pioneer.obter_pose_atual()
    xa, ya = round(cx_ini, 2), round(cy_ini, 2)

    print(f"\n[DEBUG] Posição atual do Pioneer detectada na cena: X={xa}m, Y={ya}m")
    print("-----------------------------------------------------------------")
    print("Insira as coordenadas do destino de entrega desejado (Ponto B):")
    try:
        xb = float(input("Digite o Destino X_B (metros): "))
        yb = float(input("Digite o Destino Y_B (metros): "))
    except ValueError:
        print("Entrada inválida. Usando destino padrão (X=15.0, Y=10.0)")
        xb, yb = 15.0, 10.0

    # 3. Conversão de coordenadas metros -> grade
    idx_ini_x, idx_ini_y = geografia.mundo_para_grade(xa, ya)
    idx_fim_x, idx_fim_y = geografia.mundo_para_grade(xb, yb)

    # 4. Computa a trajetória matemática segura pelo A*
    print("\n[A*] Calculando trajetória ideal sobre a grade...")
    rota_pontos = planejador.calcular_rota_a_estrela(grade_dilatada, (idx_ini_x, idx_ini_y), (idx_fim_x, idx_fim_y))

    if not rota_pontos:
        print("[ERRO CRÍTICO] Rota bloqueada ou destino inválido para o Pioneer. Abortando teste.")
        exit()

    print(f"[A* SUCESSO] Rota gerada contendo {len(rota_pontos)} nós de passagem.")

    # =====================================================================
    # PLOT DE INSPEÇÃO PRÉVIA (Aparece ANTES do robô se mover)
    # =====================================================================
    print("\n[INSPEÇÃO] Abrindo mapa de rotas na tela. Verifique o caminho calculado.")
    print("-> ATENÇÃO: FECHE a janela do gráfico para autorizar o início do movimento no CoppeliaSim!")

    plt.figure(figsize=(10, 6))
    plt.imshow(grade_dilatada, origin='lower',
               extent=[geografia.X_MIN, geografia.X_MAX, geografia.Y_MIN, geografia.Y_MAX], cmap='binary', alpha=0.4)
    rx = [pt[0] for pt in rota_pontos]
    ry = [pt[1] for pt in rota_pontos]
    plt.plot(rx, ry, color='blue', linewidth=2.5, label="Rota do A* para o Pioneer")
    plt.scatter(xa, ya, color='green', s=120, label="Partida do Pioneer")
    plt.scatter(xb, yb, color='orange', s=120, label="Alvo Selecionado")
    plt.title("Inspeção Prévia de Rota - Pioneer P3-DX", fontweight="bold")
    plt.xlabel("X (metros)")
    plt.ylabel("Y (metros)")
    plt.legend()
    plt.grid(True, linestyle="--", alpha=0.5)
    plt.tight_layout()
    plt.show()

    # =====================================================================
    # EXECUÇÃO DO MOVIMENTO FÍSICO NO COPPELIASIM (COM AUTO-RESET)
    # =====================================================================
    # Se houver simulação travada por parada forçada anterior, reseta
    if sim.getSimulationState() != sim.simulation_stopped:
        sim.stopSimulation()
        while sim.getSimulationState() != sim.simulation_stopped:
            pass

    # Inicializa o contêiner de rastro limpando os buffers antigos órfãos
    rastro_visual = sim.addDrawingObject(sim.drawing_lines, 3, 0.0, -1, 20000)
    sim.addDrawingObjectItem(rastro_visual, None)

    # Inicia a simulação em modo síncrono
    sim.setStepping(True)
    sim.startSimulation()

    for _ in range(20): client.step()

    print("\n[Execução] Simulação iniciada! Pioneer em movimento diferencial guiado...")

    pos_v_inicial = sim.getObjectPosition(pioneer.robot_handle, sim.handle_world)
    ultima_pos_rastro = pos_v_inicial

    # Varre a lista de nós sequencialmente
    for i, ponto in enumerate(rota_pontos):
        alvo_x, alvo_y = ponto[0], ponto[1]

        chegou_no_no = False
        timeout_seguranca = 0

        while not chegou_no_no:
            # Executa o cálculo da lei de controle diferencial
            chegou_no_no = pioneer.calcular_passo_controle(alvo_x, alvo_y)

            # Avança o frame físico no CoppeliaSim
            client.step()

            # Atualiza dinamicamente a linha de rastro na cena
            pos_v = sim.getObjectPosition(pioneer.robot_handle, sim.handle_world)
            sim.addDrawingObjectItem(rastro_visual, [
                ultima_pos_rastro[0], ultima_pos_rastro[1], ultima_pos_rastro[2] + 0.01,
                pos_v[0], pos_v[1], pos_v[2] + 0.01
            ])
            ultima_pos_rastro = pos_v

            # Watchdog contra travamentos físicos por colisão/escorregamento
            timeout_seguranca += 1
            if timeout_seguranca > 500:
                print(f"[DEBUG ALERTA] Pulando para o nó {i + 1} para manter a fluidez.")
                break

    # -----------------------------------------------------------------
    # SEQUÊNCIA FINAL DE PAUSAS E AUTO-LIMPEZA CORRIGIDA
    # -----------------------------------------------------------------
    pioneer.parar()
    print("\n[Destino] Ponto final alcançado com sucesso!")
    print("-> Aguardando 2 segundos com a rota exibida...")

    # Primeira Pausa: Mantém a simulação ativa com o rastro na tela
    t0 = time.time()
    while (time.time() - t0) < 2.0:
        client.step()

    print("-> Apagando a curva de rastro do chão...")
    sim.addDrawingObjectItem(rastro_visual, None)

    print("-> Aguardando mais 2 segundos com o chão limpo antes de resetar...")
    # Segunda Pausa: Mantém a simulação ativa com o chão limpo
    t1 = time.time()
    while (time.time() - t1) < 2.0:
        client.step()

    print("[SUCESSO] Ciclo completo concluído. Finalizando simulação.")
    sim.stopSimulation()