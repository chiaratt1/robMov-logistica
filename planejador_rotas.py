# planejador_rotas.py
import heapq
import math  # [NOVO] Necessário para trigonometria do Hybrid A*
import numpy as np
import matplotlib

matplotlib.use('TkAgg')
import matplotlib.pyplot as plt


class PlanejadorRotas:
    def __init__(self, resolucao=0.05, x_min=0.0, y_min=0.0):
        """
        Inicializa o planejador de trajetórias.
        A resolucao, x_min e y_min servem para converter os índices da grade
        de volta para metros reais do mundo do CoppeliaSim.
        """
        self.resolucao = resolucao
        self.x_min = x_min
        self.y_min = y_min

    def _heuristica_euclidiana(self, p1, p2):
        """Calcula a distância em linha reta (Euclidiana) entre dois pontos."""
        return np.sqrt((p1[0] - p2[0]) ** 2 + (p1[1] - p2[1]) ** 2)

    def _linha_livre(self, grade, p0, p1):  # [NOVO] Verifica visada direta sem obstáculos
        """Verifica se a linha reta entre duas células está livre de obstáculos."""
        x0, y0 = p0
        x1, y1 = p1
        dx, dy = abs(x1 - x0), abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        while True:
            if grade[y0, x0] == 1:
                return False
            if x0 == x1 and y0 == y1:
                return True
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x0 += sx
            if e2 < dx:
                err += dx
                y0 += sy

    def grade_para_mundo(self, ix, iy):
        """Converte índices inteiros da grade para coordenadas reais (X, Y) em metros."""
        x = self.x_min + (ix + 0.5) * self.resolucao
        y = self.y_min + (iy + 0.5) * self.resolucao
        return (round(x, 3), round(y, 3))

    def calcular_rota_a_estrela(self, grade, inicio, fim):
        """
        Executa o algoritmo A* padrão sobre uma grade de ocupação binária.
        grade: matriz NumPy (0=livre, 1=obstáculo)
        inicio: tupla (ix, iy) correspondente à célula inicial
        fim: tupla (ix, iy) correspondente à célula final
        Retorna: Lista de pontos reais [(x, y), ...] ou None se não achar caminho.
        """
        altura, largura = grade.shape

        # Validação de segurança das células de entrada
        if grade[inicio[1], inicio[0]] == 1 or grade[fim[1], fim[0]] == 1:
            print("[A* Alerta] Ponto inicial ou final está bloqueado por obstáculo/dilatação!")
            return None

        # Fila de prioridades (Heap) estruturada como: (custo_f, (ix, iy))
        open_set = []
        heapq.heappush(open_set, (0, inicio))

        # Dicionários para rastrear a árvore de caminhos e os custos acumulados (G)
        veio_de = {}
        g_score = {inicio: 0}

        # Movimentos possíveis na grade (8 direções: ortogonais e diagonais)
        # Formato: (delta_x, delta_y, custo_do_movimento)
        movimentos = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),  # Ortogonais
            (1, 1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (-1, -1, 1.414)  # Diagonais
        ]

        while open_set:
            _, atual = heapq.heappop(open_set)

            # Condição de parada: Se alcançou a célula de destino
            if atual == fim:
                # Reconstrói o caminho de trás para frente
                caminho_grade = [atual]
                while atual in veio_de:
                    atual = veio_de[atual]
                    caminho_grade.append(atual)
                caminho_grade.reverse()

                # [NOVO] Simplifica degraus diagonais mantendo apenas pontos de visada direta
                if len(caminho_grade) > 2:
                    caminho_simplificado = [caminho_grade[0]]
                    idx_ancora = 0
                    while idx_ancora < len(caminho_grade) - 1:
                        proximo = idx_ancora + 1
                        for j in range(len(caminho_grade) - 1, idx_ancora + 1, -1):
                            if self._linha_livre(grade, caminho_grade[idx_ancora], caminho_grade[j]):
                                proximo = j
                                break
                        caminho_simplificado.append(caminho_grade[proximo])
                        idx_ancora = proximo
                    caminho_grade = caminho_simplificado

                # Converte o caminho inteiro de células de grade para metros reais do CoppeliaSim
                caminho_mundo = [self.grade_para_mundo(pt[0], pt[1]) for pt in caminho_grade]
                return caminho_mundo

            # Explora os vizinhos da célula atual
            for dx, dy, custo_mov in movimentos:
                vizinho = (atual[0] + dx, atual[1] + dy)

                # Verifica se o vizinho está dentro dos limites da matriz
                if 0 <= vizinho[0] < largura and 0 <= vizinho[1] < altura:
                    # Se for obstáculo ou área vermelha dilatada, ignora
                    if grade[vizinho[1], vizinho[0]] == 1:
                        continue

                    # Calcula o custo G provisório para chegar até esse vizinho
                    g_provisorio = g_score[atual] + custo_mov

                    if vizinho not in g_score or g_provisorio < g_score[vizinho]:
                        veio_de[vizinho] = atual
                        g_score[vizinho] = g_provisorio
                        # F = G + H (Custo acumulado + Estimativa heurística até o fim)
                        f_score = g_provisorio + self._heuristica_euclidiana(vizinho, fim)
                        heapq.heappush(open_set, (f_score, vizinho))

        return None  # Retorna None se o caminho estiver completamente bloqueado

    def calcular_rota_hybrid_a_estrela(self, grade, pose_inicio, fim_xy, wheelbase=0.66, max_steer_deg=20.0):  # [NOVO]
        """
        Planejador Hybrid A* no espaço contínuo (x, y, theta) para veículos Ackermann.
        pose_inicio: (x_m, y_m, theta_rad)
        fim_xy: (x_m, y_m)
        Retorna: Lista de waypoints [(x, y, sentido), ...] em metros ou None.
                 [ALTERADO] sentido = 1 (de frente) ou -1 (de ré): como o carro chega naquele ponto.
                 Sem isso o controlador não sabe quais trechos foram planejados de ré.
        """
        altura, largura = grade.shape
        x0, y0, th0 = pose_inicio
        xf, yf = fim_xy

        def para_celula(x, y):
            return int((x - self.x_min) / self.resolucao), int((y - self.y_min) / self.resolucao)

        ix0, iy0 = para_celula(x0, y0)
        ixf, iyf = para_celula(xf, yf)
        if not (0 <= ix0 < largura and 0 <= iy0 < altura and 0 <= ixf < largura and 0 <= iyf < altura):
            return None
        if grade[iy0, ix0] == 1 or grade[iyf, ixf] == 1:
            print("[Hybrid A* Alerta] Origem ou destino bloqueado para o Ackermann!")
            return None

        max_steer = math.radians(max_steer_deg)
        angulos_esterco = [-max_steer, -max_steer * 0.5, 0.0, max_steer * 0.5, max_steer]
        primitivas_dir = [(1.0, 1.0), (-1.0, 2.5)]
        passo_arco = 0.30  # [ALTERADO]
        res_estado = 0.15
        num_bins_theta = 24

        def chave_estado(x, y, th):
            bx = int((x - self.x_min) / res_estado)
            by = int((y - self.y_min) / res_estado)
            th_norm = math.atan2(math.sin(th), math.cos(th))
            bth = int(((th_norm + math.pi) / (2 * math.pi)) * num_bins_theta) % num_bins_theta
            return (bx, by, bth)

        inicio_chave = chave_estado(x0, y0, th0)
        open_set = []
        heapq.heappush(open_set, (math.hypot(xf - x0, yf - y0), 0.0, x0, y0, th0, 1.0, inicio_chave))

        veio_de = {}
        poses = {inicio_chave: (x0, y0, 1)}
        g_score = {inicio_chave: 0.0}
        expandidos = 0
        LIMITE_EXPANSOES = 400000  # [NOVO] sem rota possível a busca varria o mapa inteiro e travava a janela

        while open_set:
            _, g_atual, cx, cy, cth, dir_anterior, chave_atual = heapq.heappop(open_set)
            expandidos += 1
            if expandidos > LIMITE_EXPANSOES:
                print("[Hybrid A* Alerta] Busca muito longa: desistindo (destino provavelmente inalcançável para o carro).")
                return None

            if math.hypot(xf - cx, yf - cy) <= 0.35:
                caminho = [(round(xf, 3), round(yf, 3), int(dir_anterior))]
                curr = chave_atual
                while curr in veio_de:
                    px, py, ps = poses[curr]
                    caminho.append((round(px, 3), round(py, 3), int(ps)))
                    curr = veio_de[curr]
                caminho.reverse()
                return caminho

            for direcao, mult_custo in primitivas_dir:
                for delta in angulos_esterco:
                    nx, ny, nth = cx, cy, cth
                    ds = (direcao * passo_arco) / 4.0
                    colidiu = False

                    for _ in range(4):
                        nx += ds * math.cos(nth)
                        ny += ds * math.sin(nth)
                        nth += (ds / wheelbase) * math.tan(delta)
                        ix, iy = para_celula(nx, ny)
                        if not (0 <= ix < largura and 0 <= iy < altura) or grade[iy, ix] == 1:
                            colidiu = True
                            break

                    if colidiu:
                        continue

                    nova_chave = chave_estado(nx, ny, nth)
                    penalidade_re = 0.5 if direcao != dir_anterior else 0.0
                    penalidade_curva = 0.1 * abs(delta)
                    g_novo = g_atual + passo_arco * mult_custo + penalidade_re + penalidade_curva

                    if nova_chave not in g_score or g_novo < g_score[nova_chave]:
                        g_score[nova_chave] = g_novo
                        veio_de[nova_chave] = chave_atual
                        poses[nova_chave] = (nx, ny, direcao)
                        h = 1.1 * math.hypot(xf - nx, yf - ny)
                        heapq.heappush(open_set, (g_novo + h, g_novo, nx, ny, nth, direcao, nova_chave))

        return None


# =====================================================================
# BLOCO DE TESTE CONECTADO AO COPPELIASIM (Executar sozinho)
# =====================================================================
if __name__ == "__main__":
    print("[TESTE INTEGRADO] Inicializando conexões...")

    # 1. Importa o módulo geográfico que criamos antes
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient

    try:
        from gerenciador_mapa import GerenciadorMapa

        client = RemoteAPIClient()
        sim = client.require('sim')
    except Exception as e:
        print(f"Erro de Conexão: Certifique-se de que o CoppeliaSim está aberto com a cena!\n{e}")
        exit()

    # 2. Escaneia o armazém real de vocês direto do CoppeliaSim
    gerenciador = GerenciadorMapa()
    gerenciador.carregar_e_escanear_cena(sim)

    # Menu interativo no terminal
    print("\n--- CONFIGURAÇÃO DO TESTE DE ROTA REAL ---")
    tipo_robo = input("Escolha o robô para o teste (Pioneer / YouBot / Ackermann): ").strip().lower()

    # 3. Aplica a dilatação específica com base no robô escolhido para o teste
    if tipo_robo == 'pioneer':
        grade_real = gerenciador.aplicar_dilatacao_circular(gerenciador.grade_base_original, raio_robo_metros=0.20)
    elif tipo_robo == 'youbot':
        grade_real = gerenciador.aplicar_dilatacao_circular(gerenciador.grade_base_original, raio_robo_metros=0.5)
    else:
        tipo_robo = 'ackermann'
        grade_real = gerenciador.aplicar_dilatacao_circular(gerenciador.grade_base_original, raio_robo_metros=0.45)

    # 4. Define os pontos de teste em metros reais (ajuste conforme o espaço do seu armazém)
    x_ini, y_ini = 3.0, 6.0
    x_fim, y_fim = 15.0, 10.0

    print(f"\nCalculando rota real para o {tipo_robo.capitalize()}:")
    print(f" -> Partida física: X={x_ini}m, Y={y_ini}m")
    print(f" -> Destino final: X={x_fim}m, Y={y_fim}m")

    # 5. Converte os metros do teste para os índices inteiros da grade real
    idx_ini_x, idx_ini_y = gerenciador.mundo_para_grade(x_ini, y_ini)
    idx_fim_x, idx_fim_y = gerenciador.mundo_para_grade(x_fim, y_fim)

    # 6. Executa a busca do A* na grade do armazém de vocês
    planejador = PlanejadorRotas()
    rota_final = planejador.calcular_rota_a_estrela(
        grade_real,
        (idx_ini_x, idx_ini_y),
        (idx_fim_x, idx_fim_y)
    )

    if rota_final:
        print(f"\n[SUCESSO] Rota calculada! Total de {len(rota_final)} nós gerados.")

        # PLOTAGEM GRÁFICA SOBRE O MAPA DE VOCÊS
        plt.figure(figsize=(12, 7))

        # Desenha o mapa real de vocês ao fundo (0=Livre/Branco, 1=Obstáculo ou Margem/Cinza)
        plt.imshow(grade_real, origin='lower', extent=[0, 20, 0, 12], cmap='binary', alpha=0.5)

        # Extrai os pontos em metros e plota a linha da trajetória
        rota_x = [pt[0] for pt in rota_final]
        rota_y = [pt[1] for pt in rota_final]

        cor_linha = 'magenta' if tipo_robo == 'ackermann' else 'blue'
        plt.plot(rota_x, rota_y, color=cor_linha, linewidth=3, label=f"Trajetória Calculada ({tipo_robo.capitalize()})")

        # Desenha as bolinhas de início e fim
        plt.scatter(x_ini, y_ini, color='green', s=150, zorder=5, label="Ponto de Partida")
        plt.scatter(x_fim, y_fim, color='orange', s=150, zorder=5, label="Alvo de Entrega")

        plt.title(f"Validação de Trajetória do Algoritmo A* no Armazém Real - Perfil: {tipo_robo.capitalize()}",
                  fontsize=12, fontweight="bold")
        plt.xlabel("X (metros no mundo real)")
        plt.ylabel("Y (metros no mundo real)")
        plt.legend(loc="upper left")
        plt.grid(True, linestyle="--", alpha=0.4)
        plt.tight_layout()
        plt.show()
    else:
        print(
            "\n[FALHA] Não foi possível encontrar um caminho válido. Os pontos podem estar dentro de uma parede vermelha.")