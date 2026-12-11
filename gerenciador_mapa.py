# gerenciador_mapa.py
import numpy as np
import matplotlib
matplotlib.use('TkAgg') # Garante a abertura correta da janela gráfica
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap, BoundaryNorm
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

class GerenciadorMapa:
    def __init__(self):
        """
        Inicializa as configurações geográficas fixas do armazém
        conforme o mapa validado pelo grupo.
        """
        self.X_MIN, self.X_MAX = 0.0, 20.0
        self.Y_MIN, self.Y_MAX = 0.0, 12.0
        self.RESOLUCAO = 0.05  # Células de 5x5 cm

        # Inicializa a grade principal vazia
        self.largura_grade = int(np.ceil((self.X_MAX - self.X_MIN) / self.RESOLUCAO))
        self.altura_grade = int(np.ceil((self.Y_MAX - self.Y_MIN) / self.RESOLUCAO))
        self.grade_base_original = np.zeros((self.altura_grade, self.largura_grade), dtype=np.uint8)
        self.grade_dilatada_frota = None

    def mundo_para_grade(self, x, y):
        """Converte coordenadas do mundo real (metros) para índices da grade (inteiros)."""
        ix = int((x - self.X_MIN) / self.RESOLUCAO)
        iy = int((y - self.Y_MIN) / self.RESOLUCAO)
        # Garante que os índices fiquem dentro dos limites da matriz
        ix = max(0, min(self.largura_grade - 1, ix))
        iy = max(0, min(self.altura_grade - 1, iy))
        return ix, iy

    def _ponto_no_poligono(self, x, y, vertices):
        """Verifica geometricamente se um ponto (x,y) está dentro de um polígono."""
        inside = False
        n = len(vertices)
        for i in range(n):
            x1, y1 = vertices[i]
            x2, y2 = vertices[(i + 1) % n]
            if (y1 > y) != (y2 > y):
                x_intersect = (x2 - x1) * (y - y1) / ((y2 - y1) + 1e-12) + x1
                if x < x_intersect:
                    inside = not inside
        return inside

    def _preencher_caixa(self, grid, cx, cy, sx, sy, theta):
        """Desenha um obstáculo retangular rotacionado na matriz."""
        local_vertices = np.array([[-sx/2, -sy/2], [sx/2, -sy/2], [sx/2, sy/2], [-sx/2, sy/2]])
        c, s = np.cos(theta), np.sin(theta)
        R = np.array([[c, -s], [s, c]])
        
        world_vertices = [R @ v + np.array([cx, cy]) for v in local_vertices]
        xs = [v[0] for v in world_vertices]
        ys = [v[1] for v in world_vertices]
        
        ix0, iy0 = self.mundo_para_grade(min(xs), min(ys))
        ix1, iy1 = self.mundo_para_grade(max(xs), max(ys))
        
        for iy in range(iy0, iy1 + 1):
            for ix in range(ix0, ix1 + 1):
                x = self.X_MIN + (ix + 0.5) * self.RESOLUCAO
                y = self.Y_MIN + (iy + 0.5) * self.RESOLUCAO
                if self._ponto_no_poligono(x, y, world_vertices):
                    grid[iy, ix] = 1

    @staticmethod
    def _contorno(pontos):
        """[NOVO] Contorno convexo (cadeia monótona) dos pontos vistos de cima."""
        p = sorted(set(pontos))
        if len(p) <= 2:
            return p
        def cruz(o, a, b):
            return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
        baixo, cima = [], []
        for q in p:
            while len(baixo) >= 2 and cruz(baixo[-2], baixo[-1], q) <= 0:
                baixo.pop()
            baixo.append(q)
        for q in reversed(p):
            while len(cima) >= 2 and cruz(cima[-2], cima[-1], q) <= 0:
                cima.pop()
            cima.append(q)
        return baixo[:-1] + cima[:-1]

    def _preencher_poligono(self, grid, vertices):
        """[NOVO] Marca as células cujo centro cai dentro do polígono (vértices em metros)."""
        if len(vertices) < 3:
            return
        xs = [v[0] for v in vertices]
        ys = [v[1] for v in vertices]
        ix0, iy0 = self.mundo_para_grade(min(xs), min(ys))
        ix1, iy1 = self.mundo_para_grade(max(xs), max(ys))
        for iy in range(iy0, iy1 + 1):
            for ix in range(ix0, ix1 + 1):
                x = self.X_MIN + (ix + 0.5) * self.RESOLUCAO
                y = self.Y_MIN + (iy + 0.5) * self.RESOLUCAO
                if self._ponto_no_poligono(x, y, vertices):
                    grid[iy, ix] = 1

    def _dilatar(self, grade_entrada, se):
        """[NOVO] Dilatação rápida: para cada célula do elemento estruturante, desloca a grade
        inteira e faz OU. Mesmo resultado do laço célula a célula, só que em numpy
        (antes levava vários segundos por robô na inicialização)."""
        h, w = grade_entrada.shape
        r = se.shape[0] // 2
        ocupado = grade_entrada > 0
        saida = np.zeros((h, w), dtype=bool)
        for sy, sx in np.argwhere(se > 0):
            dy, dx = sy - r, sx - r
            ys_o, ys_d = (slice(0, h - dy), slice(dy, h)) if dy >= 0 else (slice(-dy, h), slice(0, h + dy))
            xs_o, xs_d = (slice(0, w - dx), slice(dx, w)) if dx >= 0 else (slice(-dx, w), slice(0, w + dx))
            saida[ys_d, xs_d] |= ocupado[ys_o, xs_o]
        return saida.astype(np.uint8)

    def ponto_livre_mais_proximo(self, grade, x, y, raio_max_metros=0.8):
        """[NOVO] Se (x, y) cai na área dilatada (ex.: usuário clicou colado numa estante),
        devolve o centro da célula livre mais próxima, até raio_max. Senão devolve None."""
        ix, iy = self.mundo_para_grade(x, y)
        if grade[iy, ix] == 0:
            return (x, y)
        n = int(np.ceil(raio_max_metros / self.RESOLUCAO))
        melhor, melhor_d2 = None, None
        for dy in range(-n, n + 1):
            for dx in range(-n, n + 1):
                d2 = dx * dx + dy * dy
                yy, xx = iy + dy, ix + dx
                if d2 <= n * n and 0 <= yy < grade.shape[0] and 0 <= xx < grade.shape[1] \
                        and grade[yy, xx] == 0 and (melhor_d2 is None or d2 < melhor_d2):
                    melhor, melhor_d2 = (xx, yy), d2
        if melhor is None:
            return None
        return (self.X_MIN + (melhor[0] + 0.5) * self.RESOLUCAO,
                self.Y_MIN + (melhor[1] + 0.5) * self.RESOLUCAO)

    def _preencher_cilindro(self, grid, cx, cy, raio):
        """Desenha um obstáculo cilíndrico (circular) na matriz."""
        ix_c, iy_c = self.mundo_para_grade(cx, cy)
        r_celulas = int(np.ceil(raio / self.RESOLUCAO))
        
        for iy in range(iy_c - r_celulas, iy_c + r_celulas + 1):
            for ix in range(ix_c - r_celulas, ix_c + r_celulas + 1):
                if 0 <= iy < grid.shape[0] and 0 <= ix < grid.shape[1]:
                    x = self.X_MIN + (ix + 0.5) * self.RESOLUCAO
                    y = self.Y_MIN + (iy + 0.5) * self.RESOLUCAO
                    if (x - cx)**2 + (y - cy)**2 <= raio**2:
                        grid[iy, ix] = 1

    def carregar_e_escanear_cena(self, sim):
        """Varre a cena do CoppeliaSim e monta o mapa original sem dilatação."""
        print("[Mapeamento] Escaneando os obstáculos da cena...")
        self.grade_base_original.fill(0)
        obstaculos = []
        
        index = 0
        while True:
            h = sim.getObjects(index, sim.sceneobject_shape)
            if h == -1:
                break
            
            try:
                raw_name = sim.getObjectAlias(h, 1)
            except Exception:
                raw_name = sim.getObjectAlias(h)
                
            # [CORRIGIDO] o alias pode vir como caminho ("/Estante/obs_caixa[1]"): usa só o último nome
            name = raw_name.split('/')[-1]
            
            # Filtra apenas os objetos nomeados como obstáculos estáticos
            if name.startswith('obs_'):
                pos = sim.getObjectPosition(h, -1)
                
                # Coleta o tamanho tridimensional do objeto
                min_x = sim.getObjectFloatParam(h, sim.objfloatparam_objbbox_min_x)
                max_x = sim.getObjectFloatParam(h, sim.objfloatparam_objbbox_max_x)
                min_y = sim.getObjectFloatParam(h, sim.objfloatparam_objbbox_min_y)
                max_y = sim.getObjectFloatParam(h, sim.objfloatparam_objbbox_max_y)
                min_z = sim.getObjectFloatParam(h, sim.objfloatparam_objbbox_min_z)
                max_z = sim.getObjectFloatParam(h, sim.objfloatparam_objbbox_max_z)
                sx, sy = max_x - min_x, max_y - min_y
                
                if 'cyl' in name.lower() or 'cylinder' in name.lower():
                    raio = 0.5 * max(sx, sy)
                    self._preencher_cilindro(self.grade_base_original, pos[0], pos[1], raio)
                else:
                    # [CORRIGIDO] Antes usava só o ângulo gama (Euler) e o tamanho x/y local.
                    # Se a caixa estiver girada em outro eixo (ex.: parede importada "deitada"),
                    # isso desenhava a pegada errada. Agora os 8 cantos da caixa vão para o
                    # mundo pela matriz do objeto e a pegada é o contorno deles visto de cima.
                    m = sim.getObjectMatrix(h, -1)
                    cantos = []
                    for lx in (min_x, max_x):
                        for ly in (min_y, max_y):
                            for lz in (min_z, max_z):
                                cantos.append((m[0] * lx + m[1] * ly + m[2] * lz + m[3],
                                               m[4] * lx + m[5] * ly + m[6] * lz + m[7]))
                    self._preencher_poligono(self.grade_base_original, self._contorno(cantos))
                obstaculos.append(name)
            index += 1
        ocupadas = int(self.grade_base_original.sum())
        print(f"[Mapeamento] Varredura concluída: {len(obstaculos)} obstáculos obs_*, {ocupadas} células ocupadas.")
        if not obstaculos:
            print("[Mapeamento] ATENÇÃO: nenhum objeto com nome começando em 'obs_' foi achado na cena!")

    def aplicar_dilatacao_circular(self, grade_entrada, raio_robo_metros):
        """Aplica a dilatação circular matemática com base no raio de segurança fornecido."""
        h, w = grade_entrada.shape
        r_celulas = int(np.ceil(raio_robo_metros / self.RESOLUCAO))
        tamanho_se = 2 * r_celulas + 1
        
        # Cria o elemento estruturante circular
        se = np.zeros((tamanho_se, tamanho_se), dtype=np.uint8)
        for iy in range(tamanho_se):
            for ix in range(tamanho_se):
                dx = (ix - r_celulas) * self.RESOLUCAO
                dy = (iy - r_celulas) * self.RESOLUCAO
                if dx*dx + dy*dy <= raio_robo_metros * raio_robo_metros:
                    se[iy, ix] = 1
                    
        return self._dilatar(grade_entrada, se)  # [ALTERADO] versão rápida, mesmo resultado

    def liberar_partida(self, grade, x, y, raio_metros=0.8, grade_aberta=None):  # [NOVO]
        """
        Se o robô está encostado em algo, o centro dele cai dentro da área dilatada e o A* /
        Hybrid A* recusam começar ("Origem bloqueada"). Aqui, só num círculo em volta do robô,
        a grade volta a ser a original (sem dilatar), para ele conseguir sair do aperto.
        Devolve uma cópia; a grade original não é alterada.
        """
        ix, iy = self.mundo_para_grade(x, y)
        if grade[iy, ix] == 0:
            return grade  # já está livre: nada a fazer
        g = grade.copy()
        n = int(np.ceil(raio_metros / self.RESOLUCAO))
        for dy in range(-n, n + 1):
            for dx in range(-n, n + 1):
                yy, xx = iy + dy, ix + dx
                if dx * dx + dy * dy <= n * n and 0 <= yy < g.shape[0] and 0 <= xx < g.shape[1]:
                    g[yy, xx] = (self.grade_base_original if grade_aberta is None else grade_aberta)[yy, xx]
        return g

    def aplicar_dilatacao_retangular(self, grade_entrada, largura_x_metros, comprimento_y_metros, theta_rad=0.0):
        """
        Aplica dilatação morfológica usando a pegada retangular real do robô
        rotacionada no seu ângulo fixo de operação (ideal para o YouBot).
        """
        h, w = grade_entrada.shape
        raio_max = 0.5 * np.hypot(largura_x_metros, comprimento_y_metros)
        r_celulas = int(np.ceil(raio_max / self.RESOLUCAO))
        tamanho_se = 2 * r_celulas + 1

        # Matriz de rotação inversa para testar se cada célula cai dentro do retângulo do robô
        c, s = np.cos(-theta_rad), np.sin(-theta_rad)
        meia_larg = largura_x_metros / 2.0
        meio_comp = comprimento_y_metros / 2.0

        se = np.zeros((tamanho_se, tamanho_se), dtype=np.uint8)
        for iy in range(tamanho_se):
            for ix in range(tamanho_se):
                dx = (ix - r_celulas) * self.RESOLUCAO
                dy = (iy - r_celulas) * self.RESOLUCAO
                rx = c * dx - s * dy
                ry = s * dx + c * dy
                if abs(rx) <= meia_larg and abs(ry) <= meio_comp:
                    se[iy, ix] = 1

        return self._dilatar(grade_entrada, se)  # [ALTERADO] versão rápida, mesmo resultado


    def inicializar_mapa_producao(self, sim):
        """Função chamada pelo gerente de frota na versão integrada final."""
        self.carregar_e_escanear_cena(sim)
        # Define a dilatação circular unificada baseada na diagonal do YouBot (~33cm)
        self.grade_dilatada_frota = self.aplicar_dilatacao_circular(self.grade_base_original, raio_robo_metros=0.33)
        return self.grade_dilatada_frota


# =====================================================================
# BLOCO DE TESTE ISOLADO (Executa apenas se rodar este arquivo sozinho)
# =====================================================================
if __name__ == "__main__":
    print("[TESTE ISOLADO] Conectando ao CoppeliaSim para validar os 3 mapas...")
    try:
        client = RemoteAPIClient()
        sim = client.require('sim')
    except Exception as e:
        print(f"Erro de Conexão: Certifique-se de que o CoppeliaSim está aberto com a cena!\n{e}")
        exit()

    # Instancia a nossa classe geográfica
    gerenciador = GerenciadorMapa()
    
    # Executa a leitura da cena real de vocês
    gerenciador.carregar_e_escanear_cena(sim)
    
    # Calcula as 3 dilatações independentes exclusivas para o teste visual
    print("[TESTE ISOLADO] Calculando as 3 dilatações específicas...")
    mapa_pioneer = gerenciador.aplicar_dilatacao_circular(gerenciador.grade_base_original, raio_robo_metros=0.20)
    mapa_youbot = gerenciador.aplicar_dilatacao_circular(gerenciador.grade_base_original, raio_robo_metros=0.33)
    mapa_ackermann = gerenciador.aplicar_dilatacao_circular(gerenciador.grade_base_original, raio_robo_metros=0.45)

    # Configuração gráfica de exibição em paralelo (1 linha, 3 colunas)
    fig, eixos = plt.subplots(1, 3, figsize=(18, 5))
    
    # NOVO MAPA DE CORES: 0 = Branco, 1 = Vermelho, 2 = Preto
    cmap = ListedColormap(['white', 'red', 'black'])
    norm = BoundaryNorm([-0.5, 0.5, 1.5, 2.5], cmap.N)
    
    dados_mapas = [
        {"grade": mapa_pioneer, "titulo": "1. Mapa Pioneer (Raio: 0.20m)"},
        {"grade": mapa_youbot, "titulo": "2. Mapa YouBot (Raio: 0.33m)"},
        {"grade": mapa_ackermann, "titulo": "3. Mapa Ackermann (Raio: 0.45m)"}
    ]
    
    for ax, dados in zip(eixos, dados_mapas):
        # Cria uma grade visual específica para exibição de 3 cores
        grade_visual = np.zeros_like(gerenciador.grade_base_original)
        
        # 1. Onde tiver dilatação, pintamos com o valor 1 (Vermelho)
        grade_visual[dados["grade"] == 1] = 1 
        
        # 2. Onde for o obstáculo original físico, sobrepomos com o valor 2 (Preto)
        grade_visual[gerenciador.grade_base_original == 1] = 2 
        
        # Plota os mapas lado a lado mantendo a proporção real
        ax.imshow(grade_visual, origin='lower', extent=[0, 20, 0, 12], cmap=cmap, norm=norm, interpolation='nearest')
        ax.set_title(dados["titulo"], fontweight="bold")
        ax.set_xlabel("X (metros)")
        ax.set_ylabel("Y (metros)")
        ax.grid(False)

    plt.suptitle("Validação de Espaço de Configuração (C-Space) - Frota Heterogênea", fontsize=14, fontweight="bold", y=0.98)
    plt.tight_layout()
    print("[TESTE ISOLADO] Exibindo janela de mapas corrigida na tela. Feche a janela para encerrar.")
    plt.show()
