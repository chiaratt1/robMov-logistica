# modulo_logistica.py
from math import radians, sqrt

class ModuloLogistica:
    def __init__(self, planejador_rotas, gerenciador_mapa):
        """
        Gerencia as regras de alocação de tarefas e define os pontos
        de estacionamento (bases) espalhados pelo armazém.
        """
        self.planejador = planejador_rotas
        self.mapa_handler = gerenciador_mapa

        # 3 Vagas de estacionamento estratégicas e livres espalhadas pelo mapa de vocês
        # Formato de cada base: (X, Y, Orientação_graus)
        self.ESTACOES_REPOUSO = [
            (2.0, 2.0, 0),     # Estação 1: Canto inferior esquerdo (Zona Oeste)
            (10.0, 10.5, 180), # Estação 2: Superior central (Zona Norte)
            (18.5, 2.0, 180)   # Estação 3: Canto inferior direito (Zona Leste)
        ]
        
        # Limite de carga para triagem da frota heterogênea
        self.LIMITE_MASSA_LEVE = 50.0  # kg

    def calcular_base_mais_proxima(self, pos_atual_robo):
        """
        Calcula geometricamente qual das 3 estações está mais perto do robô
        no momento em que ele finaliza a entrega.
        """
        # Garante a extração pura dos floats independente do formato de lista retornado
        if isinstance(pos_atual_robo, (list, tuple)) and len(pos_atual_robo) > 0:
            if isinstance(pos_atual_robo[0], (list, tuple)):
                cx = float(pos_atual_robo[0][0])
                cy = float(pos_atual_robo[0][1])
            else:
                cx = float(pos_atual_robo[0])
                cy = float(pos_atual_robo[1])
        else:
            cx, cy = 2.0, 2.0
        
        melhor_base = self.ESTACOES_REPOUSO
        menor_distancia = float('inf')
        
        for base in self.ESTACOES_REPOUSO:
            bx, by, _ = base
            dist = sqrt((bx - cx)**2 + (by - cy)**2)
            if dist < menor_distancia:
                menor_distancia = dist
                melhor_base = base
                
        return melhor_base  # Retorna (X, Y, Theta_graus) da estação mais próxima

    def triagem_e_alocacao(self, grade, requisicao, posicoes_atuais, status_robos):
        """
        Analisa a requisição, filtra robôs disponíveis/capazes e calcula 
        o de menor custo acumulado de trajeto.
        """
        massa = requisicao["massa"]
        origem_mundo = requisicao["origem"]
        destino_mundo = requisicao["destino"]

        # 1. Filtro por Capacidade de Carga (Massa)
        robos_elegiveis = []
        if massa > self.LIMITE_MASSA_LEVE:
            print("[Logística] Carga Pesada (>50kg). Escalonamento exclusivo para o Ackermann.")
            robos_elegiveis = ["Ackermann"]
        else:
            robos_elegiveis = ["Pioneer", "YouBot"]

        melhor_robo = None
        menor_custo = float('inf')
        melhor_rota_coleta = None
        melhor_rota_entrega = None

        # Converter pontos de Coleta (A) e Entrega (B) reais para índices inteiros da grade
        idx_origem = self.mapa_handler.mundo_para_grade(origem_mundo[0], origem_mundo[1])
        idx_destino = self.mapa_handler.mundo_para_grade(destino_mundo[0], destino_mundo[1])

        # 2. Varre os robôs elegíveis para calcular os custos de trajeto
        for nome_robo in robos_elegiveis:
            # Se o robô já estiver executando uma tarefa (Luz Vermelha na interface), ignora
            if status_robos.get(nome_robo, False) == True:
                continue
                
            # Extração robusta da pose atual [pos, pos, ori] vinda dos controladores reais
            dados_pose = posicoes_atuais[nome_robo]
            
            # Navega nas sublistas caso o handle retorne estruturas encadeadas do mundo 3D
            if isinstance(dados_pose, (list, tuple)) and len(dados_pose) > 0:
                lista_pos = dados_pose[0]
                if isinstance(lista_pos, (list, tuple)) and len(lista_pos) >= 2:
                    pos_x = float(lista_pos[0])
                    pos_y = float(lista_pos[1])
                else:
                    pos_x = float(dados_pose[0])
                    pos_y = float(dados_pose[1])
            else:
                pos_x, pos_y = 2.0, 2.0
            
            idx_robo = self.mapa_handler.mundo_para_grade(pos_x, pos_y)

            # [CORRIGIDO] Cada robô planeja no SEU mapa dilatado. Antes o Pioneer usava o mapa do
            # youBot (retângulo menor) e podia receber rota por uma fresta onde ele não cabe.
            grade_robo = grade[nome_robo] if isinstance(grade, dict) else grade

            # [NOVO] A ou B colados num obstáculo caem na área dilatada e o A* recusa: usa a célula
            # livre mais próxima (até 0,8 m). Se não houver, esse robô não atende a ordem.
            a_livre = self.mapa_handler.ponto_livre_mais_proximo(grade_robo, *origem_mundo)
            b_livre = self.mapa_handler.ponto_livre_mais_proximo(grade_robo, *destino_mundo)
            if a_livre is None or b_livre is None:
                print(f" -> {nome_robo}: ponto A ou B dentro de obstáculo para o tamanho dele.")
                continue
            idx_origem = self.mapa_handler.mundo_para_grade(*a_livre)
            idx_destino = self.mapa_handler.mundo_para_grade(*b_livre)

            # Rota 1: Posição Atual do Robô -> Ponto A (Coleta)
            grade_saida = self.mapa_handler.liberar_partida(grade_robo, pos_x, pos_y)  # [CORRIGIDO] robô encostado
            rota_coleta = self.planejador.calcular_rota_a_estrela(grade_saida, idx_robo, idx_origem)
            if not rota_coleta:
                continue 

            # Rota 2: Ponto A (Coleta) -> Ponto B (Entrega)
            rota_entrega = self.planejador.calcular_rota_a_estrela(grade_robo, idx_origem, idx_destino)
            if not rota_entrega:
                continue

            # O custo total aproximado leva em conta a ida e as repetições de lote do volume
            dist_coleta = sum(sqrt((rota_coleta[i+1][0] - rota_coleta[i][0])**2 + (rota_coleta[i+1][1] - rota_coleta[i][1])**2) for i in range(len(rota_coleta) - 1))
            dist_entrega = sum(sqrt((rota_entrega[i+1][0] - rota_entrega[i][0])**2 + (rota_entrega[i+1][1] - rota_entrega[i][1])**2) for i in range(len(rota_entrega) - 1))
            custo_total = dist_coleta + (dist_entrega * requisicao["volume"])

            

            print(f" -> Avaliando {nome_robo}: Custo de deslocamento calculado em {custo_total:.2f} m.")

            if custo_total < menor_custo:
                menor_custo = custo_total
                melhor_robo = nome_robo
                melhor_rota_coleta = rota_coleta
                melhor_rota_entrega = rota_entrega

        return melhor_robo, melhor_rota_coleta, melhor_rota_entrega


# =====================================================================
# BLOCO DE TESTE ISOLADO MATEMÁTICO (Roda independente do CoppeliaSim)
# =====================================================================
if __name__ == "__main__":
    import numpy as np
    from planejador_rotas import PlanejadorRotas
    from gerenciador_mapa import GerenciadorMapa

    print("[TESTE ISOLADO LOGÍSTICA] Inicializando validação de múltiplas bases...")
    
    g_mapa = GerenciadorMapa()
    planner = PlanejadorRotas()
    logistica = ModuloLogistica(planner, g_mapa)
    grade_vazia = np.zeros((240, 400), dtype=np.uint8)

    pos_teste_pioneer = [[10.0, 6.0, 0.0], [10.0, 6.0, 0.0], [0, 0, 0]]
    base_proxima = logistica.calcular_base_mais_proxima(pos_teste_pioneer)
    
    print("\n--- Validação de Retorno à Estação Mais Próxima ---")
    print(f"Posição atual do Pioneer: {pos_teste_pioneer[0][:2]}")
    print(f"Estação de retorno selecionada automaticamente: X={base_proxima[0]}, Y={base_proxima[1]}")
