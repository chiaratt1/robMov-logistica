# gerenciador_metricas.py
import tkinter as tk
from tkinter import messagebox
import time
from math import sqrt

class GerenciadorMetricas:
    def __init__(self):
        """
        Inicializa o banco de dados interno de métricas de desempenho
        para a frota de robôs.
        """
        self.dados_correntes = {}

    def iniciar_cronometro(self, nome_robo, distancia_teorica_metros):  # [CORRIGIDO] recebe metros
        """
        Registra o carimbo de tempo inicial e armazena a estimativa
        métrica do A* antes do robô se mover.
        """
        # [CORRIGIDO] Antes: número de pontos x 0,05. Mas a rota já vem simplificada (só as quinas),
        # então isso dava ~0,3 m para qualquer rota. Agora o gerente manda o comprimento em metros.
        
        self.dados_correntes[nome_robo] = {
            "tempo_inicio": time.time(),
            "distancia_teorica": distancia_teorica_metros,
            "distancia_real": 0.0,
            "ultima_posicao": None,
            "colisoes": 0
        }
        
        # DISPARA RELATÓRIO 1: Planejador de Logística Imediato
        self.exibir_relatorio_planejamento(nome_robo, distancia_teorica_metros)

    def atualizar_deslocamento(self, nome_robo, pos_atual_mundo):
        """
        Mede a diferença de posição frame a frame para acumular 
        a distância real percorrida na simulação física.
        """
        if nome_robo not in self.dados_correntes:
            return

        # EXTRAÇÃO BLINDADA: Filtra se veio uma lista de coordenadas ou um float direto
        if isinstance(pos_atual_mundo, (list, tuple)) and len(pos_atual_mundo) >= 2:
            cx = float(pos_atual_mundo[0])
            cy = float(pos_atual_mundo[1])
        else:
            # Se for um float solto, usa o próprio argumento direto
            cx = float(pos_atual_mundo)
            cy = float(pos_atual_mundo)

        status = self.dados_correntes[nome_robo]

        if status["ultima_posicao"] is not None:
            lx, ly = status["ultima_posicao"][0], status["ultima_posicao"][1]
            # Distância Euclidiana incremental entre o frame anterior e o atual
            delta_dist = sqrt((cx - lx)**2 + (cy - ly)**2)
            
            # Filtro de ruído físico: acumula apenas se o robô realmente se deslocou
            if delta_dist > 0.001:
                status["distancia_real"] += delta_dist

        status["ultima_posicao"] = (cx, cy)

    def registrar_colisao_watchdog(self, nome_robo):
        """Contabiliza eventos onde o robô travou ou resvalou em paredes."""
        if nome_robo in self.dados_correntes:
            self.dados_correntes[nome_robo]["colisoes"] += 1

    def finalizar_e_relatar(self, nome_robo):
        """
        Para o cronômetro, calcula os dados consolidados e exibe
        o relatório final de desempenho logístico na tela.
        """
        if nome_robo not in self.dados_correntes:
            return

        status = self.dados_correntes[nome_robo]
        tempo_total = time.time() - status["tempo_inicio"]
        dist_real = status["distancia_real"]
        dist_teorica = status["distancia_teorica"]
        colisoes = status["colisoes"]

        # Limpa os dados do robô para deixá-lo pronto para a próxima tarefa
        del self.dados_correntes[nome_robo]

        # DISPARA RELATÓRIO 2: Auditoria de Desempenho Real
        self.exibir_relatorio_desempenho(nome_robo, tempo_total, dist_teorica, dist_real, colisoes)

    def exibir_relatorio_planejamento(self, nome_robo, dist_teorica):
        """Cria um pop-up gráfico de triagem de ordens."""
        win = tk.Toplevel()
        win.title("Ordem Despachada - Relatório de Planejamento")
        
        # ALTERADO: Define tamanho de 380x180 e força a abertura no canto superior direito (+800+100)
        win.geometry("380x180+800+100")
        win.configure(bg="#eef2f7")
        win.attributes("-topmost", True) 
        
        tk.Label(win, text="📊 TRIAGEM DE LOGÍSTICA ASYNC", bg="#eef2f7", font=("Arial", 11, "bold"), fg="#1e3d59").pack(pady=10)
        
        msg = (
            f"Veículo Escalado: {nome_robo}\n"
            f"Status de Carga: APROVADO\n"
            f"Distância Teórica Calculada: {dist_teorica:.2f} metros\n\n"
            "O robô foi autorizado. Iniciando trajetórias..."
        )
        tk.Label(win, text=msg, bg="#eef2f7", font=("Arial", 10), justify="left").pack(padx=15)
        tk.Button(win, text="Ok, Acompanhar", bg="#1e3d59", fg="white", font=("Arial", 9, "bold"), command=win.destroy).pack(pady=10)

    def exibir_relatorio_desempenho(self, nome_robo, tempo, dist_teorica, dist_real, colisoes):
        """Cria um pop-up gráfico com o balanço final da missão física."""
        win = tk.Toplevel()
        win.title("Missão Concluída - Relatório de Desempenho")
        
        # ALTERADO: Define tamanho de 400x240 e força a abertura no canto inferior direito (+800+350)
        # Isso empurra a janela verde para baixo da azul, eliminando a sobreposição física!
        win.geometry("400x240+800+350")
        win.configure(bg="#e8f5e9")
        win.attributes("-topmost", True)
        
        tk.Label(win, text="✅ AUDITORIA DE EXECUÇÃO FINAL", bg="#e8f5e9", font=("Arial", 11, "bold"), fg="#2e7d32").pack(pady=10)
        
        erro_percurso = abs(dist_real - dist_teorica)
        eficiencia = "Excelente (Trajetória Precisa)" if erro_percurso < 0.5 else "Regular (Houve desvios/ajustes)"

        msg = (
            f"Unidade de Frota: {nome_robo}\n"
            f"Tempo Total de Operação: {tempo:.1f} segundos\n"
            f"Distância Teórica (A*): {dist_teorica:.2f} m\n"
            f"Distância Executada (Real): {dist_real:.2f} m\n"
            f"Alertas de Obstrução Física: {colisoes}\n"
            f"Avaliação de Eficiência: {eficiencia}"
        )
        tk.Label(win, text=msg, bg="#e8f5e9", font=("Arial", 10), justify="left").pack(padx=15)
        tk.Button(win, text="Fechar e Liberar Base", bg="#2e7d32", fg="white", font=("Arial", 9, "bold"), command=win.destroy).pack(pady=12)



# =====================================================================
# BLOCO DE TESTE ISOLADO GRÁFICO (Roda independente do CoppeliaSim)
# =====================================================================
if __name__ == "__main__":
    print("[TESTE ISOLADO METRICAS] Inicializando simulação visual de pop-ups...")
    
    root = tk.Tk()
    root.withdraw() # Oculta a janela principal vazia do Tkinter
    
    metricas = GerenciadorMetricas()
    
    # 1. Simula a saída do primeiro relatório (Planejamento)
    print(" -> Gerando Pop-up de Planejamento...")
    metricas.iniciar_cronometro("YouBot", distancia_teorica_metros=7.5)
    
    # Atualiza a interface para processar a primeira janela
    root.update()
    time.sleep(1.0)
    
    # 2. Simula o robô andando e acumulando distância real
    metricas.atualizar_deslocamento("YouBot", [0.0, 0.0])
    metricas.atualizar_deslocamento("YouBot", [3.5, 4.0]) # Simula teletransporte para gerar delta
    metricas.registrar_colisao_watchdog("YouBot") # Simula um rasco leve na parede
    
    # 3. Simula a chegada e disparo do relatório final (Desempenho)
    print(" -> Gerando Pop-up de Desempenho...")
    metricas.finalizar_e_relatar("YouBot")
    
    root.mainloop()
