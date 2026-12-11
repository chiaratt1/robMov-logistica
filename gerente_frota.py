# gerente_frota.py
import tkinter as tk
from tkinter import messagebox
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import time
import math  # Adicionado para o cálculo da raiz quadrada e potências

# Importação da arquitetura modular em português desenvolvida pelo grupo
from interface_grafica import InterfaceSupervisor
from gerenciador_mapa import GerenciadorMapa
from planejador_rotas import PlanejadorRotas
from controlador_pioneer import ControladorPioneer
from controlador_youbot import ControladorYouBot
from controlador_ackermann import ControladorAckermann  # [NOVO]
from modulo_logistica import ModuloLogistica
from gerenciador_metricas import GerenciadorMetricas  # Nome do arquivo ajustado


def comprimento_rota(rota):
    """[NOVO] Comprimento da rota em metros (soma dos trechos entre pontos)."""
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(rota, rota[1:]))


class GerenteFrotaPrincipal:
    def __init__(self, root):
        self.root = root
        self.encerrando = False
        self.root.protocol("WM_DELETE_WINDOW", self.ao_fechar_janela)

        print("[Gerente] Conectando ao ecossistema do CoppeliaSim...")
        self.client = RemoteAPIClient()
        self.sim = self.client.require('sim')

        # [CORRIGIDO] Para a simulação ANTES de ler a cena. Se ela estivesse rodando (ex.: sobrou de
        # um teste), o mapa era lido com caixas/robôs fora do lugar e depois o stopSimulation
        # devolvia tudo para a posição inicial -> mapa e poses não batiam.
        if self.sim.getSimulationState() != self.sim.simulation_stopped:
            print("[Gerente] Simulação estava rodando: parando antes de ler a cena...")
            self.sim.stopSimulation()
            while self.sim.getSimulationState() != self.sim.simulation_stopped:
                time.sleep(0.05)

        # 1. Instancia os módulos de suporte geográfico e rotas
        self.geografia = GerenciadorMapa()
        self.planejador = PlanejadorRotas()
        self.logistica = ModuloLogistica(self.planejador, self.geografia)
        self.metricas = GerenciadorMetricas()

        # 2. CORREÇÃO: Primeiro fazemos apenas a leitura física dos obstáculos do armazém (Sem dilatar ainda)
        self.geografia.carregar_e_escanear_cena(self.sim)

        # 3. Instancia as caixas pretas de controle dos robôs físicos
        self.pioneer = ControladorPioneer(self.sim, robot_name='/PioneerP3DX')
        self.youbot = ControladorYouBot(self.sim, robot_name='/youBot')
        self.ackermann = ControladorAckermann(self.sim, robot_name='/Manta')  # [NOVO]

        # =====================================================================
        # CÁLCULO DINÂMICO DO RAIO MÁXIMO DE CADA ROBÔ (COM MARGEM)
        # =====================================================================
        self.raios_robos = {}
        self.dims_robos = {"Pioneer": (0.51, 0.46), "YouBot": (0.68, 0.42), "Ackermann": (0.95, 0.45)}  # [NOVO]
        margem_seguranca = 0.15  # [ALTERADO] Folga de 15 cm para o YouBot/frota não raspar em quinas

        for nome, path in [("Pioneer", '/PioneerP3DX'), ("YouBot", '/youBot'), ("Ackermann", '/Manta')]:  # [ALTERADO]
            try:
                # Obtém o handle do robô no simulador
                handle = self.sim.getObject(path)

                # [CORRIGIDO] Caixa envolvente do MODELO inteiro (corpo + rodas + peças filhas).
                # Antes pegava só a do objeto raiz: no Pioneer isso deixa as rodas de fora, o raio
                # de dilatação fica pequeno e a rota passa perto demais da parede.
                try:
                    min_x = self.sim.getObjectFloatParam(handle, self.sim.objfloatparam_modelbbox_min_x)
                    max_x = self.sim.getObjectFloatParam(handle, self.sim.objfloatparam_modelbbox_max_x)
                    min_y = self.sim.getObjectFloatParam(handle, self.sim.objfloatparam_modelbbox_min_y)
                    max_y = self.sim.getObjectFloatParam(handle, self.sim.objfloatparam_modelbbox_max_y)
                    if max_x - min_x <= 0 or max_y - min_y <= 0:
                        raise ValueError("caixa do modelo vazia")
                except Exception:
                    min_x = self.sim.getObjectFloatParam(handle, self.sim.objfloatparam_objbbox_min_x)
                    max_x = self.sim.getObjectFloatParam(handle, self.sim.objfloatparam_objbbox_max_x)
                    min_y = self.sim.getObjectFloatParam(handle, self.sim.objfloatparam_objbbox_min_y)
                    max_y = self.sim.getObjectFloatParam(handle, self.sim.objfloatparam_objbbox_max_y)

                dim_x = max_x - min_x
                dim_y = max_y - min_y

                # Diagonal completa do retângulo superior esquerdo ao inferior direito: sqrt(dx^2 + dy^2)
                # O raio máximo a partir do centro geométrico é a metade dessa diagonal.
                diagonal_completa = math.sqrt(dim_x ** 2 + dim_y ** 2)
                raio_maximo = (diagonal_completa / 2.0) + margem_seguranca

                self.raios_robos[nome] = raio_maximo
                self.dims_robos[nome] = (dim_x, dim_y)  # [NOVO] usado na manobra de saída do carro
                print(
                    f"[Gerente] Raio Máximo Calculado para {nome}: {raio_maximo:.4f}m (Dimensões: {dim_x:.2f}x{dim_y:.2f}m)")
            except Exception as e:
                # Fallback caso ocorra erro na leitura de parâmetros geométricos específicos do objeto
                if nome == "Pioneer":
                    self.raios_robos[nome] = (math.sqrt(0.51 ** 2 + 0.46 ** 2) / 2.0) + margem_seguranca
                elif nome == "YouBot":
                    self.raios_robos[nome] = (math.sqrt(0.68 ** 2 + 0.42 ** 2) / 2.0) + margem_seguranca + 0.3
                            # Garante raio real completo do YouBot (incluindo as rodas Mecanum + folga para movimento diagonal)
                else:
                    self.raios_robos[nome] = (math.sqrt(0.95 ** 2 + 0.45 ** 2) / 2.0) + margem_seguranca  # [NOVO]
                print(
                    f"[Gerente Aviso] Usando fallback de tamanho para {nome}: {self.raios_robos[nome]:.4f}m. Erro: {e}")
        # =====================================================================

        # =====================================================================
        # GERAÇÃO DOS MAPAS DE PRODUÇÃO INDIVIDUAIS DE VERDADE
        # =====================================================================
        # Criamos um dicionário para guardar a grade de navegação de cada modelo
        self.mapas_producao_frota = {}
        for nome_robo, raio_calculado in self.raios_robos.items():
            if nome_robo == "YouBot":
                _, _, th_yb = self.youbot.obter_pose_atual()
                self.mapas_producao_frota[nome_robo] = self.geografia.aplicar_dilatacao_retangular(
                    self.geografia.grade_base_original,
                    largura_x_metros=0.74,
                    comprimento_y_metros=0.88,
                    theta_rad=th_yb - (math.pi / 2.0)
                )
            else:
                self.mapas_producao_frota[nome_robo] = self.geografia.aplicar_dilatacao_circular(
                    self.geografia.grade_base_original,
                    raio_robo_metros=raio_calculado
                )


        # [NOVO] Mapa "de aperto" do carro: dilatado só pela meia largura (+5 cm). Serve para
        # conferir se ele consegue sair em linha reta (frente ou ré) quando começa colado na parede.
        meia_largura = min(self.dims_robos["Ackermann"]) / 2.0 + 0.05
        self.mapa_aperto_ackermann = self.geografia.aplicar_dilatacao_circular(
            self.geografia.grade_base_original, raio_robo_metros=meia_largura)

        # Mantém essa variável como padrão/fallback para evitar quebras em chamadas antigas
        self.grade_producao = self.mapas_producao_frota["YouBot"]
        # =====================================================================

        # 4. Estrutura de dados de controle interno da frota
        self.status_ocupado = {"Pioneer": False, "YouBot": False, "Ackermann": False}  # [ALTERADO] Todos livres
        self.fila_requisicoes = []

        # Dicionário de controle de rotas dinâmicas para o paralelismo síncrono
        self.controle_missao = {
            "Pioneer": {"estado": "LIVRE", "pontos": [], "no_atual": 0, "dados_ordem": None, "viagem_atual": 1, "total_viagens": 1},
            "YouBot": {"estado": "LIVRE", "pontos": [], "no_atual": 0, "dados_ordem": None, "viagem_atual": 1, "total_viagens": 1},
            "Ackermann": {"estado": "LIVRE", "pontos": [], "no_atual": 0, "dados_ordem": None, "viagem_atual": 1, "total_viagens": 1}
        }

        # 5. Inicializa o Painel Supervisor Gráfico passando o mapa real da cena
        limites = (
            self.geografia.X_MIN,
            self.geografia.X_MAX,
            self.geografia.Y_MIN,
            self.geografia.Y_MAX
        )
        self.interface = InterfaceSupervisor(
            self.root,
            callback_nova_requisicao=self.receber_nova_ordem,
            grade_mapa=self.geografia.grade_base_original,
            limites_mapa=limites
        )

        self.interface.definir_status_robo("Pioneer", ocupado=False)
        self.interface.definir_status_robo("YouBot", ocupado=False)
        self.interface.definir_status_robo("Ackermann", ocupado=False)

        # 6. Prepara o CoppeliaSim em modo síncrono limpo
        if self.sim.getSimulationState() != self.sim.simulation_stopped:
            self.sim.stopSimulation()
            while self.sim.getSimulationState() != self.sim.simulation_stopped:
                pass

        self.sim.setStepping(True)
        self.sim.startSimulation()
        self.pioneer.parar()
        self.youbot.parar()
        self.ackermann.parar()
        for _ in range(20):
            self.client.step()
        # [NOVO] O youBot deve manter SEMPRE o ângulo inicial: o mapa retangular dele foi
        # dilatado com esse ângulo. Primeiro mede para que lado o wz gira o robô nesta cena
        # (gira um pouco e volta), depois trava a referência do PID, uma vez só.
        self.youbot.calibrar_giro(self.client.step)
        self.youbot.resetar_referencia_angular()

        print("[Gerente] Frota em prontidão. Aguardando comandos na interface gráfica...")
        self.loop_processamento_frames()

    def _existe_robo_elegivel_livre(self, massa):
        """Verifica se há pelo menos um robô compatível com a massa disponível no momento."""
        if massa > self.logistica.LIMITE_MASSA_LEVE:
            return not self.status_ocupado["Ackermann"]
        return (not self.status_ocupado["Pioneer"]) or (not self.status_ocupado["YouBot"])

    def _calcular_rota_entre_pontos(self, nome_robo, grade_triagem, pose_ou_ponto_ini, ponto_fim):
        """Calcula a rota entre dois pontos respeitando a cinemática do robô escolhido."""
        # [NOVO] destino colado em obstáculo: usa a célula livre mais próxima (até 0,8 m)
        ponto_fim = self.geografia.ponto_livre_mais_proximo(grade_triagem, ponto_fim[0], ponto_fim[1])
        if ponto_fim is None:
            print(f"[Gerente Alerta] Destino dentro de obstáculo para o {nome_robo}.")
            return None
        grade_cheia = grade_triagem
        # [CORRIGIDO] robô encostado em algo começa "dentro" da área dilatada: libera a saída.
        # Para o carro a área liberada usa o mapa "de aperto" (meia largura), nunca o mapa sem
        # dilatação: senão o Hybrid A* põe o centro do carro colado na parede.
        grade_triagem = self.geografia.liberar_partida(
            grade_triagem, pose_ou_ponto_ini[0], pose_ou_ponto_ini[1],
            grade_aberta=self.mapa_aperto_ackermann if nome_robo == "Ackermann" else None)
        if nome_robo == "Ackermann":
            if len(pose_ou_ponto_ini) == 3:
                pose_ini = pose_ou_ponto_ini
            else:
                ix, iy = pose_ou_ponto_ini
                fx, fy = ponto_fim
                pose_ini = (ix, iy, math.atan2(fy - iy, fx - ix))
            # [CORRIGIDO] Carro colado na parede (ex.: parou num canto). Antes a área em volta dele
            # era liberada SEM dilatação e o Hybrid A* (que só confere o centro do carro) planejava
            # uma baliza ali: a frente/traseira batia na parede e o motor ficava empurrando.
            # Agora ele primeiro sai em linha reta (frente ou ré, o que for mais curto e couber)
            # até sair da área dilatada, e só depois o Hybrid A* planeja, no mapa normal.
            ix0, iy0 = self.geografia.mundo_para_grade(pose_ini[0], pose_ini[1])
            if grade_cheia[iy0, ix0]:
                saida = self._saida_em_linha_reta(pose_ini, grade_cheia)
                if saida:
                    ex, ey, _ = saida[-1]
                    resto = self.planejador.calcular_rota_hybrid_a_estrela(
                        grade_cheia, (ex, ey, pose_ini[2]), ponto_fim)
                    if resto:
                        print(f"[Gerente] Ackermann encostado: sai {math.dist(saida[-1][:2], pose_ini[:2]):.1f} m "
                              f"{'de ré' if saida[-1][2] < 0 else 'de frente'} antes de manobrar.")
                        return saida + resto
            return self.planejador.calcular_rota_hybrid_a_estrela(grade_triagem, pose_ini, ponto_fim)
        else:
            ix, iy = pose_ou_ponto_ini[0], pose_ou_ponto_ini[1]
            idx_ini = self.geografia.mundo_para_grade(ix, iy)
            idx_fim = self.geografia.mundo_para_grade(ponto_fim[0], ponto_fim[1])
            return self.planejador.calcular_rota_a_estrela(grade_triagem, idx_ini, idx_fim)

    def _ponta_vai_bater(self, pose, sentido, folga=0.10):
        """[NOVO] A ponta do carro no sentido em que ele anda está a menos de 'folga' de um
        obstáculo? (usa o mapa dilatado pela meia largura, então já conta a largura do carro)"""
        x, y, th = pose
        meio_comp = max(self.dims_robos["Ackermann"]) / 2.0
        s = 1 if sentido >= 0 else -1
        for dist in (meio_comp * 0.5, meio_comp, meio_comp + folga):
            px = x + s * dist * math.cos(th)
            py = y + s * dist * math.sin(th)
            cx, cy = self.geografia.mundo_para_grade(px, py)
            if self.mapa_aperto_ackermann[cy, cx]:
                return True
        return False

    def _saida_em_linha_reta(self, pose, grade_cheia, passo=0.1, max_dist=2.0):
        """[NOVO] Procura o menor trecho reto (de frente ou de ré, volante reto) que leva o carro
        para fora da área dilatada sem a carroceria encostar em nada. Devolve pontos
        [(x, y, sentido), ...] ou None."""
        x, y, th = pose
        meio_comp = max(self.dims_robos["Ackermann"]) / 2.0
        n = int(max_dist / passo)
        for k in range(1, n + 1):
            for sentido in (-1, 1):  # para a mesma distância, tenta a ré primeiro
                d = k * passo
                ok = True
                # o centro anda d, e a ponta do carro (frente ou traseira) vai meio comprimento além
                j = 0
                while j * 0.05 <= d + meio_comp:
                    px = x + sentido * j * 0.05 * math.cos(th)
                    py = y + sentido * j * 0.05 * math.sin(th)
                    cx, cy = self.geografia.mundo_para_grade(px, py)
                    if self.mapa_aperto_ackermann[cy, cx]:
                        ok = False
                        break
                    j += 1
                if not ok:
                    continue
                fx = x + sentido * d * math.cos(th)
                fy = y + sentido * d * math.sin(th)
                cx, cy = self.geografia.mundo_para_grade(fx, fy)
                if grade_cheia[cy, cx] == 0:
                    return [(x + sentido * i * passo * math.cos(th), y + sentido * i * passo * math.sin(th), sentido)
                            for i in range(1, k + 1)]
        return None

    def _alocar_e_iniciar_ordem(self, dados_requisicao):
        """Tenta planejar a rota e iniciar a execução da ordem imediatamente."""
        posicoes_reais = {
            "Pioneer": self.pioneer.obter_pose_atual(),
            "YouBot": self.youbot.obter_pose_atual(),
            "Ackermann": self.ackermann.obter_pose_atual()
        }

        # [CORRIGIDO] passa os mapas de todos: cada robô é avaliado no próprio mapa dilatado
        robo_escolhido, rota_A, rota_B = self.logistica.triagem_e_alocacao(
            self.mapas_producao_frota, dados_requisicao, posicoes_reais, self.status_ocupado
        )

        if robo_escolhido is None:
            return False
        grade_triagem = self.mapas_producao_frota[robo_escolhido]

        # Recalcula via Hybrid A* caso o Ackermann seja escolhido
        if robo_escolhido == "Ackermann":
            pose_ini = posicoes_reais["Ackermann"]
            ox, oy = dados_requisicao["origem"]
            dx, dy = dados_requisicao["destino"]
            rota_A = self._calcular_rota_entre_pontos("Ackermann", grade_triagem, pose_ini, (ox, oy))
            if rota_A:
                if len(rota_A) >= 2:
                    p_ant_x, p_ant_y = rota_A[-2][:2]
                    p_ult_x, p_ult_y = rota_A[-1][:2]
                    theta_A = math.atan2(p_ult_y - p_ant_y, p_ult_x - p_ant_x)
                else:
                    ix, iy, _ = pose_ini
                    theta_A = math.atan2(oy - iy, ox - ix)
                rota_B = self._calcular_rota_entre_pontos("Ackermann", grade_triagem, (ox, oy, theta_A), (dx, dy))
            if not rota_A or not rota_B:
                print("[Gerente Alerta] Hybrid A* não encontrou trajetória viável para o Ackermann.")
                return False

        rota_total = rota_A + rota_B
        total_viagens = int(dados_requisicao.get("volume", 1))
        metros_rota = comprimento_rota(rota_A) + comprimento_rota(rota_B)

        # [CORRIGIDO] O carro segue uma perna de cada vez: a rota até a entrega só é calculada
        # quando ele chega na coleta, a partir da pose REAL. Antes as duas eram emendadas e, na
        # emenda, a rota B começava com um ângulo diferente do que o carro tinha -> dava voltas.
        if robo_escolhido == "Ackermann":
            pontos_iniciais, proxima_perna = rota_A, dados_requisicao["destino"]
        else:
            pontos_iniciais, proxima_perna = rota_total, None

        dados_requisicao["robo"] = f"{robo_escolhido} (Viagem 1/{total_viagens})" if total_viagens > 1 else robo_escolhido
        if dados_requisicao not in self.fila_requisicoes:
            self.fila_requisicoes.append(dados_requisicao)
        self.interface.atualizar_painel_fila(self.fila_requisicoes)

        self.status_ocupado[robo_escolhido] = True
        self.interface.definir_status_robo(robo_escolhido, ocupado=True)
        self.metricas.iniciar_cronometro(robo_escolhido, distancia_teorica_metros=metros_rota * total_viagens)

        self.controle_missao[robo_escolhido] = {
            "estado": "INDO_COLETA",
            "pontos": pontos_iniciais,
            # [NOVO] onde termina a perna até a coleta (A) dentro de 'pontos'; None = rota de uma perna só
            "idx_coleta": len(rota_A) if proxima_perna is None else None,
            "proxima_perna": proxima_perna,
            "no_atual": 0,
            "dados_ordem": dados_requisicao,
            "viagem_atual": 1,
            "total_viagens": total_viagens,
            "passos_sem_progresso": 0,
            "melhor_dist": float("inf")
        }
        return True

    def receber_nova_ordem(self, dados_requisicao):
        """Callback acionado sempre que o usuário clica em despachar na janela."""
        print(
            f"\n[Gerente] Nova requisição: Origem={dados_requisicao['origem']}, "
            f"Destino={dados_requisicao['destino']}, Massa={dados_requisicao['massa']}kg"
        )

        if not self._existe_robo_elegivel_livre(dados_requisicao["massa"]):
            dados_requisicao["robo"] = "Aguardando robô livre..."
            self.fila_requisicoes.append(dados_requisicao)
            self.interface.atualizar_painel_fila(self.fila_requisicoes)
            print("[Gerente] Robôs ocupados. Ordem adicionada à fila de espera.")
            return

        iniciou = self._alocar_e_iniciar_ordem(dados_requisicao)
        if not iniciou:
            messagebox.showwarning(
                "Rota Não Encontrada",
                "Não foi possível calcular uma trajetória segura entre Origem e Destino.\n"
                "Verifique se os pontos não estão muito próximos de obstáculos."
            )

    def _processar_fila_espera(self):
        """Despacha automaticamente a próxima ordem da fila quando um robô fica livre."""
        for ordem in list(self.fila_requisicoes):
            if "Aguardando" in ordem.get("robo", ""):
                if self._existe_robo_elegivel_livre(ordem["massa"]):
                    iniciou = self._alocar_e_iniciar_ordem(ordem)
                    if not iniciou:
                        self.fila_requisicoes.remove(ordem)
                        self.interface.atualizar_painel_fila(self.fila_requisicoes)

    PASSOS_PRESO = 300  # passos da simulação (~15 s com passo de 50 ms)

    def _pose_de(self, nome_robo):
        if nome_robo == "Pioneer":
            return self.pioneer.obter_pose_atual()
        if nome_robo == "YouBot":
            return self.youbot.obter_pose_atual()
        return self.ackermann.obter_pose_atual()

    def _replanejar_robo_preso(self, nome_robo, missao):
        """[NOVO] Refaz a rota até o fim da perna atual, a partir da pose real do robô."""
        # [CORRIGIDO] Pioneer/youBot levam a rota "até A" + "de A até B" emendadas. Replanejar
        # direto para o último ponto pulava a coleta em A. Agora replaneja só até o fim da
        # perna atual e mantém o resto da rota.
        idx = missao.get("idx_coleta")
        if idx is not None and missao["no_atual"] < idx:
            alvo_final = missao["pontos"][idx - 1][:2]
            resto = missao["pontos"][idx:]
        else:
            alvo_final = missao["pontos"][-1][:2]
            resto = []
        print(f"[Gerente] {nome_robo} sem progresso há 15 s: replanejando a partir de onde está.")
        self.metricas.registrar_colisao_watchdog(nome_robo)
        nova = self._calcular_rota_entre_pontos(
            nome_robo, self.mapas_producao_frota[nome_robo], self._pose_de(nome_robo), alvo_final)
        if nova:
            missao["pontos"] = nova + resto
            missao["idx_coleta"] = len(nova) if resto else None
            missao["no_atual"] = 0
        else:
            # [NOVO] sem rota nova: desliga os motores e espera ~3 s antes de tentar de novo
            # (antes o carro ficava com o motor ligado empurrando a parede)
            print(f"[Gerente] {nome_robo}: não achou rota nova; parado, tentando de novo em 3 s.")
            missao["pausa"] = 60
        missao["passos_sem_progresso"] = 0
        missao["melhor_dist"] = float("inf")

    def loop_processamento_frames(self):
        """Loop síncrono mestre que roda acoplado ao Tkinter."""
        if self.encerrando:
            return

        pose_pioneer = self.pioneer.obter_pose_atual()
        pose_youbot = self.youbot.obter_pose_atual()
        pose_ackermann = self.ackermann.obter_pose_atual()

        self.metricas.atualizar_deslocamento("Pioneer", pose_pioneer[:2])
        self.metricas.atualizar_deslocamento("YouBot", pose_youbot[:2])
        self.metricas.atualizar_deslocamento("Ackermann", pose_ackermann[:2])

        poses = {"Pioneer": pose_pioneer, "YouBot": pose_youbot, "Ackermann": pose_ackermann}

        for nome_robo in ["Pioneer", "YouBot", "Ackermann"]:
            missao = self.controle_missao[nome_robo]

            if missao["estado"] != "LIVRE":
                if missao.get("pausa", 0) > 0:  # [NOVO] esperando para tentar replanejar de novo
                    missao["pausa"] -= 1
                    {"Pioneer": self.pioneer, "YouBot": self.youbot, "Ackermann": self.ackermann}[nome_robo].parar()
                    if missao["pausa"] == 0:
                        self._replanejar_robo_preso(nome_robo, missao)
                    continue
                indice = missao["no_atual"]
                lista_pontos = missao["pontos"]

                if nome_robo == "Ackermann":
                    # [CORRIGIDO] alvo móvel + sentido (frente/ré) planejado pelo Hybrid A*
                    indice = self.ackermann.escolher_alvo(lista_pontos, indice)
                    if indice != missao["no_atual"]:
                        missao["no_atual"] = indice
                        missao["melhor_dist"] = float("inf")
                    alvo_x, alvo_y, sentido = lista_pontos[indice]
                    # último ponto: o Hybrid A* já considera chegada a 0,35 m do destino
                    tol = 0.40 if indice == len(lista_pontos) - 1 else 0.25
                else:
                    alvo_x, alvo_y = lista_pontos[indice][:2]
                pose_robo = poses[nome_robo]

                if nome_robo == "Ackermann":
                    parada = indice == len(lista_pontos) - 1 or lista_pontos[indice + 1][2] != sentido
                    # [NOVO] "Para-choque": se a ponta do carro que vai na frente (frente, ou
                    # traseira de ré) está a ~10 cm de encostar em algo, não avança mais nesse
                    # sentido. Se o próximo trecho é no sentido contrário, pula para ele (a
                    # manobra continua); senão, para e replaneja. Assim o motor nunca fica
                    # empurrando a parede.
                    if self._ponta_vai_bater(pose_robo, sentido):
                        self.ackermann.parar(imediato=True)  # perto da parede: corta na hora
                        j = indice
                        while j < len(lista_pontos) - 1 and lista_pontos[j][2] == sentido:
                            j += 1
                        if lista_pontos[j][2] != sentido:
                            print("[Gerente] Ackermann perto da parede: invertendo o sentido antes da hora.")
                            missao["no_atual"] = j
                            missao["melhor_dist"] = float("inf")
                        else:
                            print("[Gerente] Ackermann perto da parede: parando e replanejando.")
                            self._replanejar_robo_preso(nome_robo, missao)
                        continue
                    chegou_no_no = self.ackermann.calcular_passo_controle(
                        float(alvo_x), float(alvo_y), sentido, tol, ponto_de_parada=parada)
                elif nome_robo == "Pioneer":
                    chegou_no_no = self.pioneer.calcular_passo_controle(float(alvo_x), float(alvo_y))
                else:
                    chegou_no_no = self.youbot.calcular_passo_controle(float(alvo_x), float(alvo_y))

                # [NOVO] Watchdog: se em 15 s o robô não chegou nem 5 cm mais perto do alvo, está
                # preso (ou o carro está dando voltas). Refaz a rota a partir de onde ele está.
                dist_alvo = math.hypot(float(alvo_x) - pose_robo[0], float(alvo_y) - pose_robo[1])
                if dist_alvo < missao["melhor_dist"] - 0.05:
                    missao["melhor_dist"] = dist_alvo
                    missao["passos_sem_progresso"] = 0
                else:
                    missao["passos_sem_progresso"] += 1
                if not chegou_no_no and missao["passos_sem_progresso"] > self.PASSOS_PRESO:
                    self._replanejar_robo_preso(nome_robo, missao)
                    continue

                if chegou_no_no:
                    missao["no_atual"] += 1
                    missao["melhor_dist"] = float("inf")
                    missao["passos_sem_progresso"] = 0

                    # [CORRIGIDO] Terminou a perna até a coleta: calcula a próxima a partir da pose real
                    if missao["no_atual"] >= len(lista_pontos) and missao.get("proxima_perna"):
                        perna = missao["proxima_perna"]
                        missao["proxima_perna"] = None
                        nova = self._calcular_rota_entre_pontos(
                            nome_robo, self.mapas_producao_frota[nome_robo], self._pose_de(nome_robo), perna)
                        if nova:
                            missao["pontos"] = nova
                            missao["idx_coleta"] = None
                            missao["no_atual"] = 0
                            continue
                        print(f"[Gerente Alerta] {nome_robo} não achou rota para {perna}.")

                    if missao["no_atual"] >= len(lista_pontos):
                        ordem = missao["dados_ordem"]

                        # Verifica se ainda há lotes restantes para repetir o ciclo B -> A -> B
                        if missao["viagem_atual"] < missao["total_viagens"]:
                            missao["viagem_atual"] += 1
                            v_atual = missao["viagem_atual"]
                            v_total = missao["total_viagens"]
                            print(f"[Gerente] {nome_robo} iniciando viagem {v_atual}/{v_total} do lote...")

                            grade_robo = self.mapas_producao_frota[nome_robo]
                            if nome_robo == "Ackermann":
                                pose_atual = self.ackermann.obter_pose_atual()
                            elif nome_robo == "Pioneer":
                                pose_atual = self.pioneer.obter_pose_atual()
                            else:
                                pose_atual = self.youbot.obter_pose_atual()

                            rota_volta_A = self._calcular_rota_entre_pontos(nome_robo, grade_robo, pose_atual, ordem["origem"])
                            if rota_volta_A and len(rota_volta_A) >= 2:
                                theta_A = math.atan2(rota_volta_A[-1][1] - rota_volta_A[-2][1], rota_volta_A[-1][0] - rota_volta_A[-2][0])
                            else:
                                theta_A = math.atan2(ordem["origem"][1] - pose_atual[1], ordem["origem"][0] - pose_atual[0])

                            rota_ida_B = self._calcular_rota_entre_pontos(
                                nome_robo, grade_robo, (ordem["origem"][0], ordem["origem"][1], theta_A), ordem["destino"]
                            )

                            if rota_volta_A and rota_ida_B:
                                if nome_robo == "Ackermann":  # [CORRIGIDO] uma perna de cada vez
                                    missao["pontos"] = rota_volta_A
                                    missao["idx_coleta"] = None
                                    missao["proxima_perna"] = ordem["destino"]
                                else:
                                    missao["pontos"] = rota_volta_A + rota_ida_B
                                    missao["idx_coleta"] = len(rota_volta_A)
                                missao["no_atual"] = 0
                                ordem["robo"] = f"{nome_robo} (Viagem {v_atual}/{v_total})"
                                self.interface.atualizar_painel_fila(self.fila_requisicoes)
                                continue

                        # Todas as viagens do lote foram concluídas
                        print(f"[Gerente] Robô {nome_robo} concluiu todas as {missao['total_viagens']} viagens no Ponto B!")
                        self.metricas.finalizar_e_relatar(nome_robo)

                        if ordem in self.fila_requisicoes:
                            self.fila_requisicoes.remove(ordem)
                        self.interface.atualizar_painel_fila(self.fila_requisicoes)

                        self.status_ocupado[nome_robo] = False
                        self.interface.definir_status_robo(nome_robo, ocupado=False)
                        missao["estado"] = "LIVRE"
                        missao["pontos"] = []
                        missao["no_atual"] = 0
                        missao["dados_ordem"] = None
                        missao["viagem_atual"] = 1
                        missao["total_viagens"] = 1

                        self._processar_fila_espera()
            else:
                if nome_robo == "Pioneer":
                    self.pioneer.parar()
                elif nome_robo == "YouBot":
                    self.youbot.parar()
                else:
                    self.ackermann.parar()

        self.sim.step()
        self.root.after(10, self.loop_processamento_frames)

    def ao_fechar_janela(self): # Adicionei isso para quando fechar a interface, ele parar a simulação do CoppeliaSim
        """Para os robôs, encerra a simulação no CoppeliaSim e fecha a interface com segurança."""
        if self.encerrando:
            return
        self.encerrando = True

        print("\n[Gerente] Encerrando sistema e parando simulação no CoppeliaSim...")
        try:
            self.pioneer.parar()
            self.youbot.parar()
            self.ackermann.parar()
            self.sim.step()
            self.sim.stopSimulation()
        except Exception as e:
            print(f"[Gerente Aviso] Erro ao enviar comando de parada ao CoppeliaSim: {e}")
        finally:
            self.root.destroy()


if __name__ == "__main__":
    janela_mestre = tk.Tk()
    gerente = GerenteFrotaPrincipal(janela_mestre)
    janela_mestre.mainloop()
    
