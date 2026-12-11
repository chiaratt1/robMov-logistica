# interface_grafica.py
import tkinter as tk
from tkinter import messagebox
import numpy as np
import matplotlib
matplotlib.use('TkAgg')
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg


class InterfaceSupervisor:
    MAX_REQUISICOES = 6

    def __init__(self, root, callback_nova_requisicao, grade_mapa=None, limites_mapa=(0.0, 20.0, 0.0, 12.0)):
        """
        Inicializa a interface gráfica do supervisor logístico.
        callback_nova_requisicao: função no gerente_frota que receberá os dados.
        grade_mapa: matriz NumPy (grade_base_original) do GerenciadorMapa para exibição interativa.
        limites_mapa: tupla (X_MIN, X_MAX, Y_MIN, Y_MAX) em metros.
        """
        self.root = root
        self.root.title("Supervisor de Frota Logística Flexível")
        self.root.geometry("620x790")
        self.root.configure(bg="#f0f2f5")

        self.callback_nova_requisicao = callback_nova_requisicao
        self.grade_mapa = grade_mapa
        self.limites_mapa = limites_mapa  # (x_min, x_max, y_min, y_max)
        self.requisicoes_na_fila = []

        # Referências da janela secundária do mapa
        self.janela_mapa = None
        self.ponto_a_temp = None
        self.ponto_b_temp = None

        # =====================================================================
        # 1. PAINEL SUPERIOR: Status dos Robôs (Luzes Indicadoras)
        # =====================================================================
        self.frame_status = tk.LabelFrame(
            root, text=" Status da Frota de Robôs ", bg="#f0f2f5",
            fg="#1e293b", font=("Segoe UI", 10, "bold")
        )
        self.frame_status.pack(fill="x", padx=15, pady=(12, 8))

        self.status_robos = {}
        for idx, nome in enumerate(["Pioneer", "YouBot", "Ackermann"]):
            self.frame_status.columnconfigure(idx, weight=1)
            self._criar_indicador_robo(self.frame_status, nome, idx)

        # =====================================================================
        # 2. PAINEL CENTRAL: Formulário de Entrada de Dados
        # =====================================================================
        self.frame_form = tk.LabelFrame(
            root, text=" Solicitação de Transporte (Entrada de Dados) ", bg="#f0f2f5",
            fg="#1e293b", font=("Segoe UI", 10, "bold")
        )
        self.frame_form.pack(fill="x", padx=15, pady=8)

        # Botão de abertura do Mapa Interativo
        self.btn_abrir_mapa = tk.Button(
            self.frame_form,
            text="🗺️  Selecionar Pontos no Mapa 2D",
            bg="#2563eb",
            fg="white",
            activebackground="#1d4ed8",
            activeforeground="white",
            font=("Segoe UI", 10, "bold"),
            cursor="hand2",
            pady=6,
            command=self._abrir_janela_mapa
        )
        self.btn_abrir_mapa.grid(row=0, column=0, columnspan=6, sticky="ew", padx=15, pady=(10, 12))

        # Coordenadas do Ponto A (Origem / Coleta)
        tk.Label(
            self.frame_form, text="Ponto A (Origem):", bg="#f0f2f5",
            fg="#15803d", font=("Segoe UI", 9, "bold")
        ).grid(row=1, column=0, sticky="w", padx=(15, 5), pady=5)

        tk.Label(self.frame_form, text="X (m):", bg="#f0f2f5", font=("Segoe UI", 9)).grid(row=1, column=1, padx=2)
        self.ent_origem_x = tk.Entry(self.frame_form, width=8, font=("Segoe UI", 9), justify="center")
        self.ent_origem_x.grid(row=1, column=2, padx=(2, 10))

        tk.Label(self.frame_form, text="Y (m):", bg="#f0f2f5", font=("Segoe UI", 9)).grid(row=1, column=3, padx=2)
        self.ent_origem_y = tk.Entry(self.frame_form, width=8, font=("Segoe UI", 9), justify="center")
        self.ent_origem_y.grid(row=1, column=4, padx=2)

        # Coordenadas do Ponto B (Destino / Entrega)
        tk.Label(
            self.frame_form, text="Ponto B (Destino):", bg="#f0f2f5",
            fg="#c2410c", font=("Segoe UI", 9, "bold")
        ).grid(row=2, column=0, sticky="w", padx=(15, 5), pady=5)

        tk.Label(self.frame_form, text="X (m):", bg="#f0f2f5", font=("Segoe UI", 9)).grid(row=2, column=1, padx=2)
        self.ent_destino_x = tk.Entry(self.frame_form, width=8, font=("Segoe UI", 9), justify="center")
        self.ent_destino_x.grid(row=2, column=2, padx=(2, 10))

        tk.Label(self.frame_form, text="Y (m):", bg="#f0f2f5", font=("Segoe UI", 9)).grid(row=2, column=3, padx=2)
        self.ent_destino_y = tk.Entry(self.frame_form, width=8, font=("Segoe UI", 9), justify="center")
        self.ent_destino_y.grid(row=2, column=4, padx=2)

        # Separador sutil
        tk.Frame(self.frame_form, height=1, bg="#cbd5e1").grid(
            row=3, column=0, columnspan=6, sticky="ew", padx=15, pady=8
        )

        # Massa e Volume
        tk.Label(
            self.frame_form, text="Massa da Carga:", bg="#f0f2f5",
            fg="#1e293b", font=("Segoe UI", 9, "bold")
        ).grid(row=4, column=0, sticky="w", padx=(15, 5), pady=5)
        self.ent_massa = tk.Entry(self.frame_form, width=10, font=("Segoe UI", 9), justify="center")
        self.ent_massa.grid(row=4, column=1, columnspan=2, sticky="w", padx=2)
        tk.Label(self.frame_form, text="kg  (>50 kg: Ackermann)", fg="#64748b", bg="#f0f2f5", font=("Segoe UI", 8)).grid(
            row=4, column=3, columnspan=3, sticky="w"
        )

        tk.Label(self.frame_form, text="Volume do Lote:", bg="#f0f2f5",
            fg="#1e293b", font=("Segoe UI", 9, "bold")
        ).grid(row=5, column=0, sticky="w", padx=(15, 5), pady=5)
        tk.Label(self.frame_form, text="viagens (repetições da rota)", fg="#64748b", bg="#f0f2f5", font=("Segoe UI", 8)).grid(
            row=5, column=3, columnspan=3, sticky="w"
        )

        self.ent_volume = tk.Entry(self.frame_form, width=10, font=("Segoe UI", 9), justify="center")
        self.ent_volume.grid(row=5, column=1, columnspan=2, sticky="w", padx=2)

        # Botão Enviar Ordem
        self.btn_enviar = tk.Button(
            self.frame_form,
            text="Despachar Requisição",
            bg="#16a34a",
            fg="white",
            activebackground="#15803d",
            activeforeground="white",
            font=("Segoe UI", 10, "bold"),
            cursor="hand2",
            padx=20,
            pady=6,
            command=self._processar_clique_enviar
        )
        self.btn_enviar.grid(row=6, column=0, columnspan=6, pady=(12, 14))

        # =====================================================================
        # 3. PAINEL INFERIOR: Lista/Fila de Requisições Atuais (Máx. 6)
        # =====================================================================
        self.frame_lista = tk.LabelFrame(
            root, text=f" Lista de Requisições Pendentes (Máx. {self.MAX_REQUISICOES}) ",
            bg="#f0f2f5", fg="#1e293b", font=("Segoe UI", 10, "bold")
        )
        self.frame_lista.pack(fill="both", expand=True, padx=15, pady=(8, 12))

        self.labels_fila = []
        for i in range(self.MAX_REQUISICOES):
            lbl = tk.Label(
                self.frame_lista,
                text=f"Trajeto {i+1} - Vazio",
                bg="white",
                fg="#64748b",
                anchor="w",
                font=("Consolas", 9),
                bd=1,
                relief="solid",
                padx=10,
                pady=4
            )
            lbl.pack(fill="x", padx=10, pady=3)
            self.labels_fila.append(lbl)

    # =========================================================================
    # JANELA DO MAPA 2D INTERATIVO
    # =========================================================================
    def _ler_pontos_atuais_dos_campos(self):
        """Lê coordenadas já preenchidas nos campos A e B (se válidas) para exibir no mapa."""
        x_min, x_max, y_min, y_max = self.limites_mapa

        def ler_par(ent_x, ent_y):
            try:
                x, y = float(ent_x.get()), float(ent_y.get())
                if x_min <= x <= x_max and y_min <= y <= y_max:
                    return (round(x, 2), round(y, 2))
            except ValueError:
                pass
            return None

        return ler_par(self.ent_origem_x, self.ent_origem_y), ler_par(self.ent_destino_x, self.ent_destino_y)


    def _abrir_janela_mapa(self):
        """Abre uma janela dedicada com o mapa 2D do armazém para seleção visual de A e B."""
        if self.janela_mapa is not None and tk.Toplevel.winfo_exists(self.janela_mapa):
            self.janela_mapa.lift()
            return

        self.ponto_a_temp, self.ponto_b_temp = self._ler_pontos_atuais_dos_campos()

        self.janela_mapa = tk.Toplevel(self.root)
        self.janela_mapa.title("Mapa 2D do Armazém - Selecione Origem (A) e Destino (B)")
        self.janela_mapa.geometry("860x620")
        self.janela_mapa.configure(bg="#f0f2f5")
        self.janela_mapa.transient(self.root)

        # Instrução superior
        tk.Label(
            self.janela_mapa,
            text="Clique em qualquer área livre do mapa para definir o Ponto A (Coleta) ou Ponto B (Entrega).",
            bg="#e2e8f0", fg="#1e293b", font=("Segoe UI", 9, "bold"), pady=8
        ).pack(fill="x")

        # Área do Gráfico Matplotlib
        frame_canvas = tk.Frame(self.janela_mapa, bg="white", bd=1, relief="sunken")
        frame_canvas.pack(fill="both", expand=True, padx=12, pady=8)

        fig = Figure(figsize=(8.2, 4.8), dpi=100)
        self.ax_mapa = fig.add_subplot(111)
        fig.subplots_adjust(left=0.07, right=0.97, top=0.92, bottom=0.11)

        self.canvas_mapa = FigureCanvasTkAgg(fig, master=frame_canvas)
        self.canvas_mapa.get_tk_widget().pack(fill="both", expand=True)

        # Conecta o evento de clique do mouse no mapa
        self.canvas_mapa.mpl_connect("button_press_event", self._ao_clicar_no_mapa)

        # Barra inferior de status das coordenadas selecionadas + botões
        frame_rodape = tk.Frame(self.janela_mapa, bg="#f0f2f5")
        frame_rodape.pack(fill="x", padx=12, pady=(4, 12))

        self.lbl_coord_a_mapa = tk.Label(
            frame_rodape, text="", bg="#f0f2f5", fg="#15803d", font=("Segoe UI", 10, "bold")
        )
        self.lbl_coord_a_mapa.pack(side="left", padx=(5, 20))

        self.lbl_coord_b_mapa = tk.Label(
            frame_rodape, text="", bg="#f0f2f5", fg="#c2410c", font=("Segoe UI", 10, "bold")
        )
        self.lbl_coord_b_mapa.pack(side="left", padx=5)

        btn_confirmar = tk.Button(
            frame_rodape,
            text="Confirmar Pontos",
            bg="#16a34a",
            fg="white",
            font=("Segoe UI", 10, "bold"),
            padx=14,
            pady=4,
            cursor="hand2",
            command=self._confirmar_pontos_do_mapa
        )
        btn_confirmar.pack(side="right", padx=5)

        btn_limpar = tk.Button(
            frame_rodape,
            text="Limpar Marcadores",
            bg="#64748b",
            fg="white",
            font=("Segoe UI", 9),
            padx=10,
            pady=4,
            cursor="hand2",
            command=self._limpar_marcadores_mapa
        )
        btn_limpar.pack(side="right", padx=5)

        self._redesenhando_mapa()

    def _redesenhando_mapa(self):
        """Renderiza a grade de obstáculos do CoppeliaSim e os marcadores A e B atuais."""
        x_min, x_max, y_min, y_max = self.limites_mapa
        self.ax_mapa.clear()

        if self.grade_mapa is not None:
            self.ax_mapa.imshow(
                self.grade_mapa,
                origin="lower",
                extent=[x_min, x_max, y_min, y_max],
                cmap="Greys",
                vmin=0,
                vmax=1,
                alpha=0.85,
                aspect="equal"
            )
        else:
            self.ax_mapa.set_facecolor("#ffffff")
            self.ax_mapa.text(
                (x_min + x_max) / 2, (y_min + y_max) / 2,
                "Mapa em modo de teste isolado\n(Sem conexão ativa com o CoppeliaSim)",
                ha="center", va="center", color="#94a3b8", fontsize=11
            )

        # Plota Ponto A se definido
        if self.ponto_a_temp is not None:
            ax_x, ax_y = self.ponto_a_temp
            self.ax_mapa.scatter(ax_x, ax_y, color="#16a34a", s=160, zorder=5, edgecolors="black", linewidth=1.5)
            self.ax_mapa.annotate(
                f"A ({ax_x:.2f}, {ax_y:.2f})",
                (ax_x, ax_y),
                textcoords="offset points",
                xytext=(8, 8),
                fontweight="bold",
                color="#14532d",
                bbox=dict(boxstyle="round,pad=0.25", fc="#dcfce7", ec="#16a34a", lw=1)
            )
            self.lbl_coord_a_mapa.config(text=f"Ponto A (Origem): X = {ax_x:.2f} m, Y = {ax_y:.2f} m")
        else:
            self.lbl_coord_a_mapa.config(text="Ponto A (Origem): Não definido")

        # Plota Ponto B se definido
        if self.ponto_b_temp is not None:
            bx_x, bx_y = self.ponto_b_temp
            self.ax_mapa.scatter(bx_x, bx_y, color="#ea580c", s=160, marker="s", zorder=5, edgecolors="black", linewidth=1.5)
            self.ax_mapa.annotate(
                f"B ({bx_x:.2f}, {bx_y:.2f})",
                (bx_x, bx_y),
                textcoords="offset points",
                xytext=(8, -16),
                fontweight="bold",
                color="#7c2d12",
                bbox=dict(boxstyle="round,pad=0.25", fc="#ffedd5", ec="#ea580c", lw=1)
            )
            self.lbl_coord_b_mapa.config(text=f"Ponto B (Destino): X = {bx_x:.2f} m, Y = {bx_y:.2f} m")
        else:
            self.lbl_coord_b_mapa.config(text="Ponto B (Destino): Não definido")

        # Linha tracejada conectando A e B se ambos existirem
        if self.ponto_a_temp is not None and self.ponto_b_temp is not None:
            self.ax_mapa.plot(
                [self.ponto_a_temp[0], self.ponto_b_temp[0]],
                [self.ponto_a_temp[1], self.ponto_b_temp[1]],
                linestyle="--", color="#2563eb", alpha=0.6, linewidth=1.5, zorder=4
            )

        self.ax_mapa.set_xlim(x_min, x_max)
        self.ax_mapa.set_ylim(y_min, y_max)
        self.ax_mapa.set_xticks(np.arange(x_min, x_max + 1, 2.0))
        self.ax_mapa.set_yticks(np.arange(y_min, y_max + 1, 2.0))
        self.ax_mapa.set_xlabel("Coordenada X (metros)", fontsize=9, fontweight="bold")
        self.ax_mapa.set_ylabel("Coordenada Y (metros)", fontsize=9, fontweight="bold")
        self.ax_mapa.set_title("Planta Baixa do Armazém (20m x 12m)", fontsize=11, fontweight="bold")
        self.ax_mapa.grid(True, linestyle=":", color="#94a3b8", alpha=0.6)

        self.canvas_mapa.draw()

    def _ponto_em_obstaculo(self, x, y):
        """Verifica se o clique caiu diretamente sobre um obstáculo físico na grade."""
        if self.grade_mapa is None:
            return False
        x_min, x_max, y_min, y_max = self.limites_mapa
        altura, largura = self.grade_mapa.shape
        ix = int(((x - x_min) / (x_max - x_min)) * largura)
        iy = int(((y - y_min) / (y_max - y_min)) * altura)
        ix = max(0, min(largura - 1, ix))
        iy = max(0, min(altura - 1, iy))
        return self.grade_mapa[iy, ix] == 1

    def _ao_clicar_no_mapa(self, event):
        """Captura o clique no mapa e exige que o usuário escolha entre Ponto A, Ponto B ou Cancelar."""
        if event.inaxes != self.ax_mapa or event.xdata is None or event.ydata is None:
            return

        x_sel = round(float(event.xdata), 2)
        y_sel = round(float(event.ydata), 2)

        x_min, x_max, y_min, y_max = self.limites_mapa
        if not (x_min <= x_sel <= x_max and y_min <= y_sel <= y_max):
            return

        if self._ponto_em_obstaculo(x_sel, y_sel):
            messagebox.showwarning(
                "Ponto Inválido",
                f"A coordenada ({x_sel:.2f} m, {y_sel:.2f} m) está sobre um obstáculo físico.\nEscolha uma área livre.",
                parent=self.janela_mapa
            )
            return

        escolha = self._perguntar_tipo_ponto(x_sel, y_sel)
        if escolha == "A":
            self.ponto_a_temp = (x_sel, y_sel)
            self._redesenhando_mapa()
        elif escolha == "B":
            self.ponto_b_temp = (x_sel, y_sel)
            self._redesenhando_mapa()

    def _perguntar_tipo_ponto(self, x, y):
        """Diálogo modal obrigatório perguntando se a coordenada é Ponto A, Ponto B ou Cancelar."""
        resultado = {"escolha": None}

        dlg = tk.Toplevel(self.janela_mapa)
        dlg.title("Confirmar Tipo de Ponto")
        dlg.geometry("360x165")
        dlg.resizable(False, False)
        dlg.configure(bg="#f8fafc")
        dlg.transient(self.janela_mapa)
        dlg.grab_set()

        self.janela_mapa.update_idletasks()
        px = self.janela_mapa.winfo_x() + (self.janela_mapa.winfo_width() // 2) - 180
        py = self.janela_mapa.winfo_y() + (self.janela_mapa.winfo_height() // 2) - 82
        dlg.geometry(f"+{px}+{py}")

        tk.Label(
            dlg,
            text=f"Coordenada selecionada:\nX = {x:.2f} m   |   Y = {y:.2f} m",
            bg="#f8fafc", fg="#0f172a", font=("Segoe UI", 10, "bold")
        ).pack(pady=(14, 6))

        tk.Label(
            dlg,
            text="Como deseja registrar este ponto?",
            bg="#f8fafc", fg="#475569", font=("Segoe UI", 9)
        ).pack(pady=(0, 12))

        frame_botoes = tk.Frame(dlg, bg="#f8fafc")
        frame_botoes.pack()

        def selecionar(opcao):
            resultado["escolha"] = opcao
            dlg.destroy()

        tk.Button(
            frame_botoes, text="Ponto A (Origem)", bg="#16a34a", fg="white",
            font=("Segoe UI", 9, "bold"), width=15, cursor="hand2",
            command=lambda: selecionar("A")
        ).pack(side="left", padx=4)

        tk.Button(
            frame_botoes, text="Ponto B (Destino)", bg="#ea580c", fg="white",
            font=("Segoe UI", 9, "bold"), width=15, cursor="hand2",
            command=lambda: selecionar("B")
        ).pack(side="left", padx=4)

        tk.Button(
            frame_botoes, text="Cancelar", bg="#cbd5e1", fg="#1e293b",
            font=("Segoe UI", 9), width=9, cursor="hand2",
            command=lambda: selecionar(None)
        ).pack(side="left", padx=4)

        self.janela_mapa.wait_window(dlg)
        return resultado["escolha"]

    def _limpar_marcadores_mapa(self):
        self.ponto_a_temp = None
        self.ponto_b_temp = None
        self._redesenhando_mapa()

    def _confirmar_pontos_do_mapa(self):
        """Transfere as coordenadas selecionadas no mapa para os campos do formulário principal."""
        if self.ponto_a_temp is not None:
            self.ent_origem_x.delete(0, tk.END)
            self.ent_origem_x.insert(0, f"{self.ponto_a_temp[0]:.2f}")
            self.ent_origem_y.delete(0, tk.END)
            self.ent_origem_y.insert(0, f"{self.ponto_a_temp[1]:.2f}")

        if self.ponto_b_temp is not None:
            self.ent_destino_x.delete(0, tk.END)
            self.ent_destino_x.insert(0, f"{self.ponto_b_temp[0]:.2f}")
            self.ent_destino_y.delete(0, tk.END)
            self.ent_destino_y.insert(0, f"{self.ponto_b_temp[1]:.2f}")

        if self.janela_mapa is not None and tk.Toplevel.winfo_exists(self.janela_mapa):
            self.janela_mapa.destroy()
            self.janela_mapa = None

    # =========================================================================
    # STATUS DOS ROBÔS E FILA DE REQUISIÇÕES (MÁX. 6)
    # =========================================================================
    def _criar_indicador_robo(self, container, nome_robo, coluna):
        """Cria o desenho do círculo indicador e o rótulo do robô."""
        sub_frame = tk.Frame(container, bg="#f0f2f5")
        sub_frame.grid(row=0, column=coluna, pady=8)

        canvas = tk.Canvas(sub_frame, width=38, height=38, bg="#f0f2f5", bd=0, highlightthickness=0)
        canvas.pack()
        luz = canvas.create_oval(4, 4, 34, 34, fill="#16a34a", outline="#1e293b", width=1.5)

        tk.Label(sub_frame, text=nome_robo, bg="#f0f2f5", fg="#1e293b", font=("Segoe UI", 9, "bold")).pack()
        self.status_robos[nome_robo] = {"canvas": canvas, "luz": luz}

    def definir_status_robo(self, nome_robo, ocupado=False):
        """Atualiza a cor do círculo indicador do robô na tela."""
        cor = "#dc2626" if ocupado else "#16a34a"
        if nome_robo in self.status_robos:
            canvas = self.status_robos[nome_robo]["canvas"]
            luz = self.status_robos[nome_robo]["luz"]
            canvas.itemconfig(luz, fill=cor)

    def atualizar_painel_fila(self, lista_tarefas_atualizada):
        """Atualiza o texto das 6 caixas da fila baseado no estado atual da lista."""
        self.requisicoes_na_fila = lista_tarefas_atualizada
        for i in range(self.MAX_REQUISICOES):
            if i < len(lista_tarefas_atualizada):
                tarefa = lista_tarefas_atualizada[i]
                em_espera = "Aguardando" in tarefa.get("robo", "")
                cor_fundo = "#e0f2fe" if em_espera else "#fef9c3"
                texto = (
                    f"Trajeto {i+1}: A[{tarefa['origem'][0]:.2f}, {tarefa['origem'][1]:.2f}] -> "
                    f"B[{tarefa['destino'][0]:.2f}, {tarefa['destino'][1]:.2f}] | {tarefa['robo']}"
                )
                self.labels_fila[i].config(text=texto, bg=cor_fundo, fg="#0f172a")
            else:
                self.labels_fila[i].config(text=f"Trajeto {i+1} - Vazio", bg="white", fg="#64748b")

    def _processar_clique_enviar(self):
        """Coleta, valida os campos e envia a estrutura de dados limpa para o gerente_frota."""
        if len(self.requisicoes_na_fila) >= self.MAX_REQUISICOES:
            messagebox.showwarning(
                "Fila Cheia",
                f"A fila de logística atingiu o limite de {self.MAX_REQUISICOES} tarefas simultâneas."
            )
            return

        try:
            ox = round(float(self.ent_origem_x.get()), 2)
            oy = round(float(self.ent_origem_y.get()), 2)
            dx = round(float(self.ent_destino_x.get()), 2)
            dy = round(float(self.ent_destino_y.get()), 2)
            massa = float(self.ent_massa.get())
            volume = int(self.ent_volume.get())

            x_min, x_max, y_min, y_max = self.limites_mapa
            if not (x_min <= ox <= x_max and x_min <= dx <= x_max and y_min <= oy <= y_max and y_min <= dy <= y_max):
                raise ValueError(f"Coordenadas fora dos limites do armazém (X: {x_min}-{x_max}m, Y: {y_min}-{y_max}m).")
            if massa <= 0 or volume <= 0:
                raise ValueError("Massa e Volume devem ser maiores que zero.")

        except ValueError as e:
            messagebox.showerror("Erro de Validação", f"Verifique os campos inseridos.\nMotivo: {e}")
            return

        dados_requisicao = {
            "origem": (ox, oy),
            "destino": (dx, dy),
            "massa": massa,
            "volume": volume,
            "robo": "Aguardando Triagem..."
        }

        self.callback_nova_requisicao(dados_requisicao)

        # Limpa as caixas de texto para a próxima requisição
        self.ent_origem_x.delete(0, tk.END)
        self.ent_origem_y.delete(0, tk.END)
        self.ent_destino_x.delete(0, tk.END)
        self.ent_destino_y.delete(0, tk.END)
        self.ent_massa.delete(0, tk.END)
        self.ent_volume.delete(0, tk.END)

# =====================================================================
# BLOCO DE TESTE ISOLADO (Executa apenas se rodar este arquivo sozinho)
# =====================================================================
if __name__ == "__main__":
    fila_simulada = []

    def funcao_teste_gerente(dados_recebidos):
        print("\n[TESTE ISOLADO] O Gerente de Frota recebeu os dados da Interface!")
        print(f" -> Origem: {dados_recebidos['origem']}")
        print(f" -> Destino: {dados_recebidos['destino']}")
        print(f" -> Massa: {dados_recebidos['massa']} kg | Volume: {dados_recebidos['volume']}")

        if dados_recebidos['massa'] > 50:
            dados_recebidos['robo'] = "Ackermann (Carga Pesada)"
            app.definir_status_robo("Ackermann", ocupado=True)
        else:
            dados_recebidos['robo'] = "YouBot (Mais Perto)"
            app.definir_status_robo("YouBot", ocupado=True)

        fila_simulada.append(dados_recebidos)
        app.atualizar_painel_fila(fila_simulada)

    janela_teste = tk.Tk()
    app = InterfaceSupervisor(janela_teste, callback_nova_requisicao=funcao_teste_gerente)
    janela_teste.mainloop()