# Logística Flexível Automatizada — Robótica Móvel (UFSC Blumenau)

Trabalho final da disciplina de Robótica Móvel (Proposta 3). Um gerente de frota em Python recebe ordens de transporte e distribui entre três robôs simulados no CoppeliaSim:

- **Pioneer P3DX** (diferencial): A* + controle P em coordenadas polares
- **KUKA youBot** (omnidirecional): A* + PD na posição e PID no ângulo
- **Manta** (Ackermann): Hybrid A* + Pure Pursuit

**Vídeo da simulação:** https://youtu.be/AZC8sjUlSis

Cargas acima de 50 kg vão para o Manta; as demais vão para o Pioneer ou o youBot, escolhido pelo menor custo de rota.

**Autores:** Enzo Minatti Chicatto Chiaratti, Henrique Kapulka Franco e João Antônio De Costa Guedes de Sousa Pinto

## Arquivos

| Arquivo | O que faz |
|---|---|
| `gerente_frota.py` | Programa principal: laço síncrono de 50 ms com o CoppeliaSim |
| `gerenciador_mapa.py` | Lê os objetos `obs_*` da cena, monta a grade de ocupação (5 cm) e faz a dilatação de cada robô |
| `planejador_rotas.py` | A* (com simplificação por linha de visada) e Hybrid A* |
| `modulo_logistica.py` | Escolha do robô pela carga e pelo custo da rota |
| `controlador_pioneer.py`, `controlador_youbot.py`, `controlador_ackermann.py` | Controlador de cada robô |
| `interface_grafica.py` | Janela do supervisor (Tkinter): pontos A e B, massa, lote e fila |
| `gerenciador_metricas.py` | Relatório de cada missão (tempo, distância planejada e real) |
| `galpao.ttt` | Cena do galpão (20 m × 12 m) usada na Mostra |

## Como rodar

1. Instale as dependências: `pip install coppeliasim-zmqremoteapi-client numpy matplotlib`
2. Abra `galpao.ttt` no CoppeliaSim (testado no CoppeliaSim Edu 4.10).
3. Na pasta do projeto, rode `python gerente_frota.py`.
4. Na janela do supervisor, marque os pontos A e B no mapa (ou digite as coordenadas), informe a massa e o lote e clique em **Despachar Requisição**.
