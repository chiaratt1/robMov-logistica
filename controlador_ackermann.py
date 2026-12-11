# controlador_ackermann.py
from math import radians, atan2, sqrt, sin, cos, pi, hypot


class ControladorAckermann:
    def __init__(self, sim, robot_name='/Manta'):
        self.sim = sim
        self.robotHandle = sim.getObject(robot_name)
        self.steerHandle = sim.getObject('/steer_joint')
        self.motorHandle = sim.getObject('/motor_joint')

        self.motor_torque = 60.0
        self.motor_velocity = 4.0  # rad/s no motor (~0,33 m/s com a roda de 0,083 m)
        self.max_steer = radians(20)

        # [CORRIGIDO] Distância entre eixos medida na calibração do Manta (calibracao_manta.json)
        self.L = 0.508

        self.sim.setJointForce(self.motorHandle, self.motor_torque)
        # [NOVO] velocidade mandada para o motor no passo anterior: ela muda no máximo
        # 'rampa' por passo (50 ms). Zerar de uma vez travava as rodas e o carro escorregava.
        self.vel_motor = 0.0
        self.rampa = 0.2

    def _mandar_velocidade(self, alvo):
        """[NOVO] Aproxima a velocidade do motor do alvo aos poucos (acelera e freia suave)."""
        self.vel_motor += max(-self.rampa, min(self.rampa, alvo - self.vel_motor))
        self.sim.setJointTargetVelocity(self.motorHandle, self.vel_motor)

    def obter_pose_atual(self):
        pos = self.sim.getObjectPosition(self.robotHandle, self.sim.handle_world)
        ori = self.sim.getObjectOrientation(self.robotHandle, self.sim.handle_world)
        # No modelo /Manta do CoppeliaSim, o eixo frontal é +Y (defasado em -pi/2 do eixo +X)
        theta = atan2(sin(ori[2] + pi / 2), cos(ori[2] + pi / 2))
        return pos[0], pos[1], theta

    def parar(self, imediato=False):
        """Freia o carro. imediato=True corta o motor de uma vez (emergência, perto da parede);
        senão a velocidade vai caindo até zero, um pouco a cada passo (o gerente chama
        parar() todo passo enquanto o carro está livre)."""
        if imediato:
            self.vel_motor = 0.0
            self.sim.setJointTargetVelocity(self.motorHandle, 0.0)
        else:
            self._mandar_velocidade(0.0)
        self.sim.setJointTargetPosition(self.steerHandle, 0.0)

    def escolher_alvo(self, pontos, indice, distancia_a_frente=0.6):
        """
        [NOVO] Alvo móvel: em vez de mirar no próximo ponto da rota (que fica a só 0,30 m),
        avança na lista até um ponto a ~0,6 m do carro. Um ponto muito perto e de lado fica
        dentro do raio mínimo de curva (~1,4 m): o carro não consegue chegar nele e fica
        dando voltas. Nunca passa de uma troca frente/ré (ali o carro precisa parar e inverter).
        pontos: [(x, y, sentido), ...] vindos do Hybrid A*.
        """
        cx, cy, _ = self.obter_pose_atual()
        sentido = pontos[indice][2]
        while (indice < len(pontos) - 1
               and hypot(pontos[indice][0] - cx, pontos[indice][1] - cy) < distancia_a_frente
               and pontos[indice + 1][2] == sentido):
            indice += 1
        return indice

    def calcular_passo_controle(self, alvo_x, alvo_y, sentido=None, tolerancia=0.25, ponto_de_parada=False):
        """
        [CORRIGIDO] Pure Pursuit: calcula o esterço do arco que leva o carro até o alvo.
            delta = atan(2 L sin(alpha) / d)
        alpha = ângulo entre a frente do carro (ou a traseira, de ré) e o alvo; d = distância.
        É a mesma geometria do modelo bicicleta usado no Hybrid A*, por isso o carro consegue
        seguir os arcos planejados. sentido: 1 frente, -1 ré (vem do planejador). Se não vier,
        engata ré quando o alvo está mais de 110 graus para trás (regra antiga).
        Retorna True quando chegou a menos de 'tolerancia' metros do alvo.
        ponto_de_parada: [NOVO] o alvo é uma troca frente/ré ou o fim da rota.
        """
        cx, cy, theta = self.obter_pose_atual()

        dx = alvo_x - cx
        dy = alvo_y - cy
        d = sqrt(dx ** 2 + dy ** 2)
        if d < tolerancia:
            return True

        # [NOVO] Num ponto de troca frente/ré o carro precisa PARAR ali. Se ele passou ao lado
        # do ponto a mais de 'tolerancia', antes ele seguia em frente tentando voltar nele, dava
        # voltas e podia bater na parede. Agora: se o ponto já ficou para trás (no sentido em
        # que ele anda) e está perto, conta como chegou e passa para o trecho seguinte.
        if ponto_de_parada and sentido is not None and d < 0.8:
            a_frente = (dx * cos(theta) + dy * sin(theta)) * (1 if sentido >= 0 else -1)
            if a_frente < 0.05:
                return True

        alpha = atan2(sin(atan2(dy, dx) - theta), cos(atan2(dy, dx) - theta))
        if sentido is None:
            sentido = -1 if abs(alpha) > radians(110) else 1
        if sentido < 0:
            # de ré, a "frente" é a traseira: o ângulo é medido em relação a ela
            alpha = atan2(sin(alpha - pi), cos(alpha - pi))

        # de ré o volante tem efeito invertido no giro do carro, por isso o "* sentido"
        u = atan2(2.0 * self.L * sin(alpha), max(d, 0.1)) * sentido
        u = max(min(u, self.max_steer), -self.max_steer)

        # [NOVO] chegando no fim da rota (ou numa troca frente/ré) o carro desacelera no último
        # 1 m: a 0,33 m/s ele parava de uma vez e a inércia levava ele além do ponto.
        velocidade = self.motor_velocity
        if ponto_de_parada:
            velocidade *= max(0.3, min(1.0, d / 1.0))
        self._mandar_velocidade(sentido * velocidade)
        self.sim.setJointTargetPosition(self.steerHandle, u)
        return False
