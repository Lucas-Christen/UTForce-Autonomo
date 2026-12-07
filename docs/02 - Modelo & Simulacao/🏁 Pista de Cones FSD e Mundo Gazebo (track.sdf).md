---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "02 - Modelo & Simulação"
topico: "Mundo SDF: física, iluminação, solo e layout dos 76 cones"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - sdf
  - gazebo-harmonic
  - pista
  - cones
  - driverless
  - fsae
---

# 🏁 Pista de Cones FSD e Mundo Gazebo (`track.sdf`)

> Mundo `formula_track` (SDF 1.8, 2.196 linhas): física a 500 Hz, sol direcional, asfalto de 150×150 m e um oval fechado de 76 cones seguindo o código de cores da Formula Student. Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## 1. Configuração do Mundo

```xml
<world name="formula_track">
  <physics name="1ms" type="ignored">
    <max_step_size>0.002</max_step_size>       <!-- 2 ms → 500 passos/s -->
    <real_time_factor>1.0</real_time_factor>
  </physics>
  <plugin filename="gz-sim-physics-system"          name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system"    name="gz::sim::systems::UserCommands"/>   <!-- necessário p/ ros_gz_sim create -->
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/> <!-- GUI -->
  <plugin filename="gz-sim-sensors-system"          name="gz::sim::systems::Sensors">
    <render_engine>ogre2</render_engine>                                                    <!-- LiDAR GPU + câmera -->
  </plugin>
  <plugin filename="gz-sim-contact-system"          name="gz::sim::systems::Contact"/>
```

| Elemento | Valor | Nota |
|---|---|---|
| Passo de física | 2 ms | mais fino que o padrão (1 ms é o nome, 2 ms o valor real); estabiliza juntas de esterço com massas pequenas |
| `type="ignored"` | — | engine escolhida pelo plugin `Physics` → **DART** (padrão Harmonic) |
| Luz `sun` | direcional, pose z=50, direção (−0,5; 0,3; −0,9), sombras ativas | as sombras longas do preview vêm daqui |
| `ground_plane` | plano 150×150 m estático, $\mu=\mu_2=1{,}2$ (ODE-style friction), cinza asfalto (0,25) | |

O nome do mundo (`formula_track`) é referenciado pelo launch no argumento `-world formula_track` do `ros_gz_sim create`.

---

## 2. Geometria do Circuito

O layout é um **oval de sentido anti-horário** (curvas à esquerda): duas retas paralelas ligadas por dois semicírculos.

```
            y ≈ 24  ← reta superior (top), sentido −X, 10+10 cones
   ┌────────────────────────────────────────────────┐
   │  T2 (centro −12, 12)                T1 (centro 12, 12)  │
   │  R_int = 10,2 (azul)                R_int = 10,2 (azul)  │
   │  R_ext = 13,8 (amarelo)             R_ext = 13,8 (amar.) │
   └────────────────────────────────────────────────┘
            y = 0  ← reta inferior (bot), sentido +X, 10+10 cones
                    ▲ largada em (0,0), portão laranja em x=0,5
```

| Segmento | Grupo de modelos | Cones/lado | Extensão | Espaçamento |
|---|---|---|---|---|
| Reta inferior (largada) | `cone_bot_l_*` (azul, y=+1,8) · `cone_bot_r_*` (amarelo, y=−1,8) | 10 + 10 | x de −12,0 a +10,5 (22,5 m) | 2,5 m |
| Curva 1 (direita do mapa) | `cone_t1_l_*` (azul, interno) · `cone_t1_r_*` (amarelo, externo) | 9 + 9 | semicírculo centro (12, 12), de y=0 a y=24 | ≈ 3,7 m (interno) / 5,0 m (externo) |
| Reta superior | `cone_top_l_*` (azul, y≈25,8→25,0) · `cone_top_r_*` (amarelo, y≈22,2→21,4) | 10 + 10 | x de +12,0 a −10,5 | 2,5 m |
| Curva 2 (esquerda do mapa) | `cone_t2_l_*` (azul) · `cone_t2_r_*` (amarelo) | 9 + 9 | semicírculo centro (−12, 12) | idem T1 |

* **Largura de pista:** 3,6 m (meia-largura 1,8 m, valor usado como `track_half_width` no piloto).
* **Comprimento aproximado da linha central:** $2 \times 22{,}5 + 2\pi \times 12 \approx 120$ m.
* **Raios:** interno 10,2 m, central 12 m, externo 13,8 m → curvatura central $\kappa = 1/12 \approx 0{,}083$ m⁻¹.
* **Detalhe:** a reta superior tem leve inclinação (y do lado azul cai de 25,8 para 25,035 ao longo de 22,5 m) — um "kink" de ~2° que testa o seguidor fora do puramente retilíneo.
* **Bounding box do circuito:** x ∈ [−25,8; 25,8], y ∈ [−1,8; 27,7] — cabe com folga no plano de 150 m.

### Velocidade-limite teórica nas curvas

Com o envelope do piloto ($a_{max} \approx 10{,}86$ m/s²) a curva de raio 12 m permitiria $v = \sqrt{a\,R} \approx 11{,}4$ m/s (41 km/h). O piloto, porém, limita por projeto a 3,8–4,0 m/s nas retas e ~2,3 m/s nas curvas — o envelope físico **nunca é o gargalo** nesta pista; os limites conservadores são de segurança de percepção.

---

## 3. Modelo de Cada Cone

```xml
<model name='cone_bot_l_0'>
  <static>true</static>
  <pose>-12.000 1.800 0.15 0 0 0</pose>          <!-- z=0,15 = metade da altura -->
  <link name='link'>
    <collision name='collision'>
      <geometry><cylinder><radius>0.12</radius><length>0.30</length></cylinder></geometry>
    </collision>
    <visual name='visual'>
      <geometry><cone><radius>0.12</radius><length>0.30</length></cone></geometry>
      <material><ambient>0.05 0.35 0.95 1</ambient><diffuse>0.05 0.35 0.95 1</diffuse>.../material>
    </visual>
  </link>
</model>
```

| Propriedade | Valor | Consequência para o piloto |
|---|---|---|
| Altura | 0,30 m | filtro Z do LiDAR aceita $z \in (-0{,}93; -0{,}63)$ relativo ao sensor a 0,98 m ⇒ 0,05 a 0,35 m acima do solo |
| Raio base | 0,12 m | cluster de cone tem $\Delta x, \Delta y < 0{,}42$ m ⇒ aceito |
| Colisão | **cilindro** (não cone) | colisão mais "gorda" no topo que o visual — o carro bate um pouco antes do que parece |
| `static` | true | cones **não caem nem se movem** quando atingidos (diferente da competição real, onde derrubar cone é penalidade) |
| Geometria `<cone>` | primitivo SDF 1.8+ | exige Gazebo Harmonic; não renderiza em versões antigas |

### Código de cores

| Cor (ambient) | Quantidade | Papel FSD | Lado no oval |
|---|---|---|---|
| Azul `0.05 0.35 0.95` | 37 | limite **esquerdo** | interno (curvas à esquerda) |
| Amarelo `0.95 0.85 0.05` | 37 | limite **direito** | externo |
| Laranja `1.0 0.4 0.0` | 2 (`cone_bot_l_5` e `cone_bot_r_5`, em x=0,5) | portão de largada/chegada (cones grandes laranjas da regra FS) | par frontal à origem |

Total: **76 cones** (o log do piloto tende a reportar ~74 "cones reais" porque o filtro de mesclagem funde vizinhos a < 1 m).

> ⚠️ O piloto **não usa cor** — classifica lado apenas pelo sinal de $y$ no frame do carro. Os laranjas são detectados como um par azul/amarelo comum. A cor existe para a câmera e para o humano no RViz/Gazebo.

---

## 4. Relação com a Largada

* Spawn em $(0, 0, 0{,}28)$ com yaw 0 ⇒ o carro nasce **no meio da reta inferior**, 12 m depois do primeiro par de cones, olhando para +X, com o portão laranja 0,5 m à frente do eixo de referência.
* O cronômetro conta volta quando o carro retorna a menos de 2,5 m de $(0,0)$ com $x > -1{,}5$, após ter se afastado mais de 5 m, e desde que a volta dure ≥ 12 s. Ver [🧠 Piloto Autonomo FSD - Control Loop, Modos de Volta e Pure Pursuit (autonomous_pilot.py) > 3. Cronômetro de Voltas](../04%20-%20Controle%20%26%20Dinamica%20Veicular/%F0%9F%A7%A0%20Piloto%20Autonomo%20FSD%20-%20Control%20Loop%2C%20Modos%20de%20Volta%20e%20Pure%20Pursuit%20%28autonomous_pilot.py%29.md#3-cronômetro-de-voltas).

---

## 5. Como a Pista Foi Gerada

O arquivo é claramente **gerado por script** (nomes `cone_<segmento>_<lado>_<i>`, poses com 3 decimais, blocos idênticos). O gerador não está no repositório. O pacote irmão possui um gerador procedural de pistas (🗺️ Gerador Procedural de Circuitos Fechados (gen_track.py)) que poderia ser adaptado para produzir variantes (chicanes, slalom, skidpad) — sugestão registrada em [🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas > 7. Roadmap Sugerido](../05%20-%20Analise%20%26%20Referencia/%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md#7-roadmap-sugerido).

Receita mínima em Python para regenerar o mesmo layout:

```python
import math
W = 1.8                      # meia-largura
straight = [(-12 + 2.5*i) for i in range(10)]          # x das retas (10 cones)
def arc(cx, cy, r, a0, a1, n=9):
    return [(cx + r*math.cos(a0 + (a1-a0)*k/(n-1)), cy + r*math.sin(a0 + (a1-a0)*k/(n-1))) for k in range(n)]
bot_l = [(x,  W) for x in straight];  bot_r = [(x, -W) for x in straight]
t1_l  = arc(12, 12, 12 - W, -math.pi/2 + 0.31, math.pi/2 - 0.31)   # interno (azul)
t1_r  = arc(12, 12, 12 + W, -math.pi/2 + 0.31, math.pi/2 - 0.31)   # externo (amarelo)
# ... top e t2 espelhados
```

---

## Ver também

* [🚗 Modelo URDF-Xacro do Monoposto FSD (formula.urdf.xacro)](%F0%9F%9A%97%20Modelo%20URDF-Xacro%20do%20Monoposto%20FSD%20%28formula.urdf.xacro%29.md)
* [👀 Pipeline de Percepcao LiDAR 3D e Clusterizacao de Cones (lidar_callback)](../03%20-%20Percepcao%20%26%20Planejamento/%F0%9F%91%80%20Pipeline%20de%20Percepcao%20LiDAR%203D%20e%20Clusterizacao%20de%20Cones%20%28lidar_callback%29.md) — como os cones deste arquivo viram clusters
* Regras de cones da categoria: 🤖 Sistemas Autonomos e Formula Driverless > 🏎️ 1. O Desafio Formula Student Driverless (FSD)
* Mundos do JetBot para comparação: 👁️ Cenas e Mundos de Simulacao (Worlds SDF)
