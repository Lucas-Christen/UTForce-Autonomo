---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "04 - Controle & Dinâmica Veicular"
topico: "Camadas de segurança reativa e máquina de estados de recuperação de bloqueio"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - seguranca
  - anti-stuck
  - maquina-de-estados
  - laserscan
  - costmap
  - driverless
---

# 🛡️ Segurança Multicamadas e Anti-Stuck FSD

> As três camadas de proteção do piloto e a máquina de estados `NORMAL → REVERSING → SCANNING → CRAWLING` que tira o carro de um cone. Na v2: anel em `perception/proximity_ring.py` (`compute_proximity_zones`), memória em `perception/cone_map.py` (`SpatialMemory`), FSM em `control/recovery_fsm.py` (`RecoveryFSM.step()` devolve `RecoveryStep`; `command != None` equivale ao `return` antecipado do laço histórico) e frenagem proativa em `control/speed_planner.py` (`apply_proximity_braking`). Testes em `test/test_recovery_fsm.py` e `test/test_proximity_ring.py`. Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## 1. As Três Camadas

| Camada | Sensor | Horizonte | Função |
|---|---|---|---|
| **1 — Planejamento** | LiDAR 3D (0,8–12 m) | 2–10 m | Pure Pursuit sobre Delaunay/racing line; desvio de perigos frontais; guardião de cones laterais |
| **2 — Anel perimétrico** | `gpu_lidar` 2D a 14 cm do solo, 180 feixes, 0,10–4,5 m, 20 Hz | 0,28–4,5 m em 360° | 10 setores direcionais; frenagem proativa; detecção de contato; gap finding; proteção traseira na ré |
| **3 — Memória espacial** | derivada do LiDAR 3D + odometria | 0,15–1,35 m à frente | lembra cones que saíram do FOV inferior do LiDAR (que só vê a partir de 0,8 m) até o carro ultrapassá-los |

O LiDAR 3D no santantônio (0,98 m) tem um **ponto cego cônico** de ~1,6 m de raio no solo; a Camada 2 (sensor no bico a 14 cm) e a Camada 3 (memória) cobrem exatamente essa lacuna.

---

## 2. Camada 2 — Anel de 10 Setores (`proximity_callback`)

### Filtros por feixe

1. Descarta `inf`/`nan` e fora de `[range_min, range_max]`.
2. Descarta $r < 0{,}28$ m (auto-reflexão nos pucks/asa).
3. Converte para o frame do chassi ($x = r\cos\theta + 1{,}44$, $y = r\sin\theta$) e descarta se cair dentro da caixa do carro $-1{,}35 \le x \le 1{,}50,\ |y| \le 0{,}78$ (feixes traseiros que atravessam o próprio chassi).

### Setorização

Ângulo normalizado para $(-180°, 180°]$ (0° = frente, positivo = esquerda):

```
                 FRONT_LEFT [0,22)     FRONT_RIGHT (−22,0)
       DIAG_FL [22,65)                          DIAG_FR (−65,−22]
  SIDE_LEFT [65,115)            ●            SIDE_RIGHT (−115,−65]
       DIAG_RL [115,155)                        DIAG_RR (−155,−115]
                 REAR_LEFT [155,180]   REAR_RIGHT [−180,−155]
```

Cada setor guarda o **mínimo** $r$ do scan (4,5 m = livre). Publicado como 10 discos em `/racing/proximity_zones`: verde ≥ 1,8 m, amarelo 0,8–1,8 m, vermelho < 0,8 m.

> Os 10 pucks visuais do URDF **não** são sensores — são decoração posicionada nas mesmas direções dos setores para dar legibilidade ao modelo.

### Usos no `control_loop`

| Uso | Setores | Regra |
|---|---|---|
| Frenagem proativa | `FRONT_LEFT` se $\delta > 0{,}06$; `FRONT_RIGHT` se $\delta < -0{,}06$; mínimo dos dois se reto | se $< 1{,}25$ m: $v \le \max(0{,}85\, v_{min,c},\ 1{,}5\, r)$ |
| Detecção de contato | `FRONT_*` | $\min < 0{,}50$ m **e** parado ⇒ anti-stuck |
| Gap finding | `FRONT_*`, `DIAG_F*`, `SIDE_*` | lado com maior folga define `escape_steer` |
| Proteção traseira | `REAR_*` | ré aborta se $< 0{,}65$ m; SCANNING só volta à ré se $> 1{,}0$ m |

Considerar a direção do esterço evita frear por cones do lado externo da curva que o feixe frontal pega quando o carro já está virando.

---

## 3. Camada 3 — Memória Espacial (`update_spatial_memory`)

Dicionário `persistent_cones[(gx≈, gy≈)] = (gx, gy, t_visto, lado)` alimentado pelo `lidar_callback` para cones com $0{,}8 < l_x < 7{,}5$ m (célula de 1/3 m).

A cada ciclo de controle:

```mermaid
flowchart TD
    A["para cada cone lembrado"] --> B{"idade > 4,5 s?"}
    B -->|sim| X["expira"]
    B -->|não| C["transforma p/ frame do carro (lx, ly)"]
    C --> D{"lx < −0,30?"}
    D -->|sim| X2["expira (ultrapassado)"]
    D -->|não| E{"0,15 < lx < 1,35 e |ly| < 0,85?"}
    E -->|sim| F["blind_spot_hazards"]
    F --> G["mescla em frontal_hazards se não houver outro a < 0,35 m"]
    G --> H["ordena por lx · publica markers"]
```

Efeito: um cone que estava a 1,5 m e "sumiu" da nuvem 3D continua como perigo frontal por até 4,5 s ou até ficar 0,30 m atrás do eixo dianteiro — permitindo desvio/frenagem no último metro.

---

## 4. Detecção de Bloqueio

Duas condições (só em `recovery_state == 'NORMAL'`), ambas exigindo **carro parado** ($|v| < 0{,}15$ m/s):

| Gatilho | Condição | Ação |
|---|---|---|
| Contato imediato | `FRONT_*` < 0,50 m **ou** perigo frontal em $h_x < 0{,}70,\ |h_y| < 0{,}50$ | anti-stuck **imediato** |
| Preso sem contato | `final_speed > 0,8` mas parado por > 2,0 s | anti-stuck após 2 s |

Ao disparar: `stuck_attempts += 1`, salva `stuck_origin_pos`, escolhe `escape_steer = ±0,44` pelo lado com maior folga em `FRONT_*`/`DIAG_F*`, entra em `REVERSING`. O contador zera quando o carro se afasta > 3,5 m do ponto onde ficou preso.

---

## 5. Máquina de Estados Anti-Stuck

```mermaid
stateDiagram-v2
    NORMAL --> REVERSING : bloqueio detectado\n(attempts++)
    REVERSING --> SCANNING : elapsed ≥ 1,8+0,5·(attempts−1) s (máx 3,2)\nou traseira < 0,65 m
    SCANNING --> REVERSING : após 0,8 s, frente < 0,60 m\ne traseira > 1,0 m e attempts < 3
    SCANNING --> CRAWLING : após 0,8 s, frente livre
    CRAWLING --> NORMAL : após 2,2 s
    NORMAL --> SAFE_STOP : bloqueio com attempts > max (3)
    SAFE_STOP --> NORMAL : após 5 s (attempts = 0)

    state REVERSING {
        [*] --> Re : v = −1,4 m/s\nδ = −0,85·escape_steer (K-turn)
    }
    state SCANNING {
        [*] --> Stop : v = 0\nδ = escape_steer (pré-esterço parado)
    }
    state CRAWLING {
        [*] --> Crawl : v ≤ 1,1 m/s\n0–0,8 s: δ ← 0,85·escape + 0,15·δ\nalvo = centerline gravada (1,2 m/s)
    }
```

### Fase 1 — `REVERSING` (marcha ré com esterço de fuga)

* Comando `linear.x = −1,4` m/s; `angular.z = −0,85 · escape_steer`.
* **Cinemática K-turn:** para que o bico aponte para o gap ao final da ré, o volante vai para o lado **oposto** ao da fuga (ré com volante à direita gira o bico para a esquerda).
* Duração cresce com as tentativas: 1,8 s, 2,3 s, 2,8 s (cap 3,2 s).
* Aborta imediatamente se `REAR_*` < 0,65 m (proteção do difusor/cones traseiros).
* Ao sair, **recalcula** `escape_steer` com gap finding em 3 setores por lado e já publica o volante virado com o carro parado.

### Fase 2 — `SCANNING` (parada com pré-esterço)

* 0,8 s parado com o volante já no ângulo de fuga (o atuador tem tempo de chegar ao batente sem depender do slew rate durante o movimento).
* Reavalia: se frente ainda < 0,60 m e há > 1,0 m atrás e `attempts < 3` ⇒ mais uma ré; senão ⇒ `CRAWLING`.

### Fase 3 — `CRAWLING` (reaceleração guiada)

* Por 2,2 s, `final_speed ≤ 1,1` m/s; nos primeiros 0,8 s o esterço é forçado a 85 % do `escape_steer`.
* O alvo vem de `fallback_recorded_target(lookahead=2,4)` sobre a **centerline gravada** (se houver > 10 pontos) — o carro volta para o meio da pista conhecida, não para o alvo dos cones (que pode estar distorcido pela posição anômala).
* Ao fim: `recovery_state = 'NORMAL'`, `stuck_timer_start = None`.

### Limite de tentativas e `SAFE_STOP` (v2.1)

Cada bloqueio detectado em `NORMAL` incrementa `stuck_attempts`; quando ultrapassa `recovery_max_attempts` (3, em `pilot.yaml`) a FSM entra em **`SAFE_STOP`**: publica $(0, 0)$, loga erro e permanece parada por `recovery_safe_stop_duration` (5 s). Depois zera as tentativas e volta a `NORMAL` (na simulação não há operador para rearmar; no carro real este estado corresponderia ao EBS). O contador também zera quando o carro se afasta > 3,5 m do ponto onde ficou preso. Até a v2.0 a detecção em `NORMAL` não tinha limite e o ciclo podia repetir indefinidamente.

---

## 6. Interação com o Restante do Loop

* Durante `REVERSING` e a espera de `SCANNING`, o `control_loop` publica `/cmd_vel` e faz **`return`** antes das etapas de frenagem proativa e markers de alvo — o Pure Pursuit é ignorado.
* Em `CRAWLING`, o fluxo normal continua (Pure Pursuit sobre a centerline gravada), apenas com teto de velocidade e esterço forçado no início.
* `in_recovery` (flag distinta!) indica "sem cones visíveis, seguindo centerline gravada" e limita a 1,3 m/s; não é o mesmo que `recovery_state`.

---

## 7. Parâmetros Consolidados

| Parâmetro | Valor |
|---|---|
| Raio de auto-reflexão do anel | 0,28 m |
| Caixa de auto-oclusão do anel | x ∈ [−1,35; 1,50], |y| ≤ 0,78 (frame do chassi) |
| Limiares dos discos | 0,80 / 1,80 m |
| Frenagem proativa | < 1,25 m → $v \le 1{,}5 r$; perigo em corredor $h_x < 1{,}4,\ |h_y| < 0{,}45$ → $v \le 1{,}4 h_x$ |
| Contato | `FRONT_*` < 0,50 m ou perigo < 0,70 m |
| Parado | $|v| < 0{,}15$ m/s |
| Preso sem contato | 2,0 s |
| Ré | −1,4 m/s; 1,8 + 0,5(n−1) s, máx 3,2 s; aborta < 0,65 m atrás |
| K-turn | δ = −0,85 · escape (escape = ±0,44) |
| Scanning | 0,8 s; reentrada se frente < 0,60 e traseira > 1,0 e n < 3 |
| Crawling | 2,2 s; v ≤ 1,1; esterço forçado 0,8 s; alvo centerline 1,2 m/s |
| Reset de tentativas | > 3,5 m do ponto preso ou saída de `SAFE_STOP` |
| `SAFE_STOP` | após `recovery_max_attempts` = 3; duração `recovery_safe_stop_duration` = 5 s |
| Memória espacial | expira 4,5 s ou $l_x < -0{,}30$; zona cega $0{,}15 < l_x < 1{,}35,\ |l_y| < 0{,}85$ |

---

## Ver também

* [🧠 Piloto Autonomo FSD - Control Loop, Modos de Volta e Pure Pursuit (autonomous_pilot.py)](%F0%9F%A7%A0%20Piloto%20Autonomo%20FSD%20-%20Control%20Loop%2C%20Modos%20de%20Volta%20e%20Pure%20Pursuit%20%28autonomous_pilot.py%29.md)
* [🚗 Modelo URDF-Xacro do Monoposto FSD (formula.urdf.xacro) > 4. Sensores Gazebo (`<gazebo reference=...><sensor>`)](../02%20-%20Modelo%20%26%20Simulacao/%F0%9F%9A%97%20Modelo%20URDF-Xacro%20do%20Monoposto%20FSD%20%28formula.urdf.xacro%29.md#4-sensores-gazebo-gazebo-referencesensor) — o sensor do anel
* Protocolo de emergência equivalente no JetBot (ré de 0,8 s): 🏎️ Controlador de Corrida Autonoma (race_follower.py)
* Regras de segurança da categoria (EBS, RES): 🤖 Sistemas Autonomos e Formula Driverless
