---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "04 - Controle & Dinâmica Veicular"
topico: "Nó principal: estado, callbacks, cronômetro, modos de operação, Pure Pursuit e modulação de velocidade"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - ros2
  - rclpy
  - pure-pursuit
  - maquina-de-estados
  - controle
  - driverless
  - fsae
---

# 🧠 Piloto Autônomo FSD — Control Loop, Modos de Volta e Pure Pursuit (`autonomous_pilot.py`)

> Nó `autonomous_pilot` (classe `FSDAutonomousRacingPilot`). Na v1 eram 1.400 linhas numa classe; desde a v2 (2026-09-16) é um **orquestrador de ~420 linhas** em `formula_autonomy/nodes/autonomous_pilot.py` que só conecta callbacks ROS, estado e a ordem do laço de 30 Hz — toda a lógica vive em módulos puros (§0). Esta nota cobre o **esqueleto do nó e o caminho normal de condução**; segurança/anti-stuck está em [🛡️ Seguranca Multicamadas e Anti-Stuck FSD (Anel de Proximidade, Memoria Espacial e K-Turn)](%F0%9F%9B%A1%EF%B8%8F%20Seguranca%20Multicamadas%20e%20Anti-Stuck%20FSD%20%28Anel%20de%20Proximidade%2C%20Memoria%20Espacial%20e%20K-Turn%29.md) e a percepção LiDAR em [👀 Pipeline de Percepcao LiDAR 3D e Clusterizacao de Cones (lidar_callback)](../03%20-%20Percepcao%20%26%20Planejamento/%F0%9F%91%80%20Pipeline%20de%20Percepcao%20LiDAR%203D%20e%20Clusterizacao%20de%20Cones%20%28lidar_callback%29.md). Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## 0. Mapa dos Módulos (v2)

| Responsabilidade | Módulo | API usada pelo nó |
|---|---|---|
| Parâmetros | `config.py` | `load_config_from_node(self)` → `PilotConfig` (+ `VehicleParams` em `cfg.vehicle`) |
| Geometria | `geometry.py` | `yaw_from_quaternion`, `local_to_global`, `pure_pursuit_curvature` |
| Percepção | `perception/cone_detector.py` | `ConeDetector.detect(arr)` → `ConeDetection(status, left, right, frontal_hazards)` |
| Mapa / memória | `perception/cone_map.py` | `GlobalConeMap.add()`, `SpatialMemory.remember_local()` / `.update()` |
| Anel | `perception/proximity_ring.py` | `compute_proximity_zones(ranges, ...)` → dict de 10 setores |
| Delaunay | `planning/track_triangulator.py` | `TrackTriangulator.triangulate()` |
| Alvo | `planning/target_selector.py` | `select_cone_target()`, `fallback_recorded_target()`, `RacingLineFollower.target()` / `.upcoming_curvature()`, `estimate_upcoming_curvature()` |
| Racing line | `planning/racing_line_optimizer.py` | `generate_optimal_racing_line()` (uma vez, fim da V1) |
| Cronômetro | `planning/lap_timer.py` | `LapTimer.update()` → `LapEvent`; `consider_record()` |
| Dinâmica | `control/vehicle_physics.py` | `compute_dynamic_steering()`, `update_calibration_sample()`, `finalize_calibration()`, `update_imu()` |
| Velocidade | `control/speed_planner.py` | `plan_speed()` → `SpeedPlan`; `describe_driving_state()`; `apply_proximity_braking()` |
| Anti-stuck | `control/recovery_fsm.py` | `RecoveryFSM.step()` → `RecoveryStep(command, final_speed, filtered_steer)` |
| RViz | `viz/markers.py` | funções que devolvem `Marker`/`MarkerArray`/`Path` |

Regra seguida na decomposição: **nenhum número mudou**. Os defaults dos dataclasses e as constantes dos módulos são os valores históricos; `control_loop` executa exatamente a mesma sequência (§4).

## 1. Estrutura do Nó

### Subscrições

| Tópico | Tipo | QoS | Callback | Atualiza |
|---|---|---|---|---|
| `/odom` | `Odometry` | depth 10 | `odom_callback` | `current_x/y/yaw/v`, `has_odom`, inicia cronômetro |
| `/lidar/points` | `PointCloud2` | `qos_profile_sensor_data` | `lidar_callback` | cones locais, perigos, mapa global, memória |
| `/sensors/proximity_scan` | `LaserScan` | sensor_data | `proximity_callback` | `proximity_zones` (10 setores) |
| `/imu/data` | `Imu` | sensor_data | `imu_callback` | `current_ax/ay/wz` → `physics.update_imu` |
| `/joint_states` (v2.1) | `JointState` | sensor_data | `joint_state_callback` | `measured_steer` (equivalente Ackermann de `steer_fl/fr_joint`) para a calibração de $K_{us}$ |

### Publicadores

`/cmd_vel` (Twist) + 10 tópicos `/racing/*` de visualização (tabela completa no hub).

### Timers

| Timer | Período | Método |
|---|---|---|
| `control_timer` | 33 ms (30 Hz) | `control_loop` |
| `telemetry_timer` | 1 s | `log_telemetry` (+ republica centerline e racing line) |

### Objetos compostos

```python
self.detector, self.cone_map, self.spatial_memory = ConeDetector(), GlobalConeMap(), SpatialMemory()
self.triangulator     = TrackTriangulator(cfg.min_track_width, cfg.max_track_width)          # 1.9 / 5.5
self.racing_optimizer = RacingLineOptimizer(cfg.track_half_width, cfg.racing_line_safety_margin)  # 1.80 / 1.05
self.physics          = VehiclePhysics(**vehicle params)                                     # 278 kg, 1.60 m, mu 1.35, 0.82
self.recovery         = RecoveryFSM(max_steer=cfg.vehicle.max_steer)                          # 0.44
self.lap_timer        = LapTimer(cfg.finish_radius, cfg.finish_rearm_radius, cfg.min_lap_time) # 2.5 / 5.0 / 12 s
self.racing_line      = None   # RacingLineFollower criado ao fim da volta 1
```

### Yaw a partir do quaternion

```python
siny_cosp = 2(q_w q_z + q_x q_y);  cosy_cosp = 1 − 2(q_y² + q_z²);  yaw = atan2(siny_cosp, cosy_cosp)
```

---

## 2. Modos de Operação

```mermaid
stateDiagram-v2
    [*] --> RECONHECIMENTO : has_odom
    RECONHECIMENTO --> OTIMIZANDO : cruza a linha após ≥12 s\n(otimizador em thread)
    OTIMIZANDO --> RACING_LINE : Future concluído
    OTIMIZANDO --> CORRIDA : otimizador lançou exceção
    RACING_LINE --> RACING_LINE : cada volta → lap_count++\nspeed_factor ↑
    CORRIDA --> CORRIDA : racing_speeds[lap]

    note right of RECONHECIMENTO
        v = 2,2 m/s (7,9 km/h)
        alvo = Delaunay/cones
        grava recorded_centerline (1 pt / 0,3 m)
        amostra K_us
    end note
    note right of RACING_LINE
        alvo = waypoint da racing line
        v = velocities[idx] × (1 + 0,08·min(2, lap−1))
        floor 2,4 m/s
    end note
    note right of CORRIDA
        fallback adaptativo
        retas 2,8/3,4/4,0 · curvas 1,9/2,1/2,3 m/s
    end note
```

| Modo | Quando | Fonte do alvo | Velocidade alvo | Piso em curva |
|---|---|---|---|---|
| `RECONHECIMENTO` | Volta 1 | Delaunay → fallback cones → centerline gravada | 2,2 m/s | 1,8 m/s |
| `OTIMIZANDO` (v2.1) | ~0,7 s após a V1 | igual ao reconhecimento, **sem** gravar centerline nem amostrar $K_{us}$ | 2,2 m/s | 1,8 m/s |
| `RACING_LINE` | Volta 2+ (normal) | waypoint da racing line a lookahead 2,1–3,0 m | perfil G-G × fator por volta | 2,4 m/s |
| `CORRIDA` | Volta 2+ se otimizador lançar exceção | igual ao reconhecimento | `racing_speeds[min(lap−1, 2)]` | `corner_speeds[...]` |
| `CRAWLING` (sub-estado) | pós-ré | centerline gravada, lookahead 2,4 | 1,2 m/s | 1,1 m/s |

> **Divergência documental:** o docstring do arquivo fala em 12/16/20 km/h e o README em "~12 km/h na Volta 2"; o código real usa 2,8/3,4/4,0 m/s = 10,1/12,2/14,4 km/h para o modo `CORRIDA`, e o modo `RACING_LINE` (o padrão) usa o perfil G-G com teto 3,8 m/s (13,7 km/h) × até 1,16 = **15,8 km/h**. Registrado em [🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas](../05%20-%20Analise%20%26%20Referencia/%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md).

---

## 3. Cronômetro de Voltas

```python
dist_to_start = hypot(x, y)
if dist_to_start < 2.5 and not crossed_finish_recently and x > -1.5:
    if lap_duration > 12.0:
        lap_count += 1  → transição de modo / registro de recorde
    lap_start_time = now; top_speed_lap = 0; crossed_finish_recently = True
elif dist_to_start > 5.0:
    crossed_finish_recently = False
```

* Linha de chegada = disco de raio 2,5 m centrado na origem do mundo (ponto de spawn), com **histerese**: precisa se afastar > 5 m para rearmar.
* `x > −1,5` evita contar quando o carro está chegando "por trás" em ré.
* Volta mínima de 12 s descarta falsos positivos no arranque.
* `crossed_finish_recently` começa `True` para não contar a largada.
* Registra `best_lap_time` e velocidade máxima da volta; imprime "⭐ NOVO RECORDE!".

Na transição da Volta 1 o nó finaliza a calibração de $K_{us}$, submete `generate_optimal_racing_line(cópia da centerline)` a um `ThreadPoolExecutor(1)` e entra em `OTIMIZANDO`; a cada ciclo checa `future.done()` e, ao concluir (`on_racing_line_ready`), cria o `RacingLineFollower`, publica `/racing/optimal_line` e `/racing/centerline` e muda para `RACING_LINE`. Desde a v2.1 a linha de chegada é a **pose inicial** do carro (não a origem do mundo).

---

## 4. `control_loop` — Ordem de Operações (30 Hz)

```mermaid
flowchart TD
    S0["has_odom? senão return"] --> S1["update_spatial_memory()<br>(Camada 3)"]
    S1 --> S2["reset stuck_attempts se > 3,5 m do ponto preso"]
    S2 --> S3["Cronômetro de voltas"]
    S3 --> S4["update_delaunay_triangulation() → tri_pts"]
    S4 --> S5{"modo / recovery_state"}
    S5 -->|RACING_LINE & NORMAL| T1["calculate_racing_line_target()<br>→ tx, ty, target_speed"]
    S5 -->|CRAWLING| T2["fallback_recorded_target(2.4) · 1,2 m/s"]
    S5 -->|outros| T3["calculate_cone_target(tri_pts)<br>RECON: grava centerline"]
    T1 & T2 & T3 --> S6["κ = 2·ty / (tx²+ty²)  (Pure Pursuit)"]
    S6 --> S7["physics.compute_dynamic_steering → filtered_steer<br>RECON: update_calibration_sample"]
    S7 --> S8["Antecipação de curvatura à frente<br>(racing line ou Delaunay) → κ_ahead, d_ahead"]
    S8 --> S9["corner_v = clamp(get_corner_speed_limit(κ_ahead))<br>compute_trail_braking → v_phys"]
    S9 --> S10["final_speed = f(modo, severidade, v_phys)"]
    S10 --> S11["driving_state_str (telemetria)"]
    S11 --> S12["Anti-stuck FSM (pode publicar e return)"]
    S12 --> S13["Frenagem proativa por proximidade/perigo"]
    S13 --> S14["publish /cmd_vel(final_speed, filtered_steer)"]
    S14 --> S15["markers: target, perceived_path, trail"]
```

### 4.1 Pure Pursuit

Com o alvo $(t_x, t_y)$ no frame do carro e $l_d^2 = t_x^2 + t_y^2$:

$$\kappa = \frac{2\, t_y}{l_d^2}$$

É a curvatura do arco que passa pela origem tangente ao eixo $x$ e pelo alvo. Convertida em esterço $\delta$ por `compute_dynamic_steering` (Ackermann + $K_{us}$ + yaw FB + slew). **Publicação (v2.1):** `publish_cmd(v, δ)` envia `angular.z = v·tan(δ)/L` (taxa de guinada, semântica do `Twist` e do plugin Gazebo); com $v = 0$ envia $\pm1$ para pré-esterçar parado. Ver [📚 Glossario FSD e Fundamentos Matematicos do Piloto Autonomo > Pure Pursuit](../05%20-%20Analise%20%26%20Referencia/%F0%9F%93%9A%20Glossario%20FSD%20e%20Fundamentos%20Matematicos%20do%20Piloto%20Autonomo.md#pure-pursuit).

### 4.2 Lookahead adaptativo

| Modo | Fórmula | Faixa |
|---|---|---|
| Cones/Delaunay | $l_d = 1{,}8 + 0{,}15\,|v|$ | [2,1; 2,8] m |
| Racing line | $l_d = 1{,}8 + 0{,}16\,|v|$ | [2,1; 3,0] m |

Curto para chicanes, cresce com velocidade para suavizar.

### 4.3 Modulação de velocidade

Severidade de curva combinada:

$$\sigma = \max\!\Big(\min\big(1, \tfrac{\kappa_{pred}}{0{,}16}\big),\ \min\big(1, \tfrac{|\delta|}{0{,}44}\big)\Big)$$

| Modo | `final_speed` |
|---|---|
| `RACING_LINE` | $\max\big(v_{min,c},\ \min(v_{alvo}, v_{phys}) \cdot (1 - 0{,}10\,\sigma^{1{,}3})\big)$ |
| Recon / Corrida | $\max\big(v_{min,c},\ \min(v_{alvo}, v_{phys}) - 0{,}35\,(v_{alvo} - v_{min,c})\,\sigma^{0{,}9}\big)$ |
| `in_recovery` (sem cones, seguindo centerline) | 1,3 m/s |

Onde $v_{phys}$ vem de `compute_trail_braking` se $\kappa_{ahead} > 0{,}04$ (R < 25 m), senão $v_{phys} = v_{alvo}$.

### 4.4 Antecipação de curvatura

* **Racing line:** `get_racing_line_upcoming_curvature` varre até 35 waypoints (~7,5 m) e devolve $\kappa_{max}$ e a distância em arco até ele.
* **Delaunay:** `estimate_upcoming_curvature` pega 3 pontos (início, meio, fim) da centerline entre 1 e 6,5 m e calcula curvatura de Menger; fallback para o $\kappa$ do próprio alvo se a estimativa for ~0.

---

## 5. Seguimento da Racing Line (`calculate_racing_line_target`)

1. **Waypoint mais próximo** com busca **localizada**: janela de 35 índices começando 5 atrás do último (`last_racing_line_idx`), evitando "saltar" para o outro lado do oval quando as retas ficam paralelas a 24 m. Na primeira chamada, `argmin` global.
2. Avança acumulando arco até $\ge l_d$ ⇒ `target_idx`.
3. $v_{alvo} = $ `velocities[target_idx]` × `speed_factor`, com `speed_factor = 1 + 0,08·min(2, lap_count − 1)` (V2 ×1,00 · V3 ×1,08 · V4+ ×1,16).
4. Transforma o waypoint global para o frame do carro; se $t_x < 0{,}6$ (alvo ao lado/atrás), força $t_x = \max(0{,}8,\ 0{,}5\,\|t\|)$ para manter o Pure Pursuit bem-posto.
5. **Guardião de cones laterais:** cones esquerdos com $0{,}35 < l_x < 2{,}5$ e $l_y < 0{,}65$ empurram $t_y$ para a direita em $\max(0{,}08,\ 0{,}45(0{,}65 - l_y))$; simétrico à direita.
6. **Desvio de perigo frontal:** se o primeiro perigo está em $0{,}35 < h_x < 2{,}2$, $|h_y| < 0{,}45$, desloca $t_y$ para o lado oposto.

---

## 6. Alvo por Cones (`calculate_cone_target`)

Prioridade em cascata:

| # | Condição | Alvo |
|---|---|---|
| 1 | ≥ 2 pontos Delaunay com $x > 0{,}4$ | ponto cuja distância é mais próxima de $l_d$ (+ desvio de perigo) |
| 2 | cones dos dois lados em $0{,}5 < x < 7{,}5$ | se $|x_L - x_R| \le 1{,}8$: ponto médio do par; senão: cone mais próximo do lookahead deslocado 1,8 m para dentro |
| 3 | só esquerda | $(x_L,\ y_L - 1{,}8)$ |
| 4 | só direita | $(x_R,\ y_R + 1{,}8)$ |
| 5 | nada visível e centerline gravada > 10 pts | `fallback_recorded_target` (**`in_recovery = True`**) |
| 6 | nada | $(l_d, 0)$ — segue reto |

Nos casos 2–4 há desvio de perigo frontal com ganho maior ($\max(0{,}20,\ 0{,}70(0{,}95 - |h_y|))$, até 3,2 m).

`fallback_recorded_target(l_d)`: acha o índice mais próximo da centerline gravada (busca linear), avança `step = clip(round(l_d/0,3), 4, 14)` pontos, transforma para o frame local e força $t_x \ge 0{,}8$ se necessário.

---

## 7. Telemetria (1 Hz)

Formato em modo racing:

```
🏎️  [RACING LINE (V3)] Vel: 12.4 km/h | G-G: 0.41G (Lat: +0.38G) | Kamm: 37% | Kus: 2.1°/G | YawErr: +0.03 | CURVA / ÁPICE (0.38G lat)
```

Formato em reconhecimento/corrida:

```
[RECONHECIMENTO (V1)] Vel:  7.9 km/h | G: 0.12G | Kamm:  9% | Kus: 1.8°/G | FL:612N/FR:615N | ACELERAÇÃO EM RETA
```

`driving_state_str` é sintetizado por prioridade: recuperação → frenagem (trail/retilínea, com G de freio) → curva (saída/ápice) → reta.

---

## 8. Atributos de Estado (Referência Rápida)

| Grupo | Atributos |
|---|---|
| Pose | `current_x, current_y, current_yaw, current_v, has_odom` |
| IMU | `current_ax, current_ay, current_wz` |
| Modo | `mode, lap_count, recovery_state, in_recovery, filtered_steer` |
| Percepção | `local_left_cones, local_right_cones, frontal_hazards, last_lidar_time` |
| Mapa | `mapped_cones [(gx,gy,side)], persistent_cones {cell: (gx,gy,t,side)}, recorded_centerline, last_record_pos` |
| Racing line | `racing_line_pts, racing_line_vels, racing_line_curvs, has_racing_line, last_racing_line_idx` |
| Segurança | `proximity_zones{10}, stuck_timer_start, state_timer_start, escape_steer, stuck_attempts, stuck_origin_pos` |
| Cronômetro | `lap_start_time, best_lap_time, top_speed_lap, crossed_finish_recently` |
| Telemetria | `driving_state_str, braking_accel_used, trail_msg` |

---

## 9. Threading e Tempo Real

* Executor **single-threaded** (`rclpy.spin`): callbacks de sensores e o `control_loop` competem pela mesma thread. Carga estimada: LiDAR 10 Hz × ~1 ms + controle 30 Hz × ~0,5 ms (Delaunay + loops) — folga grande.
* Todos os tempos usam `self.get_clock()` com `use_sim_time` ⇒ o comportamento é invariante ao RTF do Gazebo.
* (v2) Todos os campos de `PilotConfig`/`VehicleParams` são declarados como parâmetros ROS e carregados de `config/pilot.yaml`; ganhos internos de algoritmo continuam como constantes nos módulos.

---

## Ver também

* [🛡️ Seguranca Multicamadas e Anti-Stuck FSD (Anel de Proximidade, Memoria Espacial e K-Turn)](%F0%9F%9B%A1%EF%B8%8F%20Seguranca%20Multicamadas%20e%20Anti-Stuck%20FSD%20%28Anel%20de%20Proximidade%2C%20Memoria%20Espacial%20e%20K-Turn%29.md) — passos S1, S12, S13
* [⚙️ Dinamica Veicular - Circulo de Kamm, K_us, Yaw Rate e Trail Braking (vehicle_physics.py)](%E2%9A%99%EF%B8%8F%20Dinamica%20Veicular%20-%20Circulo%20de%20Kamm%2C%20K_us%2C%20Yaw%20Rate%20e%20Trail%20Braking%20%28vehicle_physics.py%29.md) — passos S7, S9
* [📈 Otimizador de Racing Line por Curvatura Minima e Perfil G-G (racing_line_optimizer.py)](../03%20-%20Percepcao%20%26%20Planejamento/%F0%9F%93%88%20Otimizador%20de%20Racing%20Line%20por%20Curvatura%20Minima%20e%20Perfil%20G-G%20%28racing_line_optimizer.py%29.md) — transição V1→V2
* [👁️ Visualizacao RViz2 e Camera Onboard com HUD (formula.rviz e camera_viewer.py)](../02%20-%20Modelo%20%26%20Simulacao/%F0%9F%91%81%EF%B8%8F%20Visualizacao%20RViz2%20e%20Camera%20Onboard%20com%20HUD%20%28formula.rviz%20e%20camera_viewer.py%29.md) — o que cada publisher desenha
* Controlador análogo do JetBot: 🏎️ Controlador de Corrida Autonoma (race_follower.py) · 🎯 Estimativa de Odometria e Contador de Voltas
