---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "05 - Análise & Referência"
topico: "Revisão técnica: pontos fortes, divergências, riscos e roadmap"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - code-review
  - debito-tecnico
  - roadmap
  - driverless
  - ros2
---

# 🔍 Análise Crítica do Projeto FSD — Inconsistências, Riscos e Melhorias Sugeridas

> Resultado da leitura integral do projeto em 2026-09-16, atualizado após a **reestruturação v2.0** e a **fase de correções v2.1** do mesmo dia. Itens ✅ estão resolvidos (com a versão entre parênteses); os que restam são melhorias de médio prazo. Três achados vieram dos testes numéricos (§6b) e foram corrigidos na v2.1. Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## 0. Pontos Fortes

(v2 acrescenta: 3 pacotes com fronteiras claras, 14 módulos puros, 31 testes, parâmetros em YAML, URDF modular, meshes 5× menores — ver [🧱 Estrutura do Pacote formula_description (CMake, package.xml e setup_workspace.sh)](../01%20-%20Arquitetura%20%26%20Setup/%F0%9F%A7%B1%20Estrutura%20do%20Pacote%20formula_description%20%28CMake%2C%20package.xml%20e%20setup_workspace.sh%29.md).)

* **Separação limpa entre algoritmo e ROS:** `vehicle_physics.py`, `racing_line_optimizer.py` e `track_triangulator.py` são classes puras, testáveis fora do ROS.
* **Pipeline FSD completo** em um único pacote: percepção → Delaunay → racing line → controle físico → segurança. Cobre as etapas 1, 3 e 4 do diagrama canônico em 🤖 Sistemas Autonomos e Formula Driverless (falta SLAM real porque a odometria é ground truth).
* **Otimização correta e eficiente:** custo quadrático convexo com gradiente analítico vetorizado; converge em milissegundos.
* **Consciência de ponto cego** bem pensada: LiDAR alto + anel baixo + memória espacial.
* **Zero-config real:** `setup_workspace.sh` + `--symlink-install` permitem iterar em `.py`/`.xacro` sem rebuild.
* **Telemetria rica** (G-G, Kamm %, $K_{us}$, cargas por roda, estado de condução) facilita depuração por log.
* **Documentação inline** em português, com fórmulas nos docstrings.

---

## 1. Divergências README / Docstrings × Código

| Item | Documento diz | Código faz | Severidade |
|---|---|---|---|
| Velocidades por volta | README: "Volta 2 ~12 km/h, 3 ~16, 4+ ~20"; docstring idem | `racing_speeds = [2.8, 3.4, 4.0]` m/s = 10,1/12,2/14,4 km/h (modo CORRIDA); modo RACING_LINE usa perfil G-G com teto 3,8 m/s × fator até 1,16 ≈ 15,8 km/h | baixa (documental) |
| "RLS" para $K_{us}$ | "Mínimos Quadrados Recursivos" | LS acumulativo sem fator de esquecimento/covariância | baixa (nomenclatura) |
| "Câmera estéreo" | comentário do URDF | uma câmera mono 640×360 | baixa |
| "10 sensores de proximidade" | README / URDF | 10 pucks visuais + **1** `gpu_lidar` 360° | baixa (funcionalmente equivalente) |
| "GPS RTK virtual" | comentário | `OdometryPublisher` ground truth (sem ruído) | informativa |
| "Método 1" ativa $K_{us}$ "nas voltas rápidas" | README | $K_{us}$ já é usado no feedforward **desde a Volta 1** (valor nominal 0,0032); a calibração só congela o valor | baixa |
| Estrutura do repositório no README | omite `display.launch.py` | existe e funciona | baixa |
| `meshes/` "chassi, rodas, asas, bico" | README | 4 STLs: chassis, wheel, lidar, camera (asas e bico fazem parte do chassis.stl) | baixa |

---

## 2. Conflito de TF (dois pais para o mesmo frame) — ✅ resolvido na v2.1

`odom_to_tf` agora publica **apenas** `odom → base_footprint` (parâmetros `odom_topic`, `odom_frame`, `base_frame`). As 6 estáticas e os aliases `formula_car/...` foram removidos; os frames dos sensores vêm só do `robot_state_publisher`.

**Onde:** `odom_to_tf.py::publish_static_sensor_transforms` publica `base_footprint → {lidar_link, camera_link, proximity_sensor_link}`; `robot_state_publisher` publica `chassis_link → {os mesmos}`.

**Efeito:** tf2 aceita o último recebido; como as duas cadeias são numericamente idênticas, o erro é invisível no RViz, mas `view_frames` e `tf2_echo` podem alternar pais e o RViz emite *"TF_OLD_DATA"/repeated data* esporádico.

**Correção sugerida (mínima):** remover as 6 transformadas estáticas de `odom_to_tf.py`. Os aliases `formula_car/base_footprint/<sensor>` são desnecessários porque o xacro define `<gz_frame_id>` para cada sensor, fazendo o `header.frame_id` bridgeado ser `lidar_link`, `camera_link`, `proximity_sensor_link`. Se algum dia o frame escopado aparecer, o certo é publicar o alias como filho do frame **ROS correspondente** (`lidar_link → formula_car/base_footprint/lidar`, identidade), não de `base_footprint`.

Severidade: **média** (débito técnico, sem impacto funcional hoje).

---

## 3. Dependências Não Declaradas — ✅ resolvido na v2

Todas abaixo agora constam em `formula_gazebo/package.xml` ou `formula_autonomy/package.xml` (`cv_bridge`/`python3-opencv` como `exec_depend`).

| Dependência | Usada por | Falta em |
|---|---|---|
| `cv_bridge`, `python3-opencv` | `camera_viewer.py` | `package.xml`, `requirements.txt`, `setup_workspace.sh` |
| `sensor_msgs_py` | `autonomous_pilot.py` | `package.xml` (vem com `sensor_msgs`, mas declarar é boa prática) |
| `rosgraph_msgs` | bridge `/clock` | `package.xml` |
| `launch`, `launch_ros`, `ament_index_python`, `xacro` (Python) | launches | `xacro` está; os demais não |
| `tf2_tools`, `teleop_twist_keyboard` | uso manual | opcional (`<test_depend>`/README) |

Severidade: **média** para `cv_bridge` (o nó falha ao iniciar em máquina limpa); baixa para os demais (`rosdep` já os traz via `ros-jazzy-desktop`).

---

## 4. Semântica de `angular.z` no `/cmd_vel` — ✅ resolvido na v2.1

Agora **todos** os componentes tratam `angular.z` como taxa de guinada (rad/s), o padrão do `Twist` e do plugin: o piloto converte com `steer_to_yaw_rate(v, δ, L)` = $v\tan\delta/L$ em `publish_cmd()` (com $v=0$ envia $\pm1$ para pré-esterçar até o batente, explorando o clamp de raio mínimo do plugin); o simulador cinemático e o HUD invertem com `yaw_rate_to_steer`. A calibração de $K_{us}$ passou a usar o esterço **medido** (`/joint_states`, `ackermann_equivalent_steer`). Texto original do problema mantido abaixo para referência.

Três interpretações coexistem:

| Componente | Interpreta `angular.z` como |
|---|---|
| `autonomous_pilot.py` | ângulo de volante $\delta$ em rad (publica `filtered_steer`) |
| `car_controller.py` | fração do batente (× 0,45) — compatível com teleop ±1 |
| plugin `gz::sim::systems::AckermannSteering` | **taxa de guinada desejada** $\omega$ (rad/s); converte em esterço por $\delta = \arctan(L\omega/v)$ |

Na faixa de operação (v ≈ 2–4 m/s, δ ≤ 0,44) a diferença entre "δ" e "ω" é um fator $v/L$ ≈ 1,3–2,5×, ou seja, o carro esterça **mais** do que o piloto pretende em velocidades acima de 1,6 m/s e **menos** abaixo. O laço de yaw-rate da IMU e o Pure Pursuit compensam parcialmente (por isso funciona), mas o feedforward $K_{us}$ e o estimador ficam contaminados — e a calibração de $K_{us}$ aprende, em parte, esse fator de escala em vez do subesterço real.

**Correção sugerida:** publicar $\omega = v \cdot \tan(\delta)/L$ em `angular.z` (ou trocar o plugin para receber ângulo via tópico de junta). Severidade: **média-alta** para a fidelidade física; **baixa** para "o carro completa a volta".

> Verificar no código-fonte do plugin da versão instalada (gz-sim 8) antes de alterar: a semântica de Twist do `AckermannSteering` é `linear.x` + `angular.z` como velocidade angular, análoga ao `DiffDrive`.

---

## 5. Código Morto e Parâmetros Não Usados

✅ na v2: `joint_state_broadcaster.py` removido; imports/argumentos não usados dos launches e `-Wall` do CMake eliminados; `numpy` não usado removido de `vehicle_physics.py`. Permanecem (preservação de comportamento): `steer_current`, `wz_imu`, `mu_current`, `K_us_calibrated`, `tri_widths` (agora `_tri_widths`), frames ópticos.

| Item | Local | Observação |
|---|---|---|
| ~~`joint_state_broadcaster.py`~~ | — | ✅ removido |
| `steer_current` | `VehiclePhysics.compute_dynamic_steering` | parâmetro recebido e ignorado |
| `wz_imu`, `current_v` (parcial) | `update_calibration_sample`, `update_imu` | recebidos e não usados |
| `mu_current` | `VehiclePhysics` | nunca atualizado (sempre = `mu_base`) |
| `K_us_calibrated` | `VehiclePhysics` | setado, nunca lido |
| `braking_accel_used` | piloto | armazenado, nunca lido |
| `tri_widths` | `control_loop` | retornado e descartado |
| `lidar_laser_frame`, `camera_optical_frame` | URDF | frames preparatórios não usados pelo Gazebo |
| ~~`DeclareLaunchArgument`, `LaunchConfiguration`~~ | `display.launch.py` | ✅ removidos |
| ~~`-Wall -Wextra -Wpedantic`~~ | CMake | ✅ removidos |

---

## 6. Fragilidades de Lógica

1. ✅ (v2.1) **Cronômetro dependente da origem do mundo.** `LapTimer.start(now, x, y, yaw)` fixa a linha de chegada na primeira pose de `/odom`; a condição "chegando pela frente" usa a projeção no eixo longitudinal inicial.
2. ✅ (v2.1) **Anti-stuck sem estado terminal.** `RecoveryFSM` entra em `SAFE_STOP` (carro parado, log de erro) quando `stuck_attempts > recovery_max_attempts` (3); após `recovery_safe_stop_duration` (5 s) zera as tentativas e volta a `NORMAL` — na simulação não há operador para rearmar.
3. ✅ (v2.1) **Otimização bloqueante no callback.** Roda em thread (`ThreadPoolExecutor(1)`), modo `OTIMIZANDO` enquanto espera.
4. **Sem tracking temporal de cones.** Cada scan reclassifica do zero; um falso positivo isolado pode virar "perigo frontal" por um ciclo e provocar freada.
5. **Rotulagem de lado por sinal de $y$** falha se o carro estiver > 45° desalinhado (após anti-stuck, por exemplo). Cor da câmera resolveria.
6. **`estimate_upcoming_curvature`** usa apenas 3 pontos (início/meio/fim) — ruidoso; em pista com kink pode subestimar.
7. ⚠️ (v2.1, parcial) **Realimentação no estimador de $K_{us}$**: o piloto agora usa o esterço **medido** (`/joint_states`). A curvatura de referência ficou **configurável** (`kus_estimator`): `tracking_trim` (padrão) usa a curvatura alvo — $K_{us}$ vira um trim de rastreamento e sobe para 4–6,5 °/G; `vehicle` usa $\omega_z/v$ e identifica o veículo puro (≈ 0,3 °/G). O A/B de 5 corridas (§6c) mostrou que o modo físico **piora** o piloto; o padrão é o trim. Por que 0,6° de feedforward decide entre 0 e 16 colisões continua **em aberto**.
8. **Dois envelopes físicos divergentes** ($\mu$=1,10×0,65 no otimizador vs 1,35×0,82 online) — o offline é o teto efetivo, tornando $a_{max}$ do `VehiclePhysics` quase irrelevante nesta pista. Unificar via um único objeto de parâmetros.
9. **Massa 271 vs 278 kg**, bitola traseira 1,25 vs 1,22 — pequenas, mas mostram parâmetros duplicados em 4 lugares (URDF, plugin, `VehiclePhysics`, `car_controller`). Centralizar em um YAML de parâmetros ROS.
10. ✅ (v2.1) **`read_points_numpy` com NaN**: `skip_nans=True` explícito.
11. **`ros_gz_sim create` sem espera** pelo mundo — em máquinas lentas pode logar erro na primeira tentativa (tem retry interno, então é cosmético).

---

## 6b. Achados dos Testes Numéricos (2026-09-16) — ✅ N1, N2 e N3 resolvidos na v2.1

* N3: `menger_curvature` e `compute_curvatures` usam a corda ($4A/(d_1 d_2\,\text{chord})$); teste exige erro < 1e-6 num círculo.
* N1+N2: `RacingLineOptimizer.build_cost_and_grad` minimiza $\sum \kappa_i^2$ com $\kappa_i = \|d2_i\|/s_i^2$ e $s_i$ = espaçamento **real** dos pontos deslocados; gradiente analítico (erro FD < 1e-5); `ftol=1e-12`, `gtol=1e-9`, `maxiter=2000` (~1.800 iterações, 0,7 s para 218 pontos). Num círculo a linha vai a $R+0{,}75$; na oval o pico de curvatura cai (0,0868 → 0,0820) e a linha abraça o lado externo — que **é** o ótimo de curvatura mínima para uma curva de 180° entre retas paralelas (o arco máximo que cabe tem raio igual ao externo). Como o solver leva ~0,7 s, o nó roda a otimização em `ThreadPoolExecutor` no modo `OTIMIZANDO` (velocidade de reconhecimento, sem gravar centerline) e troca para `RACING_LINE` quando o `Future` termina.

Tabela original:

| # | Achado | Evidência | Impacto | Correção sugerida |
|---|---|---|---|---|
| N1 | **Otimizador de racing line praticamente não otimiza.** `ftol=1e-5` é relativo a $\max(|J|,1)$; com $J \approx 0{,}2$ o L-BFGS-B para após ~8 iterações | pista oval: $|\alpha|_{max} = 2{,}6$ cm, média 0,5 cm (limite permitido 75 cm) | racing line ≈ centerline; ganho de "out-in-out" inexistente | escalar $J$ (dividir por $\Delta s^4$ ou usar `ftol=1e-12`/`gtol`), mais iterações |
| N2 | **Custo de segunda diferença sem normalização por arco favorece encurtar o caminho**, não reduzir curvatura | círculo R=12: $J(\alpha=+0{,}75\text{ p/ dentro}) = 0{,}211 < J(0) = 0{,}214 < J(-0{,}75\text{ p/ fora}) = 0{,}218$ | se N1 for corrigido sozinho, a linha vai **para dentro** das curvas | usar curvatura real $\kappa_i = \|d2_i\|/\Delta s_i^2$ com $\Delta s_i$ recalculado, ou formulação TUM (matrizes de spline) |
| N3 | **Fórmula de curvatura devolve ≈ 2/R.** `compute_curvatures`/`estimate_upcoming_curvature` usam $(d_1+d_2)/2$ no lugar da corda de Menger | círculo R=12: $\kappa = 0{,}1665$ vs $1/R = 0{,}0833$ (razão 1,998) | velocidades de curva subestimadas em $\sqrt{2}$ (mais conservador); cap 0,6 atingido cedo | trocar denominador por $d_1 d_2\,\text{chord}$ (Menger exato); revisar limiares 0,02/0,04/0,16 que foram ajustados sobre a escala errada |

O gradiente analítico do otimizador **está correto** (verificado por diferenças finitas em `test_racing_line_optimizer.py`). Os testes atuais documentam N1 e N3 como comportamento vigente e devem ser invertidos quando corrigidos.

---

## 6c. A/B do Estimador de $K_{us}$ (2026-09-16, Gazebo headless, mesma pista)

| Corrida | Estimador | $K_{us}$ final | Anti-stuck | V1 | Melhor volta |
|---|---|---|---|---|---|
| 1 (v2.0) | comando + κ alvo | 3,98 °/G | 0 | 66,0 s | 49,2 s |
| 2 (v2.1) | **medido + κ alvo** (`tracking_trim`) | 6,54 °/G | 0 | 65,8 s | **46,8 s** |
| 3 (v2.1) | medido + κ realizada (`vehicle`) | 0,36 °/G | 16 | 103 s | — |
| 4 (v2.1) | medido + κ realizada (`vehicle`) | 0,32 °/G | 12 | 77,4 s | 60,6 s |
| GUI (v2.1) | calibração desligada (1,8 °/G fixo) | 1,80 °/G | 0 | 65,9 s | 50,1 s |

Leitura: o veículo no DART é quase cinemático (subesterço real ≈ 0,3 °/G), mas o piloto **precisa** de esterço extra proporcional a $a_y$ para não tocar os cones internos na Volta 1 — ou seja, o termo $K_{us} a_y$ compensa atraso/dinâmica do atuador e do Pure Pursuit, não escorregamento de pneu. Nome honesto: *trim de rastreamento*. Investigação pendente: os avisos de anti-stuck agora incluem a posição $(x, y)$; próximo passo é traçar esterço comandado × medido × κ alvo nos pontos de colisão.

## 7. Roadmap Sugerido

> Planos detalhados por item (P0–P5) em [🗺️ Roadmap de Evolucao FSD - Planos de Implementacao (v2.2 a v3)](%F0%9F%97%BA%EF%B8%8F%20Roadmap%20de%20Evolucao%20FSD%20-%20Planos%20de%20Implementacao%20%28v2.2%20a%20v3%29.md).

### ✅ Feito na v2 (2026-09-16)

- [x] Reestruturar em `formula_description` / `formula_gazebo` / `formula_autonomy` (ament_python, `entry_points`).
- [x] Decompor `autonomous_pilot.py` em módulos puros; nó vira orquestrador.
- [x] Extrair constantes para dataclasses + `config/pilot.yaml` + parâmetros ROS.
- [x] URDF modular (6 xacros), bridge em YAML, meshes binários, `headless` no launch.
- [x] Declarar dependências ausentes; remover código morto.
- [x] 31 testes `pytest`; verificação de equivalência do URDF; integração headless.

### ✅ Feito na v2.1 (2026-09-16, correções de comportamento)

- [x] Remover as 6 TFs estáticas de `odom_to_tf` (§2).
- [x] `angular.z` = taxa de guinada em piloto, simulador cinemático e HUD (§4); $K_{us}$ com esterço medido.
- [x] N3: curvatura de Menger exata (limiares mantidos: com κ real, `kappa_ahead > 0,04` ⇒ R < 25 m, adequado).
- [x] N1 + N2: custo normalizado por arco, gradiente analítico, `ftol`/`maxiter`; otimização em thread.
- [x] `SAFE_STOP`; linha de chegada relativa à pose inicial; `skip_nans=True`.
- [x] README/docstrings alinhados; testes invertidos (37 passando).

### Curto prazo (pendente)

- [x] `git init` + primeiro commit (`0fd0862`, 2026-09-16).
- [ ] Reavaliar limiares de curvatura (`0,02`, `0,04`, `0,16`, caps `0,60`/`0,65`) e o fator `0,65` do perfil G-G agora que κ está na escala correta — a pista oval não exercita esses limites.
- [ ] Explicar o mecanismo do §6c (por que $K_{us}$ baixo causa colisões internas na V1) e, se for atraso do atuador, compensá-lo no controlador em vez de via $K_{us}$.

### Médio prazo (fidelidade)

- [ ] Unificar envelope físico entre otimizador e `VehiclePhysics` (um único objeto de parâmetros).
- [ ] Expor parâmetros do `ConeDetector`/`SpatialMemory` no YAML.
- [ ] Tracking temporal de cones; classificação por cor via câmera.

### Longo prazo (rumo ao carro real)

- [ ] Odometria realista: bridgear `/odom_wheel` + `/imu/data` → `robot_localization` EKF (🧭 Fusao Sensorial (EKF com Rodas, IMU e GPS) para Odometria Autonoma); adicionar ruído nos sensores gz.
- [ ] Classificação de cor via câmera (projeção dos clusters na imagem) e cones laranja para largada/parada.
- [ ] SLAM de cones (GraphSLAM/FastSLAM) para substituir o ground truth.
- [ ] Gerador de pistas (chicanes, skidpad, acceleration) reaproveitando 🗺️ Gerador Procedural de Circuitos Fechados (gen_track.py).
- [ ] Cones não-estáticos com penalidade de derrubada.
- [ ] Controle MPC ou Stanley no lugar do Pure Pursuit para velocidades > 8 m/s.
- [ ] Ponte para o hardware via CAN (🌉 Ponte CAN para ROS 2 (socketcan_bridge e Publicacao de Topicos)).

---

## 8. Métricas de Código

| Métrica | v1 | v2 |
|---|---|---|
| Pacotes ROS 2 | 1 | 3 |
| Arquivos (sem meshes) | 22 | ~56 |
| Linhas Python (produto) | 2.508 (piloto 1.400 = 56 %) | 2.809 (piloto 418 = 15 %; maior módulo 337) |
| Linhas de teste | 0 | ~520 (37 testes) |
| Arquivos Xacro | 1 (455 linhas) | 6 |
| Tamanho dos meshes | 39 MB (ASCII) | 7,8 MB (binário) |
| Parâmetros ROS declarados | 1 | 39 (`PilotConfig` + `VehicleParams`) |
| Dependências não declaradas | 4 grupos | 0 |

---

## Ver também

* Todas as notas técnicas do hub [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md)
* Padrões de engenharia do vault aplicáveis: 🧭 Manual Mestre de Padroes de Engenharia
