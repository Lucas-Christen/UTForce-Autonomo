# 🏎️ Formula Student Driverless (FSD) — Simulação ROS 2 & Piloto Autônomo

Simulação física e piloto autônomo de um protótipo Formula Student Driverless em **ROS 2 Jazzy** + **Gazebo Harmonic (gz-sim 8)**. Três pacotes ROS 2 com responsabilidades separadas:

| Pacote | Tipo | Conteúdo |
|---|---|---|
| `formula_description` | `ament_cmake` (só dados) | URDF/Xacro modular do carro, meshes STL binários, config do RViz |
| `formula_gazebo` | `ament_python` | mundo de cones (`track.sdf`), launch do Gazebo, ponte `ros_gz_bridge` (YAML), TF de odometria, simulador cinemático para RViz |
| `formula_autonomy` | `ament_python` | piloto autônomo: percepção LiDAR, Delaunay, racing line, dinâmica veicular, anti-stuck; parâmetros em YAML; 37 testes `pytest` |

## 📚 Documentação

A documentação técnica completa está em [`docs/`](docs/), uma cópia das notas do cofre Obsidian do projeto:

- **Comece por aqui:** [Visão Geral](docs/%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md), com o mapa de todas as notas.
- **Comandos prontos** (pistas, missões, planejador FSD, cor pela câmera, testes): [Comandos de Execução](docs/01%20-%20Arquitetura%20%26%20Setup/%E2%8C%A8%EF%B8%8F%20Comandos%20de%20Execucao%20-%20Pistas%2C%20Missoes%20e%20Testes.md).
- **Instalação e troubleshooting:** [Setup e Execução](docs/01%20-%20Arquitetura%20%26%20Setup/%F0%9F%9A%80%20Setup%20e%20Execucao%20da%20Simulacao%20FSD%20%28ROS%202%20Jazzy%20%2B%20Gazebo%20Harmonic%29.md).

A pasta também abre como cofre no Obsidian. A fonte é o cofre: para atualizar `docs/` depois de editar as notas, rode `python3 tools/sync_vault_docs.py <pasta_do_cofre> --attachments <pasta_de_anexos>` (converte os links `[[...]]` em links Markdown).

---

## 📂 Estrutura

```
formula_student_driverless/
├── setup_workspace.sh              # bootstrap: ROS check → deps → symlink em ~/ros2_ws/src → colcon build
├── requirements.txt / requirements-dev.txt
├── docs/                          # documentação técnica (cópia do cofre Obsidian; ver 📚 Documentação)
├── tools/convert_stl_to_binary.py  # utilitário usado para converter os meshes ASCII → binário
│
├── formula_description/
│   ├── urdf/
│   │   ├── formula.urdf.xacro      # raiz: parâmetros + includes + instanciação das rodas
│   │   ├── materials.xacro · chassis.xacro · wheels.xacro
│   │   ├── sensors.xacro           # LiDAR 3D, câmera, anel de proximidade, IMU (links + <gazebo><sensor>)
│   │   └── gazebo_plugins.xacro    # AckermannSteering, OdometryPublisher, JointStatePublisher, atrito
│   ├── meshes/*.stl (binário, 7,8 MB)
│   └── rviz/formula.rviz
│
├── formula_gazebo/
│   ├── launch/gazebo.launch.py     # Gazebo + spawn + bridge + odom_to_tf + RViz  (args: rviz, headless)
│   ├── launch/display.launch.py    # RViz-only com simulador cinemático
│   ├── config/bridge.yaml          # 8 tópicos gz ↔ ROS 2
│   ├── worlds/track.sdf            # oval de 76 cones
│   └── formula_gazebo/{odom_to_tf,kinematic_car_sim}.py
│
└── formula_autonomy/
    ├── launch/pilot.launch.py · config/pilot.yaml
    ├── formula_autonomy/
    │   ├── config.py               # dataclasses de parâmetros + carregamento de parâmetros ROS
    │   ├── geometry.py             # quaternion→yaw, frames, curvatura, Pure Pursuit
    │   ├── perception/             # cone_detector · cone_map (mapa global + memória espacial) · proximity_ring
    │   ├── planning/               # track_triangulator · racing_line_optimizer · target_selector · lap_timer
    │   ├── control/                # vehicle_physics · speed_planner · recovery_fsm
    │   ├── viz/markers.py          # construtores de Marker/Path para o RViz
    │   └── nodes/                  # autonomous_pilot (orquestrador) · camera_viewer
    └── test/                       # 37 testes unitários (sem ROS/Gazebo)
```

---

## 🚀 Instalação (máquina nova, ROS 2 Jazzy instalado)

```bash
git clone <URL_DO_REPOSITORIO> formula_student_driverless
cd formula_student_driverless
./setup_workspace.sh
```

O script verifica o ROS 2, instala `numpy`/`scipy`, cria o symlink `~/ros2_ws/src/formula_student_driverless`, roda `rosdep` e compila os três pacotes com `colcon build --symlink-install`.

Para a câmera onboard (opcional): `sudo apt install ros-jazzy-cv-bridge python3-opencv`.

---

## ▶️ Execução

**Terminal 1 — simulação**
```bash
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
ros2 launch formula_gazebo gazebo.launch.py            # args: rviz:=false | headless:=true
```

**Terminal 2 — piloto autônomo**
```bash
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
ros2 launch formula_autonomy pilot.launch.py           # params_file:=<meu.yaml> | overlay:=<só as chaves alteradas>
```

**Pilha de localização do carro (contrato CAN) em vez do ground truth**
```bash
ros2 launch formula_gazebo gazebo.launch.py headless:=true rviz:=false localization:=ekf_can gnss_sigma:=1.5   # M8N; 0.05 = RTK
ros2 launch formula_autonomy pilot.launch.py overlay:=$(ros2 pkg prefix formula_autonomy)/share/formula_autonomy/config/pilot_overlay_gnss.yaml
```

**Opcionais**
```bash
ros2 run formula_autonomy camera_viewer                # HUD OpenCV da câmera frontal
ros2 launch formula_gazebo display.launch.py           # RViz sem Gazebo + teleop_twist_keyboard
```

**Testes unitários**
```bash
cd formula_autonomy && python3 -m pytest -q
```

---

## 🧠 O que o piloto faz

1. **Volta 1 (reconhecimento, ~8 km/h):** detecta cones na nuvem do LiDAR 3D (filtro de altura + clusterização KD-Tree), triangula a pista por **Delaunay** (arestas azul↔amarelo → linha central), segue por **Pure Pursuit** com lookahead adaptativo, grava a trajetória e mapeia os cones. Estima online o gradiente de subesterço $K_{us}$.
2. **Transição:** otimiza a linha gravada por **curvatura mínima** (L-BFGS-B, gradiente analítico, deslocamento lateral ≤ 0,75 m) e gera o perfil de velocidade **G-G** (backward/forward pass).
3. **Voltas 2+ (racing line):** segue os waypoints ótimos com esterço físico — Ackermann + $K_{us}\,a_y$ + PD de taxa de guinada (IMU) + slew rate de 450°/s — e modula a velocidade pelo **círculo de Kamm** com **trail braking**. Agressividade cresce por volta (×1,00 / ×1,08 / ×1,16).
4. **Segurança:** anel de proximidade de 10 setores a 14 cm do solo, memória espacial de cones no ponto cego, frenagem proativa e FSM anti-stuck em 3 fases (ré com K-turn → parada com gap finding → reaceleração guiada).

Todos os parâmetros (velocidades, lookahead, geometria do veículo, cronômetro) estão em `formula_autonomy/config/pilot.yaml`.

---

## 📡 Interface ROS 2

| Tópico | Tipo | Direção |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` (`linear.x` m/s, `angular.z` **rad/s**) | piloto → Gazebo (`AckermannSteering`) |
| `/odom` | `nav_msgs/Odometry` | Gazebo (ground truth, 50 Hz) → piloto |
| `/lidar/points` | `sensor_msgs/PointCloud2` | LiDAR 360×24 @ 10 Hz |
| `/sensors/proximity_scan` | `sensor_msgs/LaserScan` | anel 180 feixes @ 20 Hz |
| `/imu/data` | `sensor_msgs/Imu` | 100 Hz |
| `/camera/image_raw` | `sensor_msgs/Image` | 640×360 @ 15 Hz |
| `/joint_states` | `sensor_msgs/JointState` | Gazebo → RSP e piloto (esterço medido p/ calibração) |
| `/vehicle/wheel_speeds`, `/vehicle/steering_angle` | `Float32MultiArray` [fl,fr,rl,rr] m/s, `Float32` rad | contrato CAN (`vehicle_sensor_adapter` no sim; bridge CAN no carro) |
| `/imu/data_raw`, `/imu/data_fused` | `sensor_msgs/Imu` | BNO085 bruto (gyro) e fundido (yaw absoluto) — contrato CAN |
| `/gps/fix`, `/gps/vel` | `NavSatFix`, `TwistWithCovarianceStamped` | NEO-M8N (ou RTK) 10 Hz — contrato CAN |
| `/odom_wheel/measured`, `/odometry/gps`, `/odometry/local`, `/odometry/landmarks` | `nav_msgs/Odometry` | entradas do `ekf_global` (rodas, GNSS em ENU, EKF local, pose por landmarks do piloto) |
| `/vehicle/slip`, `/localization/ate` | `Bool`, `Float32` | patinagem detectada (rodas × GNSS Doppler); erro de pose vs ground truth (só no sim) |
| `/clock` | — | Gazebo → ROS |
| `/racing/*` | `Path` / `Marker(Array)` | visualização no RViz |

---

## 🧪 Ferramentas de teste e pistas

```bash
tools/integration_test.sh --duration 240 --min-laps 2            # Gazebo headless + piloto → .integration/<ts>/summary.json
tools/integration_test.sh --world autocross_a --duration 330     # outra pista
tools/integration_test.sh --gazebo-args "localization:=ekf"      # EKF (robot_localization) + GNSS RTK simulado direto
tools/record_ekf_bag.sh --gazebo-args "localization:=ekf_can gnss_sigma:=1.5" --pilot-args "overlay:=<pilot_overlay_gnss.yaml>"   # pilha do carro + bag
python3 tools/analyze_ekf_bag.py .integration/bags/<run>/bag       # janelas de erro, gaps, resíduos GNSS, início da divergência
tools/kus_ab_study.sh --runs 2 --duration 150                    # A/B do estimador de K_us com telemetria
ros2 run formula_gazebo gen_track --layout autocross_a --out-dir formula_gazebo/worlds   # oval | autocross_a | skidpad | acceleration
python3 tools/analyze_tracking.py <telemetria.csv> <pilot.log>   # atraso do atuador, saturação do FB, erro lateral
```

Args do `gazebo.launch.py`: `rviz`, `headless`, `world`, `localization` (`ground_truth`|`ekf`|`ekf_can`), `gnss_sigma`, `gnss_dropout`, `scoring`. Parâmetros do piloto em `pilot.yaml` (sobrescreva com `overlay:=`): `kus_estimator`, `vehicle.steer_lead_time`, `friction.*`, `curvature_*`, `centerline_smoothing_window`, `gnss_velocity_topic`, `use_landmark_correction` + `landmark_output` (`offset`|`ekf`) + `landmark_gate*`, `use_camera_color`, `mission`, `recovery_safe_stop_latch`, `telemetry_csv`.

## 📝 Histórico

* **v2.5 (2026-09-17) — P9, precisão de cone com GNSS não-RTK:** três abordagens implementadas e medidas em bag/telemetria (σ 1,5 m). (a) landmarks → EKF (`landmark_output: ekf`, `/odometry/landmarks` como `odom2`, associação iterativa ciente do lado, gate adaptativo, dedupe do mapa): **descartado** — com ~1 cone visível por lado e mapa de 0,6 m de erro a associação é ambígua e medidas erradas de 2 m arrastam o EKF; (b) restrição de corredor (`corridor_constraint`): insuficiente sozinha; (c) voltas 2+ dirigidas pela percepção (`racing_target_source: perception`: cones vistos + offset lateral/velocidade da racing line) + memória espacial por dead reckoning (`spatial_memory_frame`) + gate do anel no FSM contra perigos fantasmas. Infra: `pilot.launch.py overlay:=`, `config/pilot_overlay_gnss.yaml`, `tools/analyze_landmark_bag.py`, scripts abortam se já há `gz sim`. Resultado (σ 1,5 m): melhor corrida 3 voltas com 2 anti-stuck e ATE 0,67 m (antes: 1 volta, 3–17 anti-stuck); a V1 ainda perde a pista em ~45 % das corridas (cone único externo em curva + fallback dependente da pose) — próximo passo é um fallback livre de pose (curvatura do giroscópio). Baseline ground truth inalterado: 6 voltas em 240 s, 46,2 s, 0 anti-stuck. Detalhes na nota do vault `🔗 Plano Sim-para-Carro (v2.4)`, seção P9.

* **v2.4 (2026-09-16) — pilha sim → carro sobre o contrato CAN:** `vehicle_sensor_adapter` publica os tópicos da telemetria do carro (rodas TLE4922, BNO085, NEO-M8N, AS5600); `wheel_odometry --source can_like` com detector de patinagem; `gnss_enu` (NavSatFix → ENU; substitui o `navsat_transform_node`, que devolvia (0,0)); EKF em dois estágios (`ekf_local` odom→base, `ekf_global` map→odom) via `localization:=ekf_can gnss_sigma:=… gnss_dropout:=…`; centerline suavizada antes da reamostragem (`centerline_smoothing_window`); anti-stuck usa `min(v_odom, v_gnss)` e enxerga patinagem. Validado com 5 bags: RTK 3 voltas ATE 0,05→0,21 m; M8N (σ 1,5 m) estável em 0,7 m mas colide na volta 2 (margem ao cone ≈ 0,75 m) → motivou o P9.

* **v2.3 (2026-09-16) — localização estável:** `wheel_odometry` (velocidade medida via `/joint_states`), `gnss_sim` (RTK simulado, `gnss_sigma`/`gnss_dropout`) fundido no EKF, `record_ekf_bag.sh` + `analyze_ekf_bag.py`. Causa raiz da divergência do EKF achada no bag: patinagem das rodas com o carro travado num cone — odometria de rodas sozinha é inobservável a isso; com GNSS o erro fica em 0,05 m (máx 0,17 m em 300 s).

* **v2.2 (2026-09-16) — roadmap P0–P5:** teste de integração versionado + CI; telemetria e estudo A/B (atraso do atuador ≈ 0,6 s medido; `kus_estimator: vehicle` vira padrão); gerador de pistas FS (4 layouts + cones dinâmicos) e `world:=`; envelope de aderência único e limiares de curvatura parametrizados; localização por `robot_localization` (`localization:=ekf`) + correção por landmarks (`use_landmark_correction`); cor via câmera (`use_camera_color`); missões FS, EBS com latch e `scorer` de cones derrubados. Detalhes e resultados em `.integration/validation/` e na nota de registro no vault.

* **v2.1 (2026-09-16) — correções de comportamento:**
  * `/cmd_vel.angular.z` agora é **taxa de guinada** (Twist padrão) em piloto, simulador cinemático e HUD; antes carregava o ângulo de volante e o plugin `AckermannSteering` esterçava $v/L$ vezes mais que o pretendido.
  * $K_{us}$ calibrado com o esterço **medido** em `/joint_states` (equivalente Ackermann), não com o comando. Modo padrão `kus_estimator: tracking_trim` (K_us como trim de rastreamento, comprovado em A/B); modo `vehicle` (curvatura realizada) disponível para estudo — piora o rastreamento nesta simulação.
  * Curvatura de Menger exata (antes devolvia ≈ 2/R).
  * Otimizador de racing line: custo normalizado pelo espaçamento real (mede curvatura, não comprimento), gradiente analítico verificado, `ftol`/`maxiter` corretos; roda em thread (modo `OTIMIZANDO`) — antes a linha "ótima" coincidia com a centerline.
  * `odom_to_tf` não publica mais TFs estáticas duplicadas dos sensores (frames com dois pais).
  * Anti-stuck ganhou `SAFE_STOP` após `recovery_max_attempts`; linha de chegada relativa à pose inicial; `skip_nans=True`.

* **v2.0 (2026-09-16):** reestruturação em 3 pacotes; `autonomous_pilot.py` (1.400 linhas) decomposto em módulos testáveis; URDF modular; parâmetros em YAML; bridge em YAML; meshes binários; 31 testes. **Comportamento do piloto preservado** — correções de bugs conhecidos ficam para a próxima etapa.
* **v1.0:** pacote único `formula_description` com scripts em `scripts/`.
