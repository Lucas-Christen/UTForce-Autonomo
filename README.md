# 🏎️ Formula Student Driverless (FSD) — Simulação ROS 2 & Piloto Autônomo

Simulação física e piloto autônomo de um protótipo Formula Student Driverless em **ROS 2 Jazzy** + **Gazebo Harmonic (gz-sim 8)**. Três pacotes ROS 2 com responsabilidades separadas:

| Pacote | Tipo | Conteúdo |
|---|---|---|
| `formula_description` | `ament_cmake` (só dados) | URDF/Xacro modular do carro, meshes STL binários, config do RViz |
| `formula_gazebo` | `ament_python` | mundo de cones (`track.sdf`), launch do Gazebo, ponte `ros_gz_bridge` (YAML), TF de odometria, simulador cinemático para RViz |
| `formula_autonomy` | `ament_python` | piloto autônomo: percepção LiDAR, Delaunay, racing line, dinâmica veicular, anti-stuck; parâmetros em YAML; 37 testes `pytest` |

---

## 📂 Estrutura

```
formula_student_driverless/
├── setup_workspace.sh              # bootstrap: ROS check → deps → symlink em ~/ros2_ws/src → colcon build
├── requirements.txt / requirements-dev.txt
├── docs/preview_formula_sensors.png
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
ros2 launch formula_autonomy pilot.launch.py           # params_file:=<meu.yaml> para outra configuração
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
| `/clock` | — | Gazebo → ROS |
| `/racing/*` | `Path` / `Marker(Array)` | visualização no RViz |

---

## 🧪 Ferramentas de teste e pistas

```bash
tools/integration_test.sh --duration 240 --min-laps 2            # Gazebo headless + piloto → .integration/<ts>/summary.json
tools/integration_test.sh --world autocross_a --duration 330     # outra pista
tools/integration_test.sh --gazebo-args "localization:=ekf"      # EKF (robot_localization) no lugar do ground truth
tools/kus_ab_study.sh --runs 2 --duration 150                    # A/B do estimador de K_us com telemetria
ros2 run formula_gazebo gen_track --layout autocross_a --out-dir formula_gazebo/worlds   # oval | autocross_a | skidpad | acceleration
python3 tools/analyze_tracking.py <telemetria.csv> <pilot.log>   # atraso do atuador, saturação do FB, erro lateral
```

Args do `gazebo.launch.py`: `rviz`, `headless`, `world`, `localization` (`ground_truth`|`ekf`), `scoring`. Parâmetros novos do piloto em `pilot.yaml`: `kus_estimator`, `vehicle.steer_lead_time`, `friction.*`, `curvature_*`, `use_landmark_correction`, `use_camera_color`, `mission`, `recovery_safe_stop_latch`, `telemetry_csv`.

## 📝 Histórico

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
