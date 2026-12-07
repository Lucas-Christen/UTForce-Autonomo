---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "01 - Arquitetura & Setup"
topico: "Arquitetura em 3 pacotes ROS 2 (v2), manifestos, build e script de bootstrap"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - ros2
  - ament-cmake
  - ament-python
  - colcon
  - rosdep
  - arquitetura
  - driverless
  - fsae
---

# 🧱 Estrutura do Repositório — 3 Pacotes ROS 2 (v2)

> Em 2026-09-16 o projeto foi **reestruturado**: o pacote único `formula_description` (ament_cmake com 8 scripts Python em `scripts/` e um nó de 1.400 linhas) virou três pacotes com responsabilidades separadas, módulos testáveis e parâmetros em YAML. **Comportamento do piloto preservado** — a correção dos bugs conhecidos é a etapa seguinte ([🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas](../05%20-%20Analise%20%26%20Referencia/%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md)). Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## 1. Por que reestruturar

| Problema no layout v1 | Consequência | Solução no v2 |
|---|---|---|
| `autonomous_pilot.py` com 1.400 linhas (percepção + planejamento + controle + FSM + markers + telemetria numa classe) | impossível testar partes isoladas; `control_loop` de 340 linhas | 14 módulos em `perception/`, `planning/`, `control/`, `viz/`; nó vira orquestrador de 418 linhas |
| `ament_cmake` sem C++, Python instalado como `PROGRAMS` + `sys.path.append` | sem `import`, sem `pytest`, sem `entry_points` | `ament_python` com `setup.py`, `console_scripts`, 31 testes |
| Descrição, simulação e autonomia no mesmo pacote | autonomia arrasta Gazebo; não roda no carro real | `formula_description` / `formula_gazebo` / `formula_autonomy` (padrão ROS) |
| ~100 constantes hard-coded, geometria repetida em 4 lugares | tuning exige editar código | `config.py` (dataclasses) + `config/pilot.yaml` + parâmetros ROS |
| URDF monolítico de 455 linhas | difícil localizar sensores/plugins | 6 arquivos xacro com `include` e propriedades compartilhadas |
| Meshes STL ASCII (39 MB) | repositório pesado, parse lento | STL binário (7,8 MB), conversão sem perda |
| Bridge como 8 strings no launch | ilegível | `config/bridge.yaml` (`config_file` do `parameter_bridge`) |
| Código morto (`joint_state_broadcaster.py`), pasta ≠ nome do pacote | confusão | removido; repositório contém os 3 pacotes |

---

## 2. Árvore de Arquivos (v2)

```
formula_student_driverless/                 ← repositório (symlink em ~/dev/ros2_ws/src/formula_student_driverless)
├── README.md · .gitignore · requirements.txt · requirements-dev.txt
├── setup_workspace.sh                      # bootstrap (ver §5)
├── docs/preview_formula_sensors.png
├── tools/
│   ├── convert_stl_to_binary.py            # utilitário que gerou os meshes binários
│   ├── integration_test.sh                 # (v2.2) Gazebo headless + piloto → summary.json (critérios de aceite)
│   ├── summarize_run.py                    # (v2.2) resumo JSON de uma corrida
│   ├── kus_ab_study.sh                     # (v2.2) A/B do estimador de K_us com telemetria
│   └── analyze_tracking.py                 # (v2.2) análise da telemetria CSV
├── .github/workflows/ci.yml                # (v2.2) pytest + pyflakes + colcon; smoke headless manual
│
├── formula_description/                    # ament_cmake — APENAS DADOS
│   ├── CMakeLists.txt · package.xml · model.config
│   ├── urdf/
│   │   ├── formula.urdf.xacro              # raiz: propriedades (wheelbase, raio, bitolas) + includes + rodas
│   │   ├── materials.xacro                 # 5 cores RViz
│   │   ├── chassis.xacro                   # base_footprint → base_link → chassis_link (230 kg)
│   │   ├── wheels.xacro                    # macros rear_wheel / front_wheel (kingpin virtual)
│   │   ├── sensors.xacro                   # LiDAR 3D, câmera, pucks + anel, IMU (links + <gazebo><sensor>)
│   │   └── gazebo_plugins.xacro            # AckermannSteering, OdometryPublisher, JointStatePublisher, atrito
│   ├── meshes/{chassis,wheel,lidar,camera}.stl   # binários
│   └── rviz/formula.rviz
│
├── formula_gazebo/                         # ament_python — SIMULAÇÃO
│   ├── package.xml · setup.py · setup.cfg · resource/formula_gazebo
│   ├── launch/gazebo.launch.py             # args: rviz (true) · headless (false)
│   ├── launch/display.launch.py            # RViz-only + simulador cinemático
│   ├── config/bridge.yaml · bridge_ekf.yaml · ekf.yaml   # (v2.2) ponte padrão / ponte p/ EKF / robot_localization
│   ├── worlds/track.sdf · oval · autocross_a · skidpad · acceleration · oval_dyn (.sdf + .yaml)   # (v2.2) gerados
│   └── formula_gazebo/
│       ├── odom_to_tf.py                   # nó odom_to_tf (só odom→base_footprint desde v2.1)
│       ├── kinematic_car_sim.py            # nó kinematic_car_sim (angular.z = taxa de guinada v2.1)
│       ├── track_generator.py              # (v2.2) `gen_track`: Catmull-Rom, R_min, cones FS, SDF+YAML
│       ├── localization_eval.py            # (v2.2) ATE /odom vs /ground_truth/odom
│       └── scorer.py                       # (v2.2) cones derrubados (mundos com --dynamic-cones)
│
└── formula_autonomy/                       # ament_python — AUTONOMIA (independente do simulador)
    ├── package.xml · setup.py · setup.cfg · resource/formula_autonomy
    ├── launch/pilot.launch.py              # arg: params_file
    ├── config/pilot.yaml                   # todos os parâmetros do piloto
    ├── formula_autonomy/
    │   ├── config.py                       # PilotConfig / VehicleParams + load_config_from_node
    │   ├── geometry.py                     # quaternion→yaw, frames, curvatura (Menger exata), Pure Pursuit, steer↔yaw-rate (v2.1)
    │   ├── perception/
    │   │   ├── cone_detector.py            # ConeDetector.detect(nuvem) → ConeDetection(status, left, right, hazards)
    │   │   ├── cone_map.py                 # GlobalConeMap (fusão a 1 m) · SpatialMemory (camada 3)
    │   │   └── proximity_ring.py           # compute_proximity_zones(LaserScan) → 10 setores
    │   ├── planning/
    │   │   ├── track_triangulator.py       # (movido, inalterado)
    │   │   ├── racing_line_optimizer.py    # (movido, inalterado)
    │   │   ├── target_selector.py          # select_cone_target · fallback_recorded_target · RacingLineFollower · estimate_upcoming_curvature
    │   │   └── lap_timer.py                # LapTimer / LapEvent
    │   ├── control/
    │   │   ├── vehicle_physics.py          # (movido, inalterado)
    │   │   ├── speed_planner.py            # plan_speed · describe_driving_state · apply_proximity_braking
    │   │   └── recovery_fsm.py             # RecoveryFSM (NORMAL→REVERSING→SCANNING→CRAWLING, SAFE_STOP v2.1)
    │   ├── viz/markers.py                  # funções puras → Marker/MarkerArray/Path
    │   └── nodes/
    │       ├── autonomous_pilot.py         # orquestrador (callbacks + ordem do control_loop)
    │       └── camera_viewer.py            # (movido, inalterado)
    └── test/                               # 38 testes pytest, sem ROS/Gazebo
        ├── test_geometry.py · test_vehicle_physics.py · test_racing_line_optimizer.py
        ├── test_track_triangulator.py · test_cone_detector.py · test_proximity_ring.py
        └── test_recovery_fsm.py · test_lap_timer_and_targets.py
```

---

## 3. Dependências entre Pacotes e Módulos

```mermaid
graph TD
    subgraph desc["formula_description (dados)"]
        URDF["urdf/*.xacro"] --> MESH["meshes/*.stl"]
        RVIZ["rviz/formula.rviz"]
    end
    subgraph gz["formula_gazebo"]
        GL["gazebo.launch.py"] --> URDF
        GL --> RVIZ
        GL --> WORLD["worlds/track.sdf"]
        GL --> BR["config/bridge.yaml"]
        GL --> OT["odom_to_tf"]
        DL["display.launch.py"] --> KS["kinematic_car_sim"]
        DL --> URDF
    end
    subgraph auto["formula_autonomy"]
        PL["pilot.launch.py"] --> YAML["config/pilot.yaml"] --> AP["nodes/autonomous_pilot"]
        AP --> CFG["config.py"]
        AP --> PER["perception/*"]
        AP --> PLAN["planning/*"]
        AP --> CTRL["control/*"]
        AP --> VIZ["viz/markers"]
        PER & PLAN & CTRL --> GEO["geometry.py"]
        PLAN --> SCIPY["scipy (Delaunay, minimize)"]
        PER --> KD["scipy KDTree"]
    end
    auto -. "só tópicos ROS" .-> gz
```

`formula_autonomy` **não depende** de `formula_gazebo` nem de `formula_description` — só de tópicos. É o que permite apontá-lo para o carro real (🌉 Ponte CAN para ROS 2 (socketcan_bridge e Publicacao de Topicos)) sem mudanças.

---

## 4. Manifestos

| Pacote | `build_type` | `depend` principais | Executáveis (`ros2 run`) |
|---|---|---|---|
| `formula_description` | `ament_cmake` | `xacro`, `robot_state_publisher`, `rviz2` (exec) | — |
| `formula_gazebo` | `ament_python` | `rclpy`, `nav_msgs`, `geometry_msgs`, `sensor_msgs`, `tf2_ros`; exec: `ros_gz_sim`, `ros_gz_bridge`, `rosgraph_msgs`, `formula_description` | `odom_to_tf`, `kinematic_car_sim` |
| `formula_autonomy` | `ament_python` | `rclpy`, `sensor_msgs`, `sensor_msgs_py`, `geometry_msgs`, `nav_msgs`, `visualization_msgs`, `python3-numpy`, `python3-scipy`; exec: `cv_bridge`, `python3-opencv` | `autonomous_pilot`, `camera_viewer` |

As dependências antes ausentes (`cv_bridge`, `sensor_msgs_py`, `rosgraph_msgs`, `launch*`) agora estão declaradas. `CMakeLists.txt` do description tem 12 linhas: só `install(DIRECTORY urdf meshes rviz)`.

---

## 5. `setup_workspace.sh` (v2)

```mermaid
flowchart TD
    A["1. /opt/ros/jazzy/setup.bash existe?"] --> B["2. numpy+scipy importáveis? senão pip / apt"]
    B --> C["3. remove symlink v1 src/formula_description<br>cria src/formula_student_driverless → repo"]
    C --> D["4. rosdep init/update/install (tolerante a offline)"]
    D --> E["5. rm build/install de formula_description v1<br>colcon build --symlink-install --packages-select (3 pacotes)"]
    E --> F["imprime comandos + como rodar pytest"]
```

* `set -euo pipefail`; `ROS2_WS` sobrescreve `~/dev/ros2_ws`.
* O `colcon` descobre os três `package.xml` recursivamente sob o symlink.
* `--symlink-install`: editar `.py`, `.xacro`, `.yaml`, `.rviz` **não exige rebuild** (exceto ao adicionar arquivos novos a `data_files`/`entry_points`).

---

## 6. Parâmetros (`config.py` + `pilot.yaml`)

`PilotConfig` e `VehicleParams` são dataclasses cujos defaults **são** os valores históricos. `load_config_from_node(node)` percorre os campos, chama `declare_parameter(nome, default)` e lê o valor — logo qualquer campo pode ser sobrescrito por YAML ou `--ros-args -p`. Campos aninhados do veículo usam prefixo `vehicle.` (ex.: `vehicle.wheelbase`).

Constantes internas de algoritmo (limiares do detector de cones, geometria dos setores do anel, ganhos do FSM) ficaram como dataclass/constantes nos próprios módulos — expostas ao YAML só quando fizer sentido calibrar.

---

## 7. Verificação da Reestruturação (2026-09-16)

| Verificação | Resultado |
|---|---|
| URDF v1 vs v2 processados pelo `xacro` | **idênticos** como conjunto de 63 elementos (ordem difere) |
| Meshes ASCII → binário | mesmo nº de triângulos (144.244 / 7.444 / 2.744 / 1.844) e bbox |
| `colcon build` dos 3 pacotes | OK (6 s) |
| `pytest` em `formula_autonomy` | 31 passed (v2.0) · 38 passed (v2.1) |
| `pyflakes` | limpo (1 aviso cosmético herdado em `camera_viewer.py`) |
| Import dos 3 launch files | OK (10 / 3 / 2 entidades) |
| Integração Gazebo headless + piloto | sensores nas taxas nominais; carro completa reconhecimento e entra em racing line (ver [🚀 Setup e Execucao da Simulacao FSD (ROS 2 Jazzy + Gazebo Harmonic)](%F0%9F%9A%80%20Setup%20e%20Execucao%20da%20Simulacao%20FSD%20%28ROS%202%20Jazzy%20%2B%20Gazebo%20Harmonic%29.md)) |

Backup do layout v1: `~/dev/pessoal/formula_student_driverless_backup_2026-09-16.tar.gz`.

---

## Ver também

* [🚀 Setup e Execucao da Simulacao FSD (ROS 2 Jazzy + Gazebo Harmonic)](%F0%9F%9A%80%20Setup%20e%20Execucao%20da%20Simulacao%20FSD%20%28ROS%202%20Jazzy%20%2B%20Gazebo%20Harmonic%29.md)
* [🌐 Launch do Gazebo, Ponte ros_gz_bridge e Arvore TF (gazebo.launch.py)](../02%20-%20Modelo%20%26%20Simulacao/%F0%9F%8C%90%20Launch%20do%20Gazebo%2C%20Ponte%20ros_gz_bridge%20e%20Arvore%20TF%20%28gazebo.launch.py%29.md)
* [🧠 Piloto Autonomo FSD - Control Loop, Modos de Volta e Pure Pursuit (autonomous_pilot.py)](../04%20-%20Controle%20%26%20Dinamica%20Veicular/%F0%9F%A7%A0%20Piloto%20Autonomo%20FSD%20-%20Control%20Loop%2C%20Modos%20de%20Volta%20e%20Pure%20Pursuit%20%28autonomous_pilot.py%29.md) — mapa dos módulos
* Pacote irmão: 🚀 Setup do Ambiente ROS 2 Jazzy, Gazebo Harmonic e Dependencias
