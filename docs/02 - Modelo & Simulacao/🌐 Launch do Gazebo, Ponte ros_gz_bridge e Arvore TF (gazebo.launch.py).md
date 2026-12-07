---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "02 - Modelo & Simulação"
topico: "Orquestração de processos, ponte gz↔ROS 2, tempo simulado e árvore de transformadas"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - ros2
  - launch
  - ros-gz-bridge
  - tf2
  - gazebo-harmonic
  - driverless
---

# 🌐 Launch do Gazebo, Ponte `ros_gz_bridge` e Árvore TF (`gazebo.launch.py`)

> Como os processos de `formula_gazebo/launch/gazebo.launch.py` sobem, como cada tópico atravessa a ponte (`config/bridge.yaml`), como o tempo simulado é propagado e como fica a árvore TF que o RViz consome. Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## 1. Sequência de Boot

```mermaid
sequenceDiagram
    autonumber
    participant L as ros2 launch
    participant GZ as gz sim -r track.sdf
    participant RSP as robot_state_publisher
    participant SP as ros_gz_sim create
    participant BR as parameter_bridge
    participant TF as odom_to_tf
    participant RV as rviz2

    L->>L: xacro.process_file(formula.urdf.xacro) → robot_desc (string XML)
    L->>L: SetEnvironmentVariable GZ_SIM_RESOURCE_PATH
    L->>GZ: ExecuteProcess (mundo formula_track, já rodando)
    L->>RSP: Node(robot_description=robot_desc, use_sim_time)
    L->>SP: Node create -name formula_car -world formula_track -string robot_desc -x 0 -y 0 -z 0.28 -Y 0
    SP->>GZ: serviço /world/formula_track/create (UserCommands)
    L->>BR: Node parameter_bridge config_file=bridge.yaml
    L->>TF: Node odom_to_tf_broadcaster
    L->>RV: Node rviz2 -d formula.rviz (IfCondition rviz)
    GZ-->>BR: /clock, /odom, sensores...
    BR-->>TF: /odom
    TF-->>RV: TF odom→base_footprint
    RSP-->>RV: TF base_footprint→...→sensores
```

Todos os nós são lançados **simultaneamente** (não há `TimerAction`/`OnProcessExit`). O `create` pode tentar spawnar antes do mundo estar pronto — na prática o `ros_gz_sim create` faz retry até o serviço aparecer.

---

## 2. Os 8 Componentes do Launch

| # | Ação | Executável | Parâmetros / argumentos | Papel |
|---|---|---|---|---|
| 0 | `DeclareLaunchArgument` ×2 | — | `rviz` (default `true`) · `headless` (default `false`) | liga/desliga RViz · servidor sem GUI |
| 1 | `SetEnvironmentVariable` | — | `GZ_SIM_RESOURCE_PATH = <pkg_parent>:<pkg_share>:<existente>:/opt/ros/jazzy/share` | resolver `package://` e `model://` |
| 2 | `ExecuteProcess` (condicional) | `gz sim -r <share>/worlds/track.sdf` **ou** `gz sim -s -r --headless-rendering ...` se `headless:=true` | `-r` = começa rodando | servidor (+ GUI) do Gazebo |
| 3 | `Node` | `robot_state_publisher` | `robot_description`, `use_sim_time: true` | TF fixa do URDF + juntas via `/joint_states` |
| 4 | `Node` | `ros_gz_sim/create` | `-name formula_car -world formula_track -string <urdf> -x 0 -y 0 -z 0.28 -Y 0` | spawn do carro |
| 5 | `Node` | `ros_gz_bridge/parameter_bridge` | `config_file: <formula_gazebo>/config/bridge.yaml`, `use_sim_time: true` | ponte gz↔ROS |
| 6 | `Node` | `formula_gazebo/odom_to_tf` | `use_sim_time: true` | TF dinâmica `odom→base_footprint` |
| 7 | `Node` | `rviz2 -d formula.rviz` | `use_sim_time: true`, condicionado a `rviz` | visualização |

**O piloto não faz parte do launch** — vive em `formula_autonomy/launch/pilot.launch.py` para poder ser reiniciado sem derrubar a simulação. O launch lê o URDF e o RViz de `formula_description` e o mundo/bridge de `formula_gazebo`.

---

## 3. Tabela da Ponte (`parameter_bridge`)

Definida em `formula_gazebo/config/bridge.yaml` (uma entrada por tópico com `ros_topic_name`, `gz_topic_name`, `ros_type_name`, `gz_type_name`, `direction: GZ_TO_ROS | ROS_TO_GZ | BIDIRECTIONAL`).

| Tópico | Tipo ROS 2 | Tipo gz | Direção | Origem gz | Consumidor ROS |
|---|---|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` (`linear.x` m/s, `angular.z` **rad/s** de guinada) | `gz.msgs.Twist` | **ROS_TO_GZ** | plugin AckermannSteering ($\delta = \arctan(L\omega/v)$) | — |
| `/odom` | `nav_msgs/msg/Odometry` | `gz.msgs.Odometry` | GZ_TO_ROS | plugin OdometryPublisher | piloto, `odom_to_tf`, `camera_viewer` |
| `/joint_states` | `sensor_msgs/msg/JointState` | `gz.msgs.Model` | gz → ROS | plugin JointStatePublisher | `robot_state_publisher`, piloto (esterço medido para calibrar $K_{us}$) |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | `gz.msgs.Image` | gz → ROS | sensor camera | RViz, `camera_viewer` |
| `/lidar/points` | `sensor_msgs/msg/PointCloud2` | `gz.msgs.PointCloudPacked` | gz → ROS | sensor gpu_lidar (`<topic>/lidar` → gz publica `/lidar/points`) | piloto, RViz |
| `/sensors/proximity_scan` | `sensor_msgs/msg/LaserScan` | `gz.msgs.LaserScan` | gz → ROS | sensor gpu_lidar 1 camada | piloto, RViz |
| `/imu/data` | `sensor_msgs/msg/Imu` | `gz.msgs.IMU` | gz → ROS | sensor imu | piloto |
| `/clock` | `rosgraph_msgs/msg/Clock` | `gz.msgs.Clock` | gz → ROS | servidor | todos os nós com `use_sim_time` |

Notas:

* O LiDAR 3D declara `<topic>/lidar</topic>`; o Gazebo publica o **LaserScan** em `/lidar` e a **nuvem** em `/lidar/points`. Só a nuvem é bridgeada.
* `/odom_wheel` (odometria de rodas do Ackermann) **não** é bridgeada — só existe no lado gz. Seria a entrada natural para um EKF futuro (🧭 Fusao Sensorial (EKF com Rodas, IMU e GPS) para Odometria Autonoma).
* O `/cmd_vel` é o **único** fluxo ROS→gz. Dois publishers (piloto + teleop) disputam sem arbitragem.
* A ponte usa QoS padrão (reliable). O piloto assina sensores com `qos_profile_sensor_data` (best-effort) — compatível, pois publisher reliable ↔ subscriber best-effort é permitido no DDS.

---

## 4. Tempo Simulado

* `/clock` é bridgeado e todos os nós do launch recebem `use_sim_time: true`.
* O piloto e o `odom_to_tf` **declaram o parâmetro por conta própria** (`if not self.has_parameter('use_sim_time'): self.declare_parameter('use_sim_time', True)`) — assim funcionam mesmo se lançados com `ros2 run` sem `--ros-args -p use_sim_time:=true`.
* Consequência: `self.get_clock().now()` nos nós retorna tempo de simulação; cronômetro de voltas e timers de anti-stuck seguem o RTF do Gazebo.
* Markers do piloto usam `rclpy.time.Time().to_msg()` (stamp **zero**) em vários publishers ⇒ RViz interpreta como "usar a TF mais recente", evitando erros de extrapolação. Já `publish_cone_markers` usa `now()`.

---

## 5. Árvore TF Resultante

```mermaid
graph TD
    ODOM["odom<br><i>(fixed frame do RViz)</i>"]
    ODOM -->|"odom_to_tf (dinâmica, 50 Hz, stamp do /odom)"| BF["base_footprint"]
    BF -->|RSP fixa| BL["base_link"]
    BL -->|RSP fixa| CH["chassis_link"]
    CH -->|RSP fixa| LID["lidar_link"]
    CH -->|RSP fixa| CAM["camera_link"]
    CH -->|RSP fixa| PROX["proximity_sensor_link"]
    CH -->|RSP fixa| IMU["imu_link"]
    CH -->|RSP fixa| PUCK["prox_*_link ×10"]
    BL -->|"RSP (joint_states)"| SFL["steer_fl_link"] --> WFL["wheel_fl_link"]
    BL -->|"RSP (joint_states)"| SFR["steer_fr_link"] --> WFR["wheel_fr_link"]
    BL -->|"RSP (joint_states)"| WRL["wheel_rl_link"]
    BL -->|"RSP (joint_states)"| WRR["wheel_rr_link"]

```

Árvore limpa desde a v2.1: `odom_to_tf` publica **apenas** `odom → base_footprint`; todos os frames de sensores vêm do `robot_state_publisher`. Até a v2.0 o nó publicava também 6 estáticas `base_footprint → lidar_link / camera_link / proximity_sensor_link` (+ aliases `formula_car/...`), criando frames com dois pais no tf2 — histórico em [🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas > 2. Conflito de TF (dois pais para o mesmo frame) — ✅ resolvido na v2.1](../05%20-%20Analise%20%26%20Referencia/%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md#2-conflito-de-tf-dois-pais-para-o-mesmo-frame---resolvido-na-v21).

---

## 6. `display.launch.py` — Modo RViz-only (em `formula_gazebo`)

| Nó | Função |
|---|---|
| `robot_state_publisher` (sem `use_sim_time`) | TF do URDF |
| `kinematic_car_sim` (ex `car_controller.py`) | recebe `/cmd_vel`, integra bicycle model, publica `/joint_states` + TF `odom→base_footprint` |
| `rviz2 -d formula.rviz` | visualização |

Não há Gazebo, sensores nem cones. Funciona como "simulador cinemático leve" para validar esterço Ackermann e TF com `teleop_twist_keyboard`. Ver [🕹️ Controlador Ackermann Cinematico e Nos Auxiliares FSD (car_controller.py e odom_to_tf.py)](../04%20-%20Controle%20%26%20Dinamica%20Veicular/%F0%9F%95%B9%EF%B8%8F%20Controlador%20Ackermann%20Cinematico%20e%20Nos%20Auxiliares%20FSD%20%28car_controller.py%20e%20odom_to_tf.py%29.md).

---

## 7. Resolução de Meshes: `GZ_SIM_RESOURCE_PATH`

```python
desc_share = get_package_share_directory('formula_description')      # .../install/formula_description/share/formula_description
gz_resource_path = f"{os.path.dirname(desc_share)}:{desc_share}:{existing}:/opt/ros/jazzy/share"
```

O URDF usa `package://formula_description/meshes/chassis.stl`. O `ros_gz_sim create` converte `package://` para `model://formula_description/meshes/...` ao spawnar; o Gazebo procura `formula_description/` dentro de cada entrada de `GZ_SIM_RESOURCE_PATH` — por isso o **pai** de `share/formula_description` é incluído. Sem isso, o carro aparece sem malha (só colisões, se habilitadas na GUI).

---

## Ver também

* [🚀 Setup e Execucao da Simulacao FSD (ROS 2 Jazzy + Gazebo Harmonic)](../01%20-%20Arquitetura%20%26%20Setup/%F0%9F%9A%80%20Setup%20e%20Execucao%20da%20Simulacao%20FSD%20%28ROS%202%20Jazzy%20%2B%20Gazebo%20Harmonic%29.md)
* [👁️ Visualizacao RViz2 e Camera Onboard com HUD (formula.rviz e camera_viewer.py)](%F0%9F%91%81%EF%B8%8F%20Visualizacao%20RViz2%20e%20Camera%20Onboard%20com%20HUD%20%28formula.rviz%20e%20camera_viewer.py%29.md)
* Launch e bridge YAML do JetBot para comparação: 🌐 Orquestrador de Launch Unificado (jetbot.launch.py) · 🌉 Configuracao da Ponte ros_gz_bridge (bridge.yaml)
