---
tipo: hub-projeto
fonte_canonica: true
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
status: desenvolvimento
status_detalhe: "Simulação funcional (Gazebo Harmonic) / Piloto autônomo em iteração contínua"
descricao: "Pacote ROS 2 formula_description: monoposto FSD simulado com LiDAR 3D, câmera, IMU e anel de proximidade, pilotado por nó autônomo com Delaunay, racing line de curvatura mínima e dinâmica veicular (Kamm, K_us, yaw-rate)."
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
disciplina: "Robótica 2"
instituicao: "UTFPR Ponta Grossa"
stack: ["ROS 2 Jazzy Jalisco", "Gazebo Harmonic (gz-sim 8)", "ros_gz_bridge", "ament_cmake", "Python 3.12", "rclpy", "NumPy", "SciPy (Delaunay, KDTree, L-BFGS-B)", "URDF/Xacro", "SDF 1.8", "RViz2", "OpenCV / cv_bridge"]
tags:
  - faculdade/disciplina
  - robotica
  - driverless
  - fsae
  - ros2
  - ros2-jazzy
  - gazebo-harmonic
  - lidar
  - delaunay
  - racing-line
  - dinamica-veicular
  - pure-pursuit
  - controle
---

# 🏎️ Formula Student Driverless (FSD) — Simulação ROS 2 & Piloto Autônomo

> **Três pacotes ROS 2 (`formula_description`, `formula_gazebo`, `formula_autonomy`)** que simulam um monoposto de Formula Student Driverless no **Gazebo Harmonic** e o pilota de forma 100% autônoma em uma pista de cones azuis/amarelos. Projeto desenvolvido por **Lucas Fernandes Christen** no contexto da disciplina Robótica 2 (UTFPR Ponta Grossa) e da equipe **UTForce E-Racing**.

![fsd_preview_formula_sensors.png](img/fsd_preview_formula_sensors.png)
*Render do modelo `formula_car` no Gazebo: chassi STL em "rosso corsa", asas, suspensão, rodas e sensores.*

---

## 📌 Identificação do Projeto

| Campo | Valor |
|---|---|
| **Pacotes ROS 2 (v2.4, `main` em `37d4da5`)** | `formula_description` (ament_cmake, dados) · `formula_gazebo` (ament_python, simulação) · `formula_autonomy` (ament_python, piloto) — Apache-2.0 |
| **Repositório local** | `/home/lucaschristen/dev/pessoal/formula_student_driverless` |
| **Workspace de build** | `~/dev/ros2_ws/src/formula_student_driverless` (symlink criado por `setup_workspace.sh`; colcon descobre os 3 pacotes) |
| **Plataforma alvo** | Ubuntu/Kubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic (`gz sim`) |
| **Linguagens** | Python 3 (4 nós + 14 módulos, ~2.900 linhas + 38 testes) · Xacro/URDF (6 arquivos) · SDF · YAML (RViz, bridge, parâmetros) |
| **Dependências Python** | `numpy>=1.24`, `scipy>=1.10` (Delaunay, KDTree, `minimize` L-BFGS-B) |
| **Tamanho** | ~60 arquivos, ~8 MB (meshes STL binários; `chassis.stl` com 144 mil triângulos) |
| **Controle de versão** | git inicializado em 2026-09-16 (`0fd0862`, v2.1); branch `main` sincronizada com `origin` ([Lucas-Christen/UTForce-Autonomo](https://github.com/Lucas-Christen/UTForce-Autonomo)), último commit `37d4da5` (2026-09-18, overlays opcionais do `pilot.launch.py`). Histórico: `9bb0a10` v2.2 (P0–P5) → `25a1c0f`/`133eccc` localização (wheel odometry, GNSS RTK) → `b035a48` v2.4 (pilha sim→carro sobre CAN) → `37d4da5`. Backup do layout v1: `~/dev/pessoal/formula_student_driverless_backup_2026-09-16.tar.gz` |

---

## 🎯 O que o projeto faz (em uma frase por camada)

1. **Simulação física:** Gazebo Harmonic carrega a pista `track.sdf` (76 cones) e o carro `formula.urdf.xacro` com plugin `AckermannSteering`, IMU, LiDAR 3D GPU, câmera RGB e um "anel de para-choque" (LiDAR 2D a 14 cm do solo).
2. **Ponte ROS 2:** `ros_gz_bridge` (configurado em `formula_gazebo/config/bridge.yaml`) traduz 8 tópicos (`/cmd_vel`, `/odom`, `/lidar/points`, `/imu/data`, ...) entre `gz.msgs` e mensagens ROS 2.
3. **Percepção:** o piloto filtra a nuvem de pontos por altura, clusteriza cones com KD-Tree e classifica esquerda/direita pelo sinal de $y$ no frame do carro.
4. **Planejamento local:** triangulação de Delaunay entre cones opostos gera a linha central; Pure Pursuit com lookahead adaptativo escolhe o alvo.
5. **Planejamento global (Volta 2+):** a linha central gravada na Volta 1 é otimizada por **curvatura mínima** (L-BFGS-B) e recebe perfil de velocidade G-G (backward/forward pass).
6. **Controle e dinâmica veicular:** feedforward Ackermann + gradiente de subesterço $K_{us}$ (auto-calibrado por mínimos quadrados), feedback PD de taxa de guinada via IMU, slew rate do atuador, círculo de Kamm e trail braking.
7. **Segurança:** três camadas (Pure Pursuit, anel de 10 setores de proximidade, memória espacial de cones no ponto cego) e máquina de estados anti-stuck em 3 fases (ré, gap finding, reaceleração).

---

## 🏗️ Arquitetura de Execução (Runtime)

```mermaid
flowchart LR
    subgraph GZ["Gazebo Harmonic — mundo formula_track"]
        World["track.sdf<br>76 cones · solo μ=1.2 · dt=2 ms"]
        Car["formula_car (URDF spawnado)<br>AckermannSteering · OdometryPublisher · JointStatePublisher"]
        Sensors["Sensores gz<br>gpu_lidar 360×24 @10 Hz · camera 640×360 @15 Hz<br>gpu_lidar 2D 180 feixes @20 Hz · IMU @100 Hz"]
    end

    Bridge["ros_gz_bridge<br>parameter_bridge (8 tópicos)"]

    subgraph ROS["ROS 2 Jazzy"]
        RSP["robot_state_publisher<br>(TF interno do URDF)"]
        OdomTF["formula_gazebo/odom_to_tf<br>odom → base_footprint"]
        Pilot["formula_autonomy/autonomous_pilot @30 Hz<br>perception · planning · control · viz"]
        RViz["rviz2 (formula.rviz)"]
        Cam["formula_autonomy/camera_viewer (HUD OpenCV)"]
    end

    World --> Car --> Sensors
    Sensors -->|"gz.msgs"| Bridge
    Bridge -->|"/lidar/points · /imu/data · /odom<br>/sensors/proximity_scan · /camera/image_raw · /joint_states · /clock"| Pilot
    Bridge --> OdomTF
    Bridge --> RViz
    Bridge --> Cam
    Pilot -->|"/cmd_vel (Twist)"| Bridge -->|"gz.msgs.Twist"| Car
    Pilot -->|"/racing/* (Path, MarkerArray)"| RViz
    RSP --> RViz
    OdomTF --> RViz
```

---

## 🧭 Mapa da Documentação Técnica no Obsidian

```mermaid
graph TD
    Root([🏎️ FSD — Simulação ROS 2 & Piloto Autônomo])

    Root --> M1["📁 01 - Arquitetura & Setup"]
    Root --> M2["📁 02 - Modelo & Simulação"]
    Root --> M3["📁 03 - Percepção & Planejamento"]
    Root --> M4["📁 04 - Controle & Dinâmica Veicular"]
    Root --> M5["📁 05 - Análise & Referência"]

    M1 --> N11["🧱 Estrutura do Pacote formula_description (CMake, package.xml e setup_workspace.sh)"]
    M1 --> N12["🚀 Setup e Execucao da Simulacao FSD (ROS 2 Jazzy + Gazebo Harmonic)"]
    M1 --> N12b["⌨️ Comandos de Execucao - Pistas, Missoes e Testes"]

    M2 --> N21["🚗 Modelo URDF-Xacro do Monoposto FSD (formula.urdf.xacro)"]
    M2 --> N22["🏁 Pista de Cones FSD e Mundo Gazebo (track.sdf)"]
    M2 --> N23["🌐 Launch do Gazebo, Ponte ros_gz_bridge e Arvore TF (gazebo.launch.py)"]
    M2 --> N24["👁️ Visualizacao RViz2 e Camera Onboard com HUD (formula.rviz e camera_viewer.py)"]

    M3 --> N31["👀 Pipeline de Percepcao LiDAR 3D e Clusterizacao de Cones (lidar_callback)"]
    M3 --> N32["🔺 Triangulacao de Delaunay da Pista e Centerline Topologica (track_triangulator.py)"]
    M3 --> N33["📈 Otimizador de Racing Line por Curvatura Minima e Perfil G-G (racing_line_optimizer.py)"]

    M4 --> N41["⚙️ Dinamica Veicular - Circulo de Kamm, K_us, Yaw Rate e Trail Braking (vehicle_physics.py)"]
    M4 --> N42["🧠 Piloto Autonomo FSD - Control Loop, Modos de Volta e Pure Pursuit (autonomous_pilot.py)"]
    M4 --> N43["🛡️ Seguranca Multicamadas e Anti-Stuck FSD (Anel de Proximidade, Memoria Espacial e K-Turn)"]
    M4 --> N44["🕹️ Controlador Ackermann Cinematico e Nos Auxiliares FSD (car_controller.py e odom_to_tf.py)"]

    M5 --> N51["🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas"]
    M5 --> N52["📚 Glossario FSD e Fundamentos Matematicos do Piloto Autonomo"]
    M5 --> N53["🗺️ Roadmap de Evolucao FSD - Planos de Implementacao (v2.2 a v3)"]
    M5 --> N54["🚧 Registro de Implementacao v2.2 - Planos P0 a P5 Executados"]
    M5 --> N55["🔗 Plano Sim-para-Carro - Pilha de Localizacao Unica sobre a Telemetria CAN (v2.4)"]
```

### 📁 01 - Arquitetura & Setup
1. [🧱 Estrutura do Repositório (3 pacotes, v2)](01%20-%20Arquitetura%20%26%20Setup/%F0%9F%A7%B1%20Estrutura%20do%20Pacote%20formula_description%20%28CMake%2C%20package.xml%20e%20setup_workspace.sh%29.md): por que e como o pacote único virou `formula_description` / `formula_gazebo` / `formula_autonomy`, árvore de arquivos, manifestos, `setup_workspace.sh`, parâmetros YAML e verificação da reestruturação.
2. [🚀 Setup e Execução da Simulação](01%20-%20Arquitetura%20%26%20Setup/%F0%9F%9A%80%20Setup%20e%20Execucao%20da%20Simulacao%20FSD%20%28ROS%202%20Jazzy%20%2B%20Gazebo%20Harmonic%29.md): passo a passo em máquina nova, comandos de inspeção (`ros2 topic`, `gz topic`), variáveis de ambiente e troubleshooting.
   - [⌨️ Comandos de Execução](01%20-%20Arquitetura%20%26%20Setup/%E2%8C%A8%EF%B8%8F%20Comandos%20de%20Execucao%20-%20Pistas%2C%20Missoes%20e%20Testes.md): cola de comandos completos por pista (`track`, `autocross_a`, `oval`, `skidpad`, `acceleration`), missões, overlays, planejador FSD + cor pela câmera, `integration_test.sh` e ferramentas de análise.

### 📁 02 - Modelo & Simulação
1. [🚗 Modelo URDF-Xacro do Monoposto](02%20-%20Modelo%20%26%20Simulacao/%F0%9F%9A%97%20Modelo%20URDF-Xacro%20do%20Monoposto%20FSD%20%28formula.urdf.xacro%29.md): árvore de links e juntas, massas e inércias, geometria Ackermann, posicionamento dos 4 sensores e parâmetros dos plugins `gz::sim::systems::*`.
2. [🏁 Pista de Cones e Mundo Gazebo](02%20-%20Modelo%20%26%20Simulacao/%F0%9F%8F%81%20Pista%20de%20Cones%20FSD%20e%20Mundo%20Gazebo%20%28track.sdf%29.md): geometria do oval (2 retas + 2 semicírculos de raio 12 m), 76 cones em 8 grupos, portão laranja de largada, física DART e iluminação.
3. [🌐 Launch, Bridge e Árvore TF](02%20-%20Modelo%20%26%20Simulacao/%F0%9F%8C%90%20Launch%20do%20Gazebo%2C%20Ponte%20ros_gz_bridge%20e%20Arvore%20TF%20%28gazebo.launch.py%29.md): os 8 nós/processos do launch, tabela completa de tópicos bridgeados, `GZ_SIM_RESOURCE_PATH`, `use_sim_time` e a árvore `odom → base_footprint → ...`.
4. [👁️ RViz2 e Câmera Onboard](02%20-%20Modelo%20%26%20Simulacao/%F0%9F%91%81%EF%B8%8F%20Visualizacao%20RViz2%20e%20Camera%20Onboard%20com%20HUD%20%28formula.rviz%20e%20camera_viewer.py%29.md): os 14 displays configurados, código de cores dos markers e o HUD estilo F1 desenhado com OpenCV.

### 📁 03 - Percepção & Planejamento
1. [👀 Percepção LiDAR 3D e Clusterização](03%20-%20Percepcao%20%26%20Planejamento/%F0%9F%91%80%20Pipeline%20de%20Percepcao%20LiDAR%203D%20e%20Clusterizacao%20de%20Cones%20%28lidar_callback%29.md): filtro de auto-reflexão, ROI por altura ($-0{,}93 < z < -0{,}63$ m), clusterização euclidiana com KD-Tree, rejeição de solo por $\Delta z$ e mapeamento global sem duplicatas.
2. [🔺 Triangulação de Delaunay](03%20-%20Percepcao%20%26%20Planejamento/%F0%9F%94%BA%20Triangulacao%20de%20Delaunay%20da%20Pista%20e%20Centerline%20Topologica%20%28track_triangulator.py%29.md): extração de arestas transversais azul↔amarelo, filtros de largura (1,9 a 5,5 m), pontos médios, reamostragem e markers no RViz.
3. [📈 Otimizador de Racing Line](03%20-%20Percepcao%20%26%20Planejamento/%F0%9F%93%88%20Otimizador%20de%20Racing%20Line%20por%20Curvatura%20Minima%20e%20Perfil%20G-G%20%28racing_line_optimizer.py%29.md): formulação $\min \sum \|p_{i+1}-2p_i+p_{i-1}\|^2$, gradiente analítico, limites de deslocamento lateral, curvatura discreta e perfilador de velocidade backward/forward.

### 📁 04 - Controle & Dinâmica Veicular
1. [⚙️ Dinâmica Veicular](04%20-%20Controle%20%26%20Dinamica%20Veicular/%E2%9A%99%EF%B8%8F%20Dinamica%20Veicular%20-%20Circulo%20de%20Kamm%2C%20K_us%2C%20Yaw%20Rate%20e%20Trail%20Braking%20%28vehicle_physics.py%29.md): envelope G-G ($a_{max}\approx 10{,}86$ m/s²), transferência de carga nas 4 rodas, síntese de esterço FF+FB, slew rate de 450°/s, estimador de $K_{us}$ e trail braking.
2. [🧠 Piloto Autônomo](04%20-%20Controle%20%26%20Dinamica%20Veicular/%F0%9F%A7%A0%20Piloto%20Autonomo%20FSD%20-%20Control%20Loop%2C%20Modos%20de%20Volta%20e%20Pure%20Pursuit%20%28autonomous_pilot.py%29.md): o nó de 1.400 linhas: estado interno, callbacks, cronômetro de voltas, transição Reconhecimento → Racing Line, cálculo de alvo, modulação de velocidade e telemetria.
3. [🛡️ Segurança e Anti-Stuck](04%20-%20Controle%20%26%20Dinamica%20Veicular/%F0%9F%9B%A1%EF%B8%8F%20Seguranca%20Multicamadas%20e%20Anti-Stuck%20FSD%20%28Anel%20de%20Proximidade%2C%20Memoria%20Espacial%20e%20K-Turn%29.md): os 10 setores do anel de proximidade, memória espacial persistente, detecção de bloqueio e a máquina de estados `NORMAL → REVERSING → SCANNING → CRAWLING`.
4. [🕹️ Controlador Cinemático e Auxiliares](04%20-%20Controle%20%26%20Dinamica%20Veicular/%F0%9F%95%B9%EF%B8%8F%20Controlador%20Ackermann%20Cinematico%20e%20Nos%20Auxiliares%20FSD%20%28car_controller.py%20e%20odom_to_tf.py%29.md): modo "RViz-only" sem Gazebo (`display.launch.py`), bicycle model integrado a 50 Hz, watchdog de comandos, publicador de TF e o broadcaster de juntas vestigial.

### 📁 05 - Análise & Referência
1. [🔍 Análise Crítica](05%20-%20Analise%20%26%20Referencia/%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md): divergências README × código, conflito de TF duplicado, dependências ausentes, código morto, fragilidades do cronômetro e roadmap sugerido.
2. [📚 Glossário e Fundamentos](05%20-%20Analise%20%26%20Referencia/%F0%9F%93%9A%20Glossario%20FSD%20e%20Fundamentos%20Matematicos%20do%20Piloto%20Autonomo.md): Pure Pursuit, curvatura, Ackermann, círculo de Kamm, gradiente de subesterço, Delaunay, L-BFGS-B, quaternion → yaw e demais conceitos usados no código.
3. [🗺️ Roadmap de Evolução (v2.2 → v3.0)](05%20-%20Analise%20%26%20Referencia/%F0%9F%97%BA%EF%B8%8F%20Roadmap%20de%20Evolucao%20FSD%20-%20Planos%20de%20Implementacao%20%28v2.2%20a%20v3%29.md): planos P0–P5 com desenho, passos, aceite e riscos — CI, trim de $K_{us}$, gerador de pistas, EKF/SLAM, cor via câmera, missões FS.
4. [🚧 Registro de Implementação v2.2](05%20-%20Analise%20%26%20Referencia/%F0%9F%9A%A7%20Registro%20de%20Implementacao%20v2.2%20-%20Planos%20P0%20a%20P5%20Executados.md): o que de fato entrou em cada plano, arquivos, verificação (corridas headless), decisões e pendências.
5. [🔗 Plano Sim → Carro (v2.4)](05%20-%20Analise%20%26%20Referencia/%F0%9F%94%97%20Plano%20Sim-para-Carro%20-%20Pilha%20de%20Localizacao%20Unica%20sobre%20a%20Telemetria%20CAN%20%28v2.4%29.md): contrato de sensores da telemetria CAN, adaptador do sim, EKF em 2 estágios com `navsat_transform`, replay de logs reais, landmarks com GNSS não-RTK.

---

## ⚡ Execução Rápida

```bash
# Instalação única (verifica ROS 2 Jazzy, instala numpy/scipy, cria symlink em ~/dev/ros2_ws e compila)
cd /home/lucaschristen/dev/pessoal/formula_student_driverless
./setup_workspace.sh
```

```bash
# Terminal 1 — Gazebo Harmonic + bridge + TF + RViz2   (args: rviz:=false | headless:=true)
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash
ros2 launch formula_gazebo gazebo.launch.py
```

```bash
# Terminal 2 — Piloto autônomo com parâmetros de config/pilot.yaml
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash
ros2 launch formula_autonomy pilot.launch.py
```

```bash
# Opcionais — câmera onboard com HUD · testes unitários
ros2 run formula_autonomy camera_viewer
cd ~/dev/pessoal/formula_student_driverless/formula_autonomy && python3 -m pytest -q
```

Detalhes, flags e troubleshooting em [🚀 Setup e Execucao da Simulacao FSD (ROS 2 Jazzy + Gazebo Harmonic)](01%20-%20Arquitetura%20%26%20Setup/%F0%9F%9A%80%20Setup%20e%20Execucao%20da%20Simulacao%20FSD%20%28ROS%202%20Jazzy%20%2B%20Gazebo%20Harmonic%29.md). Comandos por pista e missão em [⌨️ Comandos de Execucao - Pistas, Missoes e Testes](01%20-%20Arquitetura%20%26%20Setup/%E2%8C%A8%EF%B8%8F%20Comandos%20de%20Execucao%20-%20Pistas%2C%20Missoes%20e%20Testes.md).

---

## 📡 Interface ROS 2 do Sistema (Resumo)

| Tópico | Tipo | Sentido | Produtor → Consumidor |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | ROS → gz | `autonomous_pilot` → plugin `AckermannSteering` (`linear.x` m/s, `angular.z` **taxa de guinada** rad/s = $v\tan\delta/L$; até v2.0 carregava o ângulo) |
| `/odom` | `nav_msgs/Odometry` | gz → ROS | plugin `OdometryPublisher` (ground truth, 50 Hz) → piloto, `odom_to_tf`, `camera_viewer` |
| `/odom_wheel` | gz interno | — | odometria de rodas do plugin Ackermann (não bridgeada) |
| `/lidar/points` | `sensor_msgs/PointCloud2` | gz → ROS | `gpu_lidar` 360×24 @10 Hz → piloto (percepção de cones), RViz |
| `/sensors/proximity_scan` | `sensor_msgs/LaserScan` | gz → ROS | `gpu_lidar` 2D 180 feixes @20 Hz → piloto (anel de proximidade) |
| `/imu/data` | `sensor_msgs/Imu` | gz → ROS | IMU @100 Hz → piloto (yaw-rate FB, G-G, calibração $K_{us}$) |
| `/camera/image_raw` | `sensor_msgs/Image` | gz → ROS | câmera 640×360 @15 Hz → RViz, `camera_viewer` |
| `/joint_states` | `sensor_msgs/JointState` | gz → ROS | `JointStatePublisher` → `robot_state_publisher`, piloto (esterço medido) |
| `/clock` | `rosgraph_msgs/Clock` | gz → ROS | tempo de simulação (`use_sim_time: true`) |
| `/racing/detected_cones` | `MarkerArray` | ROS | mapa global de cones (cilindros azul/amarelo, frame `odom`) |
| `/racing/target_point` | `Marker` | ROS | esfera verde do alvo Pure Pursuit (frame `base_footprint`) |
| `/racing/perceived_path` | `Path` | ROS | curva suave até o alvo |
| `/racing/car_trail` | `Path` | ROS | rastro do carro (máx. 500 poses) |
| `/racing/centerline` | `Path` | ROS | linha central gravada na Volta 1 |
| `/racing/optimal_line` | `Path` | ROS | racing line otimizada |
| `/racing/frontal_hazards` | `MarkerArray` | ROS | cones no corredor frontal (vermelho) |
| `/racing/proximity_zones` | `MarkerArray` | ROS | 10 "semáforos" do anel de proximidade |
| `/racing/persistent_cones` | `MarkerArray` | ROS | memória espacial (ponto cego) |
| `/racing/delaunay_triangulation` | `MarkerArray` | ROS | malha Delaunay (ciano/azul/amarelo/verde) |

---

## 📐 Números-Chave do Sistema

| Grandeza | Valor | Onde está definido |
|---|---|---|
| Entre-eixos $L$ | 1,60 m | URDF (rodas em $x=\pm0{,}80$), `VehiclePhysics`, plugin Ackermann |
| Bitola | 1,22 m (dianteira 2×0,61; traseira 2×0,625) | URDF / plugin |
| Raio da roda | 0,255 m | URDF / plugin |
| Esterço máximo | 0,45 rad (URDF/plugin) · 0,44 rad (piloto) | `steer_*_joint`, `max_steer` |
| Massa | 230 kg chassi + rodas/sensores ≈ 271 kg (URDF) · 278 kg (modelo físico) | URDF / `VehiclePhysics` |
| Atrito pneu | $\mu_1=\mu_2=1{,}5$ (rodas) · 1,2 (solo) · 1,35 (modelo) | URDF / SDF / `VehiclePhysics` |
| Aceleração combinada máx. | $1{,}35 \cdot 9{,}81 \cdot 0{,}82 \approx 10{,}86$ m/s² (≈1,11 G) | `a_total_max` |
| Velocidades alvo | Recon 2,2 m/s · retas 2,8 / 3,4 / 4,0 m/s · curvas 1,9 / 2,1 / 2,3 m/s | `formula_autonomy/config/pilot.yaml` |
| Perfil G-G da racing line | $v \in [2{,}2;\,3{,}8]$ m/s, $a_{brake}=2{,}8$, $a_{accel}=1{,}8$ m/s² | `profile_velocities` |
| Otimizador (v2.1) | $\min\sum\kappa_i^2$, $|\alpha| \le 0{,}75$ m, L-BFGS-B ≤ 2000 it (~0,7 s, em thread) | `optimize_racing_line` |
| Loop de controle | 30 Hz (33 ms) | `control_period` em `pilot.yaml` |
| Passo de física | 2 ms (500 Hz), RTF 1,0 | `track.sdf` |
| Pista | oval ≈ 120 m, largura 3,6 m, 76 cones (37 azuis, 37 amarelos, 2 laranjas) | `track.sdf` |
| Ponto de largada | $(0, 0, 0{,}28)$ apontando $+X$ | `formula_gazebo/launch/gazebo.launch.py` |

---

## 🔗 Relações com Outras Notas do Vault

* Disciplina-mãe: Visao Geral - Robotica 2
* Plataforma irmã em escala reduzida (mesma stack ROS 2 Jazzy + Gazebo Harmonic): 🤖 Plataforma Autonoma JetBot ROS 2 - Visao Geral
* Contexto da competição e categoria: 🤖 Sistemas Autonomos e Formula Driverless
* Integração futura com o carro real (CAN, EKF): 🌉 Ponte CAN para ROS 2 (socketcan_bridge e Publicacao de Topicos) · 🧭 Fusao Sensorial (EKF com Rodas, IMU e GPS) para Odometria Autonoma
* 🏠 Voltar para o Painel Principal
