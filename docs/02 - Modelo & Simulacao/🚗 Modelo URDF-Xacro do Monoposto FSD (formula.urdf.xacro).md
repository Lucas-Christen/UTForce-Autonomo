---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "02 - Modelo & Simulação"
topico: "Descrição física do veículo: links, juntas, inércias, sensores e plugins Gazebo"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - urdf
  - xacro
  - gazebo-harmonic
  - ackermann
  - lidar
  - imu
  - sensores
  - driverless
---

# 🚗 Modelo URDF-Xacro do Monoposto FSD (`formula.urdf.xacro`)

> Descrição do carro para o `robot_state_publisher` (TF), RViz (meshes) e Gazebo Harmonic (colisões, inércias, sensores, plugins). Desde a v2 está dividida em **6 arquivos xacro** em `formula_description/urdf/` (ver §0); o resultado processado é idêntico ao arquivo monolítico original. Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## 0. Organização dos Arquivos (v2)

| Arquivo | Conteúdo |
|---|---|
| `formula.urdf.xacro` | raiz: propriedades compartilhadas (`wheelbase` 1,60 · `wheel_radius` 0,255 · `front_half_track` 0,610 · `rear_half_track` 0,625 · `steer_limit` 0,45 · `mesh_scale`), `include` dos demais e instanciação das 4 rodas |
| `materials.xacro` | 5 materiais RViz |
| `chassis.xacro` | `base_footprint` → `base_link` → `chassis_link` |
| `wheels.xacro` | macros `rear_wheel` e `front_wheel` (usam as propriedades da raiz) |
| `sensors.xacro` | LiDAR 3D, câmera (+ frame óptico), 10 pucks + `proximity_sensor_link`, IMU — cada um com seu bloco `<gazebo reference><sensor>` ao lado do link |
| `gazebo_plugins.xacro` | macro `tire_friction` ×4, plugins `Imu`, `AckermannSteering` (usa `${wheelbase}`, `${wheel_radius}`, `${steer_limit}`), `OdometryPublisher`, `JointStatePublisher` |

Os `include` usam `$(find formula_description)/urdf/...`, então o pacote precisa estar instalado (ou sourced) para o `xacro` resolver. Verificação feita em 2026-09-16: `xacro` do v1 e do v2 produzem o mesmo conjunto de 63 elementos.

## 1. Árvore Cinemática

```mermaid
graph TD
    BF["base_footprint<br><i>(projeção no solo, sem geometria)</i>"] -->|fixed| BL["base_link<br><i>(sem geometria)</i>"]
    BL -->|fixed| CH["chassis_link<br>mesh chassis.stl · box colisão 2,4×0,5×0,35 @ z=0,25<br><b>m = 230 kg</b>"]

    BL -->|"continuous (Y) · x=-0,80 y=+0,625 z=0,255"| WRL["wheel_rl_link · 9,5 kg"]
    BL -->|"continuous (Y) · x=-0,80 y=-0,625"| WRR["wheel_rr_link · 9,5 kg"]

    BL -->|"revolute (Z) ±0,45 rad · x=+0,80 y=+0,61 z=0,255"| SFL["steer_fl_link · 2 kg"]
    BL -->|"revolute (Z) ±0,45 rad · x=+0,80 y=-0,61"| SFR["steer_fr_link · 2 kg"]
    SFL -->|"continuous (Y)"| WFL["wheel_fl_link · 8,5 kg"]
    SFR -->|"continuous (Y)"| WFR["wheel_fr_link · 8,5 kg"]

    CH -->|"fixed · x=-0,15 z=0,98"| LID["lidar_link · 0,85 kg<br>+ mastro Ø60×284 mm"]
    LID -->|"fixed · z=+0,04"| LLF["lidar_laser_frame"]
    CH -->|"fixed · x=1,36 z=0,26"| CAM["camera_link · 0,35 kg"]
    CAM -->|"fixed · rpy(-π/2,0,-π/2)"| COF["camera_optical_frame"]
    CH -->|"fixed · x=1,44 z=0,14"| PROX["proximity_sensor_link"]
    CH -->|"fixed · z=0,25"| IMU["imu_link"]
    CH -->|"fixed ×10"| PUCKS["prox_*_link (10 pucks decorativos)"]
```

### Convenções de eixos

* `base_footprint` está **no solo** (z=0); o carro é spawnado a z=0,28 para as rodas (raio 0,255) assentarem sem interpenetrar.
* $+X$ é a frente do carro, $+Y$ a esquerda, $+Z$ para cima (REP-103).
* Rodas giram em torno de $Y$ local (`axis 0 1 0`); esterço em torno de $Z$.

---

## 2. Dimensões Principais

| Parâmetro | Valor | Comentário |
|---|---|---|
| Entre-eixos $L$ | 1,60 m | rodas em $x=\pm 0{,}80$ |
| Bitola dianteira | 1,22 m | $y=\pm0{,}61$ nas juntas de esterço |
| Bitola traseira | 1,25 m | $y=\pm0{,}625$ (plugin usa 1,22 para ambas) |
| Raio da roda | 0,255 m | colisão cilíndrica; dianteira 0,18 m de largura, traseira 0,22 m |
| Esterço máximo | ±0,45 rad (≈ ±25,8°) | `limit lower/upper`, effort 400 N·m, velocidade 8 rad/s |
| Massa total | 230 + 2·9,5 + 2·8,5 + 2·2 + 0,85 + 0,35 = **271,2 kg** | modelo `VehiclePhysics` assume 278 kg |
| Inércia do chassi | $I_{xx}=18{,}5$, $I_{yy}=45$, $I_{zz}=52$ kg·m² | centrada em $(0,0,0{,}25)$ |
| Bbox do mesh chassi | 2,63 × 1,26 × 0,83 m (x ∈ [−1,23; 1,40]) | STL em mm com `scale 0.001` |
| Altura do LiDAR 3D | 0,98 m (topo do santantônio/airbox) | referência para o filtro de altura do piloto |
| Altura do anel de proximidade | 0,14 m | "altura de para-choque" (cones têm 0,30 m) |

### Macros Xacro

* `rear_wheel(prefix, y_offset)` — link + junta `continuous` direto em `base_link`.
* `front_wheel(prefix, y_offset)` — cria **dois** links: `steer_<p>_link` (revolute em Z, massa fictícia 2 kg para o DART aceitar a junta) e `wheel_<p>_link` (continuous em Y) — padrão "kingpin virtual".
* `proximity_puck(prefix, x, y, z, yaw)` — puck visual (Ø44×25 mm preto + lente azul) sem colisão nem inércia. São **10 pucks puramente cosméticos**: o sensor real é um único `gpu_lidar` de 360° em `proximity_sensor_link`.

---

## 3. Materiais (RViz)

| Nome | RGBA | Uso |
|---|---|---|
| `rosso_corsa` | 0,85 0,05 0,05 | chassi |
| `carbon_black` | 0,12 0,12 0,13 | mastro do LiDAR, pucks |
| `tire_rubber` | 0,18 0,18 0,18 | rodas |
| `aluminum_silver` | 0,75 0,75 0,78 | câmera |
| `sensor_blue` | 0,1 0,4 0,9 | LiDAR, lentes dos pucks |

Os materiais URDF só afetam o RViz. No Gazebo, o STL aparece com a cor padrão/materiais do próprio render (o preview mostra o vermelho porque o Gazebo Harmonic converte `<material>` do URDF ao spawnar via SDF).

---

## 4. Sensores Gazebo (`<gazebo reference=...><sensor>`)

| Sensor | Tipo gz | Link | Resolução / FOV | Alcance | Taxa | Tópico gz |
|---|---|---|---|---|---|---|
| **LiDAR 3D** `lidar` | `gpu_lidar` | `lidar_link` | 360 feixes horizontais (1°) × 24 camadas verticais de −0,55 a +0,18 rad (−31,5° a +10,3°) | 0,20 – 30 m, res. 0,02 m | 10 Hz | `/lidar` → nuvem em `/lidar/points` |
| **Anel de proximidade** `proximity_scan` | `gpu_lidar` (1 camada) | `proximity_sensor_link` | 180 feixes em 360° (2°) | 0,10 – 4,50 m, res. 0,01 m | 20 Hz | `/sensors/proximity_scan` (LaserScan) |
| **Câmera** `camera` | `camera` | `camera_link` | 640×360 RGB8, HFOV 1,396 rad (80°) | clip 0,1 – 80 m | 15 Hz | `/camera/image_raw` |
| **IMU** `imu_sensor` | `imu` | `imu_link` (CG, z=0,25) | 6-DOF | — | 100 Hz | `/imu/data` |

Todos com `<always_on>1`, `<visualize>false` e `<gz_frame_id>` igual ao nome do link ROS — o que garante que os `header.frame_id` das mensagens bridgeadas batam com a TF do `robot_state_publisher`.

### Por que o LiDAR olha mais para baixo que para cima

FOV vertical assimétrico (−31,5° / +10,3°): a 0,98 m de altura, a camada mais baixa toca o solo a ≈1,6 m de distância e a mais alta sobe apenas 0,18 m a cada metro. Isso concentra as 24 camadas na faixa onde estão os cones (0 – 0,30 m). O piloto explora isso com o filtro $z \in (-0{,}93, -0{,}63)$ m relativo ao sensor — ver [👀 Pipeline de Percepcao LiDAR 3D e Clusterizacao de Cones (lidar_callback)](../03%20-%20Percepcao%20%26%20Planejamento/%F0%9F%91%80%20Pipeline%20de%20Percepcao%20LiDAR%203D%20e%20Clusterizacao%20de%20Cones%20%28lidar_callback%29.md).

---

## 5. Plugins de Sistema (`<gazebo><plugin>`)

### 5.1 `gz::sim::systems::AckermannSteering`

| Parâmetro | Valor | Significado |
|---|---|---|
| `left_joint` / `right_joint` | `wheel_rl_joint` / `wheel_rr_joint` | rodas **traseiras tracionadas** (RWD) |
| `left_steering_joint` / `right_steering_joint` | `steer_fl_joint` / `steer_fr_joint` | esterço dianteiro |
| `kingpin_width` · `wheel_separation` | 1,22 m | bitola usada na geometria Ackermann interna |
| `steering_limit` | 0,45 rad | saturação |
| `wheel_base` · `wheel_radius` | 1,60 m · 0,255 m | |
| `min_velocity` / `max_velocity` | −5 / +25 m/s | limites de comando |
| `min_acceleration` / `max_acceleration` | ±10 m/s² | rampa interna do plugin |
| `topic` | `/cmd_vel` | recebe `gz.msgs.Twist` |
| `odom_topic` | `/odom_wheel` | odometria **de rodas** (não bridgeada) |
| `frame_id` / `child_frame_id` | `odom` / `base_footprint` | |

**Semântica do `/cmd_vel`:** o plugin interpreta o Twist como (velocidade linear, **taxa de guinada** $\omega$) e converte para esterço via raio $R = v/\omega$ e geometria de Ackermann ($\delta_{int/ext} = \arctan(L/(R \mp k/2))$), com clamp no raio mínimo $L/\sin(\text{steering\_limit})$. Desde a v2.1 o piloto publica exatamente isso ($\omega = v\tan\delta/L$); até a v2.0 enviava o ângulo $\delta$ no lugar de $\omega$ — histórico em [🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas > 4. Semântica de `angular.z` no `/cmd_vel` — ✅ resolvido na v2.1](../05%20-%20Analise%20%26%20Referencia/%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md#4-semântica-de-angularz-no-cmd_vel---resolvido-na-v21).

### 5.2 `gz::sim::systems::OdometryPublisher` — "GPS RTK virtual"

Publica em `/odom` a pose **exata** do modelo (ground truth) a 50 Hz, `dimensions 3`, frames `odom → base_footprint`. É esta odometria, sem drift, que alimenta o piloto e o `odom_to_tf.py`. O comentário do próprio arquivo a chama de *"Sensor GPS RTK Virtual / Odometria de Alta Precisão (Centimétrica / Zero Drift)"* — uma simplificação deliberada que dispensa SLAM/EKF nesta fase.

### 5.3 `gz::sim::systems::JointStatePublisher`

Publica todas as juntas em `/joint_states` (`gz.msgs.Model`), bridgeado para `sensor_msgs/JointState` e consumido pelo `robot_state_publisher` — assim as rodas giram e esterçam no RViz sincronizadas com o Gazebo.

### 5.4 `gz::sim::systems::Imu`

Sistema necessário para o sensor `imu` funcionar (sem ele o `<sensor type="imu">` não publica).

### 5.5 Atrito

`<mu1>1.5</mu1><mu2>1.5</mu2>` nos 4 links de roda. O solo em `track.sdf` tem $\mu=1{,}2$. O DART usa uma combinação dos dois (tipicamente o menor ou média geométrica dependendo da configuração); o modelo analítico `VehiclePhysics` assume $\mu=1{,}35$ com margem 0,82.

---

## 6. Frames Ópticos e Convenções ROS

* `lidar_laser_frame` = `lidar_link` deslocado +0,04 m em Z (centro óptico do sensor real). O Gazebo, contudo, publica a nuvem no frame `lidar_link` (`gz_frame_id`), então este frame é apenas preparatório.
* `camera_optical_frame` com `rpy = (−π/2, 0, −π/2)` implementa a convenção REP-104: $Z$ para frente, $X$ direita, $Y$ baixo. Também não usado pelo Gazebo (imagem sai em `camera_link`).

---

## 7. Checklist de Coerência URDF × Restante do Sistema

| Item | URDF | Outros arquivos | Status |
|---|---|---|---|
| Altura LiDAR | 0,98 m | `odom_to_tf` publica estático em (−0,15, 0, 0,98) · piloto usa −0,98 no filtro Z | ✅ coerente |
| Posição câmera | (1,36, 0, 0,26) | `odom_to_tf` idem | ✅ |
| Posição anel | (1,44, 0, 0,14) | piloto soma 1,44 em `x_local` para filtrar auto-oclusão | ✅ |
| Compensação LiDAR em X | −0,15 | piloto subtrai 0,15 dos centróides (`cx = c[0] - 0.15`) | ✅ |
| Esterço máx. | 0,45 | piloto usa 0,44 (`vehicle.max_steer`); `kinematic_car_sim` 0,45 | ⚠️ diferença intencional (margem) |
| Massa | 271,2 kg | `vehicle.mass` 278 kg em `pilot.yaml` | ⚠️ ~2,5 % de diferença |
| Bitola traseira | 1,25 m | plugin 1,22 | ⚠️ desprezível |

---

## Ver também

* [🏁 Pista de Cones FSD e Mundo Gazebo (track.sdf)](%F0%9F%8F%81%20Pista%20de%20Cones%20FSD%20e%20Mundo%20Gazebo%20%28track.sdf%29.md)
* [🌐 Launch do Gazebo, Ponte ros_gz_bridge e Arvore TF (gazebo.launch.py)](%F0%9F%8C%90%20Launch%20do%20Gazebo%2C%20Ponte%20ros_gz_bridge%20e%20Arvore%20TF%20%28gazebo.launch.py%29.md)
* Modelo análogo do robô em escala: 📦 Modelo SDF 1.9 e Fisica DART do Robo
* Fundamentos: [📚 Glossario FSD e Fundamentos Matematicos do Piloto Autonomo > Geometria de Ackermann](../05%20-%20Analise%20%26%20Referencia/%F0%9F%93%9A%20Glossario%20FSD%20e%20Fundamentos%20Matematicos%20do%20Piloto%20Autonomo.md#geometria-de-ackermann)
