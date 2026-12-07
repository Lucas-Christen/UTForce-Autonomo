---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "04 - Controle & Dinâmica Veicular"
topico: "Nós auxiliares: simulador cinemático para RViz, publicador de TF e broadcaster de juntas"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - ros2
  - ackermann
  - bicycle-model
  - tf2
  - joint-state
  - driverless
---

# 🕹️ Controlador Ackermann Cinemático e Nós Auxiliares FSD

> Dois nós pequenos do pacote `formula_gazebo` (v2): `kinematic_car_sim` (ex `car_controller.py`, simulador cinemático para o modo sem Gazebo) e `odom_to_tf` (TF `odom → base_footprint` a partir do `/odom` do Gazebo). O `joint_state_broadcaster.py` vestigial foi **removido** na reestruturação. Código dos dois nós inalterado (só renome de classe/nó). Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## 1. `kinematic_car_sim.py` — Nó `kinematic_car_sim` (ex `car_controller.py`)

Usado **apenas** por `formula_gazebo/launch/display.launch.py`. Substitui o Gazebo por um bicycle model integrado em Python, para que o RViz mostre o carro andando e esterçando com `teleop_twist_keyboard`.

### Interface

| Direção | Tópico / Frame | Tipo |
|---|---|---|
| assina | `/cmd_vel` | `Twist` (`linear.x` m/s; `angular.z` × 0,45 → ângulo de volante) |
| publica | `/joint_states` | `JointState` (6 juntas) |
| publica | TF `odom → base_footprint` | `TransformBroadcaster` |
| timer | 50 Hz (`dt` = 0,02 s) | `update_physics` |

### Parâmetros

| | Valor |
|---|---|
| `wheelbase` | 1,60 m |
| `track_width` | 1,22 m |
| `wheel_radius` | 0,255 m |
| `max_steer` | 0,45 rad |
| Filtro de velocidade | $v \leftarrow v + 0{,}10\,(v_{alvo} - v)$ por ciclo (τ ≈ 0,2 s) |
| Filtro de esterço | $\delta \leftarrow \delta + 0{,}12\,(\delta_{alvo} - \delta)$ (τ ≈ 0,17 s) |
| Watchdog | sem comando por 0,8 s ⇒ alvos zerados (parada suave) |

### Ciclo `update_physics`

```mermaid
flowchart LR
    W["watchdog 0,8 s"] --> F["filtros 1ª ordem v, δ"]
    F --> ACK["Ackermann exato:<br>R = L/tan δ<br>δ_L = atan(L/(R − W/2)) · δ_R = atan(L/(R + W/2))"]
    F --> BM["Bicycle model:<br>ω = v·tan δ / L<br>ψ += ω dt · x += v cos ψ dt · y += v sin ψ dt"]
    F --> WH["θ_roda = fmod(θ + v/r · dt, 2π)"]
    BM --> TF["TF odom→base_footprint<br>quaternion (0,0,sin ψ/2, cos ψ/2)"]
    ACK & WH --> JS["/joint_states:<br>steer_fl=δ_L, steer_fr=δ_R, wheel_*=θ"]
```

* **Ackermann exato**: as rodas interna e externa recebem ângulos diferentes (a interna mais fechada), ao contrário do Gazebo `AckermannSteering` que também faz isso internamente. Para $\delta = 0{,}45$: $R = 3{,}31$ m, $\delta_L = 0{,}53$, $\delta_R = 0{,}39$ rad.
* A mesma rotação $\theta$ é aplicada às 4 rodas (sem diferencial) — cosmético.
* `fmod(…, 2π)` evita crescimento indefinido do ângulo (jitter em float).
* Não há dinâmica (massa, escorregamento) — é puramente cinemático.

### Semântica de `angular.z`

`raw_steer = msg.angular.z * 0.45`: o teleop padrão manda `angular.z = ±1` ⇒ volante a ±0,45 rad (batente). Já o piloto autônomo publica `angular.z = δ` diretamente (rad). Se o piloto fosse usado com `display.launch.py`, o esterço ficaria multiplicado por 0,45. Os dois caminhos nunca se cruzam nos launches atuais, mas a semântica difere — ver [🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas > 4. Semântica de `angular.z` no `/cmd_vel` — ✅ resolvido na v2.1](../05%20-%20Analise%20%26%20Referencia/%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md#4-semântica-de-angularz-no-cmd_vel---resolvido-na-v21).

---

## 2. `odom_to_tf.py` — Nó `odom_to_tf_broadcaster` (executável `odom_to_tf`)

Usado por `formula_gazebo/launch/gazebo.launch.py`. O plugin `OdometryPublisher` do Gazebo publica `/odom` mas **não** publica TF no lado ROS; este nó converte cada `Odometry` em `TransformStamped odom → base_footprint` com o mesmo stamp da mensagem (50 Hz).

```python
t.header.stamp = msg.header.stamp        # tempo de simulação da própria odometria
t.header.frame_id = 'odom'; t.child_frame_id = 'base_footprint'
t.transform.translation = pose.position; t.transform.rotation = pose.orientation
```

### Transformadas estáticas adicionais

No construtor publica, via `StaticTransformBroadcaster`, seis transformadas com pai `base_footprint`:

| Filho | (x, y, z) | Motivo declarado |
|---|---|---|
| `lidar_link` | (−0,15; 0; 0,98) | "garantir TF para nuvem mesmo com atraso de relógio" |
| `formula_car/base_footprint/lidar` | idem | alias caso o Gazebo publique frame escopado |
| `camera_link` | (1,36; 0; 0,26) | idem |
| `formula_car/base_footprint/camera` | idem | alias |
| `proximity_sensor_link` | (1,44; 0; 0,14) | idem |
| `formula_car/base_footprint/proximity_scan` | idem | alias |

**Problema:** `lidar_link`, `camera_link` e `proximity_sensor_link` já são filhos de `chassis_link` na TF do `robot_state_publisher`. Frame com dois pais viola o modelo de árvore do tf2; como os valores coincidem numericamente (a cadeia `base_footprint → base_link → chassis_link` é identidade), o RViz não mostra deslocamento, mas gera avisos e o `view_frames` fica inconsistente. Os aliases `formula_car/...` são redundantes desde que o xacro usa `<gz_frame_id>`. Detalhes e correção em [🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas > 2. Conflito de TF (dois pais para o mesmo frame) — ✅ resolvido na v2.1](../05%20-%20Analise%20%26%20Referencia/%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md#2-conflito-de-tf-dois-pais-para-o-mesmo-frame---resolvido-na-v21).

### Por que não usar `robot_localization`/EKF

Nesta fase, `/odom` é ground truth (sem ruído nem drift), então a TF direta é exata. Quando a odometria real (rodas `/odom_wheel` + IMU) entrar, este nó seria substituído pelo `ekf_node` — ver 🧭 Fusao Sensorial (EKF com Rodas, IMU e GPS) para Odometria Autonoma.

---

## 3. `joint_state_broadcaster.py` — removido na v2

Publicava a 30 Hz um `JointState` com as 6 juntas em zero e não era referenciado por nenhum launch (em `gazebo.launch.py` as juntas vêm do plugin `JointStatePublisher` do Gazebo; em `display.launch.py`, do simulador cinemático). Removido em 2026-09-16 ([🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas > 5. Código Morto e Parâmetros Não Usados](../05%20-%20Analise%20%26%20Referencia/%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md#5-código-morto-e-parâmetros-não-usados)).

---

## 4. Tabela Comparativa dos Nós Auxiliares

| Nó | Launch | Assina | Publica | Timer | Linhas |
|---|---|---|---|---|---|
| `formula_gazebo/kinematic_car_sim` | `display` | `/cmd_vel` | `/joint_states`, TF `odom→base_footprint` | 50 Hz | 149 |
| `formula_gazebo/odom_to_tf` | `gazebo` | `/odom` | TF `odom→base_footprint` + 6 estáticas | — (por mensagem) | 85 |
| `formula_autonomy/camera_viewer` | nenhum (manual) | `/camera/image_raw`, `/odom`, `/cmd_vel` | janela OpenCV | — | 122 |

---

## Ver também

* [🌐 Launch do Gazebo, Ponte ros_gz_bridge e Arvore TF (gazebo.launch.py)](../02%20-%20Modelo%20%26%20Simulacao/%F0%9F%8C%90%20Launch%20do%20Gazebo%2C%20Ponte%20ros_gz_bridge%20e%20Arvore%20TF%20%28gazebo.launch.py%29.md) — onde estes nós são lançados e a árvore TF resultante
* [🚗 Modelo URDF-Xacro do Monoposto FSD (formula.urdf.xacro)](../02%20-%20Modelo%20%26%20Simulacao/%F0%9F%9A%97%20Modelo%20URDF-Xacro%20do%20Monoposto%20FSD%20%28formula.urdf.xacro%29.md) — nomes das juntas publicadas
* [📚 Glossario FSD e Fundamentos Matematicos do Piloto Autonomo > Geometria de Ackermann](../05%20-%20Analise%20%26%20Referencia/%F0%9F%93%9A%20Glossario%20FSD%20e%20Fundamentos%20Matematicos%20do%20Piloto%20Autonomo.md#geometria-de-ackermann)
