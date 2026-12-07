---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "05 - Análise & Referência"
topico: "Conceitos, fórmulas e termos usados no código, com ponte para onde cada um aparece"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - glossario
  - fundamentos
  - dinamica-veicular
  - geometria-computacional
  - controle
  - driverless
---

# 📚 Glossário FSD e Fundamentos Matemáticos do Piloto Autônomo

> Referência rápida dos conceitos que o código assume conhecidos. Cada verbete aponta para a nota onde o conceito é aplicado. Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## Competição e Domínio

### Formula Student Driverless (FSD)
Categoria da Formula Student em que o monoposto percorre pistas delimitadas por cones **sem piloto**. Provas: Acceleration, Skidpad, Autocross (pista desconhecida, 1 volta) e Trackdrive (10 voltas na pista já mapeada). O projeto simula um **Trackdrive**: Volta 1 = mapeamento (como o Autocross), Voltas 2+ = hot laps. Regras de cor: azul à esquerda, amarelo à direita, laranja para largada/parada. → 🤖 Sistemas Autonomos e Formula Driverless, [🏁 Pista de Cones FSD e Mundo Gazebo (track.sdf)](../02%20-%20Modelo%20%26%20Simulacao/%F0%9F%8F%81%20Pista%20de%20Cones%20FSD%20e%20Mundo%20Gazebo%20%28track.sdf%29.md)

### EBS (Emergency Brake System) / RES
Sistema de frenagem de emergência exigido pela regra; o projeto **não** o modela (o anti-stuck não tem estado terminal). → [🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas](%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md)

---

## Geometria e Cinemática

### Bicycle model (modelo de bicicleta)
Reduz o carro de 4 rodas a 2 (uma por eixo) no plano. Com velocidade $v$, esterço $\delta$ e entre-eixos $L$:
$$\dot\psi = \frac{v \tan\delta}{L}, \quad \dot x = v\cos\psi, \quad \dot y = v\sin\psi$$
Usado por `car_controller.py` para integrar a pose e, implicitamente, por todo o piloto ao converter curvatura em esterço. → [🕹️ Controlador Ackermann Cinematico e Nos Auxiliares FSD (car_controller.py e odom_to_tf.py)](../04%20-%20Controle%20%26%20Dinamica%20Veicular/%F0%9F%95%B9%EF%B8%8F%20Controlador%20Ackermann%20Cinematico%20e%20Nos%20Auxiliares%20FSD%20%28car_controller.py%20e%20odom_to_tf.py%29.md)

### Geometria de Ackermann
Em curva, as rodas dianteiras devem apontar para o mesmo centro de rotação; a interna vira mais. Com raio $R = L/\tan\delta$ e bitola $W$:
$$\delta_{int} = \arctan\frac{L}{R - W/2}, \qquad \delta_{ext} = \arctan\frac{L}{R + W/2}$$
Implementado em `car_controller.py` e internamente pelo plugin `gz::sim::systems::AckermannSteering`. → [🚗 Modelo URDF-Xacro do Monoposto FSD (formula.urdf.xacro)](../02%20-%20Modelo%20%26%20Simulacao/%F0%9F%9A%97%20Modelo%20URDF-Xacro%20do%20Monoposto%20FSD%20%28formula.urdf.xacro%29.md)

### Curvatura $\kappa$
Inverso do raio de curvatura: $\kappa = 1/R$ (m⁻¹). Relações usadas: $\delta = \arctan(L\kappa)$; $a_y = v^2\kappa$; $\omega = v\kappa$. Curvatura discreta de **Menger** para três pontos $p_1, p_2, p_3$:
$$\kappa = \frac{4\,\text{Área}(p_1p_2p_3)}{|p_1p_2|\,|p_2p_3|\,|p_1p_3|} = \frac{2\,|v_1 \times v_2|}{d_1 d_2 \cdot \text{chord}}$$
→ [📈 Otimizador de Racing Line por Curvatura Minima e Perfil G-G (racing_line_optimizer.py)](../03%20-%20Percepcao%20%26%20Planejamento/%F0%9F%93%88%20Otimizador%20de%20Racing%20Line%20por%20Curvatura%20Minima%20e%20Perfil%20G-G%20%28racing_line_optimizer.py%29.md)

### Twist e taxa de guinada
`geometry_msgs/Twist` em veículos terrestres: `linear.x` = velocidade (m/s), `angular.z` = **taxa de guinada** $\omega$ (rad/s). Para um veículo Ackermann, $\omega = v\tan\delta/L$ e $\delta = \arctan(L\omega/v)$; o plugin do Gazebo usa o raio $R = v/\omega$. Enviar o ângulo $\delta$ no campo de $\omega$ (erro corrigido na v2.1) esterça $v/L$ vezes mais que o pretendido.

### Pure Pursuit
Controlador geométrico de seguimento de caminho. Escolhe um ponto do caminho a uma distância de lookahead $l_d$ e comanda a curvatura do arco que passa pela origem do veículo (tangente ao eixo $x$) e pelo alvo $(t_x, t_y)$:
$$\kappa = \frac{2\, t_y}{l_d^2}, \qquad l_d^2 = t_x^2 + t_y^2$$
Lookahead maior ⇒ trajetória mais suave, corta curvas; menor ⇒ mais fiel, oscila. O piloto usa $l_d = 1{,}8 + 0{,}15v$ (2,1–3,0 m). → [🧠 Piloto Autonomo FSD - Control Loop, Modos de Volta e Pure Pursuit (autonomous_pilot.py)](../04%20-%20Controle%20%26%20Dinamica%20Veicular/%F0%9F%A7%A0%20Piloto%20Autonomo%20FSD%20-%20Control%20Loop%2C%20Modos%20de%20Volta%20e%20Pure%20Pursuit%20%28autonomous_pilot.py%29.md)

### Quaternion → yaw
Para $q = (x, y, z, w)$:
$$\psi = \operatorname{atan2}\big(2(wz + xy),\ 1 - 2(y^2 + z^2)\big)$$
E o inverso para rotação pura em $z$: $q = (0, 0, \sin\frac{\psi}{2}, \cos\frac{\psi}{2})$.

### Transformação de frame (2D)
Local → global: $g = p_{car} + R(\psi)\, l$; global → local: $l = R(\psi)^\top (g - p_{car})$, com $R(\psi) = \begin{bmatrix}\cos\psi & -\sin\psi\\ \sin\psi & \cos\psi\end{bmatrix}$. Usado no mapeamento de cones e no seguimento da racing line.

### Frames REP-103 / REP-105
`base_footprint` (projeção no solo), `base_link`, `odom` (frame contínuo, pode ter drift — aqui é ground truth), `map` (não usado). Eixos: $x$ frente, $y$ esquerda, $z$ cima. → [🌐 Launch do Gazebo, Ponte ros_gz_bridge e Arvore TF (gazebo.launch.py)](../02%20-%20Modelo%20%26%20Simulacao/%F0%9F%8C%90%20Launch%20do%20Gazebo%2C%20Ponte%20ros_gz_bridge%20e%20Arvore%20TF%20%28gazebo.launch.py%29.md)

---

## Dinâmica Veicular

### Círculo de Kamm / Diagrama G-G
O pneu entrega uma força total limitada por $\mu F_z$; em acelerações: $\sqrt{a_x^2 + a_y^2} \le \mu g$. Frear e virar ao mesmo tempo divide o orçamento. O projeto usa $a_{max} = \mu g s$ com margem $s$. → [⚙️ Dinamica Veicular - Circulo de Kamm, K_us, Yaw Rate e Trail Braking (vehicle_physics.py)](../04%20-%20Controle%20%26%20Dinamica%20Veicular/%E2%9A%99%EF%B8%8F%20Dinamica%20Veicular%20-%20Circulo%20de%20Kamm%2C%20K_us%2C%20Yaw%20Rate%20e%20Trail%20Braking%20%28vehicle_physics.py%29.md)

### Trail braking
Técnica de pilotagem: manter frenagem decrescente durante a entrada da curva, "caminhando" pela borda do círculo de Kamm do eixo $-a_x$ para o eixo $a_y$. Carrega o eixo dianteiro (mais aderência para esterçar). O código calcula $a_{x,disp} = \sqrt{a_{max}^2 - a_y^2}$ a cada ciclo.

### Gradiente de subesterço $K_{us}$
Quanto volante adicional é necessário por unidade de aceleração lateral para manter a curva, além da geometria de Ackermann: $\delta = \arctan(L\kappa) + K_{us}\, a_y$. Unidades: rad/(m/s²) ou °/G (1 °/G = 0,00178 rad/(m/s²)). $K_{us} > 0$ = subesterçante (estável), $< 0$ = sobresterçante. Fórmula clássica: $K_{us} = \frac{m}{L}\left(\frac{l_r}{C_f} - \frac{l_f}{C_r}\right)$ com rigidezes de curva $C_f, C_r$. O projeto **estima** $K_{us}$ por mínimos quadrados na Volta 1.

### Taxa de guinada (yaw rate) $\omega_z$
Velocidade angular do chassi em torno de $z$, medida pelo giroscópio da IMU. Em regime permanente, $\omega = v\kappa$. Erro entre desejado e medido alimenta o PD de esterço (contra-esterço automático se o carro gira demais).

### Transferência de carga
Deslocamento de força normal entre rodas por aceleração: longitudinal $\Delta F_z = m a_x h_{cg}/L$; lateral $\Delta F_z = m a_y h_{cg}/t_w$. Aqui só telemetria.

### Slew rate
Máxima taxa de variação de um atuador: $|\dot\delta| \le 7{,}85$ rad/s (450°/s) para a direção.

### Velocidade-limite de curva
$v_{max} = \sqrt{a_{lat,max}/\kappa} = \sqrt{a_{lat,max} R}$. Para $R = 12$ m e $a = 7$ m/s²: 9,2 m/s.

### Distância de frenagem
$d = \frac{v^2 - v_t^2}{2a} + v\, t_{reação}$.

### Mínimos quadrados (LS) sem intercepto
Para o modelo $y = k\,x$: $\hat k = \frac{\sum x_i y_i}{\sum x_i^2}$. Versão **recursiva** (RLS) atualizaria $\hat k$ e uma covariância $P$ a cada amostra com fator de esquecimento $\lambda$ — o código usa a forma acumulativa acima com filtro passa-baixa na saída.

---

## Percepção

### PointCloud2 / `sensor_msgs_py.point_cloud2`
Mensagem ROS de nuvem de pontos em buffer binário com campos (`x`, `y`, `z`, `intensity`, ...). `read_points_numpy` converte em `ndarray (N, k)`. → [👀 Pipeline de Percepcao LiDAR 3D e Clusterizacao de Cones (lidar_callback)](../03%20-%20Percepcao%20%26%20Planejamento/%F0%9F%91%80%20Pipeline%20de%20Percepcao%20LiDAR%203D%20e%20Clusterizacao%20de%20Cones%20%28lidar_callback%29.md)

### KD-Tree
Árvore binária que particiona o espaço por coordenadas alternadas; consulta de vizinhos em raio (`query_ball_point`) em $O(\log n + k)$. `scipy.spatial.KDTree`.

### Clusterização euclidiana
Agrupar pontos por proximidade (distância < raio). Variantes: DBSCAN (densidade), Euclidean Cluster Extraction (PCL, expansão iterativa). O projeto usa single-pass com bola de 0,35 m em torno da semente.

### ROI (Region of Interest)
Recorte espacial da nuvem antes do processamento pesado. Aqui: $0{,}8 < x < 12$, $|y| < 4{,}5$, faixa de altura dos cones.

### `qos_profile_sensor_data`
Perfil QoS ROS 2 *best-effort, volatile, depth 5* — adequado a sensores de alta taxa onde perder uma mensagem é preferível a atrasar.

---

## Planejamento

### Triangulação de Delaunay
Para um conjunto de pontos no plano, a triangulação em que nenhum ponto está dentro do círculo circunscrito de qualquer triângulo; maximiza o menor ângulo. Dual do diagrama de Voronoi. `scipy.spatial.Delaunay` (Qhull), $O(n \log n)$. Em FSD: arestas que ligam cone azul a amarelo cruzam a pista; seus pontos médios formam a linha central. → [🔺 Triangulacao de Delaunay da Pista e Centerline Topologica (track_triangulator.py)](../03%20-%20Percepcao%20%26%20Planejamento/%F0%9F%94%BA%20Triangulacao%20de%20Delaunay%20da%20Pista%20e%20Centerline%20Topologica%20%28track_triangulator.py%29.md)

### Centerline / Racing line
*Centerline*: linha equidistante das bordas. *Racing line*: traçado que minimiza tempo (ou, como proxy, curvatura) usando toda a largura — **out-in-out**: entra por fora, ápice por dentro, sai por fora.

### Curvatura mínima (Minimum Curvature Trajectory)
Otimização $\min_\alpha \sum \kappa_i^2$ com $\kappa_i = \|p_{i+1} - 2p_i + p_{i-1}\|/s_i^2$, $p_i = c_i + \alpha_i n_i$, $|\alpha_i| \le \alpha_{max}$, $s_i$ = espaçamento real. Sem a normalização por $s_i^2$ o custo mede comprimento, não curvatura (erro corrigido na v2.1). Referência: Heilmeier et al., TUM, *"Minimum curvature trajectory planning and control for an autonomous race car"* (2019). → [📈 Otimizador de Racing Line por Curvatura Minima e Perfil G-G (racing_line_optimizer.py)](../03%20-%20Percepcao%20%26%20Planejamento/%F0%9F%93%88%20Otimizador%20de%20Racing%20Line%20por%20Curvatura%20Minima%20e%20Perfil%20G-G%20%28racing_line_optimizer.py%29.md)

### L-BFGS-B
*Limited-memory Broyden–Fletcher–Goldfarb–Shanno with Bounds*: método quase-Newton que aproxima a Hessiana com poucos vetores e aceita limites por variável. Precisa do gradiente (fornecido analiticamente). `scipy.optimize.minimize(method='L-BFGS-B')`.

### Perfil de velocidade backward/forward
Dado o limite lateral por ponto, o *backward pass* impõe $v_i \le \sqrt{v_{i+1}^2 + 2 a_{brake}\Delta s}$ (sempre dá para frear a tempo) e o *forward pass* impõe $v_i \le \sqrt{v_{i-1}^2 + 2 a_{accel}\Delta s}$ (limite de tração). Duas passadas em circuito fechado.

### Lookahead adaptativo
$l_d$ cresce com a velocidade para dar tempo de reação e suavizar; piso para não oscilar em baixa velocidade.

---

## Simulação e Middleware

### Gazebo Harmonic (gz-sim 8)
Versão LTS do Gazebo moderno (ex-Ignition) pareada com ROS 2 Jazzy. Plugins de sistema `gz::sim::systems::*` (Physics, Sensors, AckermannSteering, OdometryPublisher, JointStatePublisher, Imu, Contact, UserCommands, SceneBroadcaster). Render **ogre2** para sensores GPU. → [🏁 Pista de Cones FSD e Mundo Gazebo (track.sdf)](../02%20-%20Modelo%20%26%20Simulacao/%F0%9F%8F%81%20Pista%20de%20Cones%20FSD%20e%20Mundo%20Gazebo%20%28track.sdf%29.md)

### DART
Motor de física padrão do Gazebo Harmonic (Dynamic Animation and Robotics Toolkit). Escolhido quando `<physics type="ignored">`.

### SDF vs URDF vs Xacro
SDF: formato nativo do Gazebo (mundos e modelos). URDF: formato ROS de descrição de robô (árvore). Xacro: macros/expressões sobre URDF (`${pi/2}`, `<xacro:macro>`). O launch processa o Xacro → URDF string → `ros_gz_sim create` converte para SDF ao spawnar.

### `ros_gz_bridge` / `parameter_bridge`
Nó que traduz mensagens entre `gz.msgs` (protobuf sobre gz-transport) e ROS 2. Sintaxe `topic@ros_type[gz_type` (gz→ROS), `]` (ROS→gz), `@` (ambos). → [🌐 Launch do Gazebo, Ponte ros_gz_bridge e Arvore TF (gazebo.launch.py)](../02%20-%20Modelo%20%26%20Simulacao/%F0%9F%8C%90%20Launch%20do%20Gazebo%2C%20Ponte%20ros_gz_bridge%20e%20Arvore%20TF%20%28gazebo.launch.py%29.md)

### `use_sim_time` / `/clock`
Parâmetro que faz `node.get_clock()` seguir o tópico `/clock` (tempo do simulador) em vez do relógio de parede.

### tf2 / `robot_state_publisher`
Biblioteca de transformadas com árvore de frames (cada frame tem **um** pai). `robot_state_publisher` publica as transformadas fixas do URDF e as móveis a partir de `/joint_states`.

### `gpu_lidar`
Sensor gz que traça raios na GPU; publica `LaserScan` (1 camada) e/ou `PointCloudPacked` (multi-camada) em `<topic>` e `<topic>/points`.

### `ament_cmake` / `colcon` / `rosdep`
Build system ROS 2 (CMake + macros ament) · ferramenta de build de workspace · instalador de dependências de sistema a partir do `package.xml`. → [🧱 Estrutura do Pacote formula_description (CMake, package.xml e setup_workspace.sh)](../01%20-%20Arquitetura%20%26%20Setup/%F0%9F%A7%B1%20Estrutura%20do%20Pacote%20formula_description%20%28CMake%2C%20package.xml%20e%20setup_workspace.sh%29.md)

### RTF (Real Time Factor)
Razão tempo simulado / tempo real. 1,0 = tempo real. Cai com muitos triângulos de colisão ou sensores GPU pesados.

---

## Tabela de Conversões Úteis

| De | Para | Fator |
|---|---|---|
| m/s | km/h | × 3,6 |
| rad | graus | × 57,30 |
| 1 °/G de $K_{us}$ | rad/(m/s²) | × 0,00178 |
| G | m/s² | × 9,81 |
| curvatura 0,083 m⁻¹ | raio | 12 m |
| 450 °/s | rad/s | 7,85 |
| 30 Hz | período | 33,3 ms |

---

## Ver também

* Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md)
* Disciplina: Visao Geral - Robotica 2
