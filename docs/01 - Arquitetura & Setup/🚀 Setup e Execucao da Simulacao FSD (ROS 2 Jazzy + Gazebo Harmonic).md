---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "01 - Arquitetura & Setup"
topico: "Instalação, execução, inspeção e troubleshooting da simulação"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - ros2
  - ros2-jazzy
  - gazebo-harmonic
  - colcon
  - troubleshooting
  - driverless
---

# 🚀 Setup e Execução da Simulação FSD

> Guia operacional: do zero até o carro dando voltas sozinho, com comandos de inspeção e resolução dos problemas mais prováveis. Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).
>
> **Só quer os comandos?** Pistas (`world:=`), missões, planejador FSD, cor pela câmera e testes automáticos estão prontos para colar em [⌨️ Comandos de Execucao - Pistas, Missoes e Testes](%E2%8C%A8%EF%B8%8F%20Comandos%20de%20Execucao%20-%20Pistas%2C%20Missoes%20e%20Testes.md).

---

## 1. Pré-requisitos

| Item | Como verificar |
|---|---|
| Ubuntu/Kubuntu 24.04 | `lsb_release -a` |
| ROS 2 Jazzy Jalisco | `ls /opt/ros/jazzy/setup.bash` |
| Gazebo Harmonic + ponte | `sudo apt install ros-jazzy-ros-gz` (instala `gz-sim8`, `ros_gz_sim`, `ros_gz_bridge`) · `gz sim --version` |
| Ferramentas de build | `sudo apt install python3-colcon-common-extensions python3-rosdep` |
| GPU/OpenGL funcional | os dois sensores `gpu_lidar` e a câmera usam o render engine **ogre2**; sem aceleração gráfica a simulação fica muito lenta ou os sensores não publicam |
| Extras para a câmera OpenCV | `sudo apt install ros-jazzy-cv-bridge python3-opencv` |

---

## 2. Instalação (uma vez)

```bash
cd /home/lucaschristen/dev/pessoal/formula_student_driverless
./setup_workspace.sh
```

O que acontece está detalhado em [🧱 Estrutura do Pacote formula_description (CMake, package.xml e setup_workspace.sh) > 5. `setup_workspace.sh` (v2)](%F0%9F%A7%B1%20Estrutura%20do%20Pacote%20formula_description%20%28CMake%2C%20package.xml%20e%20setup_workspace.sh%29.md#5-setup_workspacesh-v2). Resultado esperado no final:

```
✅ Formula Student Driverless configurado com sucesso!
```

Verificação:

```bash
source ~/dev/ros2_ws/install/setup.bash
ros2 pkg prefix formula_autonomy             # ~/dev/ros2_ws/install/formula_autonomy
ros2 pkg executables formula_gazebo          # odom_to_tf, kinematic_car_sim
ros2 pkg executables formula_autonomy        # autonomous_pilot, camera_viewer
cd ~/dev/pessoal/formula_student_driverless/formula_autonomy && python3 -m pytest -q   # 70 passed
```

---

## 3. Execução

### Terminal 1 — Simulação

```bash
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash
ros2 launch formula_gazebo gazebo.launch.py
```

Argumentos aceitos:

| Argumento | Padrão | Efeito |
|---|---|---|
| `rviz` | `true` | `rviz:=false` não abre o RViz2 (útil em máquinas fracas) |
| `headless` | `false` | `headless:=true` roda só o servidor (`gz sim -s --headless-rendering`), sem GUI — usado nos testes de integração |

Sequência que deve aparecer no log: Gazebo abre a janela com a pista, `ros_gz_sim create` spawna `formula_car` em $(0,0,0{,}28)$, o `parameter_bridge` carrega `config/bridge.yaml` e `odom_to_tf` imprime *"Transmissor TF ... ativo"*. A simulação já inicia **rodando** (flag `-r`).

### Terminal 2 — Piloto autônomo

```bash
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash
ros2 launch formula_autonomy pilot.launch.py                     # usa config/pilot.yaml
# ou, sem launch:
ros2 run formula_autonomy autonomous_pilot --ros-args --params-file <caminho>/pilot.yaml
```

Para experimentar outra configuração: `ros2 launch formula_autonomy pilot.launch.py params_file:=/caminho/meu.yaml` (qualquer campo de `PilotConfig`, ex.: `recon_speed`, `lookahead_max_racing`, `vehicle.mass`).

Log esperado:

```
🏎️  FÓRMULA STUDENT DRIVERLESS - RACING PILOT ATIVO
Volta 1: Reconhecimento e Gravação da Pista (~8 km/h)
...
🟢 ODOMETRIA CONECTADA em (0.00, 0.00)
[RECONHECIMENTO (V1)] Vel:  7.9 km/h | G: 0.12G | Kamm:  9% | Kus: 1.8°/G | FL:612N/FR:615N | ACELERAÇÃO EM RETA
```

Ao fechar a Volta 1 (≥ 12 s e passagem a menos de 2,5 m da origem):

```
🏁 VOLTA 1 (RECONHECIMENTO) CONCLUÍDA! Tempo: 58.31s
🗺️ PISTA TOTALMENTE MAPEADA COM 74 CONES REAIS!
🎯 [AUTO-CALIBRAÇÃO MÉTODO 1] K_us identificado: 2.14°/G ...
🏎️ RACING LINE CALCULADA COM 219 WAYPOINTS ÓTIMOS!
🔥 INICIANDO MODO RACING: TANGENCIANDO ÁPICES (OUT-IN-OUT)!
```

### Terminal 3 (opcional) — Câmera onboard com HUD

```bash
ros2 run formula_autonomy camera_viewer
```

### Modo alternativo — apenas RViz, sem Gazebo

```bash
ros2 launch formula_gazebo display.launch.py
# em outro terminal, teleoperação manual:
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Usa o nó `kinematic_car_sim` (ex `car_controller.py`) como "simulador cinemático" (ver [🕹️ Controlador Ackermann Cinematico e Nos Auxiliares FSD (car_controller.py e odom_to_tf.py)](../04%20-%20Controle%20%26%20Dinamica%20Veicular/%F0%9F%95%B9%EF%B8%8F%20Controlador%20Ackermann%20Cinematico%20e%20Nos%20Auxiliares%20FSD%20%28car_controller.py%20e%20odom_to_tf.py%29.md)). Não há sensores nem cones; serve para validar URDF, TF e esterço Ackermann visualmente.

---

## 4. Comandos de Inspeção Úteis

```bash
# Tópicos e taxas
ros2 topic list
ros2 topic hz /lidar/points            # ~10 Hz
ros2 topic hz /imu/data                # ~100 Hz
ros2 topic hz /odom                    # ~50 Hz
ros2 topic echo /cmd_vel               # comandos do piloto (linear.x, angular.z)

# Árvore TF
ros2 run tf2_tools view_frames         # gera frames.pdf
ros2 run tf2_ros tf2_echo odom base_footprint

# Lado Gazebo
gz topic -l                            # tópicos nativos gz
gz topic -e -t /odom_wheel             # odometria de rodas do plugin Ackermann (não bridgeada)
gz model --list

# Teleop manual sobrepondo o piloto (cuidado: dois publishers em /cmd_vel)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

---

## 5. Variáveis de Ambiente Relevantes

| Variável | Quem define | Para quê |
|---|---|---|
| `GZ_SIM_RESOURCE_PATH` | `gazebo.launch.py` (prefixa `<pkg_parent>:<pkg_share>:...:/opt/ros/jazzy/share`) | Gazebo resolver `package://formula_description/meshes/*.stl` e `model://` |
| `ROS_DOMAIN_ID` | usuário | isolar DDS se houver outras máquinas na rede |
| `LIBGL_ALWAYS_SOFTWARE=1` | usuário (fallback) | forçar render por software se ogre2 falhar em VM |
| `QT_QPA_PLATFORM=xcb` | usuário (Wayland) | evitar problemas do Gazebo GUI/RViz em sessões Wayland |

---

## 6. Troubleshooting

| Sintoma | Causa provável | Ação |
|---|---|---|
| Carro aparece **branco/sem mesh** no Gazebo | `GZ_SIM_RESOURCE_PATH` não inclui o `share` do pacote | Rodar via `ros2 launch` (não `gz sim` direto); conferir `echo $GZ_SIM_RESOURCE_PATH` |
| `/lidar/points` não publica | GPU/ogre2 indisponível; sensor system não carregou | Ver log do Gazebo por `[Sensors]`; testar `LIBGL_ALWAYS_SOFTWARE=1`; garantir `ros-jazzy-ros-gz` completo |
| Piloto não se move, log parado em *"RACING PILOT ATIVO"* | `/odom` não chega (bridge falhou ou spawn falhou) | `ros2 topic hz /odom`; verificar se `formula_car` existe em `gz model --list` |
| RViz mostra `No transform from [lidar_link] to [odom]` | `odom_to_tf` não subiu ou `use_sim_time` divergente | Checar `/clock` bridgeado; todos os nós do launch usam `use_sim_time: true`, o piloto declara o parâmetro internamente |
| Aviso TF *"TF_REPEATED_DATA"* ou frame com dois pais | versão < 2.1 do `odom_to_tf` (publicava estáticas duplicadas) | Atualizar para v2.1; ver [🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas > 2. Conflito de TF (dois pais para o mesmo frame) — ✅ resolvido na v2.1](../05%20-%20Analise%20%26%20Referencia/%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md#2-conflito-de-tf-dois-pais-para-o-mesmo-frame---resolvido-na-v21) |
| `ModuleNotFoundError: cv_bridge` | pacote de sistema ausente (declarado como `exec_depend` opcional) | `sudo apt install ros-jazzy-cv-bridge python3-opencv` |
| Volta nunca conta | carro não passa a < 2,5 m de $(0,0)$ ou volta < 12 s | Ver lógica em [🧠 Piloto Autonomo FSD - Control Loop, Modos de Volta e Pure Pursuit (autonomous_pilot.py) > 3. Cronômetro de Voltas](../04%20-%20Controle%20%26%20Dinamica%20Veicular/%F0%9F%A7%A0%20Piloto%20Autonomo%20FSD%20-%20Control%20Loop%2C%20Modos%20de%20Volta%20e%20Pure%20Pursuit%20%28autonomous_pilot.py%29.md#3-cronômetro-de-voltas) |
| Carro para com log `[SAFE_STOP]` | anti-stuck esgotou `recovery_max_attempts` (3) no mesmo local | Aguarda 5 s e tenta de novo sozinho; ou reposicionar via GUI do Gazebo |
| Simulação lenta (RTF < 0,5) | chassis.stl de 144 k triângulos + 2 LiDARs GPU | Rodar `rviz:=false` ou `headless:=true`; reduzir `samples` em `sensors.xacro`; simplificar STL |

---

## 7. Encerramento Limpo

`Ctrl+C` no Terminal 1 derruba Gazebo, bridge, RSP, `odom_to_tf` e RViz juntos (todos filhos do launch). O piloto no Terminal 2 (filho de `pilot.launch.py`) captura `KeyboardInterrupt` e chama `destroy_node()`/`shutdown()`. Se sobrar processo `gz sim` órfão: `pkill -f "gz sim"`.

---

## Ver também

* [🌐 Launch do Gazebo, Ponte ros_gz_bridge e Arvore TF (gazebo.launch.py)](../02%20-%20Modelo%20%26%20Simulacao/%F0%9F%8C%90%20Launch%20do%20Gazebo%2C%20Ponte%20ros_gz_bridge%20e%20Arvore%20TF%20%28gazebo.launch.py%29.md)
* [👁️ Visualizacao RViz2 e Camera Onboard com HUD (formula.rviz e camera_viewer.py)](../02%20-%20Modelo%20%26%20Simulacao/%F0%9F%91%81%EF%B8%8F%20Visualizacao%20RViz2%20e%20Camera%20Onboard%20com%20HUD%20%28formula.rviz%20e%20camera_viewer.py%29.md)
* Setup análogo documentado para o JetBot: 🚀 Setup do Ambiente ROS 2 Jazzy, Gazebo Harmonic e Dependencias

---

## 8. Teste de Integração Headless (reprodutível)

Executado em 2026-09-16 após a reestruturação, sem GUI:

```bash
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash
export QT_QPA_PLATFORM=offscreen
ros2 launch formula_gazebo gazebo.launch.py headless:=true rviz:=false &
sleep 20 && ros2 launch formula_autonomy pilot.launch.py
```

| Verificação | Resultado |
|---|---|
| `ros2 topic hz` | `/odom` 47,8 Hz · `/lidar/points` 9,5 Hz · `/imu/data` 95 Hz |
| Volta 1 | concluída em 66,0 s (sim), 36 amostras de calibração, $K_{us}$ = 3,98 °/G (v2.0); v2.1 padrão: 65,8 s, 6,54 °/G |
| Racing line | 227 waypoints, perfil 2,2–3,8 m/s |
| Volta 2 | 13,6 km/h nas retas, 8,6 km/h nas curvas, sem anti-stuck |
| Voltas 3–7 (v2.1) | 47,3 → 46,8 s, máx 15,8 km/h, 0 anti-stuck |
| Volta 3 | iniciada (fator ×1,08) |
