---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "01 - Arquitetura & Setup"
topico: "Comandos prontos: pistas, missões, overlays, planejador FSD, cor pela câmera e testes automáticos"
data_atualizacao: 2026-12-07
autor: "Lucas Fernandes Christen"
tags:
  - ros2
  - ros2-jazzy
  - gazebo-harmonic
  - comandos
  - driverless
---

# ⌨️ Comandos de Execução — Pistas, Missões e Testes

> Cola de comandos completos. Cada bloco já traz os `source`, então pode ser colado direto num terminal novo. Instalação e troubleshooting: [🚀 Setup e Execucao da Simulacao FSD (ROS 2 Jazzy + Gazebo Harmonic)](%F0%9F%9A%80%20Setup%20e%20Execucao%20da%20Simulacao%20FSD%20%28ROS%202%20Jazzy%20%2B%20Gazebo%20Harmonic%29.md). Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

## 📍 Onde fica cada coisa

| O quê | Caminho |
|---|---|
| Código (git, GitHub `Lucas-Christen/UTForce-Autonomo`, branch `main`) | `~/dev/pessoal/formula_student_driverless` |
| Workspace ROS 2 (build) | `~/dev/ros2_ws` (`src/formula_student_driverless` é um link para o código) |
| Parâmetros do piloto | `formula_autonomy/config/pilot.yaml` |
| Pistas | `formula_gazebo/worlds/<nome>.sdf` + `<nome>.yaml` (pose de largada) |

> [!warning] Mudou código? Recompile
> O workspace **não** usa `--symlink-install`: qualquer edição em `.py` só vale depois do build.

```bash
source /opt/ros/jazzy/setup.bash && cd ~/dev/ros2_ws && colcon build && source install/setup.bash
```

## 🏁 Pistas disponíveis

| `world:=`        | Pista                                                   | Comprimento | Largura | Raio mín. | Situação                                           |
| ---------------- | ------------------------------------------------------- | ----------- | ------- | --------- | -------------------------------------------------- |
| `track` (padrão) | Pista original                                          | —           | —       | —         | ✅ 5 voltas, melhor 46,2 s                          |
| `autocross_a`    | Curva larga, chicane, slalom, hairpin R≈4,5 m           | 185 m       | 3,2 m   | 4,4 m     | ✅ com planejador FSD (ver abaixo)                  |
| `oval`           | 2 retas + 2 semicírculos                                | 120 m       | 3,6 m   | 8,0 m     | ✅                                                  |
| `oval_dyn`       | Oval com cones **não estáticos** (para `scoring:=true`) | 120 m       | 3,6 m   | 8,0 m     | ⚠️ lento (RTF 0,2–0,3)                             |
| `skidpad`        | “8” com círculos R=9,125 m                              | 180 m       | 3,0 m   | 9,1 m     | ⚠️ abre, mas falta a lógica de percurso do skidpad |
| `acceleration`   | Reta de 75 m + 100 m de frenagem                        | 180 m       | 3,0 m   | —         | ⚠️ abre, mas falta a lógica de percurso da prova   |

## 🚗 Rodar com a janela aberta (2 terminais)

**Terminal 1 — Gazebo + RViz** (troque `autocross_a` pela pista desejada):

```bash
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash && ros2 launch formula_gazebo gazebo.launch.py world:=autocross_a
```

**Terminal 2 — piloto** (depois que o carro aparecer):

```bash
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash && ros2 launch formula_autonomy pilot.launch.py
```

Para parar: `Ctrl+C` no terminal 2 e depois no 1.

### Opções do `gazebo.launch.py`

| Argumento | Padrão | Para quê |
|---|---|---|
| `world:=<nome>` | `track` | Escolhe a pista (tabela acima) |
| `rviz:=false` | `true` | Não abre o RViz |
| `headless:=true` | `false` | Gazebo sem janela (testes) |
| `localization:=ekf_can` | `ground_truth` | Pose vinda de EKF sobre o contrato CAN (como no carro real); `ekf` = GNSS RTK simulado direto |
| `gnss_sigma:=1.0` | `0.05` | Ruído do GNSS em metros (RTK ≈ 0,05; GNSS simples ≈ 1,0) |
| `gnss_dropout:=0.1` | `0.0` | Fração de amostras GNSS perdidas |
| `scoring:=true` | `false` | Conta cones derrubados (+2 s/cone); só com `world:=oval_dyn` |

### Opções do `pilot.launch.py`

| Argumento | Para quê |
|---|---|
| `overlay:=<arquivo.yaml>` | YAML com **só as chaves que mudam** sobre o `pilot.yaml` (forma recomendada) |
| `params_file:=<arquivo.yaml>` | Substitui o `pilot.yaml` inteiro |

Formato de um overlay:

```yaml
autonomous_pilot:
  ros__parameters:
    recon_speed: 2.5
```

## 🧭 Planejador FSD + cor dos cones (configuração que passa no `autocross_a`)

O `pilot.yaml` padrão ainda usa o planejador Delaunay histórico, que **bate no `autocross_a`**. Para o autocross, use o planejador da FaSTTUBe (`ft-fsd-path-planning`) com cor dos cones.

| Modo | Cor dos cones vem de | Uso | Resultado no `autocross_a` |
|---|---|---|---|
| Câmera | Câmera (HSV + votos no mapa) | **Carro real** e validação | ✅ 5 voltas, 0 anti-stuck, melhor 73,2 s |
| Oráculo | Arquivo do mundo (`.sdf`) | **Só simulação**, para isolar planejamento/controle | ✅ 4 voltas, 0 anti-stuck, melhor 73,5 s |
| Pilot padrão | — | Referência antiga | ⚠️ 3 voltas com 10 anti-stuck, melhor 89,7 s |

**1. Criar o overlay da câmera** (uma vez; grava em `~/fsd_overlay_ac_fsd_camera.yaml`):

```bash
printf 'autonomous_pilot:\n  ros__parameters:\n    path_planner: fsd\n    fsd_mission: autocross\n    racing_target_source: fsd\n    use_camera_color: true\n    sim_cone_colors_world: ""\n    telemetry_csv: /tmp/fsd_ac_camcor.csv\n' > ~/fsd_overlay_ac_fsd_camera.yaml && cat ~/fsd_overlay_ac_fsd_camera.yaml
```

**2. Terminal 1 — Gazebo no autocross:**

```bash
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash && ros2 launch formula_gazebo gazebo.launch.py world:=autocross_a
```

**3. Terminal 2 — piloto com planejador FSD e cor pela câmera:**

```bash
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash && ros2 launch formula_autonomy pilot.launch.py overlay:=$HOME/fsd_overlay_ac_fsd_camera.yaml
```

No terminal 2, a cada segundo:
- `[COR] ... | mapa: 109/112 cones com cor` — quantos cones do mapa já têm cor votada.
- `[FSD-PATH] alvo da biblioteca em 100% dos ciclos` — quanto o caminho da biblioteca foi usado (o resto cai no Delaunay).

**Variante com oráculo (só sim):** troque `use_camera_color: true` por `use_camera_color: false` e `sim_cone_colors_world: ""` por `sim_cone_colors_world: autocross_a`.

> [!info] Dependências do planejador FSD
> Instaladas com `pip install --user -r requirements.txt` (`fsd-path-planning` fixado num commit, `numba<0.60` por conflito com o `python3-coverage` do Ubuntu 24.04). Sem a biblioteca, o piloto avisa no log e cai no Delaunay.

## 🎯 Missões FS

A missão é um parâmetro do piloto (`mission`), passado por overlay. Padrão: `endurance` (voltas sem limite).

| `mission:` | Comportamento |
|---|---|
| `endurance` | Sem limite de voltas (padrão) |
| `trackdrive` | 10 voltas e parada controlada |
| `autocross` | 1 volta e parada controlada |
| `skidpad` | 4 voltas e parada (lógica do “8” ainda pendente) |
| `acceleration` | Para após 75 m (lógica da prova ainda pendente) |

`mission_laps: N` sobrescreve o número de voltas; `mission_stop_distance` (padrão 30 m) é a distância de parada após a linha.

Exemplo — trackdrive de 3 voltas no oval. **Criar o overlay:**

```bash
printf 'autonomous_pilot:\n  ros__parameters:\n    mission: trackdrive\n    mission_laps: 3\n' > ~/fsd_overlay_trackdrive3.yaml && cat ~/fsd_overlay_trackdrive3.yaml
```

**Terminal 1:**

```bash
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash && ros2 launch formula_gazebo gazebo.launch.py world:=oval
```

**Terminal 2:**

```bash
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash && ros2 launch formula_autonomy pilot.launch.py overlay:=$HOME/fsd_overlay_trackdrive3.yaml
```

## 📡 Localização como no carro real (EKF + GNSS)

**Terminal 1:**

```bash
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash && ros2 launch formula_gazebo gazebo.launch.py localization:=ekf_can gnss_sigma:=1.0
```

**Terminal 2** (overlay do repositório para pose ruidosa):

```bash
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash && ros2 launch formula_autonomy pilot.launch.py overlay:=$HOME/dev/pessoal/formula_student_driverless/formula_autonomy/config/pilot_overlay_gnss.yaml
```

Detalhes: [🔗 Plano Sim-para-Carro - Pilha de Localizacao Unica sobre a Telemetria CAN (v2.4)](../05%20-%20Analise%20%26%20Referencia/%F0%9F%94%97%20Plano%20Sim-para-Carro%20-%20Pilha%20de%20Localizacao%20Unica%20sobre%20a%20Telemetria%20CAN%20%28v2.4%29.md).

## 🤖 Teste automático sem janela (`integration_test.sh`)

Sobe Gazebo headless + piloto por N segundos, resume e diz **PASSOU/FALHOU**. Aborta se já houver um `gz sim` rodando.

```bash
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash && cd ~/dev/pessoal/formula_student_driverless && tools/integration_test.sh --world autocross_a --duration 420 --min-laps 3 --max-anti-stuck 2 --out-dir ~/fsd_run_ac_fsd_camera --pilot-args "overlay:=$HOME/fsd_overlay_ac_fsd_camera.yaml"
```

| Opção | Padrão | Para quê |
|---|---|---|
| `--world <nome>` | `track` | Pista |
| `--duration <s>` | 300 | Tempo de simulação |
| `--min-laps N` | 2 | Voltas mínimas para passar |
| `--max-anti-stuck N` | 0 | Acionamentos máximos do anti-stuck |
| `--out-dir <pasta>` | — | Onde salvar `sim.log`, `pilot.log`, `topics.log`, `summary.json` |
| `--params <yaml>` | `pilot.yaml` | Troca o YAML inteiro |
| `--pilot-args "..."` | — | Argumentos extras do piloto (ex.: `overlay:=...`) |
| `--gazebo-args "..."` | — | Argumentos extras do Gazebo (ex.: `scoring:=true`) |

Ver o resultado:

```bash
cat ~/fsd_run_ac_fsd_camera/summary.json
```

## 🧪 Testes unitários

```bash
source /opt/ros/jazzy/setup.bash && cd ~/dev/pessoal/formula_student_driverless/formula_autonomy && python3 -m pytest -q test
```

Hoje: **82 testes** em `formula_autonomy`. Os de `formula_gazebo` precisam do ROS sourced:

```bash
source /opt/ros/jazzy/setup.bash && cd ~/dev/pessoal/formula_student_driverless/formula_gazebo && python3 -m pytest -q test
```

## 📊 Telemetria e análise de direção

Ligue o CSV com `telemetry_csv: /tmp/fsd_telemetry.csv` num overlay, rode as voltas e depois:

```bash
source /opt/ros/jazzy/setup.bash && cd ~/dev/pessoal/formula_student_driverless && python3 tools/analyze_tracking.py /tmp/fsd_telemetry.csv
```

> [!note] `e_lat` mede distância à centerline de Delaunay, **não** o erro de seguimento no modo RACING_LINE.

## 🎨 Avaliar a cor dos cones pela câmera (bag)

**1. Gravar** câmera + LiDAR + odometria enquanto a simulação roda (num terceiro terminal; `Ctrl+C` para parar):

```bash
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash && mkdir -p ~/fsd_bags && ros2 bag record -s mcap -o ~/fsd_bags/cor_teste /camera/image_raw /lidar/points /odom /clock
```

**2. Medir** acerto por distância, erro de posição das manchas e cor final de cada cone do mapa (salva imagens de acertos/erros em `~/fsd_eval_cor`):

```bash
source /opt/ros/jazzy/setup.bash && source ~/dev/ros2_ws/install/setup.bash && cd ~/dev/pessoal/formula_student_driverless/formula_autonomy && PYTHONPATH=$PWD:$PYTHONPATH python3 ../tools/eval_cone_color.py ~/fsd_bags/cor_teste autocross_a ~/fsd_eval_cor --blobs
```

Resultado de referência (2026-12-03): 99,1% de acerto quando o cone está na imagem; mapa com 106/112 cones certos.

## 🧰 Outras ferramentas (`tools/`)

| Script | Para quê |
|---|---|
| `record_ekf_bag.sh` | Grava bag de uma corrida headless com EKF |
| `analyze_ekf_bag.py <bag>` | Analisa o EKF gravado |
| `analyze_landmark_bag.py <bag>` | Avalia a pose por landmarks |
| `summarize_run.py <out_dir>` | Resume logs de uma corrida em JSON |
| `kus_ab_study.sh` | Estudo A/B do estimador de K_us |

## 🩺 Problemas comuns

| Sintoma | Causa | Solução |
|---|---|---|
| Gazebo cai com *segmentation fault* (Ogre2) logo ao abrir | Driver NVIDIA atualizado sem reiniciar (`nvidia-smi` diz *Driver/library version mismatch*) | Reiniciar o PC |
| `integration_test.sh` aborta na hora | Já existe um `gz sim` aberto | Fechar a simulação aberta |
| Mudança no código não fez efeito | Build sem `--symlink-install` | Rodar o `colcon build` do topo desta nota |
| `[FSD-PATH]` mostra 0% ou aviso de biblioteca ausente | `fsd-path-planning` não instalado | `pip install --user -r requirements.txt` na raiz do código |
