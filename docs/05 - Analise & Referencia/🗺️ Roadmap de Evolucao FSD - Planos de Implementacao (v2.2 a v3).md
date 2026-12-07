---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "05 - Análise & Referência"
topico: "Planos de implementação detalhados para as próximas versões (v2.2 → v3.0)"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - roadmap
  - planejamento
  - driverless
  - ros2
  - ekf
  - slam
  - visao-computacional
---

# 🗺️ Roadmap de Evolução FSD — Planos de Implementação (v2.2 → v3.0)

> Ponto de partida: **v2.1**, commit `0fd0862` ("inicio"), 39 testes, piloto completa voltas em 46,4 s sem colisões na oval.
>
> **Status (2026-09-16):** P0, P1, P2 implementados e validados em simulação; P3 validado com GNSS RTK simulado (ATE 5 cm; odometria de rodas sozinha é cega à patinagem — causa raiz achada por `ros2 bag`), P5 trackdrive validado; P4 implementado mas **falhou em simulação** (desligado por padrão). ver [🚧 Registro de Implementacao v2.2 - Planos P0 a P5 Executados](%F0%9F%9A%A7%20Registro%20de%20Implementacao%20v2.2%20-%20Planos%20P0%20a%20P5%20Executados.md) para o que entrou, resultados das corridas e pendências (lead compensation não validada, loop closure, portão laranja, skidpad/acceleration). Cada plano abaixo tem objetivo, estado atual, desenho, passos com arquivos, critérios de aceite, riscos e esforço. Ordem recomendada: **P0 → P1 → P2 → P3 → P4 → P5** (cada um depende do anterior estar estável). Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md) · Diagnóstico de origem: [🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas](%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md).

```mermaid
gantt
    title Sequência sugerida (esforço em dias úteis)
    dateFormat  X
    axisFormat  %s
    section Infra
    P0 Integração automatizada + CI        :p0, 0, 1
    section Controle
    P1 Explicar/corrigir o trim de K_us    :p1, after p0, 2
    section Pista
    P2 Gerador de pistas + limiares + envelope :p2, after p1, 3
    section Localização
    P3 Odometria realista + EKF + SLAM de cones :p3, after p2, 10
    section Percepção
    P4 Cor via câmera + cones laranja      :p4, after p2, 5
    section Regras
    P5 Missões FS, EBS e pontuação         :p5, after p3, 4
```

---

## P0 — Teste de Integração no Repositório + CI (≈ 1 dia) — v2.2

**Objetivo.** Transformar o script de integração headless (hoje em `/tmp`) em ferramenta versionada, e rodar `pytest` a cada push.

**Estado atual.** Integração feita à mão com `integration.sh`/`monitor.sh` na pasta de scratch da sessão; resultados só em log.

**Desenho.**
* `tools/integration_test.sh`: sobe `gazebo.launch.py headless:=true rviz:=false`, espera `/odom`, sobe `pilot.launch.py` (aceita `params_file`), roda por `--duration` s, encerra tudo (por PID, nunca `pkill -f` com padrão que apareça na própria linha de comando), e chama `tools/summarize_run.py`.
* `tools/summarize_run.py`: lê o log do piloto → JSON `{laps: [...], best_lap, anti_stuck, safe_stop, kus_final, max_speed_kmh, topic_rates}` e código de saída ≠ 0 se `anti_stuck > limite` ou `laps < mínimo`.
* `.github/workflows/ci.yml`: job 1 `pytest` em contêiner `ros:jazzy-ros-base` (`apt install python3-scipy python3-numpy`); job 2 opcional (manual/`workflow_dispatch`) com `osrf/ros:jazzy-desktop-full` + `gz-harmonic` para o smoke headless (GPU por software: `LIBGL_ALWAYS_SOFTWARE=1`, limite 10 min).

**Passos.**
1. Copiar/limpar `integration.sh` → `tools/integration_test.sh` (parâmetros: `--duration`, `--params`, `--out-dir`).
2. Escrever `tools/summarize_run.py` (regex sobre as linhas `VOLTA`, `PRESO/COLADO`, `SAFE_STOP`, `K_us`).
3. Adicionar `ament_flake8`/`pytest` como `colcon test` do `formula_autonomy` (`test/test_flake8.py`, `test/test_pep257.py` opcionais).
4. `ci.yml` com os dois jobs; badge no README.

**Aceite.** `tools/integration_test.sh --duration 240` termina sozinho, imprime JSON e retorna 0 na oval; CI verde no `pytest`.

**Riscos.** Renderização GPU em CI (sensores `gpu_lidar`): se o job headless falhar por EGL, manter só como `workflow_dispatch` local.

---

## P1 — Explicar e Corrigir o "Trim" de $K_{us}$ (≈ 2 dias) — v2.2

**Objetivo.** Entender por que o modo `vehicle` (K_us ≈ 0,3 °/G, fisicamente correto) provoca 12–16 colisões e o `tracking_trim` (4–6,5 °/G) zero; mover a compensação para o lugar certo no controlador, para que o estimador físico volte a ser o padrão.

**Estado atual.** Tabela A/B em [🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas > 6c. A/B do Estimador de $K_{us}$ (2026-09-16, Gazebo headless, mesma pista)](%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md#6c-ab-do-estimador-de-k_us-2026-09-16-gazebo-headless-mesma-pista). Avisos de anti-stuck já logam $(x, y)$. Hipóteses: **H1** atraso do atuador (slew 7,85 rad/s + rampa de aceleração do plugin) faz o carro entrar atrasado na curva; **H2** lookahead mínimo 2,1 m (≈ 1 s a 2,2 m/s) curto demais para o atraso; **H3** autoridade do PD de guinada (±0,12 rad, $K_p$ 0,35) insuficiente para fechar o erro sem o FF inflado.

**Desenho.**
* Gravador de telemetria por ciclo (30 Hz) em CSV, ligado por parâmetro `telemetry_csv: <path>`: `t, x, y, yaw, v, mode, kappa_target, kappa_real(wz/v), delta_ff, delta_fb, delta_cmd, delta_meas, ay, ax, wz, target_x, target_y, e_lat(centerline Delaunay), zones_front_min, recovery_state`.
* Script de análise `tools/analyze_tracking.py`: (i) atraso δ_meas vs δ_cmd por correlação cruzada; (ii) erro lateral à centerline nos 3 s antes de cada colisão; (iii) histograma de $\delta_{fb}$ saturado em ±0,12.

**Passos.**
1. `formula_autonomy/telemetry.py` (`TelemetryRecorder`, escrita bufferizada) + chamada no fim de `control_loop`.
2. Rodar 2 corridas headless com `kus_estimator: vehicle` e 2 com `tracking_trim`, mesmo `--duration`, salvando CSV.
3. Analisar. Decisão por evidência:
   * H1 confirmada → **lead compensation**: $\delta_{cmd} = \delta_{des} + \tau_{act}\,\dot\delta_{des}$ (τ estimado no passo 2), ou reduzir `min/max_acceleration` do plugin `AckermannSteering` para refletir o carro real e recalibrar.
   * H2 confirmada → `lookahead_min` dependente do atraso: $l_d = v\,(t_{lat} + 0{,}6)$ com piso 2,1 m; expor `lookahead_latency_s`.
   * H3 confirmada → subir `kp_yaw`/clip (parametrizar `yaw_fb_kp`, `yaw_fb_kd`, `yaw_fb_limit` no `VehicleParams`) e adicionar termo integral limitado (anti-windup) — este integral **é** o trim, mas explícito.
4. Tornar `kus_estimator: vehicle` o padrão **só** se passar no aceite; caso contrário manter `tracking_trim` e registrar.

**Aceite.** Com o estimador `vehicle`: 0 anti-stuck em 3 corridas consecutivas de 4 voltas, melhor volta ≤ 47 s, $K_{us}$ final entre 0,2 e 1,5 °/G. Testes unitários novos para o lead/integral e para o gravador.

**Riscos.** Efeito pode ser não linear (contato com cone vira caos); mitigar com 3 repetições por configuração e comparar distribuições, não uma corrida.

---

## P2 — Gerador de Pistas FSD, Limiares de Curvatura e Envelope Único (≈ 3 dias) — v2.3

**Objetivo.** Ter pistas que exercitem frenagem, trail braking, out-in-out e os limiares de curvatura (a oval R = 12 m não ativa nada disso: as velocidades são cortadas pelos clips 2,2–3,8 m/s).

**Estado atual.** `track.sdf` gerado por script perdido; JetBot tem gerador procedural (🗺️ Gerador Procedural de Circuitos Fechados (gen_track.py), harmônicos de Fourier + paredes). Dois envelopes de atrito divergentes (otimizador 1,10 × 0,65 vs `VehiclePhysics` 1,35 × 0,82). Limiares `0,02 / 0,04 / 0,16 / 0,60 / 0,65` calibrados quando κ valia 2/R.

**Desenho.**
* `formula_gazebo/formula_gazebo/track_generator.py` (+ entry point `gen_track`): linha central por **pontos de controle + spline Catmull-Rom** fechada (mais controlável que Fourier para hairpins), reamostrada a 0,5 m; cones a cada `spacing` (padrão 4 m em reta, 2,5 m em curva, regra FS: ≤ 5 m) deslocados ±`half_width` (padrão 1,5 m → pista 3 m, regra FS ≥ 3 m); par laranja na largada; `<pose>` de spawn e metadados em `worlds/<nome>.yaml` (largada, comprimento, largura, raio mínimo).
* Layouts prontos: `oval` (reproduz o atual), `autocross_a` (hairpin R ≈ 4,5 m + chicane + slalom 7,5 m), `skidpad` (∞ com R = 9,125 m), `acceleration` (reta 75 m).
* `gazebo.launch.py` ganha `world:=<nome>`; spawn lê o YAML.
* Envelope único: `FrictionEnvelope(mu, margin, a_brake_max, a_accel_max)` em `config.py` → `VehiclePhysics` e `RacingLineOptimizer.profile_velocities` recebem o mesmo objeto (o otimizador usa `0,65·mu·g` → passa a usar `margin`).
* Limiares como parâmetros: `curvature_corner_threshold` (hoje 0,04 → "R < 25 m"), `curvature_speed_limit_threshold` (0,02), `pure_pursuit_severity_kappa` (0,16), `curvature_cap` (0,60/0,65). Revisar cada um em κ real: sugestões iniciais 0,05 / 0,03 / 0,12 / 0,45.

**Passos.**
1. Gerador + 4 layouts + testes (`test_track_generator.py`: fechamento, largura, espaçamento ≤ 5 m, sem cruzamento).
2. `world:=` no launch; `tools/integration_test.sh --world autocross_a`.
3. `FrictionEnvelope`; remover números duplicados; testes de consistência (mesmo $a_{lat,max}$ nos dois lugares).
4. Parametrizar limiares; corrida-base na oval não pode regredir (aceite P0).
5. Ajustar limiares/velocidades para completar `autocross_a`; registrar antes/depois.

**Aceite.** Piloto completa 3 voltas em `autocross_a` sem `SAFE_STOP`; log mostra `TRAIL BRAKING` nos hairpins; teste sintético de hairpin no otimizador mostra ápice **por dentro** (α > 0 no meio da curva) e entrada/saída por fora; oval mantém ≤ 47 s.

**Riscos.** Delaunay com hairpin fechado gera arestas transversais espúrias (cone da entrada ↔ cone da saída): já filtrado por `max_track_width` 5,5 m, mas talvez precise de filtro por ângulo com a direção do carro. Slalom quebra a classificação por sinal de $y$ → motiva P4.

---

## P3 — Odometria Realista, EKF e SLAM de Cones (≈ 2 semanas) — v2.4 / v3.0

**Objetivo.** Substituir o `/odom` perfeito (`OdometryPublisher`) por localização estimada, como no carro real.

**Estado atual.** `/odom` = ground truth 50 Hz; `/odom_wheel` (plugin Ackermann) existe no gz mas não é bridgeado; IMU sem ruído; `GlobalConeMap` já funde detecções em odom (média 0,8/0,2, raio 1 m) mas não corrige a pose. Referências no vault: 🧭 Fusao Sensorial (EKF com Rodas, IMU e GPS) para Odometria Autonoma.

**Desenho — Fase A (EKF, ≈ 4 dias).**
* Xacro: `<noise>` gaussiano na IMU (giro 0,005 rad/s, acel 0,05 m/s²) e no `/odom_wheel` (não há noise nativo → nó `wheel_odom_noiser` ou usar `/joint_states` para calcular odometria de rodas com escorregamento realista: $v = r\,(\omega_{rl}+\omega_{rr})/2$, $\dot\psi = v\tan\bar\delta/L$).
* `bridge.yaml`: `+ /odom_wheel`, renomear ground truth para `/ground_truth/odom`.
* `formula_gazebo/config/ekf.yaml` para `robot_localization/ekf_node`: `odom0` = odometria de rodas (vx, vyaw), `imu0` = `/imu/data` (yaw rate, ax), frame `odom → base_footprint` publicado pelo EKF; `odom_to_tf` fica opcional (`use_ground_truth_tf:=true` para depuração).
* Piloto assina `odom_topic` (parâmetro; padrão `/odometry/filtered`).
* `formula_autonomy/nodes/localization_eval.py`: ATE/RPE contra `/ground_truth/odom`, publica `/eval/ate`.

**Desenho — Fase B (SLAM de cones, ≈ 6 dias).**
* Frame `map`: mapa de landmarks $\{(x, y, cor, n_{obs})\}$ construído na Volta 1 (hoje `GlobalConeMap`).
* Correção de pose a cada scan (10 Hz): associação por vizinho mais próximo com gate 1,0 m → transformação rígida 2D (Umeyama/Kabsch, `numpy.linalg.svd`) entre cones observados (frame base) e landmarks → publica `map → odom` como TF (correção lenta, filtrada) e `/racing/pose_map`.
* Volta 1 com drift: landmarks acumulam erro; ao fechar a volta, **loop closure**: alinhar os últimos 20 m de cones com os primeiros 20 m e distribuir a correção ao longo da volta (pose graph simples: `scipy.sparse.linalg.lsqr` sobre poses da centerline + restrições de landmark). Alternativa mais robusta: `gtsam` (pip) com `ISAM2` — decidir após medir o drift do EKF.
* Racing line e cronômetro passam a operar em `map`.

**Passos.**
1. Fase A completa com avaliação: registrar drift por volta (esperado 1–3 % da distância).
2. Refatorar `GlobalConeMap` → `perception/landmark_map.py` com associação + contagem de observações + remoção de espúrios.
3. `planning/pose_correction.py` (Umeyama gated) + publicação de `map→odom`.
4. Loop closure ao fim da Volta 1; comparar centerline gravada antes/depois com ground truth.
5. Testes unitários: Umeyama recupera rotação/translação conhecidas; associação rejeita outliers; loop closure fecha um circuito sintético com drift injetado.

**Aceite.** Com ruído ligado e sem ground truth no piloto: ATE < 0,3 m após correção, 4 voltas sem colisão na oval e 3 no `autocross_a`; cronômetro conta voltas corretamente (linha de chegada em `map`).

**Riscos.** Falsos positivos de cone corrompem o mapa → exigir $n_{obs} \ge 3$ antes de usar como landmark. Custo computacional do SVD a 10 Hz é desprezível; pose graph com `lsqr` pode levar centenas de ms → rodar na thread do otimizador.

---

## P4 — Classificação de Cor via Câmera e Cones Laranja (≈ 1 semana) — v2.5

**Objetivo.** Rotular cones por cor real (azul/amarelo/laranja) em vez do sinal de $y$; habilitar portão de largada e zonas de parada.

**Estado atual.** Câmera 640×360, HFOV 80° em `camera_link` (1,36; 0; 0,26), publicada a 15 Hz, usada só para visualização. Classificação geométrica falha com desalinhamento > 45° (slalom, saída de anti-stuck).

**Desenho.**
* Intrínsecos a partir do xacro: $f_x = f_y = \tfrac{W}{2\tan(HFOV/2)} \approx 381$ px, $c = (320, 180)$; publicar `CameraInfo` (sensor gz já fornece em `/camera/camera_info` → bridgear).
* `perception/cone_color.py`: para cada centróide (frame LiDAR → `camera_optical_frame` via TF estática do URDF), projetar; recortar ROI proporcional à distância (cone 0,3 m alto → $h_{px} = f\cdot 0{,}3/d$); histograma HSV; regras: azul H∈[100,130], amarelo H∈[20,35], laranja H∈[5,20], S > 0,4; confiança = fração de pixels na classe.
* Fusão: `cor = argmax(P_camera · prior_geométrico)`; se confiança < 0,5 usar só geometria (comportamento atual). Memória de cor por landmark (P3) estabiliza.
* Sincronização: guardar última imagem com stamp; usar se |Δt| < 100 ms.
* Laranja: par laranja define **portão** → `LapTimer` passa a usar o portão detectado (em `map`) em vez da pose inicial; cones laranja pequenos = zona de frenagem (missão P5).
* Markers coloridos pela cor detectada; tópico novo `/racing/cones_classified` (`MarkerArray`, ou mensagem própria `formula_msgs/ConeArray` se criar pacote de mensagens).

**Passos.**
1. Bridgear `CameraInfo`; utilitário de projeção com teste (ponto conhecido → pixel).
2. `cone_color.py` + `cv_bridge` no piloto (dependência passa de opcional a obrigatória — ou nó separado `cone_classifier` para manter o piloto sem OpenCV).
3. Fusão com prior geométrico; parâmetro `use_camera_color`.
4. Portão laranja no cronômetro.
5. Testes: imagem sintética (retângulos coloridos) + centróides → classes; projeção; fallback sem imagem.

**Aceite.** ≥ 95 % dos cones da oval classificados corretamente na Volta 1 (comparar com nomes `cone_*_l/r` do SDF via ground truth); slalom do `autocross_a` sem inversão de lado; laranja detectado na largada.

**Riscos.** Iluminação/sombras no Gazebo alteram HSV → usar limiares largos + `S` mínimo; oclusão parcial → confiança baixa → fallback.

---

## P5 — Missões Formula Student, EBS e Pontuação (≈ 4 dias) — v3.0

**Objetivo.** Executar as provas com as regras: Autocross (1 volta, pista desconhecida), Trackdrive (10 voltas + parada em 30 m), Skidpad, Acceleration; penalizar cones derrubados; parada de emergência real.

**Estado atual.** Piloto roda indefinidamente; `SAFE_STOP` retoma sozinho após 5 s; cones estáticos (nunca caem).

**Desenho.**
* `planning/mission.py`: máquina de estados por missão (`mission:` parâmetro): `WAIT_GO → RUN → FINISH → STOPPED`; Trackdrive conta 10 voltas e aciona frenagem controlada até $v = 0$ dentro de 30 m após o portão; Skidpad usa sequência de 4 voltas em ∞ (2 direita, 2 esquerda) com o portão laranja central; Acceleration segue reta e freia após 75 m.
* `/ebs` (`std_msgs/Bool`): `SAFE_STOP` sem retomada automática quando `mission_ebs_latch: true` (regra); GUI/serviço `~/reset_ebs` para rearmar.
* Cones dinâmicos: gerador (P2) emite `<static>false</static>`, massa 0,45 kg, atrito alto; `scorer.py` bridgeia `/world/formula_track/dynamic_pose/info` (ou `pose/info`) e conta cones deslocados > 0,2 m (DOO/knocked); tempo de volta + 2 s por cone derrubado (regra FS) publicado em `/racing/score` e escrito em JSON ao final.
* `tools/summarize_run.py` (P0) incorpora a pontuação.

**Passos.**
1. `mission.py` + integração no `control_loop` (substitui a lógica fixa de modos por missão).
2. Trackdrive com parada controlada (perfil de frenagem via `VehiclePhysics.calculate_braking_distance`).
3. EBS com latch + serviço de reset.
4. Cones dinâmicos no gerador + `scorer.py`.
5. Testes: máquina de missão (contagem, transições); scorer com poses sintéticas.

**Aceite.** Trackdrive: 10 voltas e parada dentro de 30 m; `SAFE_STOP` com latch não retoma; relatório final com tempos, cones derrubados e penalidades.

**Riscos.** Cones dinâmicos aumentam custo de física (76 corpos) → manter estáticos como opção (`dynamic_cones:=false`).

---

## Dependências entre Planos

```mermaid
graph LR
    P0[P0 Integração + CI] --> P1[P1 Trim de K_us]
    P1 --> P2[P2 Pistas + limiares + envelope]
    P2 --> P3[P3 EKF + SLAM de cones]
    P2 --> P4[P4 Cor via câmera]
    P3 --> P5[P5 Missões FS + EBS + pontuação]
    P4 --> P5
```

* P4 pode andar em paralelo a P3 (áreas diferentes do código); ambos precisam das pistas de P2 para serem testados de verdade.
* Cada plano entrega uma tag (`v2.2`, `v2.3`, …) e atualiza as notas técnicas correspondentes no vault.

---

## Ver também

* [🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas](%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md) — diagnóstico que originou este roadmap
* [🧱 Estrutura do Pacote formula_description (CMake, package.xml e setup_workspace.sh)](../01%20-%20Arquitetura%20%26%20Setup/%F0%9F%A7%B1%20Estrutura%20do%20Pacote%20formula_description%20%28CMake%2C%20package.xml%20e%20setup_workspace.sh%29.md) — onde cada novo arquivo entra
* 🗺️ Gerador Procedural de Circuitos Fechados (gen_track.py) — base para P2
* 🧭 Fusao Sensorial (EKF com Rodas, IMU e GPS) para Odometria Autonoma — base para P3
* 🤖 Sistemas Autonomos e Formula Driverless — regras e missões para P5
