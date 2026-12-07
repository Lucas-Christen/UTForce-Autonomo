---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "05 - Análise & Referência"
topico: "O que foi implementado em cada plano do roadmap (v2.2), como foi verificado e o que ficou pendente"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - roadmap
  - implementacao
  - ekf
  - slam
  - visao-computacional
  - driverless
  - ros2
---

# 🚧 Registro de Implementação v2.2 — Planos P0 a P5 Executados

> Execução dos planos de [🗺️ Roadmap de Evolucao FSD - Planos de Implementacao (v2.2 a v3)](%F0%9F%97%BA%EF%B8%8F%20Roadmap%20de%20Evolucao%20FSD%20-%20Planos%20de%20Implementacao%20%28v2.2%20a%20v3%29.md) em 2026-09-16, a partir do commit `0fd0862` (v2.1). Feito inicialmente em árvore não commitada para revisão; depois commitado como `9bb0a10` (v2.2). Cada seção: o que entrou, arquivos, como foi verificado, pendências. Números das corridas de validação na seção 7. Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## 1. P0 — Integração automatizada + CI ✅

| Arquivo | Função |
|---|---|
| `tools/integration_test.sh` | Gazebo headless + piloto por `--duration` s; args `--world`, `--params`, `--gazebo-args`, `--min-laps`, `--max-anti-stuck`; espera `/odom` antes de iniciar o piloto; encerra por PID (SIGINT → filhos → `pkill -f` por nome — seguro dentro do script) |
| `tools/summarize_run.py` | `pilot.log`/`sim.log`/`topics.log` → `summary.json` (voltas, melhor volta, anti-stuck, SAFE_STOP, $K_{us}$, waypoints, vel. máx, taxas, ATE, cones derrubados) e código de saída pelos critérios |
| `tools/kus_ab_study.sh` | roda N corridas por modo de estimador com telemetria CSV e análise |
| `.github/workflows/ci.yml` | `pytest` + `pyflakes` em `ros:jazzy-ros-base`; `colcon build`; smoke headless como `workflow_dispatch` |

Verificação: corrida-base `p0` → 5 voltas, melhor 47,16 s, 0 anti-stuck, `passed: true`. Lições: `set -u` quebra o `source` do ROS (`AMENT_TRACE_SETUP_FILES`); `pkill -x` falha porque o kernel trunca o nome do processo em 15 caracteres.

## 2. P1 — Trim de $K_{us}$ explicado ✅ (mecanismo medido, correção opcional)

* `formula_autonomy/telemetry.py` (`TelemetryRecorder`, parâmetro `telemetry_csv`): 26 colunas a 30 Hz (κ alvo, κ real, δ_ff/fb/cmd/medido, erro lateral, setores…).
* `tools/analyze_tracking.py`: atraso por correlação cruzada, saturação do PD de guinada, erro lateral, contexto de cada anti-stuck.
* **Achado:** atraso δ_medido × δ_comandado ≈ **580–610 ms** (H1 confirmada); PD de guinada satura em só 6 % dos ciclos (H3 descartada); erro lateral médio 0,2–0,3 m à centerline.
* **A/B com o script novo (4 corridas, 150 s):** `vehicle` 0,35 e 0,88 °/G · `tracking_trim` 6,27 e 5,88 °/G — **todas com 0 anti-stuck** e voltas 46,5–47,0 s. A "regressão" dos runs 3/4 da v2.1 não era do estimador: o script antigo iniciava o piloto 20 s fixos após o Gazebo (sensores ainda subindo); o novo espera `/odom`. Conclusão: **`kus_estimator: vehicle` vira padrão** (fisicamente honesto), `tracking_trim` mantido como opção.
* Compensação de avanço do atuador implementada como opção (`vehicle.steer_lead_time`, padrão 0 = desligada): $\delta_{cmd} = \delta_{des} + \tau\,\dot\delta_{des}$, limitada pelo slew. **Não validada em simulação** (pendência): testar τ ≈ 0,2–0,4 s em `autocross_a`.

## 3. P2 — Pistas, limiares e envelope único ✅

* `formula_gazebo/track_generator.py` (`ros2 run formula_gazebo gen_track --layout … [--dynamic-cones]`): Catmull-Rom fechada → reamostragem 0,5 m → `enforce_min_radius` (suavização Laplaciana iterativa até R ≥ alvo) → cones por arco (≤ 5 m; 2,5 m em curva) → SDF + YAML (largada, comprimento, largura, R_min, contagens).
* Layouts: `oval` (120 m, R 8 m), `autocross_a` (185 m, R_min 4,4 m: curva larga, chicane, slalom, hairpin), `skidpad` (∞ R 9,125 m), `acceleration` (75 m + frenagem), `oval_dyn` (cones não estáticos). `track.sdf` original preservado como padrão.
* `gazebo.launch.py`: `world:=<nome>` (pose de largada do YAML), `localization:=ground_truth|ekf`, `scoring:=true`.
* `FrictionEnvelope` (`config.py`, prefixo `friction.*`): um só envelope alimenta `VehiclePhysics` e `profile_velocities` (antes 1,35×0,82 vs 1,10×0,65). Limiares de curvatura viraram parâmetros (`curvature_corner_threshold` 0,04, `curvature_speed_limit_threshold` 0,02, `curvature_severity_ref` 0,16, `curvature_cap` 0,65) — valores mantidos; reavaliação fica para depois dos resultados no autocross.
* Testes: `formula_gazebo/test/test_track_generator.py` (6) + `test_config_envelope.py` (3).

## 4. P3 — Localização: EKF (`robot_localization`) + landmarks ✅ (estável com GNSS RTK simulado: ATE 5 cm; 7 iterações, ver §7)

**Fase A.** `formula_gazebo/config/ekf.yaml` + `sensor_cov_relay` (covariância nas mensagens do Gazebo) + `wheel_odometry` (velocidade medida das rodas via `/joint_states`) + `gnss_sim` (RTK simulado, `gnss_sigma`/`gnss_dropout`). Lição central: **odometria de rodas é cega à patinagem** (carro parado contra cone, rodas a 1,8 m/s) — sem medida absoluta de posição nenhum ajuste de covariância/gate/aceleração resolve; com GNSS o erro fica limitado a centímetros (`ekf_node`, 2D, `odom0` = `/odom_wheel` do plugin Ackermann com $v_x$ e $\dot\psi$; `imu0` = `/imu/data` com $\dot\psi$ e $a_x$), `bridge_ekf.yaml` (ground truth → `/ground_truth/odom`, `/odom_wheel` bridgeado), ruído gaussiano na IMU via `xacro` arg `sensor_noise` (ligado em `localization:=ekf`), nó `localization_eval` (ATE média/RMS/máx em `/localization/ate` e no log). O EKF publica `/odom` e a TF; o piloto não muda.

**Fase B.** `formula_autonomy/localization/`: `LandmarkMap` (associação com gate 1 m, contagem de observações, congelamento após a Volta 1) e `associate_and_correct` (Umeyama 2D com gate, mínimo de pares, passo limitado). No piloto (`use_landmark_correction`): pose de trabalho = pose em `map` = offset ∘ odometria; a cada ciclo após a V1 alinha cones observados aos landmarks confiáveis e ajusta o offset com ganho 0,3; publica TF `map → odom`. Testes: `test_localization.py` (4).

Decisão: EKF Python próprio foi escrito e depois **removido** ao instalar `robot_localization` (evitar duas implementações).

## 5. P4 — Cor via câmera ⚠️ (implementado, falhou em simulação; desligado por padrão)

`perception/cone_color.py`: `CameraModel` ($f = W/(2\tan(HFOV/2)) \approx 381$ px; pose câmera←LiDAR do URDF), projeção dos centróides, ROI proporcional à distância, HSV em numpy puro (sem `cv2`), classes azul/amarelo/laranja com confiança; `fuse_side` (cor confiável vence a geometria). No piloto (`use_camera_color`): imagem `rgb8/bgr8` lida sem `cv_bridge`, idade máxima 150 ms, estatísticas `[COR]` no log a 1 Hz. Testes: `test_cone_color.py` (4). Pendente: usar o par laranja no cronômetro.

## 6. P5 — Missões, EBS e pontuação ✅ (trackdrive validado em sim: 2 voltas + parada em 30 m)

* `planning/mission.py` (`Mission`): `endurance` (padrão, sem limite) | `trackdrive` (10 voltas) | `autocross` (1) | `skidpad` (4) | `acceleration` (75 m); estados `RUN → STOPPING → FINISHED` com teto de velocidade $v \le \sqrt{2 a d_{restante}}$ até parar em `mission_stop_distance` (30 m). Piloto publica `/mission/finished`.
* EBS: `recovery_safe_stop_latch: true` mantém `SAFE_STOP` definitivo; `/ebs` (`Bool`) e serviço `~/reset_ebs` (`std_srvs/Trigger`).
* `formula_gazebo/scorer.py`: assina `/world/formula_track/dynamic_pose/info` (cones dinâmicos), conta cones deslocados > 0,2 m, publica `/racing/score` (JSON) e +2 s/cone. Testes: `test_mission.py` (2).

## 7. Corridas de Validação (headless, `tools/integration_test.sh`)

Todas com `tools/integration_test.sh` (Gazebo headless, sem GUI). Corridas encerradas às 16:50 a pedido; P3 e P5 ficaram sem validação em simulação (comandos abaixo).

| Corrida | Config | Voltas | V1 | Melhor | Anti-stuck | Resultado |
|---|---|---|---|---|---|---|
| `p0` (baseline) | oval `track`, padrão | 5 | 67,5 s | 47,16 s | 0 | ✅ |
| A/B `vehicle` ×2 | 150 s | 3 / 2 | 66,0 / 65,7 s | 46,98 / 50,19 s | 0 / 0 | ✅ K_us 0,35 / 0,88 °/G |
| A/B `tracking_trim` ×2 | 150 s | 4 / 4 | 65,1 / 66,0 s | 46,46 / 46,52 s | 0 / 0 | ✅ K_us 6,27 / 5,88 °/G |
| `p2_autocross` | `world:=autocross_a`, 330 s | 3 | 97,2 s | 85,1 s | **6** | ⚠️ completa, mas colide no slalom (4; 41) e no hairpin (−16…−21; 12…18) — exatamente os riscos previstos no plano (classificação por sinal de y no slalom; R 4,4 m + atraso 0,6 s no hairpin) |
| `p4_color` | `use_camera_color: true`, 150 s | 2 | 98,8 s | 92,3 s | **26** | ❌ classificador em sim: 65 % dos cones "indefinido", amarelo 2× mais que azul → lados trocados → colisões. **Mantido desligado por padrão.** Provável: dessincronia imagem×LiDAR a 2–4 m/s (150 ms ≈ 0,5 m) e iluminação/sombra do Gazebo fora das faixas HSV. Módulo passa nos testes sintéticos |
| `p3a_ekf` v1 | `localization:=ekf` (rodas: $v_x$ + $\dot\psi$; IMU: $\dot\psi$ + $a_x$) | 5 | 66,3 s | 50,6 s | 0 | ❌ pose do EKF diverge: yaw +0,25 °/s (ω das rodas = $v\tan\delta/L$ superestima em curva; covariância zero na msg do Gazebo) — ATE média 21 m |
| `p3a_ekf` v2 | rodas só $v_x$ (+ `rejection_threshold`) | 2 | 66,8 s | 121,9 s | 0 | ❌ yaw ok (7°) mas **saltos de posição > 100 m** |
| `p3a_ekf` v3 | + IMU só $\dot\psi$ (sem $a_x$) | 2 | 66,5 s | 50,9 s | 0 | ❌ mesmos saltos (n≈12 k) → causa: covariância zero + gate de Mahalanobis rejeita medidas normais → filtro em malha aberta |
| `p3b_landmarks` v2/v3 | EKF + `use_landmark_correction` | 3 / 0 | 66,1 s / — | 53,8 s / — | 0 | ⚠️ ATE 0,13–0,67 m enquanto associa (vs 20–30 m sem correção); perde quando o EKF salta (v3: fugiu antes da V1) |
| `p3a_ekf` v4 | + `sensor_cov_relay` (covariância realista), sem gate | 2 | 66,2 s | 51,7 s | 0 | ⚠️ **melhor até agora**: ATE 1,2–1,4 m (rms 1,9 m), yaw < 3° durante V1–V2 (~250 m, drift ≈ 0,5 %); a partir da V3 surge viés de velocidade (erro médio cresce ~0,1 m/s; máx 55 m) — o `/odom_wheel` do plugin Ackermann publica a velocidade **comandada** (valor = comando até 1e-10), não a medida |
| `p3b_landmarks` v4 | EKF v4 + correção por landmarks (76 cones, 76 confiáveis) | 2 | 130 s | 51,6 s | 0 | ⚠️ ATE 0,11–0,52 m até ~V2 (3× melhor que o EKF puro); depois o viés supera o gate de 1 m e a associação se perde (máx 43 m). V1 lenta (130 s) porque a correção ainda não atua e a pose de trabalho já está em `map` |
| `p3a_ekf` v5 | + nó `wheel_odometry` (velocidade **medida** das rodas traseiras via `/joint_states`, guinada pelo esterço medido) | 2 | 66,1 s | 51,2 s | 0 | ⚠️ mesmo padrão: ATE 0,6–1,4 m até a V2, divergência a partir da V2→V3 (máx 30→113 m). Como a fonte medida repete o comportamento da comandada, a hipótese passa a ser **patinagem das rodas traseiras** nas retomadas da V3 (plugin com `max_acceleration` 10 m/s²): odometria de rodas superestima $v$ nos dois casos |
| `p3a_ekf` v6 | + plugin `AckermannSteering` com `max_acceleration` 3,0 / −6,0 m/s² (teste da hipótese de patinagem) | 2 | 67,9 s | 51,4 s | 0 | ❌ **não resolveu** (ATE 1,2–2,0 m até n≈10 k, depois 11 → 58 m). Alteração do plugin **revertida** (10 m/s²) para manter a dinâmica validada nas demais corridas |
| `p3a_ekf` **v7 (GNSS)** | `wheel_odometry` + giroscópio + `gnss_sim` (RTK σ = 5 cm, 10 Hz) como `odom1` (x, y); bag de 300 s | 3 | 66,5 s | 49,3 s | 0 | ✅ **ATE média 0,04–0,05 m, máx 0,17 m ao longo de 190 s** (limitado, sem deriva); velocidades EKF = reais em todas as janelas; 0 lacunas de mensagens. Yaw 2,5–8° (só giroscópio + observabilidade via movimento) — próximo refinamento |
| `p5_trackdrive` v1/v2 | `world:=oval_dyn scoring:=true mission: trackdrive laps 2` | 1 / 1 | 60,1 / 60,4 s | — | 0 | ⏳ RTF ≈ 0,2–0,3 com 82 cones dinâmicos: 220–320 s de relógio ≈ 1 volta |
| `p5_trackdrive` v3 | idem, 600 s | 2 | 60,07 s | 44,58 s | 0 | ✅ missão dispara após a 2ª volta, parada controlada 14,7 → 8,6 → 4,4 → 0 km/h dentro de 30 m e permanece parado; 0 cones derrubados; `scorer` bridgeado (nenhum evento) |

Para completar a validação pendente (≈ 5 min cada):

```bash
tools/integration_test.sh --gazebo-args "localization:=ekf" --duration 200 --min-laps 2
tools/integration_test.sh --gazebo-args "localization:=ekf" --params .integration/validation/pilot_landmarks.yaml --duration 200 --min-laps 2
tools/integration_test.sh --world oval_dyn --gazebo-args "scoring:=true" --params .integration/validation/pilot_trackdrive.yaml --duration 220 --min-laps 2 --max-anti-stuck 3
```

## 8. Pendências que ficaram

- [ ] Validar `steer_lead_time` (P1) em `autocross_a` — candidato direto a reduzir as 6 colisões do hairpin.
- [x] `wheel_odometry` a partir de `/joint_states` (v5) — não resolveu sozinho.
- [x] **Causa raiz do EKF encontrada com `ros2 bag` (20:22):** `tools/record_ekf_bag.sh` + `tools/analyze_ekf_bag.py`. No bag, em t = 24 s o carro para contra um cone ($v_{gt} = 0{,}00$ por 140 s) enquanto as rodas traseiras giram a 1,80 m/s → o EKF integra 1,8 m/s de posição fantasma (erro cresce ~1,7 m/s, a taxa vista em todas as corridas). E o **anti-stuck usa a velocidade do `/odom`** (= rodas) → nunca dispara. Odometria de rodas é inobservável a patinagem; sem medida absoluta o filtro não corrige. Solução (sensor, como nos FSD reais): GNSS RTK simulado (`gnss_sim`: pose real + ruído σ, 10 Hz, dropout) fundido como `odom1` (x, y) no EKF; args `gnss_sigma`, `gnss_dropout` no launch.
- [ ] ~~**EKF: divergência reprodutível após ~200 s de simulação**~~ (resolvido acima; texto original mantido para histórico) (6 iterações: fonte comandada/medida, com/sem $a_x$, com/sem gate, com/sem limite de aceleração — sempre o mesmo padrão: ATE ≤ 1,5 m até ~n=10 k amostras, depois crescimento de 1–3 m/s). Hipóteses restantes: (i) numérica no `ekf_node` sem medida absoluta de pose (P cresce sem limite; testar `dynamic_process_noise_covariance` e `smooth_lagged_data`, ou fixar P de posição via pseudo-medida fraca); (ii) evento discreto do piloto na transição V2→V3 (fator de velocidade 1,08) — descartável gravando `ros2 bag` de `/odom`, `/odom_wheel/measured`, `/imu/data/cov`, `/ground_truth/odom` e reproduzindo offline; (iii) EKF 2D próprio (já escrito e removido na v2.2) como comparação controlada. Enquanto isso o padrão continua `localization:=ground_truth`; a fase B (landmarks) já demonstrou 0,1–0,7 m enquanto o EKF se comporta.
- [ ] Yaw do EKF (2,5–8° com GNSS): fundir heading (GNSS dual-antena simulado ou magnetômetro) ou `navsat_transform_node` com `use_odometry_yaw`; testar `gnss_sigma:=1.0` (GNSS simples) e `gnss_dropout:=0.2`.
- [ ] Anti-stuck: adicionar detecção de patinagem independente do `/odom` (rodas girando × cones parados no frame do carro, ou EKF+GNSS já resolve). Reavaliar P3-B (landmarks) sobre o EKF estável.
- [ ] Reduzir o custo dos cones dinâmicos (`oval_dyn` a RTF 0,2–0,3): cones dinâmicos só perto do carro ou colisão mais barata.
- [ ] P4: sincronizar imagem com o stamp do scan (buffer de imagens + interpolação), calibrar faixas HSV com amostras do Gazebo (ferramenta de dump de ROI), e só então reavaliar `use_camera_color`.
- [ ] Reavaliar limiares de curvatura e velocidades com dados do autocross (P2).
- [ ] Loop closure ao fim da Volta 1 (P3-B usa só correção incremental).
- [ ] Portão laranja no cronômetro; skidpad/acceleration exigem lógica de percurso própria (P4/P5).
- [ ] CI headless depende de renderização em contêiner (mantido manual).
