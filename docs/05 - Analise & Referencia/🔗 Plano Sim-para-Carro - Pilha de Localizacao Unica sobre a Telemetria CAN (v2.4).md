---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "05 - Análise & Referência"
topico: "Plano de integração sim ↔ carro: contrato de sensores da telemetria CAN, pilha de localização única, replay de logs reais"
data_atualizacao: 2026-09-17
autor: "Lucas Fernandes Christen"
tags:
  - roadmap
  - telemetria
  - can-bus
  - ekf
  - gnss
  - driverless
  - ros2
---

# 🔗 Plano Sim → Carro — Pilha de Localização Única sobre a Telemetria CAN (v2.4)

> Objetivo: a **mesma** pilha de localização (odometria de rodas + IMU + GNSS → EKF → landmarks) roda alimentada pelo Gazebo **ou** pela ponte CAN do carro, sem mudar uma linha. Base: 📊 Matriz de Mensagens CAN e Dicionario de IDs (DBC Veicular) (canônica), 🌉 Ponte CAN para ROS 2 (socketcan_bridge e Publicacao de Topicos), 🧭 Fusao Sensorial (EKF com Rodas, IMU e GPS) para Odometria Autonoma. Ponto de partida: v2.3 (EKF + GNSS RTK simulado, ATE 5 cm; causa raiz da patinagem em [🚧 Registro de Implementacao v2.2 - Planos P0 a P5 Executados](%F0%9F%9A%A7%20Registro%20de%20Implementacao%20v2.2%20-%20Planos%20P0%20a%20P5%20Executados.md)). Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## 0. Contrato de sensores (o que o carro **e** o sim publicam)

Unidades SI no ROS (conversão dos fatores CAN acontece na ponte / no adaptador). Frames REP-103 (`base_footprint`, `imu_link`, `gps_link`).

| Tópico ROS | Tipo | Taxa | Origem CAN (matriz) | Conteúdo |
|---|---|---|---|---|
| `/vehicle/wheel_speeds` | `std_msgs/Float32MultiArray` `[fl, fr, rl, rr]` **m/s** | 100 Hz | `0x201 VDNF_Wheel`, `0x221 VDNR_Wheel` (u16 ×0,01 km/h) | velocidade linear em cada roda (TLE4922) |
| `/vehicle/steering_angle` | `std_msgs/Float32` **rad**, esquerda + | 100 Hz | `0x10x steer_angle` (i16 ×0,1 °) | ângulo equivalente de bicycle (AS5600 no volante ÷ relação da caixa) |
| `/imu/data_raw` | `sensor_msgs/Imu` (sem orientação) | 100 Hz | `0x500 INU_Accel` (accel ×0,001 g, `gyro_yaw_rate` ×0,01 °/s) + `0x501` (roll/pitch rate) | BNO085 bruto |
| `/imu/data` | `sensor_msgs/Imu` (com orientação) | 100 Hz | `0x501 INU_Attitude` (`att_roll/pitch/yaw` ×0,01 °) | BNO085 fundido (magnetômetro) — **heading** |
| `/gps/fix` | `sensor_msgs/NavSatFix` | 10 Hz | `0x502 INU_GPS_Pos` (lat/lon ×1e-7 °), `0x503` (alt, sats) | NEO-M8N: σ ≈ 1,5–2,5 m, atraso 100–200 ms |
| `/gps/vel` | `geometry_msgs/TwistWithCovarianceStamped` | 10 Hz | `0x503 INU_GPS_Vel` (speed ×0,01 km/h, heading ×0,01 °) | velocidade/rumo GNSS |

Regra: a ponte CAN (`can_to_ros2_bridge`) e o adaptador do sim (`vehicle_sensor_adapter`) são os **únicos** que conhecem os fatores CAN / o Gazebo. Tudo acima deles é comum.

---

## P6 — Adaptador do simulador para o contrato (1 dia) ✅ implementado

Arquivos: `formula_gazebo/formula_gazebo/vehicle_sensor_adapter.py` (+ `test_vehicle_sensor_adapter.py`: ENU↔lat/lon e fatores CAN), `gps_link` no `sensors.xacro`. Publica `/imu/data_fused` (BNO085 com orientação) além do contrato; GNSS com fila de latência.

* `formula_gazebo/vehicle_sensor_adapter.py`: de `/joint_states` → `/vehicle/wheel_speeds` (4 rodas, $v = r\,\omega$) e `/vehicle/steering_angle` (equivalente Ackermann); de `/imu/data` do Gazebo → `/imu/data_raw` (com bias/ruído BNO085: giro 0,004 rad/s, acel 0,05 m/s²) e `/imu/data` com orientação (yaw verdadeiro + ruído σ 1° + bias lento, simulando o BNO085 fundido); de `/ground_truth/odom` → `/gps/fix` (ENU → lat/lon em torno de um datum, σ, atraso, dropout) e `/gps/vel`.
* Parâmetros: `gps_sigma` (1,5 m padrão M8N; 0,05 = RTK), `gps_latency`, `gps_dropout`, `heading_sigma_deg`, `datum_lat/lon`.
* Launch: `sensors:=gazebo|can_like` (padrão `gazebo`, comportamento atual). `can_like` liga o adaptador e a pilha do P7.
* Aceite: `ros2 topic hz` nas taxas da tabela; teste unitário das conversões (km/h, graus, ENU↔lat/lon com erro < 1 cm em 1 km).

## P7 — Pilha de localização única (1 dia) ✅ implementado e validado (GNSS M8N σ 1,5 m)

Arquivos: `wheel_odometry.py` (parâmetro `source: joint_states|can_like`), `config/ekf_local.yaml`, `config/ekf_global.yaml`, `config/navsat.yaml`, `gazebo.launch.py` modo `localization:=ekf_can` (adaptador → wheel_odometry → `ekf_local` → `navsat_transform_node` → `ekf_global` → `/odom` em `map`, TFs `map→odom` e `odom→base_footprint`); `tools/record_ekf_bag.sh` grava também `/gps/fix`, `/odometry/gps`, `/odometry/local`, `/imu/data_fused`, `/vehicle/*`; `tools/analyze_ekf_bag.py` avalia EKF local e resíduos GNSS.

* `wheel_odometry` ganha modo `source: can_like` (assina `/vehicle/wheel_speeds` + `/vehicle/steering_angle`) — mesmo nó no carro.
* `robot_localization` em 2 estágios, como no plano de telemetria: `ekf_local` (rodas $v_x$ + IMU $\dot\psi$ → `odom→base_footprint`, 50 Hz) e `ekf_global` (+ `navsat_transform_node` sobre `/gps/fix` e `/imu/data` com orientação → `map→odom`, 20 Hz). Configs `ekf_local.yaml`, `ekf_global.yaml`, `navsat.yaml` em `formula_gazebo/config` (idênticas no carro).
* Piloto: `odom_topic` = `/odometry/global` (ou continua em `/odom` via remap); frame de trabalho `map`. Landmarks (P3-B) operam sobre o global.
* Aceite (sim, `sensors:=can_like`, M8N σ 1,5 m): ATE do global < 1,0 m e yaw < 2° em 4 voltas; 0 anti-stuck; com `gps_dropout:=0.3` a pose não salta > 2 m. Com RTK (σ 0,05): ATE < 0,15 m.

### Resultados P6/P7 (headless, bags em `.integration/bags/ekf_can_run*`, 300 s cada)

| Corrida | Mudança | Racing line | ATE global (média / máx) | Resíduo GNSS | Piloto |
|---|---|---|---|---|---|
| run1 | `navsat_transform_node` | — | ❌ `/odometry/gps` = (0, 0) sempre → EKF global preso na origem; carro trava na 1ª curva (fallback pela centerline no frame errado) | −24 / −9,6 m (offset) | 0 voltas |
| run2 | **`gnss_enu` próprio** (NavSatFix → ENU, datum fixo) | 392 wp (ruído de pose fixado pela reamostragem) | 0,5–0,9 m na V1 ✅; depois travado num cone (rodas 2,4 m/s × real 0) | média ≈ 0, σ 1,54/1,51 m ✅ | V1 68 s; colisão na V2 (traçado lixo), anti-stuck cego |
| run3 | + detector de patinagem (`/vehicle/slip`, covariância inflada) + anti-stuck por velocidade GNSS | 377 wp (suavização ainda pós-reamostragem) | 0,5–0,8 m, máx 4 m | idem | V1 68 s; **anti-stuck passa a disparar** (10×), patinagem detectada 6× |
| run4 | + suavização da centerline **antes** da reamostragem (janela 11 ≈ 6 m) | **232 wp** ✅ | 0,5–0,66 m, máx 3,6 m, yaw < 1° | média ≈ 0, σ 1,52 m | V1 68 s; V2: 3 anti-stuck na curva 2 (erro de pose 0,6 m + traçado gravado com 0,6 m ≈ margem de 0,75 m) |
| rtk | `gnss_sigma:=0.05` (RTK) | 224 wp ✅ | **0,05 m** na V1 → 0,21 m médio / máx 0,60 m (deriva lenta do local dominando entre fixes), yaw 0,7° | — | **3 voltas** (132 / 60,8 / 56,3 s); 2 patinagens detectadas e recuperadas pelo anti-stuck (antes invisíveis) |

Leitura: com GNSS de 1,5 m a pilha é **estável e limitada** (nada foge), mas a precisão não basta para seguir racing line entre cones a 0,75 m de margem — exatamente o papel do P9 (landmarks sobre o EKF). Com RTK a pilha completa voltas (3 em 300 s) com ATE ≤ 0,2 m; a V1 lenta (132 s) e as 2 patinagens indicam que o piloto ainda toca cones no reconhecimento quando a pose tem 5–20 cm de erro — ajuste fino do EKF global (mais peso no GNSS RTK: `odom1` σ = 0,05 já é usado; reduzir ruído de processo de posição) e P9 devem fechar isso.

Lições: `pkill -f` com padrões genéricos dentro do script de cleanup matava os monitores da própria sessão — usar scripts em arquivo; `ros2 bag` (mcap) precisa de `reindex -s mcap` quando a gravação é interrompida por sinal; `navsat_transform_node` dispensado.

## P8 — Replay de telemetria real (2 dias)

* `tools/can_log_to_bag.py`: lê CSV/BLF do blackbox (Raspberry, `python-can`), decodifica pela matriz (DBC gerado da nota) e escreve `ros2 bag` **no contrato da seção 0** com stamps do log.
* `tools/analyze_ekf_bag.py` ganha modo sem ground truth: resíduos GNSS × EKF, consistência rodas × IMU (detector de patinagem: $|v_{rr}-v_{fr}|$), latência entre sensores, perda de fix.
* Rodar a pilha do P7 em `ros2 bag play --clock` de um dia de pista; produzir relatório.
* Aceite: pilha roda sem alterar config; resíduos GNSS com média ≈ 0 e σ compatível com o M8N; nenhum salto > 2 m fora de perda de fix.
* **Dependência:** um log de pista real (CSV/BLF). Sem ele, o item fica pronto com um log **sintético** gerado a partir do sim (mesmo conversor).

## P9 — Precisão de cone com GNSS não-RTK ✅ executado (2026-09-17)

Objetivo: com GNSS classe M8N (σ 1,5 m) completar 3 voltas sem anti-stuck. Em v2.4 o EKF ficava em 0,7 m de erro e o carro batia na volta 2 (margem ao cone ≈ 0,75 m). O anti-stuck por patinagem (segunda metade do P9 original) já entrou na v2.4 (`/vehicle/slip`, `gnss_velocity_topic`).

### P9-a — Landmarks como medida de pose do EKF (implementado, **descartado com dados**)

Ideia: alinhar (Umeyama 2D) os cones vistos ao mapa da volta 1 e publicar a pose corrigida em `/odometry/landmarks` (x, y, yaw + covariância), fundida como `odom2` no `ekf_global`. Melhorias sobre o P3-B: associação iterativa (ICP de 3 passos), ciente do lado (esquerdo × direito), gate adaptativo à covariância do `/odom` (`landmark_gate` … `landmark_gate_max`), mapa congelado sem deriva (`alpha_frozen = 0`) e com fusão de duplicatas ao congelar (`landmark_merge_radius`). Parâmetro `landmark_output: offset | ekf`. Código e testes ficam (útil com RTK ou mapa externo da pista).

| Corrida (300 s, σ 1,5 m) | Voltas | Anti-stuck | ATE médio | Medidas landmark | Observação |
|---|---|---|---|---|---|
| A `p9_m8n` | 2 | 5 | 0,73 m | 22 / ~700 ciclos | **inválida**: máquina suspendeu no meio (relógio 21:52 → 09:02); LiDAR cego em 35/49 ciclos da V1 |
| B `p9_m8n_drop` (dropout 0,2) | 2 | 5 | 0,40 m | 42 / ~1 300 | **inválida**: 2º Gazebo (GUI, ground truth em `/odom`) rodou de t = 109 s a 151 s |
| C `p9_c` (min_pairs 3, gate 1,5 m, dedupe) | 1 | 17 | 0,97 m | 76 / ~1 600 (5 %) | válida: **pior que sem landmarks** |

Análise do bag C (`tools/analyze_landmark_bag.py`): erro da medida por landmarks vs ground truth p50 0,27 m mas **p90 1,03 m, máx 1,97 m**, com σ declarado 0,15 m. Causa: só 3–5 cones visíveis por varredura, cones do mesmo lado a 5 m e mapa construído com pose de 0,6 m de erro ⇒ o alinhamento rígido é ambíguo (deslizar um cone na fileira cabe no gate). Uma medida errada de 2 m com σ 0,15 m arrasta o EKF (erro 1,4–1,7 m em t = 90–150 s). Gate menor ⇒ taxa de associação → 0. Conclusão: alinhamento global a um mapa ruidoso não fecha com M8N.

Lições de método registradas: (1) `tools/record_ekf_bag.sh` e `integration_test.sh` agora **abortam se já há `gz sim`** (outra sessão publica `/odom` e contamina); (2) checar `frame_id`/covariância dos `/odom` do bag antes de concluir (foi assim que o 2º Gazebo apareceu).

### P9-b — Restrição de corredor (implementado, insuficiente sozinho)

Ataca o sintoma (colisão lateral) sem mapa global: nas voltas 2+, o alvo da racing line é limitado ao corredor dos cones **vistos agora** — a centerline de Delaunay ao vivo (frame do carro) e a racing line (frame `map`, pose da volta 1) diferem exatamente pelo erro de pose acumulado entre voltas (`constrain_to_corridor` em `planning/target_selector.py`; `corridor_constraint`, `corridor_slack`). **Run D** (σ 1,5 m): 1 volta, 15 anti-stuck, ATE 0,91 m; o corredor só atuou em 17/2 242 ciclos — quando a racing line saía do corredor o carro já estava fora da pista e sem Delaunay (sem par de cones ⇒ sem restrição).

### Diagnóstico por telemetria (run F, `telemetry_csv`, 7 230 ciclos)

| Modo | Delaunay disponível | cones/lado visíveis | ciclos sem cone | ciclos c/ perigo frontal |
|---|---|---|---|---|
| RECONHECIMENTO (V1) | 3 % | 1,0 / 1,0 | 7 % | 39 % |
| RACING_LINE (V2+) | 1 % | 0,6 / 0,7 | 19 % | 50 % |

Três fatos decisivos:
1. **A percepção do sim é esparsa**: LiDAR 360×24 + `cluster_min_points 3` ⇒ cones visíveis só até ~8 m, ~1 por lado. A volta 1 funciona pela **heurística de pares/cone único** (`select_cone_target`), não por Delaunay. Qualquer estratégia que dependa de Delaunay nas voltas 2+ cai no waypoint global em > 90 % dos ciclos.
2. **Excursões do EKF**: com σ 1,5 m a média fica em 0,8–0,9 m, mas o máximo chega a 4,4 m — durante cada anti-stuck as rodas patinam, a odometria infla e o GNSS de 1,5 m corrige devagar (com RTK corrige em < 1 s). Alvo global com pose 4 m errada ⇒ novo anti-stuck ⇒ ciclo vicioso. Nos instantes de "PRESO" a telemetria mostra alvos a 4 m lateral com anel de proximidade livre.
3. **Perigos fantasmas**: 3 das 13 paradas foram "OBSTÁCULO COLADO NO BICO (**4,50 m**)": anel livre a 4,5 m, mas a memória espacial (camada 3, cones guardados em frame global por 4,5 s) reprojetou um cone da borda para a frente do carro após um salto da pose ⇒ freada ⇒ parada ⇒ ré.

### P9-c — Voltas 2+ dirigidas pela percepção + correções de robustez (implementado)

* `racing_target_source: perception` — o alvo das voltas 2+ vem dos cones vistos (Delaunay quando existe, senão a mesma heurística de pares da V1); a racing line fornece só o **offset lateral de projeto** (novo 4º retorno `offsets` de `generate_optimal_racing_line`, aplicado na normal da centerline ao vivo e limitado pela largura vista) e a **velocidade G-G** do waypoint correspondente. Só sem nenhum cone à frente recorre ao waypoint global. Erro de pose passa a afetar apenas o casamento da posição no arco (`RacingLineFollower.perception_target`).
* `spatial_memory_frame: dead_reckoning` — memória de perigos integra v + giroscópio localmente (sem saltos GNSS).
* `RecoveryFSM`: perigo frontal da memória só vira "colado no bico" se o anel de proximidade confirmar (< 1,2 m) — fim do fantasma a 4,50 m.
* Voltas 2+ sem cone algum: mantém a direção do último alvo por 1,5 s (`perception_hold_s`) e limita o lateral do waypoint global de fallback (`global_fallback_max_lateral`). V1 sem cones: `v1_no_cone_fallback` (`wrap` padrão | `arc` experimental).

#### Resultados P9-c (headless, σ 1,5 m, 300 s; baseline = ground truth com `pilot.yaml` padrão, 240 s)

| Corrida | Config | Voltas | Anti-stuck | ATE médio | Observação |
|---|---|---|---|---|---|
| E | perception (só) | inválida | — | — | V1 cega após freada fantasma (118/160 ciclos em recuperação) |
| F | perception + telemetria | 2 | 13 | 0,94 m | diagnóstico: 93 % dos ciclos caíam no waypoint global |
| **G** | perception (Delaunay **ou pares da V1**) + memória DR + gate FSM | **3** (66,2 / 52,5 / 75,6 s) | **2** | 0,67 m | **melhor resultado com M8N**; cones vistos em 86 % dos ciclos; os 2 anti-stuck ocorreram em ciclos sem cone (fallback global) |
| H | G + hold 1,5 s + clamp lateral | inválida | 2 | — | V1 saiu da pista na curva 1 (fallback sem cones apontou ao início da pista) |
| I | H + fallback V1 "reto" | inválida | 0 | — | V1 saiu na curva 2 e seguiu reto até (−75, −39) |
| J | H + fallback V1 por arco gravado | 2 (66,9 / 98,3 s) | 4 | 0,85 m | V1 OK; baseline GT **falhou** (hold recuava o alvo → curvatura do Pure Pursuit explodia) |
| K | J + hold só angular | inválida | 0 | — | V1 saiu na curva 2; arco sobre centerline ruidosa dá curvatura aleatória; baseline GT passou (6 voltas, 46,2 s) |

Estado entregue (`pilot.yaml` padrão inalterado; overlay GNSS = configuração da run G): baseline ground truth **passa** (6 voltas em 240 s, melhor 46,2 s, 0 anti-stuck); com M8N a V1 completa em ~55 % das corridas e, quando completa, o carro faz 3 voltas com 0–2 anti-stuck.

**Causa residual (V1 com pose ruidosa):** na entrada das curvas à esquerda o LiDAR vê só o cone externo (nl = 1, nr = 0) e a heurística de cone único mira 1,8 m à direita dele — para fora da curva; sem cones, nenhum fallback baseado na centerline gravada funciona, porque a linha gravada com pose de 0,6 m de jitter a 0,3 m de espaçamento não tem direção nem curvatura confiáveis (nem índice mais próximo). Com ground truth a mesma heurística nunca falha (6 baselines seguidas). Próximo passo concreto: fallback **livre de pose** na V1 — manter a curvatura medida pelo giroscópio (κ = ω_z / v) no último avistamento de cone por até ~3 s (continua a curva), e tratar o caso "só cone externo em curva" olhando o sinal de ω_z antes de mirar para o lado oposto.

**Recomendação de hardware:** a pilha inteira já fecha 3 voltas com ATE 0,05–0,2 m com GNSS RTK (σ 0,05 m, v2.4). Um receptor RTK (u-blox ZED-F9P + base/NTRIP) resolve o problema na raiz; o caminho só-software exige SLAM de cones completo e LiDAR mais denso (o 360×24 do sim vê ~1 cone por lado).

## Ordem e dependências

```mermaid
graph LR
    P6[P6 adaptador sim → contrato] --> P7[P7 pilha única: ekf_local + navsat + ekf_global]
    P7 --> P9[P9 precisao de cone c/ M8N: corredor]
    P6 --> P8[P8 replay de logs reais]
    P7 --> P8
```

Executados: P6, P7 (v2.4) e P9 (v2.5, acima). P8 aguarda um log de pista real (o conversor pode ser escrito com log sintético).
