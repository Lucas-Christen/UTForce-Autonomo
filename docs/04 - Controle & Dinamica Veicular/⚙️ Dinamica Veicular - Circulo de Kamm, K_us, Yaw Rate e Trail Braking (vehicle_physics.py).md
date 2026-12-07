---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "04 - Controle & Dinâmica Veicular"
topico: "Modelo analítico de dinâmica veicular usado online pelo piloto"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - dinamica-veicular
  - circulo-de-kamm
  - subesterco
  - yaw-rate
  - trail-braking
  - controle
  - driverless
---

# ⚙️ Dinâmica Veicular — Círculo de Kamm, $K_{us}$, Yaw Rate e Trail Braking (`vehicle_physics.py`)

> Classe pura `VehiclePhysics` (`formula_autonomy/control/vehicle_physics.py`, 337 linhas, sem ROS; testes em `test/test_vehicle_physics.py`). Instanciada pelo nó com os campos `vehicle.*` de `pilot.yaml`. Encapsula o "senso físico" do piloto: quanto o pneu aguenta, quanto esterçar para uma curvatura desejada em dada velocidade, quão rápido o volante pode girar, quanto frear e quando. Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## 1. Parâmetros do Veículo

```python
VehiclePhysics(mass=278.0, wheelbase=1.60, track_width=1.22, cg_height=0.25,
               weight_dist_front=0.45, mu_base=1.35, safety_margin=0.82)
```

| Símbolo | Valor | Derivação |
|---|---|---|
| $m$ | 278 kg | massa com sensores (URDF soma 271 kg) |
| $L$ | 1,60 m | entre-eixos |
| $t_w$ | 1,22 m | bitola |
| $h_{cg}$ | 0,25 m | altura do CG (coincide com `imu_link`) |
| $l_f = L(1 - 0{,}45)$ | 0,88 m | CG → eixo dianteiro |
| $l_r = L \cdot 0{,}45$ | 0,72 m | CG → eixo traseiro |
| $F_{zf,0} = m g\, l_r / L$ | ≈ 1.227 N | carga estática dianteira (45 %) |
| $F_{zr,0} = m g\, l_f / L$ | ≈ 1.500 N | carga estática traseira (55 %) |
| $\mu$ | 1,35 | slick de corrida |
| $s$ | 0,82 | margem operacional |
| $a_{max} = \mu g s$ | **10,86 m/s² ≈ 1,11 G** | raio do círculo de Kamm |

> Note a convenção pouco usual: `lf = L*(1 - weight_dist_front)`. Com 45 % de peso na frente, o CG está **mais perto da traseira**, logo $l_f > l_r$. Correto.

---

## 2. Círculo de Kamm (Envelope G-G)

O pneu entrega força total limitada: $\sqrt{a_x^2 + a_y^2} \le a_{max}$.

```
            a_x (frenagem/aceleração)
               ▲
     ┌─────────┼─────────┐   a_max = 10,86 m/s²
     │    ╭────┼────╮    │
     │  ╭╯     │     ╰╮  │   utilização = √(ax²+ay²)/a_max
     │ ╭╯      │      ╰╮ │
─────┼─┼───────●───────┼─┼─────▶ a_y (lateral)
     │ ╰╮      │      ╭╯ │
     │  ╰╮     │     ╭╯  │   Trail braking = caminhar pela borda
     │    ╰────┼────╯    │   do círculo do eixo −a_x para o eixo a_y
     └─────────┼─────────┘
```

Métodos:

| Método | Fórmula | Uso |
|---|---|---|
| `update_imu(ax, ay, wz, v)` | `friction_utilization = min(1, hypot(ax,ay)/a_max)`; chama `compute_wheel_loads` | telemetria "Kamm: NN%" |
| `get_corner_speed_limit(κ)` | $v = \sqrt{a_{max}/\kappa}$, mín 1,2 m/s, 25 m/s se $\kappa < 10^{-4}$ | velocidade alvo de curva |
| `get_steering_saturation_limit(v)` | $\kappa_{max} = a_{max}/v^2$; $\delta = \arctan(L\kappa_{max}) + 0{,}10$; clip [0,12; 0,44] | "anti-understeer guard": não adianta esterçar além do que o pneu converte em curva |

---

## 3. Transferência de Carga nas 4 Rodas (`compute_wheel_loads`)

Modelo quase-estático de corpo rígido:

$$\Delta F_{z,long} = m\, a_x\, \frac{h_{cg}}{L}, \qquad \Delta F_{z,lat} = m\, a_y\, \frac{h_{cg}}{t_w}$$

$$F_{z,f} = F_{zf,0} - \Delta F_{z,long}, \quad F_{z,r} = F_{zr,0} + \Delta F_{z,long}$$

A transferência lateral é repartida por eixo proporcionalmente à carga estática ($l_r/L$ na frente, $l_f/L$ atrás — aproximação sem rigidez de rolagem):

$$F_{fl} = \tfrac{F_{z,f}}{2} - \Delta F_{z,lat}\tfrac{l_r}{L}, \quad F_{fr} = \tfrac{F_{z,f}}{2} + \Delta F_{z,lat}\tfrac{l_r}{L}, \quad (\text{idem traseira com } l_f/L)$$

Piso de 10 N por roda (nunca negativo). **Convenção de sinal:** $a_x < 0$ em frenagem ⇒ $\Delta F_{z,long} < 0$ ⇒ $F_{z,f}$ **aumenta**. $a_y > 0$ (curva à esquerda) carrega as rodas **direitas** (externas). A IMU do Gazebo mede aceleração própria incluindo gravidade em $z$, mas $a_x$, $a_y$ no plano estão corretos.

Hoje as cargas são **apenas telemetria** (`FL:612N/FR:615N` no log). Não realimentam $\mu$ nem limites — porta aberta para um modelo de pneu dependente de carga.

---

## 4. Síntese de Esterço (`compute_dynamic_steering`)

Entrada: curvatura desejada $\kappa$ (do Pure Pursuit), velocidade $v$, $\omega_z$ medido pela IMU, $dt$. Saída: `(steer_cmd, δ_ff, δ_fb, e_ω)`.

```mermaid
flowchart LR
    K["κ alvo"] --> KIN["δ_kin = atan(L·κ)"]
    K --> AY["a_y,teo = v²·κ"]
    AY --> US["δ_us = K_us · a_y,teo"]
    KIN & US --> FF["δ_ff = δ_kin + δ_us"]
    K --> WT["ω_alvo = v·κ"]
    IMU["ω_z IMU"] --> ERR["e = ω_alvo − ω_z"]
    WT --> ERR
    ERR --> PD["δ_fb = 0,35·e + 0,035·ė<br>clip ±0,12 rad"]
    FF & PD --> SUM["δ_des = δ_ff + δ_fb"]
    SUM --> SAT["clip ±δ_sat(v)<br>(anti-understeer)"]
    SAT --> SLEW["|Δδ| ≤ 7,85 rad/s · dt<br>(≈0,26 rad por ciclo de 33 ms)"]
    SLEW --> OUT["steer_cmd"]
```

### [A] Feedforward com gradiente de subesterço

$$\delta_{ff} = \underbrace{\arctan(L\kappa)}_{\text{Ackermann}} + \underbrace{K_{us}\, v^2 \kappa}_{\text{deriva dos pneus}}$$

$K_{us}$ nominal = 0,0032 rad/(m/s²) ≈ **1,8 °/G**. Em veículo subesterçante, para manter a curva em alta velocidade é preciso mais volante que a geometria pura sugere.

### [B] Feedback de taxa de guinada (PD)

$\omega_{alvo} = v\kappa$ é a taxa de guinada de um veículo em regime permanente na curvatura $\kappa$. O erro entra num PD com $K_p = 0{,}35$, $K_d = 0{,}035$, autoridade limitada a ±0,12 rad (≈7°) para não desestabilizar. Se o carro gira **mais** que o desejado (sobresterço/derrapagem traseira), $e < 0$ ⇒ o termo reduz o esterço = **contra-esterço automático**.

### [C] Slew rate do atuador

$$|\delta_k - \delta_{k-1}| \le \dot\delta_{max}\, dt, \quad \dot\delta_{max} = 7{,}85\ \text{rad/s} = 450°/\text{s}$$

Representa a caixa de direção elétrica real (a junta URDF permite 8 rad/s). A 30 Hz, o volante leva ≈ 0,11 s de batente a batente (−0,44 → +0,44). O estado `last_cmd_steer` faz o objeto ser **stateful** — deve ser único por veículo.

### Nota sobre `steer_current`

O parâmetro `steer_current` é recebido mas **não utilizado** dentro do método (o slew usa o `last_cmd_steer` interno). Inofensivo, mas confuso.

---

## 5. Auto-Calibração de $K_{us}$ ("Método 1")

Durante a Volta 1, `update_calibration_sample` acumula pares $(a_y,\ \delta_{med} - \arctan(L\kappa_{ref}))$ em trechos estáveis, com $\delta_{med}$ o esterço **medido** nas juntas e $\kappa_{ref}$ a curvatura alvo (padrão) ou realizada (modo `vehicle`) — ver abaixo:

| Critério de amostra válida | Valor |
|---|---|
| velocidade | $v \ge 1{,}5$ m/s |
| aceleração lateral | $|a_y| \ge 1{,}2$ m/s² |
| coerência | $a_y \cdot \delta \ge 0$ (e $\omega_z \cdot \delta \ge 0$ no modo `vehicle`) |

Modelo linear $\delta_{dyn} = K_{us}\, a_y$ ⇒ mínimos quadrados sem intercepto:

$$\hat K_{us} = \frac{\sum a_y\, \delta_{dyn}}{\sum a_y^2}$$

A partir de 15 amostras (e $\sum a_y^2 > 1$), a cada nova amostra: clip em $[0{,}0005;\ 0{,}012]$ (0,3 – 6,9 °/G) e filtro passa-baixa $K_{us} \leftarrow 0{,}92 K_{us} + 0{,}08 \hat K_{us}$. `finalize_calibration()` marca `K_us_calibrated = True` e devolve o valor em °/G para o log.

> O docstring chama de "RLS" (Recursive Least Squares), mas a implementação é um **estimador batch acumulativo** (somas crescentes, sem fator de esquecimento nem matriz de covariância). Funcionalmente é um LS recursivo de 1 parâmetro sem esquecimento — adequado aqui.

**Desde a v2.1** a amostra usa o esterço **medido** nas juntas `steer_fl/fr_joint` (`/joint_states`, `ackermann_equivalent_steer`). A curvatura de referência depende de `kus_estimator` (`pilot.yaml`):

| Modo | $\kappa_{ref}$ | O que $K_{us}$ significa | Resultado no A/B |
|---|---|---|---|
| `tracking_trim` (**padrão**) | curvatura **alvo** do Pure Pursuit | quanto volante extra por $a_y$ o carro precisou para seguir o alvo — absorve atraso do atuador e do plugin | 4–6,5 °/G · 0 anti-stuck · 46,8 s |
| `vehicle` (experimental) | $\omega_z / v$ (realizada, IMU) | gradiente de subesterço físico do veículo | ≈ 0,3 °/G · 12–16 anti-stuck · voltas 60+ s |

O veículo simulado no DART é quase cinemático; o que o piloto realmente precisa é do trim. Detalhes e tabela completa em [🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas > 6c. A/B do Estimador de $K_{us}$ (2026-09-16, Gazebo headless, mesma pista)](../05%20-%20Analise%20%26%20Referencia/%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md#6c-ab-do-estimador-de-k_us-2026-09-16-gazebo-headless-mesma-pista).

---

## 6. Frenagem e Trail Braking

### `calculate_braking_distance(v, v_t, a)`

$$d = \frac{v^2 - v_t^2}{2a} + v \cdot t_{reação}, \qquad t_{reação} = 0{,}08\ \text{s},\quad a_{padrão} = 0{,}7\, a_{max} \approx 7{,}6\ \text{m/s}^2$$

### `compute_trail_braking(v, v_alvo, d_curva, δ, dt)`

1. Curvatura atual pela geometria: $\kappa = \tan\delta / L$; $a_y = v^2 \kappa$ (clip 0,98 $a_{max}$).
2. Frenagem disponível pelo círculo de Kamm: $a_{x,disp} = \sqrt{a_{max}^2 - a_y^2}$, mínimo 0,8 m/s².
3. Distância necessária $d_{nec}$ com $a_{x,disp}$.
4. Decisão:

| Condição | Retorno | Estado |
|---|---|---|
| $v \le v_{alvo}$ | $v$ | `TRAÇÃO / MANUTENÇÃO` |
| $d_{curva} \le d_{nec}$ | $v - \min(a_{req}, a_{x,disp})\, dt$ com $a_{req} = (v^2 - v_t^2)/(2 d)$ | `TRAIL BRAKING (x G freio \| y G lat)` se $\delta > 0{,}08$, senão `FRENAGEM RETILÍNEA` |
| caso contrário | $v$ | `ACELERAÇÃO EM RETA` |

O efeito "trail braking" surge naturalmente: conforme o volante gira na entrada da curva, $a_y$ cresce e $a_{x,disp}$ diminui — o freio é aliviado progressivamente ao longo da borda do círculo.

---

## 7. Tabela de Constantes

| Constante | Valor | Papel |
|---|---|---|
| `K_us` inicial | 0,0032 rad/(m/s²) | 1,8 °/G |
| `kp_yaw` / `kd_yaw` | 0,35 / 0,035 | PD de guinada |
| clip `delta_fb` | ±0,12 rad | autoridade do feedback |
| `steer_slew_rate` | 7,85 rad/s | atuador |
| `dt` aceito | [0,005; 0,1] s | proteção |
| `v` mínimo em cálculos | 0,2 m/s (esterço), 1,0 m/s (saturação) | evita divisão por zero |
| `t_reaction` | 0,08 s | latência do sistema |
| frenagem padrão | 0,70 $a_{max}$ | conservador |
| `a_x,disp` mínimo | 0,8 m/s² | sempre pode frear um pouco |
| faixa `K_us` | [0,0005; 0,012] | 0,3 – 6,9 °/G |
| filtro de aprendizado | 0,92 / 0,08 | constante de tempo ≈ 12 amostras |

---

## Ver também

* [🧠 Piloto Autonomo FSD - Control Loop, Modos de Volta e Pure Pursuit (autonomous_pilot.py)](%F0%9F%A7%A0%20Piloto%20Autonomo%20FSD%20-%20Control%20Loop%2C%20Modos%20de%20Volta%20e%20Pure%20Pursuit%20%28autonomous_pilot.py%29.md) — quem chama estes métodos a 30 Hz
* [📈 Otimizador de Racing Line por Curvatura Minima e Perfil G-G (racing_line_optimizer.py) > 7. Divergências entre Modelos Físicos](../03%20-%20Percepcao%20%26%20Planejamento/%F0%9F%93%88%20Otimizador%20de%20Racing%20Line%20por%20Curvatura%20Minima%20e%20Perfil%20G-G%20%28racing_line_optimizer.py%29.md#7-divergências-entre-modelos-físicos)
* [📚 Glossario FSD e Fundamentos Matematicos do Piloto Autonomo](../05%20-%20Analise%20%26%20Referencia/%F0%9F%93%9A%20Glossario%20FSD%20e%20Fundamentos%20Matematicos%20do%20Piloto%20Autonomo.md) — Kamm, subesterço, bicycle model
* Fusão IMU no carro real: 🧭 Fusao Sensorial (EKF com Rodas, IMU e GPS) para Odometria Autonoma
