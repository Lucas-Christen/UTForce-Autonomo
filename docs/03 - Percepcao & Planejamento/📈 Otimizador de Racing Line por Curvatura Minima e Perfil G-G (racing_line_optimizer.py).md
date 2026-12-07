---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "03 - Percepção & Planejamento"
topico: "Otimização convexa do traçado (curvatura mínima) e perfil de velocidade por círculo de aderência"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - racing-line
  - otimizacao
  - scipy
  - l-bfgs-b
  - curvatura-minima
  - perfil-de-velocidade
  - driverless
---

# 📈 Otimizador de Racing Line por Curvatura Mínima e Perfil G-G (`racing_line_optimizer.py`)

> Classe pura `RacingLineOptimizer` (`formula_autonomy/planning/racing_line_optimizer.py`, 240 linhas; testes em `test/test_racing_line_optimizer.py`). Recebe a linha central gravada na Volta 1 e devolve (i) o traçado de curvatura mínima dentro das margens, (ii) a curvatura em cada waypoint e (iii) o perfil de velocidade fisicamente atingível. Executado **uma vez**, ao fim da Volta 1. Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## 1. Pipeline `generate_optimal_racing_line(recorded_centerline)`

```mermaid
flowchart LR
    REC["recorded_centerline<br>(x,y) a cada 0,3 m na V1 (~400 pts)"] --> RS["resample_track<br>fecha o loop · espaçamento 0,55 m<br>(~219 pts para 120 m)"]
    RS --> TN["compute_tangents_and_normals<br>t_i = (p_{i+1} − p_{i−1})/‖·‖ · n_i = (−t_y, t_x)"]
    TN --> OPT["optimize_racing_line<br>min J(α) via L-BFGS-B, |α_i| ≤ 0,75"]
    OPT --> PTS["opt_points = c_i + α_i · n_i"]
    PTS --> CURV["compute_curvatures (Menger, cap 0,6)"]
    CURV --> VEL["profile_velocities<br>lateral → backward → forward"]
    VEL --> OUT["(opt_points, velocities, curvatures)"]
```

---

## 2. Reamostragem (`resample_track`)

* Fecha o circuito se $\|p_{n} - p_0\| > 0{,}4$ m (anexa $p_0$ ao final).
* Calcula comprimento de arco acumulado e interpola linearmente $x(s)$, $y(s)$ em $n = \max(30, \lfloor L/0{,}55 \rceil)$ amostras com `endpoint=False` (o último ponto não repete o primeiro — o traçado é tratado como **anel** via `np.roll`).
* Retorna a entrada inalterada se houver < 10 pontos ou $L < 10$ m (proteção para voltas abortadas).

Para a pista de ≈120 m: **≈ 219 waypoints** (o log do piloto confirma "RACING LINE CALCULADA COM N WAYPOINTS").

---

## 3. Formulação da Curvatura Mínima

### 3.1 Variáveis

Cada ponto ótimo é a linha central deslocada ao longo da normal:

$$p_i(\alpha) = c_i + \alpha_i\, n_i, \qquad \alpha_i \in [-\alpha_{max}, \alpha_{max}]$$

com $\alpha_{max} = \max(0{,}35,\; w/2 - m) = 1{,}80 - 1{,}05 = \mathbf{0{,}75\ m}$. A margem de 1,05 m é justificada no código: meia-largura do carro com rodas esterçadas (0,83 m) + folga do cone (0,22 m).

### 3.2 Função objetivo (v2.1)

Curvatura discreta normalizada pelo espaçamento **real** dos pontos deslocados:

$$\kappa_i = \frac{\|d_i\|}{s_i^2}, \qquad d_i = p_{i+1} - 2p_i + p_{i-1}, \qquad s_i = \tfrac{1}{2}\big(\|p_{i+1}-p_i\| + \|p_i - p_{i-1}\|\big)$$

$$J(\alpha) = \sum_i \kappa_i^2 + \lambda \sum_i (\alpha_{i+1} - \alpha_i)^2, \qquad \lambda = 0{,}35$$

com $p_i = c_i + \alpha_i n_i$. A normalização por $s_i^2$ é o que faz $J$ medir **curvatura**: a formulação original (v1/v2.0) usava só $\sum\|d_i\|^2$, que num círculo é *proporcional ao raio* — o otimizador preferia **encurtar** o caminho (cortar por dentro) a suavizá-lo. $J$ deixou de ser quadrática, mas é suave e o problema continua bem-comportado dentro da caixa.

### 3.3 Gradiente analítico

Por regra do produto, $\partial(\kappa_i^2)/\partial\alpha_j = \dfrac{2\, d_i\cdot \partial d_i/\partial\alpha_j}{s_i^4} - \dfrac{4\|d_i\|^2}{s_i^5}\, \dfrac{\partial s_i}{\partial\alpha_j}$, onde $\alpha_j$ afeta $d_{j-1}, d_j, d_{j+1}$ (coeficientes $+n_j, -2n_j, +n_j$) e $s_{j-1}, s_j, s_{j+1}$ via as derivadas dos comprimentos $\partial\|e_i\|/\partial\alpha_{i+1} = \hat e_i\cdot n_{i+1}$, $\partial\|e_i\|/\partial\alpha_i = -\hat e_i\cdot n_i$. Implementado em `RacingLineOptimizer.build_cost_and_grad(c, normals, λ)` (método estático, testável) com `np.roll`; verificado por diferenças finitas com erro relativo < 1e-5 em `test_racing_line_optimizer.py`.

### 3.4 Solver

```python
minimize(cost_and_grad, alpha_0=0, jac=True, bounds=[(-0.75, 0.75)]*n,
         method='L-BFGS-B', options={'maxiter': 2000, 'ftol': 1e-12, 'gtol': 1e-9})
```

O objetivo é quase plano perto do ótimo (gradientes ~1e-3), por isso o solver precisa de ~1.800 iterações (≈ 0,7 s para 218 pontos). Por esse custo o nó executa a otimização em **thread** (`ThreadPoolExecutor`, modo `OTIMIZANDO`) e só troca para `RACING_LINE` quando o `Future` termina. Se `res.success` for `False` (atingiu `maxiter`), o código usa `res.x` mesmo assim (solução viável, respeita os bounds).

> Histórico (v1/v2.0): `ftol=1e-5` era efetivamente absoluto para $J \approx 0{,}2$ e o solver parava após ~8 iterações com $|\alpha_i| < 3$ cm — a racing line coincidia com a centerline. Corrigido na v2.1.

### 3.5 O que emerge (verificado na v2.1)

* **Círculo** de raio 12 m: $\alpha_i \to -0{,}75$ em todos os pontos (raio 12,75 m) — teste `test_optimizer_pushes_outward_on_circle`.
* **Oval** (2 retas + 2 semicírculos): a linha abraça o **lado externo** o tempo todo (α ≈ −0,75 nas retas e nas curvas). Isso **é** o ótimo de curvatura mínima para uma curva de 180° entre retas paralelas: o maior arco que cabe no corredor tem exatamente o raio externo (12,75 m); o out-in-out clássico só aparece quando a geometria permite um arco *maior* que a borda externa (curvas < 180°, chicanes). Pico de curvatura cai de 0,0868 para 0,0820 m⁻¹ (~5,5 %), sem zig-zag (|Δα| entre vizinhos < 0,05).
* Perfil de velocidade nesta pista continua limitado pelos clips (2,2–3,8 m/s), não pela física.

> ⚠️ A formulação **não** é "tempo mínimo" (que exigiria o modelo de veículo dentro da otimização). Curvatura mínima é a aproximação padrão em FSD (ver TUM `global_racetrajectory_optimization`), com a vantagem de ser convexa.

---

## 4. Curvatura Discreta (`compute_curvatures`)

Para cada tripla $(p_{i-1}, p_i, p_{i+1})$ usa a curvatura de **Menger** exata (círculo circunscrito):

$$\kappa_i = \frac{2\,|v_1 \times v_2|}{d_1\, d_2\, \text{chord}} = \frac{4\,\text{Área}}{d_1 d_2\, \text{chord}}, \quad \text{cap } \kappa \le 0{,}6\ \text{m}^{-1}\ (R \ge 1{,}67\ \text{m})$$

> Até a v2.0 o denominador usava $(d_1+d_2)/2$ no lugar da corda e devolvia ≈ $2/R$ (achado N3).

Loop Python de $n$ iterações — ~219 → desprezível. Curvatura **sem sinal** (`abs`), suficiente para limite de velocidade.

---

## 5. Perfil de Velocidade (`profile_velocities`)

Parâmetros padrão: $\mu = 1{,}10$, $v_{min} = 2{,}2$, $v_{max} = 3{,}8$ m/s, $a_{brake} = 2{,}8$, $a_{accel} = 1{,}8$ m/s².

### Passo 1 — limite lateral

$$a_{lat,max} = 0{,}65\, \mu g \approx 7{,}0\ \text{m/s}^2, \qquad v_{lat,i} = \sqrt{a_{lat,max} / \kappa_i}\ \ (\kappa_i > 0{,}02), \quad \text{clip}[v_{min}, v_{max}]$$

Para a curva de 12,75 m: $v_{lat} = \sqrt{7{,}0 \times 12{,}75} \approx 9{,}5$ m/s — bem acima do $v_{max}=3{,}8$. **Na pista atual o perfil é dominado pelos clips, não pela física.** O envelope só morderia em curvas com $R < 2$ m.

### Passo 2 — backward pass (frenagem)

Percorre do fim para o início, duas vezes (por ser anel):

$$v_i \leftarrow \min\!\big(v_i,\ \sqrt{v_{i+1}^2 + 2\, a_{brake}\, \Delta s_i}\big)$$

Garante que de qualquer ponto seja possível frear até o próximo limite. O ponto onde $v_i$ começa a cair é o **braking point**.

### Passo 3 — forward pass (aceleração)

$$v_i \leftarrow \min\!\big(v_i,\ \sqrt{v_{i-1}^2 + 2\, a_{accel}\, \Delta s_{i-1}}\big)$$

Limita a taxa de ganho de velocidade na saída de curva (motor/tração). Duas passadas para propagar ao redor do anel.

Resultado: `velocities[i]` em m/s, consumido por `calculate_racing_line_target` com um fator de agressividade por volta (×1,00 / ×1,08 / ×1,16 em V2/V3/V4+).

---

## 6. Parâmetros Consolidados

| Parâmetro | Valor | Onde |
|---|---|---|
| `track_half_width` | 1,80 m | construtor (piloto) |
| `safety_margin` | 1,05 m | construtor (piloto) |
| `max_offset` ($\alpha_{max}$) | 0,75 m | derivado |
| `target_spacing` | 0,55 m | `resample_track` |
| $\lambda$ suavização | 0,35 | `cost_and_grad` |
| `maxiter` / `ftol` / `gtol` | 2000 / 1e-12 / 1e-9 | `minimize` |
| cap de curvatura | 0,60 m⁻¹ | `compute_curvatures` |
| $\mu$, fator lateral | 1,10 · 0,65 | `profile_velocities` |
| $v_{min}$ / $v_{max}$ | 2,2 / 3,8 m/s (7,9 / 13,7 km/h) | idem |
| $a_{brake}$ / $a_{accel}$ | 2,8 / 1,8 m/s² | idem |
| `ds` mínimo | 0,05 m → força 0,50 | proteção contra divisão degenerada |

---

## 7. Divergências entre Modelos Físicos

Existem **dois envelopes** no projeto que não conversam:

| | `RacingLineOptimizer.profile_velocities` | `VehiclePhysics` |
|---|---|---|
| $\mu$ | 1,10 | 1,35 |
| fator de margem | 0,65 | 0,82 |
| $a_{lat,max}$ | ≈ 7,0 m/s² | ≈ 10,86 m/s² |
| $a_{brake}$ | 2,8 m/s² fixo | $0{,}70 \cdot a_{max} \approx 7{,}6$ ou via Kamm |

O perfil offline é ~35 % mais conservador que o controlador online. Em runtime, o piloto toma `min(target_speed, v_phys)`, então o perfil offline **é o teto efetivo** — unificar os parâmetros é sugestão em [🔍 Analise Critica do Projeto FSD - Inconsistencias, Riscos e Melhorias Sugeridas](../05%20-%20Analise%20%26%20Referencia/%F0%9F%94%8D%20Analise%20Critica%20do%20Projeto%20FSD%20-%20Inconsistencias%2C%20Riscos%20e%20Melhorias%20Sugeridas.md).

---

## 8. Teste Rápido Fora do ROS

```python
import numpy as np, math
from racing_line_optimizer import RacingLineOptimizer
# oval sintético: 2 retas de 22,5 m + 2 semicírculos R=12
t = np.linspace(0, 2*math.pi, 400, endpoint=False)
pts = [(12*math.cos(a)+ (12 if math.cos(a)>0 else -12)*0, 12*math.sin(a)+12) for a in t]  # simplificado: círculo R=12
opt = RacingLineOptimizer(1.8, 1.05)
p, v, k = opt.generate_optimal_racing_line(pts)
print(len(p), v.min()*3.6, v.max()*3.6, k.max())   # ~137 pts, 13.7 km/h, 13.7 km/h, ~0.078
```

Num círculo perfeito o otimizador empurra todos os $\alpha_i \to -0{,}75$ (para fora, aumentando o raio) — teste de sanidade do sinal das normais.

---

## Ver também

* [🔺 Triangulacao de Delaunay da Pista e Centerline Topologica (track_triangulator.py)](%F0%9F%94%BA%20Triangulacao%20de%20Delaunay%20da%20Pista%20e%20Centerline%20Topologica%20%28track_triangulator.py%29.md) — planejamento local usado na Volta 1 para gravar a centerline
* [⚙️ Dinamica Veicular - Circulo de Kamm, K_us, Yaw Rate e Trail Braking (vehicle_physics.py)](../04%20-%20Controle%20%26%20Dinamica%20Veicular/%E2%9A%99%EF%B8%8F%20Dinamica%20Veicular%20-%20Circulo%20de%20Kamm%2C%20K_us%2C%20Yaw%20Rate%20e%20Trail%20Braking%20%28vehicle_physics.py%29.md) — envelope online
* [🧠 Piloto Autonomo FSD - Control Loop, Modos de Volta e Pure Pursuit (autonomous_pilot.py) > 5. Seguimento da Racing Line (`calculate_racing_line_target`)](../04%20-%20Controle%20%26%20Dinamica%20Veicular/%F0%9F%A7%A0%20Piloto%20Autonomo%20FSD%20-%20Control%20Loop%2C%20Modos%20de%20Volta%20e%20Pure%20Pursuit%20%28autonomous_pilot.py%29.md#5-seguimento-da-racing-line-calculate_racing_line_target) — como os waypoints e velocidades são consumidos
* [📚 Glossario FSD e Fundamentos Matematicos do Piloto Autonomo > L-BFGS-B](../05%20-%20Analise%20%26%20Referencia/%F0%9F%93%9A%20Glossario%20FSD%20e%20Fundamentos%20Matematicos%20do%20Piloto%20Autonomo.md#l-bfgs-b)
* Perfil de velocidade adaptativo do JetBot (abordagem por aprendizado, não por física): 📈 Aprendizado Espacial de Velocidade por Trecho (AIMD Profiling)
