---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "03 - Percepção & Planejamento"
topico: "Do PointCloud2 ao par de listas de cones (esquerda/direita): filtros, clusterização e mapeamento global"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - lidar
  - pointcloud2
  - clusterizacao
  - kdtree
  - percepcao
  - driverless
---

# 👀 Pipeline de Percepção LiDAR 3D e Clusterização de Cones

> Desde a v2 vive em `formula_autonomy/perception/`: `ConeDetector.detect()` (`cone_detector.py`, filtros + clusterização + classificação), `GlobalConeMap` e `SpatialMemory` (`cone_map.py`). O nó apenas chama `detect()` no `lidar_callback` e trata os três status (`skip` / `empty` / `ok`). Converte a nuvem 360×24 do `gpu_lidar` em duas listas ordenadas de cones locais, uma lista de perigos frontais, um mapa global sem duplicatas e a memória espacial. Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## 1. Visão Geral do Fluxo

```mermaid
flowchart TD
    PC["/lidar/points (PointCloud2, ~8.640 pts @10 Hz)"] --> RD["pc2.read_points_numpy(x,y,z)"]
    RD --> SELF["1. Filtro de auto-reflexão<br>remove −1,15<x<1,65 e |y|≤0,75"]
    SELF --> ROI["2. ROI + altura<br>0,8<x<12 · |y|<4,5 · −0,93<z<−0,63"]
    ROI -->|"< 3 pontos"| EMPTY["listas vazias; return"]
    ROI --> KD["3. KDTree 2D · query_ball_point r=0,35"]
    KD --> CL["Clusters com 3–35 pts<br>Δz ≥ 0,05 · Δx,Δy < 0,42"]
    CL --> CEN["Centróide (x̄, ȳ)"]
    CEN --> COMP["4. Compensação x −0,15 (offset do sensor)"]
    COMP --> CLS{"y ≥ 0 ?"}
    CLS -->|sim| L["local_left_cones (azuis)"]
    CLS -->|não| R["local_right_cones (amarelos)"]
    COMP --> HZ{"0,25<x<4,5 e |y|<0,9?"}
    HZ -->|sim| FH["frontal_hazards"]
    L & R --> GLOB["5. Transformação p/ odom<br>add_to_global_cone_map · persistent_cones"]
    GLOB --> MK["publish_cone_markers · publish_hazard_markers"]
```

---

## 2. Etapas em Detalhe

### 2.1 Leitura

```python
arr = pc2.read_points_numpy(msg, field_names=['x', 'y', 'z'])   # (N, 3) float32
```

Frame: `lidar_link` (0,98 m acima do solo, 0,15 m atrás da origem do chassi). Um scan completo tem $360 \times 24 = 8.640$ pontos, boa parte `inf`/`nan` para feixes sem retorno em 30 m — `read_points_numpy` já ignora NaN por padrão (`skip_nans=True`)? **Não:** o padrão é `skip_nans=False`; contudo, os filtros de intervalo seguintes eliminam NaN/inf naturalmente porque comparações com NaN retornam `False`.

### 2.2 Filtro de auto-reflexão

$$-1{,}15 \le x \le 1{,}65 \;\wedge\; |y| \le 0{,}75 \Rightarrow \text{descartar}$$

Caixa que envolve chassi (bbox do STL: x ∈ [−1,23; 1,40] em relação ao chassi ⇒ [−1,08; 1,55] no frame do LiDAR), asas e rodas. Evita que a própria carroceria vire "cone".

### 2.3 Região de interesse e filtro de altura

| Eixo | Faixa (frame LiDAR) | Justificativa |
|---|---|---|
| $x$ | $0{,}8 < x < 12$ m | só à frente; 12 m ≈ 3 s de antecipação a 4 m/s |
| $y$ | $|y| < 4{,}5$ m | 2,5× a meia-largura da pista — captura o corredor e as curvas |
| $z$ | $-0{,}93 < z < -0{,}63$ m | solo em $z=-0{,}98$; cones ocupam $[-0{,}98; -0{,}68]$; a faixa aceita **0,05 a 0,35 m acima do solo**, rejeitando o plano do chão (< 5 cm) |

O filtro de altura é o principal mecanismo **anti-solo** — dispensa RANSAC de plano porque a simulação é perfeitamente plana.

### 2.4 Clusterização euclidiana (região de crescimento simplificada)

```python
tree = KDTree(pts_2d)                       # apenas (x, y)
for i in range(n):
    if visited[i]: continue
    neighbors = tree.query_ball_point(pts_2d[i], 0.35)
    if len(neighbors) >= 3:
        cluster = [idx for idx in neighbors if not visited[idx]]; marca visitados
        if 3 <= len(cluster) <= 35:
            dz, dx, dy = np.ptp(cluster_pts, axis=0)
            if dz >= 0.05 and dx < 0.42 and dy < 0.42:
                cones.append(centroid_xy)
```

| Critério | Valor | Efeito |
|---|---|---|
| Raio de vizinhança | 0,35 m | maior que o diâmetro do cone (0,24 m) e menor que o espaçamento mínimo entre cones (2,5 m) |
| Tamanho do cluster | 3 a 35 pontos | descarta ruído isolado e blobs grandes (paredes, outro veículo) |
| $\Delta z \ge 0{,}05$ m | verticalidade | rejeita manchas planas remanescentes |
| $\Delta x, \Delta y < 0{,}42$ m | compacidade | cone tem Ø0,24 m; 0,42 tolera espalhamento angular a 12 m (1° ≈ 0,21 m) |

É um **single-pass**: cada ponto é visitado uma vez e o cluster é a bola de raio 0,35 em torno da semente (sem expansão iterativa como no DBSCAN/Euclidean Cluster Extraction do PCL). Suficiente porque um cone cabe inteiro dentro da bola. Complexidade $O(n \log n)$ para construir a árvore + $O(n \cdot k)$ nas consultas, com $n$ tipicamente < 300 pontos após os filtros.

### 2.5 Compensação e classificação

```python
cx = c[0] - 0.15          # LiDAR está 0,15 m atrás da origem do chassi ⇒ traz p/ frame base_footprint
if 0.25 < cx < 4.5 and abs(cy) < 0.90: frontal.append(...)
left if cy >= 0 else right
```

* **Classificação por sinal de $y$**, não por cor: à esquerda do eixo longitudinal ⇒ "azul", à direita ⇒ "amarelo". Funciona enquanto o carro estiver razoavelmente alinhado ao corredor; em curvas fechadas um cone interno pode cruzar o eixo e ser mal-rotulado — a triangulação de Delaunay e o filtro de largura mitigam isso.
* **Perigos frontais**: corredor de 1,8 m de largura até 4,5 m à frente. Alimentam desvio ativo e frenagem proativa.
* Listas ordenadas por $x$ crescente (mais próximo primeiro).

### 2.6 Mapeamento global e memória espacial

Transformação local → `odom`:

$$\begin{bmatrix} g_x \\ g_y \end{bmatrix} = \begin{bmatrix} x_{car} \\ y_{car} \end{bmatrix} + \begin{bmatrix} \cos\psi & -\sin\psi \\ \sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} l_x \\ l_y \end{bmatrix}$$

* **`add_to_global_cone_map`**: se já existe cone mapeado a < 1,0 m, atualiza com média exponencial $p \leftarrow 0{,}8\,p + 0{,}2\,p_{novo}$ (mantém o lado original); senão, adiciona. Busca linear $O(M)$ com $M \le 76$ — trivial.
* **`persistent_cones`** (Camada 3): apenas cones com $0{,}8 < l_x < 7{,}5$ entram, chaveados por célula de $1/3$ m (`round(g*3)/3`) com timestamp. Consumidos em `update_spatial_memory` (ver [🛡️ Seguranca Multicamadas e Anti-Stuck FSD (Anel de Proximidade, Memoria Espacial e K-Turn)](../04%20-%20Controle%20%26%20Dinamica%20Veicular/%F0%9F%9B%A1%EF%B8%8F%20Seguranca%20Multicamadas%20e%20Anti-Stuck%20FSD%20%28Anel%20de%20Proximidade%2C%20Memoria%20Espacial%20e%20K-Turn%29.md)).

---

## 3. Parâmetros Consolidados

Todos vivem no dataclass `ConeDetectorParams` (`cone_detector.py`) e nos argumentos de `SpatialMemory`/`GlobalConeMap` — ainda não expostos como parâmetros ROS.

| Parâmetro | Valor | Local no código |
|---|---|---|
| Caixa de auto-reflexão | x ∈ [−1,15; 1,65], |y| ≤ 0,75 | `mask_self` |
| ROI | x ∈ (0,8; 12), |y| < 4,5 | `mask_cones` |
| Faixa de altura | z ∈ (−0,93; −0,63) | `mask_cones` |
| Raio KD-Tree | 0,35 m | `query_ball_point` |
| Pontos por cluster | 3 – 35 | condição |
| Δz mínimo | 0,05 m | condição |
| Δx, Δy máximos | 0,42 m | condição |
| Offset sensor | −0,15 m em x | `cx = c[0] - 0.15` |
| Corredor de perigo | x ∈ (0,25; 4,5), |y| < 0,90 | `frontal` |
| Fusão de mapa | raio 1,0 m, α = 0,2 | `add_to_global_cone_map` |
| Memória espacial | 0,8 < lx < 7,5; célula 1/3 m | `persistent_cones` |

---

## 4. Limitações e Hipóteses Implícitas

1. **Solo plano**: o filtro de altura fixo quebra em rampas/ondulações (o mundo é plano, então ok).
2. **Sem uso de intensidade/cor**: um cone laranja ou um cone derrubado seria tratado igual; cor viria da câmera (fusão não implementada).
3. **Sem rastreamento temporal (tracking)**: cada scan recomeça do zero; a suavidade vem só do mapa global e da memória espacial.
4. **Rotulagem por lado geométrico**: sensível a desalinhamento do carro > ~45°.
5. **Cones atrás do carro são descartados** (x > 0,8) — por isso existe o anel de proximidade para a ré.
6. Processamento no callback ROS (thread do executor single-threaded): a 10 Hz com < 300 pontos filtrados, o custo é desprezível, mas o `control_loop` a 30 Hz compartilha a mesma thread.

---

## 5. Ideias de Evolução

* Substituir o single-pass por DBSCAN (`sklearn`) ou Euclidean Clustering incremental para robustez a cones parcialmente ocluídos.
* Projetar centróides na imagem da câmera (matriz intrínseca da HFOV 80°) e amostrar a cor para classificar azul/amarelo/laranja de verdade.
* Publicar os cones como `visualization_msgs/MarkerArray` já é feito; publicar também como `PoseArray`/mensagem custom facilitaria consumo por outros nós.
* ✅ (v2) Testes unitários sintéticos em `test/test_cone_detector.py`: cones em posições conhecidas, solo puro (`empty`), carroceria (`skip`) e blob plano rejeitado.

---

## Ver também

* [🔺 Triangulacao de Delaunay da Pista e Centerline Topologica (track_triangulator.py)](%F0%9F%94%BA%20Triangulacao%20de%20Delaunay%20da%20Pista%20e%20Centerline%20Topologica%20%28track_triangulator.py%29.md) — consumidor direto das listas de cones
* [🚗 Modelo URDF-Xacro do Monoposto FSD (formula.urdf.xacro) > 4. Sensores Gazebo (`<gazebo reference=...><sensor>`)](../02%20-%20Modelo%20%26%20Simulacao/%F0%9F%9A%97%20Modelo%20URDF-Xacro%20do%20Monoposto%20FSD%20%28formula.urdf.xacro%29.md#4-sensores-gazebo-gazebo-referencesensor) — parâmetros do sensor que geram esta nuvem
* [🏁 Pista de Cones FSD e Mundo Gazebo (track.sdf) > 3. Modelo de Cada Cone](../02%20-%20Modelo%20%26%20Simulacao/%F0%9F%8F%81%20Pista%20de%20Cones%20FSD%20e%20Mundo%20Gazebo%20%28track.sdf%29.md#3-modelo-de-cada-cone) — dimensões que justificam os limiares
* Percepção análoga no JetBot (LaserScan 2D + PCA): 🏎️ Controlador de Corrida Autonoma (race_follower.py)
