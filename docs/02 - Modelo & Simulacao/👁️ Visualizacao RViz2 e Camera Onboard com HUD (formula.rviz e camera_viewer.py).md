---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "02 - Modelo & Simulação"
topico: "Configuração do RViz2, semântica dos markers e HUD OpenCV da câmera frontal"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - rviz2
  - opencv
  - cv-bridge
  - visualizacao
  - markers
  - driverless
---

# 👁️ Visualização RViz2 e Câmera Onboard com HUD

> O que cada um dos 14 displays do `formula.rviz` mostra, o significado das cores dos markers publicados pelo piloto e como o `camera_viewer.py` desenha um HUD estilo F1 sobre a imagem da câmera. Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## 1. `formula.rviz` — Displays Configurados

Fixed Frame: **`odom`** (o carro se move na tela; a pista fica parada). Vista `Orbit`.

| # | Display | Classe | Tópico / Fonte | O que mostra |
|---|---|---|---|---|
| 1 | Grid | `rviz_default_plugins/Grid` | — | grade de referência |
| 2 | RobotModel | `RobotModel` | `/robot_description` | carro com meshes STL, rodas girando/esterçando |
| 3 | TF | `TF` | árvore tf2 | frames (útil para depurar o conflito de TF) |
| 4 | LiDAR 3D Points | `PointCloud2` | `/lidar/points` | nuvem 360×24 colorida por intensidade |
| 5 | Front Camera | `Image` | `/camera/image_raw` | painel de imagem 640×360 |
| 6 | Racing Centerline | `Path` | `/racing/centerline` | trajetória gravada na Volta 1 |
| 7 | Traçado Ótimo (Racing Line) | `Path` | `/racing/optimal_line` | saída do otimizador de curvatura mínima |
| 8 | Cones Detectados (Percepção) | `MarkerArray` | `/racing/detected_cones` | mapa global de cones (azul/amarelo) |
| 9 | Trajetória Dinâmica entre Cones | `Path` | `/racing/perceived_path` | curva do carro até o alvo Pure Pursuit |
| 10 | Lookahead Target | `Marker` | `/racing/target_point` | esfera verde = ponto perseguido |
| 11 | Car Trail | `Path` | `/racing/car_trail` | rastro (últimas 500 poses, 1 a cada 0,35 m) |
| 12 | Perigos Frontais Imediatos | `MarkerArray` | `/racing/frontal_hazards` | cilindros vermelhos no corredor do bico |
| 13 | Anel 360 Proximidade (Semáforo) | `MarkerArray` | `/racing/proximity_zones` | 10 discos verde/amarelo/vermelho |
| 14 | Memória Espacial de Cones (Ponto Cego) | `MarkerArray` | `/racing/persistent_cones` | cones lembrados fora do FOV |
| 15 | Triangulação de Delaunay | `MarkerArray` | `/racing/delaunay_triangulation` | malha ciano/azul/amarelo + esferas verdes |
| 16 | Sensor de Para-Choque 14cm | `LaserScan` | `/sensors/proximity_scan` | os 180 feixes do anel |

---

## 2. Dicionário Visual dos Markers do Piloto

| Marker | Namespace | Frame | Forma / Escala | Cor | Significado |
|---|---|---|---|---|---|
| Cone mapeado esquerdo | `mapped_cones` | `odom` | cilindro Ø0,28 × 0,32 m | azul (0,05; 0,40; 0,95) | cone global do lado esquerdo (média móvel 0,8/0,2) |
| Cone mapeado direito | `mapped_cones` | `odom` | idem | amarelo (0,95; 0,85; 0,05) | idem lado direito |
| Alvo Pure Pursuit | `target` id 999 | `base_footprint` | esfera Ø0,45 m a z=0,35 | verde (0; 1; 0,2) | ponto $(t_x, t_y)$ perseguido neste ciclo |
| Perigo frontal | `frontal_hazards` | `base_footprint` | cilindro Ø0,35 × 0,38 m | vermelho vivo | cone com $0{,}25 < x < 4{,}5$ e $|y| < 0{,}9$ ou vindo da memória espacial |
| Setor de proximidade | `proximity_sectors` | `base_footprint` | disco Ø0,14 × 0,08 m | verde ≥ 1,8 m · amarelo 0,8–1,8 m · vermelho < 0,8 m | menor distância medida no setor |
| Cone persistente | `persistent_cones` | `odom` | cilindro Ø0,22 × 0,24 m, α 0,55 | azul-claro / amarelo-claro | cone lembrado até ser ultrapassado ou expirar (4,5 s) |
| Aresta transversal Delaunay | `delaunay_cross` | `base_footprint` | LINE_LIST 0,05 m | ciano (0,15; 0,9; 1,0) | par azul↔amarelo válido (largura 1,9–5,5 m) |
| Borda esquerda | `delaunay_left` | `base_footprint` | LINE_LIST 0,04 m | azul | aresta azul↔azul ≤ 6,5 m |
| Borda direita | `delaunay_right` | `base_footprint` | LINE_LIST 0,04 m | amarelo-ouro | aresta amarelo↔amarelo ≤ 6,5 m |
| Centerline topológica | `delaunay_midpoints` | `base_footprint` | SPHERE_LIST Ø0,16 m | verde (0; 1; 0,4) | pontos médios reamostrados das arestas transversais |

Os markers em `base_footprint` acompanham o carro; os em `odom` ficam fixos no mundo. Quase todos usam **stamp zero** para que o RViz sempre use a TF mais recente.

### Como ler a cena durante uma volta rápida

1. Esfera verde à frente = para onde o carro mira (2,1 a 3,0 m à frente).
2. Linha `optimal_line` deve cortar por dentro das curvas em relação à `centerline` (efeito out-in-out do otimizador).
3. Discos do anel virando amarelo/vermelho no lado interno da curva = carro tangenciando o limite de 0,75 m de deslocamento lateral permitido.
4. Cilindro vermelho grande à frente = frenagem/desvio proativo ativado.

---

## 3. `camera_viewer.py` — Câmera Onboard com HUD

Nó `camera_viewer` que assina três tópicos e desenha um overlay de telemetria com OpenCV.

```mermaid
flowchart LR
    IMG["/camera/image_raw<br>(Image RGB8 640×360 @15 Hz)"] --> CB["cv_bridge.imgmsg_to_cv2('bgr8')"]
    ODOM["/odom"] --> SPD["current_speed_kmh = |v_x| × 3,6"]
    CMD["/cmd_vel"] --> STR["current_steer = angular.z"]
    CB --> HUD["Desenho do HUD"]
    SPD --> HUD
    STR --> HUD
    HUD --> WIN["cv2.imshow('🏎️ Câmera Onboard Dianteira - Fórmula Prototype')<br>cv2.waitKey(1)"]
```

### Elementos do HUD

| Elemento | Posição | Implementação |
|---|---|---|
| Barras translúcidas | topo (0–50 px) e rodapé (h−50–h) | `cv2.rectangle` em cópia + `cv2.addWeighted(0.65/0.35)` |
| Título | (20, 32) | `"FÓRMULA PROTOTYPE // ONBOARD VISION"`, `FONT_HERSHEY_DUPLEX` |
| Piloto | canto superior direito | `"PILOTO: AUTÔNOMO"` em verde |
| Velocidade | rodapé esquerdo | `f"VELOCIDADE: {kmh:4.1f} km/h"` em ciano |
| Barra de volante | centro do rodapé | linha de ±100 px; comprimento `clip(steer × 80, −100, 100)`; laranja à direita, verde à esquerda |
| Resolução | rodapé direito | `"640x360"` |
| Mira | centro da imagem | `cv2.drawMarker(MARKER_CROSS, 18 px)` |

Observações:

* Fontes Hershey do OpenCV **não renderizam acentos** — "FÓRMULA" e "AUTÔNOMO" aparecem com glifos `?`. Cosmético.
* A barra de volante assume `angular.z` como ângulo de volante em rad (±0,44 → ±35 px). Coerente com a semântica adotada pelo piloto.
* Não é lançado por nenhum launch file; roda com `ros2 run formula_autonomy camera_viewer` (módulo `formula_autonomy/nodes/camera_viewer.py`).
* Dependências `cv_bridge` e `python3-opencv` declaradas como `exec_depend` em `formula_autonomy/package.xml` (v2); instalar via apt se ausentes.

---

## 4. Dicas de Uso do RViz2 neste Projeto

* Para depurar percepção, desligue `RobotModel` e `LiDAR 3D Points` e deixe só `Cones Detectados` + `Triangulação` + `Lookahead Target`.
* Para analisar a racing line, mude o Fixed Frame para `odom`, desligue tudo exceto `Racing Centerline`, `Traçado Ótimo` e `Car Trail` e observe o rastro convergir para a linha ótima nas voltas 2+.
* `TF` com "Show Names" ligado revela o problema de dois pais em `lidar_link` (o frame "pisca" entre posições idênticas).
* Salve alterações com `Ctrl+S` no RViz — como o build usa `--symlink-install`, o `formula_description/rviz/formula.rviz` do repositório é atualizado diretamente.
* Os markers são construídos por funções puras em `formula_autonomy/viz/markers.py` (`proximity_markers`, `triangulation_markers`, `target_marker`, ...) e apenas publicados pelo nó.

---

## Ver também

* [🌐 Launch do Gazebo, Ponte ros_gz_bridge e Arvore TF (gazebo.launch.py)](%F0%9F%8C%90%20Launch%20do%20Gazebo%2C%20Ponte%20ros_gz_bridge%20e%20Arvore%20TF%20%28gazebo.launch.py%29.md)
* [🧠 Piloto Autonomo FSD - Control Loop, Modos de Volta e Pure Pursuit (autonomous_pilot.py)](../04%20-%20Controle%20%26%20Dinamica%20Veicular/%F0%9F%A7%A0%20Piloto%20Autonomo%20FSD%20-%20Control%20Loop%2C%20Modos%20de%20Volta%20e%20Pure%20Pursuit%20%28autonomous_pilot.py%29.md) — onde os markers são publicados
* [🛡️ Seguranca Multicamadas e Anti-Stuck FSD (Anel de Proximidade, Memoria Espacial e K-Turn)](../04%20-%20Controle%20%26%20Dinamica%20Veicular/%F0%9F%9B%A1%EF%B8%8F%20Seguranca%20Multicamadas%20e%20Anti-Stuck%20FSD%20%28Anel%20de%20Proximidade%2C%20Memoria%20Espacial%20e%20K-Turn%29.md) — semântica dos setores do anel
