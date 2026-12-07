---
tipo: nota-tecnica
area: faculdade
projeto: "Formula Student Driverless — Simulação ROS 2 & Piloto Autônomo"
modulo: "03 - Percepção & Planejamento"
topico: "Triangulação de Delaunay entre cones opostos, extração da linha central e visualização"
data_atualizacao: 2026-09-16
autor: "Lucas Fernandes Christen"
tags:
  - delaunay
  - scipy
  - planejamento
  - centerline
  - driverless
  - geometria-computacional
---

# 🔺 Triangulação de Delaunay da Pista e Centerline Topológica (`track_triangulator.py`)

> Classe pura `TrackTriangulator` (`formula_autonomy/planning/track_triangulator.py`, 134 linhas, sem ROS; testes em `test/test_track_triangulator.py`) que recebe cones esquerdos e direitos no frame do carro e devolve a linha central da pista como pontos médios das arestas que cruzam o corredor. É a técnica canônica de planejamento local em FSD (usada por AMZ, KA-RaceIng, etc.). Hub: [🏎️ Formula Student Driverless (FSD) - Simulacao ROS 2 e Piloto Autonomo - Visao Geral](../%F0%9F%8F%8E%EF%B8%8F%20Formula%20Student%20Driverless%20%28FSD%29%20-%20Simulacao%20ROS%202%20e%20Piloto%20Autonomo%20-%20Visao%20Geral.md).

---

## 1. Ideia Central

Dado o conjunto $P = L \cup R$ de cones (esquerdos e direitos), a triangulação de Delaunay $DT(P)$ conecta pontos vizinhos sem arestas cruzadas e maximiza o menor ângulo dos triângulos. Em um corredor de cones, isso produz três tipos de aresta:

| Tipo | Rótulos | Interpretação | Uso |
|---|---|---|---|
| **Transversal** | azul ↔ amarelo | atravessa a pista | ponto médio ⇒ **centerline**; comprimento ⇒ **largura local** |
| Borda esquerda | azul ↔ azul | limite esquerdo | visualização |
| Borda direita | amarelo ↔ amarelo | limite direito | visualização |

Arestas transversais com comprimento fora de $[w_{min}, w_{max}]$ são "atalhos" espúrios (ex.: ligando cone da entrada ao da saída de uma chicane) e são descartadas.

```mermaid
flowchart LR
    IN["left_cones (x,y)…<br>right_cones (x,y)…"] --> STK["np.vstack + labels (0=L, 1=R)"]
    STK --> DT["scipy.spatial.Delaunay(pts)"]
    DT --> ED["Arestas únicas dos simplices<br>(u<v em set)"]
    ED --> CLS{"labels iguais?"}
    CLS -->|"≠ e 1,9 ≤ d ≤ 5,5"| CROSS["cross_edges + midpoint (mx,my,w)"]
    CLS -->|"0-0 e d ≤ 6,5"| LE["left_edges"]
    CLS -->|"1-1 e d ≤ 6,5"| RE["right_edges"]
    CROSS --> SORT["sort por x (avanço longitudinal)"]
    SORT --> DEDUP["remove vizinhos < 0,35 m"]
    DEDUP --> SM["smooth_path: reamostragem por arco<br>max(25, 3n) pontos"]
    SM --> OUT["centerline_pts, widths, cross, left, right"]
```

---

## 2. Interface

```python
TrackTriangulator(min_track_width=2.0, max_track_width=5.5, max_boundary_edge=6.5)
# O piloto instancia com min_track_width=1.9

centerline_pts, widths, cross_edges, left_edges, right_edges = tri.triangulate(left_cones, right_cones)
```

| Saída | Tipo | Conteúdo |
|---|---|---|
| `centerline_pts` | `list[(x, y)]` | pontos médios suavizados, frame do carro, ordenados por $x$ |
| `widths` | `list[float]` | largura local (comprimento da aresta) por ponto médio **antes** da suavização |
| `cross_edges` | `list[(p1, p2, dist)]` | arestas transversais válidas |
| `left_edges` / `right_edges` | `list[(p1, p2)]` | bordas |

Condições de retorno vazio: falta de cones em um dos lados, menos de 3 pontos no total, ou `Delaunay` lançar exceção (pontos colineares — `QhullError`).

---

## 3. Parâmetros e Justificativas

| Parâmetro | Valor (piloto) | Motivo |
|---|---|---|
| `min_track_width` | 1,9 m | pista tem 3,6 m; 1,9 rejeita arestas azul↔amarelo "diagonais curtas" impossíveis e tolera pista mais estreita em chicanes |
| `max_track_width` | 5,5 m | 3,6 m nominal + diagonal entre pares deslocados 2,5 m: $\sqrt{3{,}6^2 + 2{,}5^2} \approx 4{,}4$; 5,5 dá margem sem aceitar arestas de curva a curva |
| `max_boundary_edge` | 6,5 m | espaçamento entre cones do mesmo lado é 2,5 m (retas) a 5 m (externo das curvas) |
| Dedup | 0,35 m | remove pontos médios quase coincidentes gerados por dois triângulos que compartilham a mesma diagonal |
| Reamostragem | `max(25, 3·n)` pontos por interpolação linear no comprimento de arco | densidade uniforme para o Pure Pursuit escolher o ponto a distância exata do lookahead |

---

## 4. Filtragem de Entrada feita pelo Piloto

`update_delaunay_triangulation()` só passa cones com $-0{,}5 < x < 10$ m. A cada ciclo de controle (30 Hz) a triangulação é refeita do zero — com ≤ 20 cones isso custa dezenas de microssegundos (Qhull em 2D é $O(n \log n)$).

A ordenação dos pontos médios **por $x$** assume que a pista avança predominantemente para a frente do carro. Em curvas de 180°, pontos da "volta" podem se intercalar; como o horizonte é curto (10 m) e a curva tem raio 12 m, o efeito é pequeno.

---

## 5. Exemplo Numérico (reta com par deslocado)

Cones esquerdos: $(2, 1{,}8), (4{,}5, 1{,}8)$; direitos: $(3, -1{,}8), (5{,}5, -1{,}8)$.

Delaunay dos 4 pontos gera 2 triângulos e 5 arestas:

| Aresta | Comprimento | Tipo | Aceita? |
|---|---|---|---|
| L(2)–L(4,5) | 2,5 | borda esq. | ✅ |
| R(3)–R(5,5) | 2,5 | borda dir. | ✅ |
| L(2)–R(3) | 3,74 | transversal | ✅ → mid (2,5; 0) |
| L(4,5)–R(3) | 3,90 | transversal | ✅ → mid (3,75; 0) |
| L(4,5)–R(5,5) | 3,74 | transversal | ✅ → mid (5; 0) |

Centerline: $(2{,}5;0), (3{,}75;0), (5;0)$ → reamostrada em 25 pontos entre $x=2{,}5$ e $x=5$. Largura estimada ≈ 3,7–3,9 m (superestimada em pares deslocados; a largura real 3,6 seria dada só por pares alinhados).

---

## 6. Como o Piloto Consome a Saída

Em `calculate_cone_target(triangulated_pts)` ([🧠 Piloto Autonomo FSD - Control Loop, Modos de Volta e Pure Pursuit (autonomous_pilot.py)](../04%20-%20Controle%20%26%20Dinamica%20Veicular/%F0%9F%A7%A0%20Piloto%20Autonomo%20FSD%20-%20Control%20Loop%2C%20Modos%20de%20Volta%20e%20Pure%20Pursuit%20%28autonomous_pilot.py%29.md)):

1. Filtra pontos com $x > 0{,}4$.
2. Se houver ≥ 2, escolhe o ponto cuja distância euclidiana está **mais próxima do lookahead** $l_d \in [2{,}1; 2{,}8]$ m.
3. Aplica desvio de perigos frontais e retorna $(t_x, t_y)$ para o Pure Pursuit.
4. Se a triangulação falhar (ex.: só um lado visível em saída de curva), cai no fallback heurístico por pares de cones ou pela centerline gravada.

Também alimenta `estimate_upcoming_curvature(tri_pts)` para antecipar frenagem no modo de reconhecimento.

---

## 7. Comparação com a Literatura FSD

| Aspecto | Este projeto | Abordagem típica (AMZ "fluela", KIT) |
|---|---|---|
| Entrada | cones rotulados por lado geométrico | cones com cor (câmera) ou probabilidade |
| Seleção de caminho | pontos médios + Pure Pursuit no mais próximo do lookahead | busca em árvore de caminhos sobre os midpoints com custo de largura/ângulo/cor |
| Suavização | interpolação linear por arco | B-spline / spline cúbica |
| Horizonte | 10 m | 10–20 m |
| Rejeição de outliers | filtro de comprimento | filtro de comprimento + consistência de cor + verossimilhança |

O código está a um passo (busca em grafo sobre midpoints com custo) do estado da arte para chicanes complexas.

---

## Ver também

* [👀 Pipeline de Percepcao LiDAR 3D e Clusterizacao de Cones (lidar_callback)](%F0%9F%91%80%20Pipeline%20de%20Percepcao%20LiDAR%203D%20e%20Clusterizacao%20de%20Cones%20%28lidar_callback%29.md) — origem das listas de cones
* [📈 Otimizador de Racing Line por Curvatura Minima e Perfil G-G (racing_line_optimizer.py)](%F0%9F%93%88%20Otimizador%20de%20Racing%20Line%20por%20Curvatura%20Minima%20e%20Perfil%20G-G%20%28racing_line_optimizer.py%29.md) — planejamento global que substitui esta centerline nas voltas 2+
* [📚 Glossario FSD e Fundamentos Matematicos do Piloto Autonomo > Triangulação de Delaunay](../05%20-%20Analise%20%26%20Referencia/%F0%9F%93%9A%20Glossario%20FSD%20e%20Fundamentos%20Matematicos%20do%20Piloto%20Autonomo.md#triangulação-de-delaunay)
* Visão da categoria: 🤖 Sistemas Autonomos e Formula Driverless
