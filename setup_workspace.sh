#!/usr/bin/env bash
# Bootstrap do workspace Formula Student Driverless (3 pacotes ROS 2):
#   formula_description  URDF/Xacro, meshes, RViz (apenas dados)
#   formula_gazebo       mundo, launch Gazebo Harmonic, ponte ros_gz, nos de suporte
#   formula_autonomy     piloto autonomo (percepcao, planejamento, controle)
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="${ROS2_WS:-$HOME/dev/ros2_ws}"
LINK_NAME="formula_student_driverless"

echo "🏎️  Configurando o workspace Formula Student Driverless..."

# 1. ROS 2 Jazzy
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
    echo "❌ ROS 2 Jazzy não encontrado em /opt/ros/jazzy/setup.bash"
    exit 1
fi
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash

# 2. Dependências Python (numpy, scipy)
echo "📦 Verificando dependências Python..."
if ! python3 -c "import numpy, scipy" 2>/dev/null; then
    python3 -m pip install -r "$REPO_DIR/requirements.txt" --break-system-packages \
        || { sudo apt-get update && sudo apt-get install -y python3-numpy python3-scipy; }
fi

# 3. Vincula o repositório (com os 3 pacotes) ao workspace
mkdir -p "$WS_DIR/src"
if [ -L "$WS_DIR/src/formula_description" ]; then
    echo "🧹 Removendo symlink antigo src/formula_description (layout v1)..."
    rm "$WS_DIR/src/formula_description"
fi
if [ ! -e "$WS_DIR/src/$LINK_NAME" ]; then
    echo "🔗 Vinculando $REPO_DIR -> $WS_DIR/src/$LINK_NAME"
    ln -s "$REPO_DIR" "$WS_DIR/src/$LINK_NAME"
fi

# 4. Dependências ROS 2 via rosdep (tolerante a offline)
echo "📦 Instalando dependências ROS 2 via rosdep..."
sudo rosdep init 2>/dev/null || true
rosdep update 2>/dev/null || true
rosdep install --from-paths "$REPO_DIR" --ignore-src -r -y || echo "⚠️  rosdep falhou; verifique dependências manualmente."

# 5. Build
echo "🔨 Compilando formula_description, formula_gazebo e formula_autonomy..."
cd "$WS_DIR"
rm -rf build/formula_description install/formula_description   # limpa artefatos do layout v1
colcon build --symlink-install --packages-select formula_description formula_gazebo formula_autonomy

cat <<MSG

==========================================================
✅ Formula Student Driverless configurado com sucesso!
==========================================================
Terminal 1 (simulação Gazebo Harmonic + RViz):
  source /opt/ros/jazzy/setup.bash && source $WS_DIR/install/setup.bash
  ros2 launch formula_gazebo gazebo.launch.py

Terminal 2 (piloto autônomo):
  source /opt/ros/jazzy/setup.bash && source $WS_DIR/install/setup.bash
  ros2 launch formula_autonomy pilot.launch.py

Testes unitários (sem ROS/Gazebo):
  cd $REPO_DIR/formula_autonomy && python3 -m pytest -q
==========================================================
MSG
