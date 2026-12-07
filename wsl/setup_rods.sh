#!/usr/bin/env bash
# Installs the two rod simulators used by rodsim/ (rodsim/README.md):
#   PyElastica  (Cosserat rods)           pip install pyelastica
#   Py-DiSMech  (discrete elastic rods)   github.com/StructuresComp/dismech-python
# into their own Python environment, ~/sofa/rodvenv (separate from SOFA's).
set -e
mkdir -p "$HOME/sofa"; cd "$HOME/sofa"
export PATH="$HOME/.local/bin:$PATH"
command -v uv >/dev/null || curl -LsSf https://astral.sh/uv/install.sh | sh
command -v git >/dev/null || { echo "git is needed: sudo apt install -y git"; exit 1; }
unset PYTHONHOME PYTHONPATH
# Py-DiSMech needs Python 3.13 or newer
if [ -d rodvenv ] && ! rodvenv/bin/python -c "import sys; sys.exit(sys.version_info < (3, 13))" 2>/dev/null; then rm -rf rodvenv; fi
[ -d rodvenv ] || uv venv --python 3.13 rodvenv
uv pip install --python rodvenv/bin/python pyelastica numba numpy scipy matplotlib pillow ipython plotly ipywidgets pyvista imageio
[ -d dismech-python ] || git clone --depth 1 https://github.com/StructuresComp/dismech-python.git
uv pip install --python rodvenv/bin/python -e dismech-python
cd /tmp && "$HOME/sofa/rodvenv/bin/python" -c "import elastica, dismech; print('PyElastica and Py-DiSMech are ready')"
