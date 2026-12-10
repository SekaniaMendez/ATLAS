# Resolve the active Python, including Miniconda base, for capture commands.
if [ -n "${CONDA_PREFIX:-}" ] && [ -x "$CONDA_PREFIX/bin/python" ]; then
    ATLAS_CAPTURE_PYTHON="$CONDA_PREFIX/bin/python"
elif ! ATLAS_CAPTURE_PYTHON=$(command -v python3 || command -v python); then
    printf '%s\n' 'Se necesita Python 3. Si usas Miniconda, activa base con conda activate base.' >&2
    exit 1
fi
