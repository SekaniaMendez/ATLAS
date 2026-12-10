# Sourced by the capture launchers after conda activate atlas-capture.
if [[ -z "${CONDA_PREFIX:-}" || ! -x "$CONDA_PREFIX/bin/python" ]]; then
    printf '%s\n' 'Activa el entorno con conda activate atlas-capture.' \
        'Para crearlo desde ATLAS, ejecuta conda create -n atlas-capture --override-channels -c conda-forge --file environment.yml' >&2
    exit 1
fi
ATLAS_CAPTURE_PYTHON="$CONDA_PREFIX/bin/python"
