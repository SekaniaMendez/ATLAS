# Launchers set ATLAS_ROOT. Keep capture independent of the reconstruction environment.
if [ -n "${ATLAS_CAPTURE_PYTHON:-}" ]; then
    if [ ! -x "$ATLAS_CAPTURE_PYTHON" ]; then
        printf 'Intérprete ATLAS no disponible: %s\n' "$ATLAS_CAPTURE_PYTHON" >&2
        exit 1
    fi
elif [ -x "$ATLAS_ROOT/build/atlas-capture/bin/python" ]; then
    ATLAS_CAPTURE_PYTHON="$ATLAS_ROOT/build/atlas-capture/bin/python"
elif [ -n "${VIRTUAL_ENV:-}" ] && [ -x "$VIRTUAL_ENV/bin/python" ]; then
    ATLAS_CAPTURE_PYTHON="$VIRTUAL_ENV/bin/python"
elif [ -n "${CONDA_PREFIX:-}" ] && [ -x "$CONDA_PREFIX/bin/python" ]; then
    ATLAS_CAPTURE_PYTHON="$CONDA_PREFIX/bin/python"
elif ! ATLAS_CAPTURE_PYTHON=$(command -v python3 || command -v python); then
    printf '%s\n' 'Prepara el entorno de captura de ATLAS según README.md.' >&2
    exit 1
fi
