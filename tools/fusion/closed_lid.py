"""Amphetamine closed-display protection scoped to one fusion run on macOS."""
from contextlib import contextmanager
from dataclasses import dataclass
import fcntl
import math
from pathlib import Path
import re
import subprocess
import sys
import time


def _output(command):
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=75, check=True)
    except (OSError, subprocess.SubprocessError) as error:
        detail = (getattr(error, "stderr", "") or str(error)).strip()
        raise RuntimeError(f"No se pudo controlar Amphetamine: {detail}") from error
    return result.stdout.strip()


def check_amphetamine():
    # Look up the registered app without sending it an Apple event or opening it.
    query = ('ObjC.import("AppKit"); '
             'ObjC.unwrap($.NSWorkspace.sharedWorkspace.URLForApplicationWithBundleIdentifier('
             '"com.if.Amphetamine").path) || ""')
    if not _output(["/usr/bin/osascript", "-l", "JavaScript", "-e", query]):
        raise RuntimeError("Instala Amphetamine para usar --tapa-cerrada, o elige --tapa-abierta.")


def _tell(body):
    return _output(["/usr/bin/osascript", "-e",
                    'tell application id "com.if.Amphetamine"\n' + body + '\nend tell'])


@dataclass(frozen=True)
class Session:
    # -3 inactive, -2 app/date, -1 trigger, 0 indefinite, positive timed.
    remaining: int
    trigger: bool
    closed: bool
    display: bool
    saver: bool


def _state():
    value = _tell("return {session time remaining, session is Trigger, closed display mode enabled, "
                  "display sleep allowed, screen saver allowed}")
    fields = [item.strip() for item in value.split(",")]
    if len(fields) != 5 or any(item not in ("true", "false") for item in fields[1:]):
        raise RuntimeError(f"Estado de Amphetamine desconocido: {value}")
    return Session(int(fields[0]), *(item == "true" for item in fields[1:]))


def _assertion():
    # The scripting dictionary exposes no session ID. A manual restart gets
    # a new system assertion even when both sessions have identical options.
    listing = _output(["/usr/bin/pmset", "-g", "assertions"])
    matches = re.findall(r"pid\s+(\d+)\(Amphetamine\):\s*\[(0x[0-9a-fA-F]+)\]"
                         r"[^\n]*?\bPreventUserIdleSystemSleep\b", listing)
    return matches[0] if len(matches) == 1 else None


def _verify_lid():
    for attempt in range(5):
        properties = _output(["/usr/sbin/ioreg", "-r", "-n", "IOPMrootDomain", "-d", "1"])
        if re.search(r'"AppleClamshellCausesSleep"\s*=\s*No\b|"SleepDisabled"\s*=\s*Yes\b', properties):
            return
        if attempt < 4:
            time.sleep(.25)
    raise RuntimeError("macOS no confirmó la protección de la tapa. Revisa el modo de tapa cerrada "
                       "en Amphetamine o usa --tapa-abierta.")


def _start(minutes, display):
    interval = "minutes" if minutes else "0"
    _tell(f"start new session with options {{duration:{minutes}, interval:{interval}, "
          f"displaySleepAllowed:{str(display).lower()}}}")


def _set_option(command):
    # Without an active session these commands change the GLOBAL preferences.
    _tell('if not (session is active) then error "Sesión de Amphetamine terminada"\n' + command)


def _restore(before, deadline):
    if before.remaining == -3 or (deadline is not None and time.time() >= deadline):
        _tell("end session")
        return
    # The supported API accepts whole minutes. Round up by at most 59 seconds.
    minutes = max(1, math.ceil((deadline - time.time()) / 60)) if deadline is not None else 0
    _start(minutes, before.display)
    actual = _state()
    if actual.closed != before.closed:
        _set_option("enable closed display mode" if before.closed else "disable closed display mode")
    if actual.saver != before.saver:
        _set_option("allow screen saver" if before.saver else "prevent screen saver")


def _finish(before, deadline, previous_id, owned_id, expected, entered, announce):
    current = _state()
    if current.remaining != 0 or current.trigger:
        return
    assertion = _assertion()
    # A failed start may have switched sessions before returning its ID.
    replaced = assertion != previous_id or before.remaining == -3
    ours = (owned_id is not None and assertion == owned_id) or (not entered and replaced)
    if ours and (not entered or current == expected):
        _restore(before, deadline)
        announce("Finalizó la protección de ATLAS. Amphetamine recuperó tu configuración anterior.")
    else:
        announce("La sesión de Amphetamine cambió durante el recorrido. Revisa la sesión que quedó activa.")


@contextmanager
def closed_lid(announce):
    check_amphetamine()
    lock_dir = Path.home() / "Library/Caches/com.atlas.fusion"
    lock_dir.mkdir(parents=True, exist_ok=True)
    with (lock_dir / "amphetamine.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError("Otra captura ATLAS ya gestiona la tapa en esta Mac.") from error
        with _protect(announce):
            yield


@contextmanager
def _protect(announce):
    before = _state()
    if before.trigger or (before.remaining < 0 and before.remaining != -3):
        raise RuntimeError("Amphetamine tiene una sesión por regla, aplicación o fecha. "
                           "Finalízala o usa --tapa-abierta para conservarla.")
    if before.remaining == 0 and before.closed:
        _verify_lid()
        announce("Tapa cerrada · usando tu sesión indefinida de Amphetamine.")
        yield
        return
    deadline = time.time() + before.remaining if before.remaining > 0 else None
    previous_id = _assertion()  # establish access to powerd before starting
    if before.remaining != -3 and previous_id is None:
        raise RuntimeError("No se pudo identificar la sesión previa de Amphetamine.")
    owned_id = None
    expected = None
    entered = False
    try:
        _start(0, before.display)
        expected = _state()
        if expected.remaining != 0 or expected.trigger:
            raise RuntimeError("Amphetamine no confirmó la sesión indefinida.")
        owned_id = _assertion()
        if owned_id is None:
            raise RuntimeError("Amphetamine no publicó la aserción de energía de esta sesión.")
        if not expected.closed:
            _set_option("enable closed display mode")
            expected = _state()
        if expected.remaining != 0 or expected.trigger or not expected.closed:
            raise RuntimeError("Amphetamine no activó la protección al cerrar la tapa.")
        _verify_lid()
        # Changing session options can recreate the app's power assertion.
        owned_id = _assertion() or owned_id
        announce("Tapa cerrada · Amphetamine activo durante la captura y la copia final.")
        entered = True
        yield
    finally:
        pending = sys.exc_info()[1]
        try:
            _finish(before, deadline, previous_id, owned_id, expected, entered, announce)
        except (RuntimeError, ValueError, OSError) as error:
            detail = f"No se pudo confirmar el cierre de Amphetamine. Revisa su sesión: {error}"
            if pending is None:
                raise RuntimeError(detail) from error
            announce(detail)
