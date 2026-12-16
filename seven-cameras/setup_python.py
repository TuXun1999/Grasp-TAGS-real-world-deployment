#!/usr/bin/env python3
"""Prepare only this camera node's .venv; uv is an optional accelerator.

The bootstrap interpreter may be the host's system Python. The camera runtime
uses a separate compatible interpreter, including a remote Conda Python on CS0.
CS1 defaults to its system Python to preserve the installed GI extension ABI.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import urllib.request

ROOT = Path(__file__).resolve().parent
GET_PIP_URL = (
    "https://raw.githubusercontent.com/pypa/get-pip/"
    "8c427468071b5d15717839ffd76c53a96df8b703/public/get-pip.py"
)
GET_PIP_SHA256 = "356e0d0de21cdc348c3394084d90939b85e4246c4d14c76aee6ca4f46646ea98"


def supported_python(executable):
    try:
        result = subprocess.run(
            [str(executable), "-c", "import json,sys; print(json.dumps(list(sys.version_info[:2])))"],
            capture_output=True, text=True, timeout=10, check=True)
        return (3, 10) <= tuple(json.loads(result.stdout)) < (3, 14)
    except (OSError, subprocess.SubprocessError, ValueError, TypeError):
        return False


def find_python(role, environ=None):
    env = os.environ if environ is None else environ
    explicit = env.get("CAMERA_SETUP_PYTHON")
    home = Path(env.get("HOME", str(Path.home())))
    if explicit:
        # Preserve the old uv-style shorthand for an installed interpreter.
        candidate = "python" + explicit if explicit[0].isdigit() else explicit
        candidates = [candidate]
    elif role == "cs1":
        candidates = ["/usr/bin/python3"]
    else:
        candidates = ["python3.12", str(home / "miniforge3/bin/python"),
                      str(home / "miniconda3/bin/python"), str(home / "anaconda3/bin/python"),
                      "python3.13", "python3.11", "python3.10", "python3"]
    for candidate in candidates:
        executable = shutil.which(candidate, path=env.get("PATH"))
        if executable and supported_python(executable):
            return executable
    raise RuntimeError(
        "No compatible camera Python found (requires 3.10-3.13). "
        "Set CAMERA_SETUP_PYTHON to a compatible Python ON THIS CAMERA SERVER, "
        "e.g. $HOME/miniforge3/bin/python on CS0. CS1 normally uses /usr/bin/python3 for GI.")


def has_module(python, name):
    result = subprocess.run(
        [str(python), "-c", "import importlib.util,sys; sys.exit(0 if importlib.util.find_spec(sys.argv[1]) else 1)", name],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
    return result.returncode == 0


def bootstrap_pip(python, root):
    """Use the official, pinned PyPA bootstrap only inside the checked .venv."""
    destination = Path(root) / "runtime/bootstrap/get-pip.py"
    if destination.is_file():
        payload = destination.read_bytes()
    else:
        print("ensurepip is absent; downloading the pinned PyPA pip bootstrap for this .venv.", flush=True)
        with urllib.request.urlopen(GET_PIP_URL, timeout=30) as response:
            payload = response.read(3 * 1024 * 1024 + 1)
    if hashlib.sha256(payload).hexdigest() != GET_PIP_SHA256:
        raise RuntimeError("PyPA pip bootstrap SHA256 mismatch; nothing was executed.")
    if not destination.is_file():
        destination.parent.mkdir(parents=True, exist_ok=True)
        temporary = destination.with_suffix(".tmp")
        temporary.write_bytes(payload)
        temporary.replace(destination)
    subprocess.run([str(python), str(destination), "--isolated", "--disable-pip-version-check", "--no-input",
                    "--cache-dir", str(Path(root) / "runtime/pip-cache")], check=True)


def setup(role, root=ROOT, environ=None):
    if role not in ("cs0", "cs1"):
        raise ValueError("Camera host must be cs0 or cs1.")
    env = dict(os.environ if environ is None else environ)
    root = Path(root).resolve()
    environment = root / ".venv"
    python = environment / "bin/python"
    # A .venv symlink could point at someone else's shared environment.
    if environment.is_symlink():
        raise RuntimeError("This setup requires its own .venv directory, not a symlink to another environment.")
    explicit_uv = env.get("UV_BIN")
    uv = shutil.which(explicit_uv or "uv", path=env.get("PATH"))
    if explicit_uv and not uv:
        raise RuntimeError("UV_BIN is set but is not executable; correct it or unset it to use venv/pip.")
    if not uv:
        home_uv = Path(env.get("HOME", str(Path.home()))) / ".local/bin/uv"
        uv = str(home_uv) if home_uv.is_file() and os.access(home_uv, os.X_OK) else None
    if not python.is_file():
        if environment.exists():
            raise RuntimeError("An incomplete .venv already exists; inspect it before retrying setup.")
        if uv:
            selected = env.get("CAMERA_SETUP_PYTHON") or ("3.12" if role == "cs0" else "/usr/bin/python3")
            subprocess.run([uv, "venv", "--python", selected, str(environment)], check=True, cwd=root)
        else:
            selected = find_python(role, env)
            print("Creating camera .venv with " + selected + " (uv is not needed).", flush=True)
            subprocess.run([selected, "-m", "venv", "--without-pip", str(environment)], check=True, cwd=root)
    if not supported_python(python):
        raise RuntimeError("Camera .venv must use Python 3.10-3.13; its current interpreter is unsupported.")
    # Verify the destination before any installer is allowed to modify packages.
    subprocess.run([str(python), "-c",
                    "import pathlib,sys; expected=pathlib.Path(sys.argv[1]).resolve(); "
                    "assert pathlib.Path(sys.prefix).resolve()==expected and sys.prefix!=sys.base_prefix, "
                    "'Refusing package installation outside the project .venv'", str(environment)], check=True)
    requirements = root / ("requirements-cs1.txt" if role == "cs1" else "requirements.txt")
    wheelhouse = Path(env.get("CAMERA_WHEELHOUSE", str(root / "runtime/wheels"))).resolve()
    if env.get("CAMERA_WHEELHOUSE") and not wheelhouse.is_dir():
        raise RuntimeError("CAMERA_WHEELHOUSE must name an existing wheel directory on this server.")
    offline = (["--no-index", "--find-links", str(wheelhouse)]
               if env.get("CAMERA_WHEELHOUSE") or (wheelhouse.is_dir() and any(wheelhouse.glob("*.whl"))) else [])
    if uv:
        subprocess.run([uv, "pip", "install", "--python", str(python), *offline,
                        "-r", str(requirements)], check=True, cwd=root)
    else:
        if not has_module(python, "pip"):
            if has_module(python, "ensurepip"):
                subprocess.run([str(python), "-m", "ensurepip", "--upgrade"], check=True)
            else:
                bootstrap_pip(python, root)
        subprocess.run([str(python), "-m", "pip", "--isolated", "install", "--disable-pip-version-check",
                        "--no-input", "--cache-dir", str(root / "runtime/pip-cache"),
                        *offline, "-r", str(requirements)], check=True, cwd=root)
    print("Camera Python environment ready: " + str(python), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=("cs0", "cs1"))
    args = parser.parse_args()
    try:
        setup(args.role)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        raise SystemExit("Camera Python setup failed: " + str(exc)) from exc


if __name__ == "__main__":
    main()
