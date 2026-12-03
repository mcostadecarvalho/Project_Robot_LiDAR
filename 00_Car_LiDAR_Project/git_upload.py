"""Sube esta carpeta a un repositorio Git remoto.

Uso:
    python git_upload.py <URL_REMOTO> [-m "mensaje"] [-b main]
Ejemplo:
    python git_upload.py https://github.com/mcostadecarvalho/MicrosControl.git/00_Car_LiDAR_Project.git
"""
import argparse
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
GITIGNORE = "Debug/\nRelease/\n*.o\n*.d\n*.elf\n*.map\n*.su\n*.cyclo\n.metadata/\n"


def git(*args, check=True):
    print("> git", " ".join(args))
    return subprocess.run(["git", *args], cwd=ROOT, check=check,
                          capture_output=False, text=True)


def git_out(*args):
    r = subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True)
    return r.stdout.strip()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("remote", help="URL del repositorio remoto")
    p.add_argument("-m", "--message", default="Subida del proyecto Car LiDAR")
    p.add_argument("-b", "--branch", default="main")
    a = p.parse_args()

    try:
        subprocess.run(["git", "--version"], check=True, capture_output=True)
    except (FileNotFoundError, subprocess.CalledProcessError):
        sys.exit("Git no está instalado o no está en el PATH.")

    if not (ROOT / ".git").exists():
        git("init")
    git("checkout", "-B", a.branch)

    gi = ROOT / ".gitignore"
    if not gi.exists():
        gi.write_text(GITIGNORE, encoding="utf-8")

    git("add", "-A")
    if git_out("status", "--porcelain"):
        git("commit", "-m", a.message)
    else:
        print("Nada nuevo para commitear.")

    if "origin" in git_out("remote").split():
        git("remote", "set-url", "origin", a.remote)
    else:
        git("remote", "add", "origin", a.remote)

    git("push", "-u", "origin", a.branch)
    print("Listo: carpeta subida.")


if __name__ == "__main__":
    main()
