"""Single-instance visualization launcher using the current Python environment."""
from pathlib import Path
import subprocess
import sys
from .config import ROOT,LOGS


def ensure_visualization():
    logs=LOGS/'detection';logs.mkdir(parents=True,exist_ok=True)
    interpreter=Path(sys.executable).with_name('pythonw.exe')
    if not interpreter.exists():interpreter=Path(sys.executable)
    with (logs/'window_error.txt').open('a',encoding='utf-8') as errors:
        subprocess.Popen([str(interpreter),str(ROOT/'fixed_ibvs.py'),'view'],cwd=str(ROOT),
                         stdout=subprocess.DEVNULL,stderr=errors,close_fds=True)
