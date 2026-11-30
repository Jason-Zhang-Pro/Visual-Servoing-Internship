"""Select the project environment when an entry point is run with system Python."""
from pathlib import Path
import subprocess
import sys


def use_project_python():
    root=Path(__file__).resolve().parents[1]
    environment=root/'.venv'
    interpreter=environment/'Scripts/python.exe'
    if Path(sys.prefix).resolve()==environment.resolve():
        return
    if not interpreter.is_file():
        raise RuntimeError('Project Python environment is missing. Run setup.cmd first.')
    # Keep the same terminal, arguments and working directory; propagate exit status.
    result=subprocess.call([str(interpreter),str(Path(sys.argv[0]).resolve()),*sys.argv[1:]])
    raise SystemExit(result)
