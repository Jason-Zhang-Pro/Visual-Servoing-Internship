"""Project paths and user-editable settings."""
import json
from pathlib import Path
import tempfile

ROOT=Path(__file__).resolve().parent.parent
LOGS=ROOT/'logs'
STAGING=Path(tempfile.gettempdir())/'cr7_ibvs_runtime'
SETTINGS=json.loads((ROOT/'config/default.json').read_text(encoding='utf-8'))
