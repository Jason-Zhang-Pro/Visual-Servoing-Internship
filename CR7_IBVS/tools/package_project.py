"""Package active sources/models; omit logs, caches and historical archives."""
from pathlib import Path
import hashlib
import json
import zipfile


def main():
    root = Path(__file__).resolve().parents[1]
    destination = root.parent / 'deliveries'
    destination.mkdir(exist_ok=True)
    output = destination / 'CR7_IBVS_Gazebo.zip'
    excluded = {'logs', '__pycache__', '.git', '.venv', '.venv-gazebo', 'archive'}
    files = [p for p in sorted(root.rglob('*')) if p.is_file()
             and not any(part in excluded for part in p.relative_to(root).parts)
             and p.suffix not in ('.pyc', '.zip')]
    manifest = {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    temporary = output.with_suffix('.zip.tmp')
    with zipfile.ZipFile(temporary, 'w', zipfile.ZIP_DEFLATED) as archive:
        for p in files:
            archive.write(p, Path(root.name) / p.relative_to(root))
        archive.writestr(f'{root.name}/manifest.json', json.dumps(manifest, indent=2))
    with zipfile.ZipFile(temporary) as archive:
        if archive.testzip() is not None:
            raise RuntimeError('Package checksum validation failed')
    temporary.replace(output)
    print(f'{output}\n{len(files)} files, {output.stat().st_size / 1024**2:.1f} MiB')


if __name__ == '__main__':
    main()
