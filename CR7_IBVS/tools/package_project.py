"""打包当前源码与模型，不包含日志、缓存和历史归档。"""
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
            raise RuntimeError('项目包校验失败')
    temporary.replace(output)
    print(f'{output}\n文件数：{len(files)}，大小：{output.stat().st_size / 1024**2:.1f} 兆字节')


if __name__ == '__main__':
    main()
