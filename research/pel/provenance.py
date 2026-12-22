"""Record execution context without environment variables or machine identity."""
from datetime import datetime, timezone
from importlib.metadata import PackageNotFoundError, version
import hashlib
import os
import platform
import subprocess
from pathlib import Path


def file_digest(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def execution_metadata(root, inputs=()):
    """Identify software, source revision and input bytes; no claimed graph date.

    UTC timestamp is read from the execution host, explicitly labelled as such.
    A replay timestamp is not a measurement/acquisition timestamp.
    """
    def git(*args):
        result = subprocess.run(['git', '-C', str(root), *args], capture_output=True, text=True)
        return result.stdout.strip() if result.returncode == 0 else None
    packages = {}
    for name in ('nltk', 'requests', 'numpy', 'scipy', 'matplotlib', 'pytest'):
        try:
            packages[name] = version(name)
        except PackageNotFoundError:
            packages[name] = None
    return {'host_timestamp_utc': datetime.now(timezone.utc).isoformat(),
            'git_revision': git('rev-parse', 'HEAD'),
            'git_dirty': bool(git('status', '--porcelain')),
            'python': platform.python_version(), 'system': platform.system(),
            'machine': platform.machine(), 'cpu_count': os.cpu_count(),
            'packages': packages,
            'inputs_sha256': {str(Path(p).relative_to(root)): file_digest(p) for p in inputs}}
