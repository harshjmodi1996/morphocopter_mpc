"""Where this repository's source folder is, so nodes can read and write files there.

Several nodes load files straight from the source folder (common.py settings, CSV tables,
conversion_functions.py) so that editing them needs no colcon rebuild. The location is found in this order:

1. The MORPHOCOPTER_MPC_ROOT environment variable, if set (path of the cloned repository).
2. The path recorded by folding_drone/setup.py at `colcon build` (see _source_root.py).
3. The real path of this file, which is in the source folder with `colcon build --symlink-install`
   or when the code is run from source.

REPO_ROOT : the cloned repository (folder with folding_drone/, morphocopter_planning/, ...)
LOG_DIR   : controller CSV logs, <workspace>/log/custom_logs/folding_drone/log_files, where <workspace> is the
            folder above src/ when the repository is cloned into <workspace>/src/, otherwise REPO_ROOT.
"""
import os


def _is_repo_root(path):
    return bool(path) and os.path.isfile(os.path.join(path, 'folding_drone', 'folding_drone', 'conversion_functions.py'))


def _find_repo_root():
    candidates = []
    env_root = os.environ.get('MORPHOCOPTER_MPC_ROOT')
    if env_root:
        candidates.append(('MORPHOCOPTER_MPC_ROOT', os.path.abspath(os.path.expanduser(env_root))))
    try:
        from folding_drone._source_root import SOURCE_ROOT   # written by setup.py at build time
        candidates.append(('colcon build', SOURCE_ROOT))
    except ImportError:
        pass
    candidates.append(('this file', os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))))

    for _, path in candidates:
        if _is_repo_root(path):
            return path
    tried = '\n  '.join(f'{source}: {path}' for source, path in candidates)
    raise RuntimeError('Cannot find the morphocopter_mpc source folder. Tried:\n  ' + tried +
                       '\nRebuild with colcon, or set MORPHOCOPTER_MPC_ROOT to the cloned repository.')


REPO_ROOT = _find_repo_root()

_repo_parent = os.path.dirname(REPO_ROOT)
WORKSPACE_DIR = os.path.dirname(_repo_parent) if os.path.basename(_repo_parent) == 'src' else REPO_ROOT
LOG_DIR = os.path.join(WORKSPACE_DIR, 'log', 'custom_logs', 'folding_drone', 'log_files')
os.makedirs(LOG_DIR, exist_ok=True)
