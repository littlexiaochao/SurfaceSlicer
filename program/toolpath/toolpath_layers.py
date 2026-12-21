"""Generate walls and infill independently, yielding results in slice order."""

from collections import deque
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
import logging
from multiprocessing import get_context
import os
import sys

if __package__:
    from .toolpath_geometry import build_layer_paths
else:
    from toolpath_geometry import build_layer_paths


def _worker_count(layers, workers):
    # A spawned worker needs an importable entry point. Interactive callers
    # can still use the same planner directly.
    main_file = getattr(sys.modules.get('__main__'), '__file__', '')
    if not main_file or main_file.startswith('<'):
        return 1
    if workers is None:
        if len(layers) < 8 or sum(layer['triangles'].size for layer in layers) < 4500:
            return 1
        workers = max(1, min(4, (os.cpu_count() or 1) - 1))
    return max(1, min(len(layers), workers))


def iter_layer_paths(layers, settings, skin_roles, workers=None):
    """Keep a small queue of in-flight layers while the caller assembles paths."""
    count = _worker_count(layers, workers)
    next_layer = 0
    if count > 1:
        pool = None
        try:
            # Forking a threaded HTTP server can inherit locked native libraries.
            pool = ProcessPoolExecutor(max_workers=count, mp_context=get_context('spawn'))
            pending = deque()
            submitted = 0
            while next_layer < len(layers):
                while submitted < min(len(layers), next_layer + count * 2):
                    pending.append(pool.submit(build_layer_paths, layers[submitted],
                                               settings, skin_roles[submitted]))
                    submitted += 1
                planned = pending.popleft().result()
                next_layer += 1
                yield planned
        except (BrokenProcessPool, OSError) as error:
            logging.getLogger(__name__).warning('Layer workers unavailable. Continuing in order: %s', error)
        finally:
            if pool is not None:
                pool.shutdown(wait=True, cancel_futures=True)

    for index in range(next_layer, len(layers)):
        yield build_layer_paths(layers[index], settings, skin_roles[index])
