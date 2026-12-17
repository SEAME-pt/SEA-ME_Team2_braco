"""The arm's 3D model for the page: braco_description's plain URDF and its meshes.

The page draws the same files as RViz and Gazebo, read from the repository (no copy in web/,
no ROS needed). The meshes are COLLADA text, about 35 MB: each one is compressed once, in the
request's worker thread, and kept in memory. Not a GZipMiddleware: it would compress again on
every request, in the event loop that also renews the arm's control lease.
"""

import gzip
from functools import lru_cache
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[2] / 'ros2_ws' / 'src' / 'braco_description'
MEDIA_TYPES = {'.urdf': 'application/xml', '.dae': 'model/vnd.collada+xml', '.png': 'image/png'}
COMPRESSED = ('.urdf', '.dae')  # a PNG is compressed already


def find(path):
    """The file for a path relative to the package, or None: only the URDF and the meshes."""
    files = [PACKAGE / 'urdf' / 'braco.urdf', *(PACKAGE / 'meshes').rglob('*')]
    for file in files:
        if file.suffix in MEDIA_TYPES and file.relative_to(PACKAGE).as_posix() == path:
            return file if file.is_file() else None
    return None


@lru_cache(maxsize=64)
def _compressed(file, _etag):
    """_etag is only part of the cache key: a changed file is compressed again."""
    return gzip.compress(file.read_bytes(), compresslevel=6)


def load(file, accept_encoding='', if_none_match=''):
    """(status, body, headers) of a model file.

    no-cache makes the browser keep its copy and ask each time if it is still good: a reload
    gets 304s instead of the meshes, and a changed model shows at once.
    """
    stat = file.stat()
    etag = 'W/"{:x}-{:x}"'.format(stat.st_mtime_ns, stat.st_size)
    headers = {'ETag': etag, 'Cache-Control': 'no-cache', 'Vary': 'Accept-Encoding'}
    if etag in if_none_match:
        return 304, b'', headers
    headers['Content-Type'] = MEDIA_TYPES[file.suffix]
    if file.suffix in COMPRESSED and 'gzip' in accept_encoding:
        headers['Content-Encoding'] = 'gzip'
        return 200, _compressed(file, etag), headers
    return 200, file.read_bytes(), headers
