"""写 binary PCD 文件（FIELDS x y z，float32 交错存储）。"""

# pyright: reportAttributeAccessIssue=false
from pathlib import Path

import numpy as np

# PCL 的 PCDReader 认这个头；VIEWPOINT 用单位姿态即可
_HEADER = (
    '# .PCD v0.7 - Point Cloud Data file format\n'
    'VERSION 0.7\n'
    'FIELDS x y z\n'
    'SIZE 4 4 4\n'
    'TYPE F F F\n'
    'COUNT 1 1 1\n'
    'WIDTH {n}\n'
    'HEIGHT 1\n'
    'VIEWPOINT 0 0 0 1 0 0 0\n'
    'POINTS {n}\n'
    'DATA binary\n'
)


def write_pcd(path, xyz):
    """把 ``(N, 3)`` 的 float32 点集写成 binary PCD。"""
    xyz = np.ascontiguousarray(xyz, dtype=np.float32)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, 'wb') as file:
        file.write(_HEADER.format(n=len(xyz)).encode('ascii'))
        file.write(xyz.tobytes())
