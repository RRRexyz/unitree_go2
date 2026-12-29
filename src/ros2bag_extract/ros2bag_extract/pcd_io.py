"""读写 binary PCD 点云文件。"""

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


def read_pcd_xyz(path):
    """读取 binary PCD 的 XYZ，支持 PCL 写入的其他字段和字段偏移。"""
    with Path(path).open('rb') as file:
        header = {}
        for line in iter(file.readline, b''):
            tokens = line.decode('ascii').split()
            if not tokens or tokens[0].startswith('#'):
                continue
            header[tokens[0]] = tokens[1:]
            if tokens[0] == 'DATA':
                break
        if header.get('DATA') != ['binary']:
            raise ValueError(f'{path} 必须是 DATA binary 的 PCD 文件')

        fields = header['FIELDS']
        sizes = [int(value) for value in header['SIZE']]
        types = header['TYPE']
        counts = [int(value) for value in header.get('COUNT', ['1'] * len(fields))]
        points = int(header['POINTS'][0])
        width, height = int(header['WIDTH'][0]), int(header['HEIGHT'][0])
        if (len(set(fields)) != len(fields) or len(fields) != len(sizes)
                or len(fields) != len(types) or len(fields) != len(counts)
                or any(count < 1 for count in counts) or points < 0
                or width < 0 or height < 1 or points != width * height):
            raise ValueError(f'{path} 的 PCD 头字段或点数无效')
        dtype_fields = []
        for name, size, kind, count in zip(fields, sizes, types, counts):
            code = {'F': 'f', 'I': 'i', 'U': 'u'}.get(kind)
            valid_sizes = (4, 8) if kind == 'F' else (1, 2, 4, 8)
            if code is None or size not in valid_sizes:
                raise ValueError(f'{path} 的 PCD 字段类型无效：{name}')
            dtype = np.dtype(f'<{code}{size}')
            dtype_fields.append((name, dtype) if count == 1 else (name, dtype, (count,)))
        dtype = np.dtype(dtype_fields)
        for name in 'xyz':
            if name not in fields or counts[fields.index(name)] != 1:
                raise ValueError(f'{path} 缺少标量坐标字段 {name}')
        data = np.fromfile(file, dtype=dtype, count=points)
        if len(data) != points or file.read(1):
            raise ValueError(f'{path} 的 PCD 数据长度与头中点数不符')
    return np.column_stack([data[name] for name in 'xyz']).astype(np.float32, copy=False)
