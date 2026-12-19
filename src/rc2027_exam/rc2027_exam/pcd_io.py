"""Load ROS occupancy maps (YAML+PGM/PNG) and PCL PCD point clouds without ROS truth deps."""
from pathlib import Path
from struct import unpack

import numpy as np
from PIL import Image
import yaml


def load_occupancy_map(path):
    """Return (grid_int8, resolution, origin_xyyaw) with values in {-1, 0, 100}."""
    path = Path(path)
    meta = yaml.safe_load(path.read_text(encoding='utf-8'))
    image_path = Path(meta['image'])
    if not image_path.is_absolute():
        image_path = path.parent / image_path
    image = np.asarray(Image.open(image_path).convert('L'))[::-1]
    probability = image / 255.0 if int(meta.get('negate', 0)) else 1.0 - image / 255.0
    occupied = float(meta.get('occupied_thresh', 0.65))
    free = float(meta.get('free_thresh', 0.196))
    values = np.where(probability > occupied, 100,
                      np.where(probability < free, 0, -1)).astype(np.int8)
    resolution = float(meta['resolution'])
    origin = np.asarray(meta['origin'], dtype=float)
    if not np.isfinite(resolution) or resolution <= 0 or origin.shape != (3,) or not np.isfinite(origin).all():
        raise ValueError('Invalid occupancy map resolution or origin')
    return values, resolution, origin


def lzf_decompress(compressed, expected):
    """Decode the bounded LZF stream used by PCL binary_compressed PCD."""
    result = bytearray()
    cursor = 0
    while cursor < len(compressed):
        control = compressed[cursor]
        cursor += 1
        if control < 32:
            length = control + 1
            if cursor + length > len(compressed) or len(result) + length > expected:
                raise ValueError('Invalid LZF literal length')
            result.extend(compressed[cursor:cursor + length])
            cursor += length
            continue
        length = control >> 5
        if length == 7:
            length += compressed[cursor]
            cursor += 1
        offset = ((control & 31) << 8) + compressed[cursor] + 1
        cursor += 1
        length += 2
        if offset > len(result) or len(result) + length > expected:
            raise ValueError('Invalid LZF back-reference')
        start = len(result) - offset
        while length:
            count = min(length, offset)
            result.extend(result[start:start + count])
            start += count
            length -= count
    if len(result) != expected:
        raise ValueError('Incorrect LZF output length')
    return result


def load_pcd_xyz(path):
    """Parse ASCII, binary, or binary_compressed PCD and return (N, 3) float64 XYZ."""
    fields = {}
    with Path(path).open('rb') as file:
        for _ in range(32):
            line = file.readline(4096).decode('ascii').strip()
            if not line:
                break
            if line.startswith('#'):
                continue
            key, *values = line.split()
            fields[key.upper()] = values
            if key.upper() == 'DATA':
                break
        names = fields['FIELDS']
        counts = [int(x) for x in fields.get('COUNT', ['1'] * len(names))]
        points = int(fields['POINTS'][0])
        if not 0 < points <= 10_000_000 or not {'x', 'y', 'z'} <= set(names):
            raise ValueError('PCD lacks a valid XYZ point count')
        mode = fields['DATA'][0]
        if mode == 'ascii':
            data = np.loadtxt(file, ndmin=2, max_rows=points + 1)
            if data.shape != (points, sum(counts)):
                raise ValueError('PCD ASCII dimensions do not match its header')
            indices = np.cumsum([0, *counts[:-1]])
            return data[:, [indices[names.index(axis)] for axis in 'xyz']].astype(np.float64)
        types = {'F': 'f', 'I': 'i', 'U': 'u'}
        dtype = np.dtype([(n, '<' + types[t] + s, (c,))
                          for n, t, s, c in zip(names, fields['TYPE'], fields['SIZE'], counts, strict=True)])
        expected = points * dtype.itemsize
        if expected > 256 * 1024 * 1024:
            raise ValueError('PCD payload exceeds the loader limit')
        if mode == 'binary':
            data = np.frombuffer(file.read(expected + 1), dtype=dtype)
            if len(data) != points:
                raise ValueError('PCD binary dimensions do not match its header')
            return np.column_stack([data[axis][:, 0] for axis in 'xyz']).astype(np.float64)
        if mode == 'binary_compressed':
            header = file.read(8)
            if len(header) != 8:
                raise ValueError('Incomplete PCD compression header')
            compressed_size, size = unpack('<II', header)
            if size != expected or compressed_size > size + size // 16 + 1024:
                raise ValueError('PCD compressed dimensions do not match its header')
            data = file.read(compressed_size + 1)
            if len(data) != compressed_size:
                raise ValueError('Incomplete PCD compressed payload')
            decoded = lzf_decompress(data, size)
            offset = 0
            fields_by_axis = {}
            for name, count in zip(names, counts, strict=True):
                scalar = dtype.fields[name][0].base
                if name in 'xyz':
                    fields_by_axis[name] = np.frombuffer(
                        decoded, dtype=scalar, count=points * count, offset=offset
                    ).reshape(points, count)[:, 0]
                offset += points * scalar.itemsize * count
            return np.column_stack([fields_by_axis[axis] for axis in 'xyz']).astype(np.float64)
        raise ValueError(f'Unsupported PCD encoding {mode!r}')
