#!/usr/bin/env python3
"""Converte STL ASCII em STL binario (sem perda). Uso: convert_stl_to_binary.py in.stl out.stl"""
import struct
import sys


def read_ascii(path):
    tris, cur, normal = [], [], (0.0, 0.0, 0.0)
    with open(path) as f:
        for line in f:
            t = line.split()
            if not t:
                continue
            if t[0] == 'facet' and t[1] == 'normal':
                normal, cur = tuple(map(float, t[2:5])), []
            elif t[0] == 'vertex':
                cur.append(tuple(map(float, t[1:4])))
            elif t[0] == 'endfacet':
                tris.append((normal, cur))
    return tris


def write_binary(path, tris):
    with open(path, 'wb') as f:
        f.write(b'binary STL (formula_description)'.ljust(80, b'\0'))
        f.write(struct.pack('<I', len(tris)))
        for n, vs in tris:
            f.write(struct.pack('<3f', *n))
            for v in vs:
                f.write(struct.pack('<3f', *v))
            f.write(struct.pack('<H', 0))


if __name__ == '__main__':
    src, dst = sys.argv[1], sys.argv[2]
    tris = read_ascii(src)
    write_binary(dst, tris)
    print(f'{src} -> {dst}: {len(tris)} triangulos')
