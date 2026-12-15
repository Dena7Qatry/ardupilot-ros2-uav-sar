#!/usr/bin/env python3
"""
Convert the SAR heightmap into a low-poly OBJ terrain mesh.

Why: the Quadro 1000M GPU in this machine cannot compile the ogre2
heightmap shaders (HlmsPbs pixel shader failure -> sim crash), and
dartsim does not implement heightmap collision. A plain triangle mesh
uses the standard render/collision path and works everywhere.

The terrain shape is identical to make_hilly_sar_heightmap.py.
Output: models/hilly_terrain/meshes/terrain.obj (meters, world-aligned)
"""
import os
import sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_hilly_sar_heightmap import build_heightmap, height_at, WORLD_SIZE

N = 129                      # vertices per side (128 x 128 x 2 = 32,768 tris)
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   "..", "models", "hilly_terrain", "meshes", "terrain.obj")

H = build_heightmap()
IMG = H.shape[0]

# bilinear sample of the heightmap at the decimated grid
xs_w = np.linspace(-WORLD_SIZE / 2, WORLD_SIZE / 2, N)   # +x -> right
ys_w = np.linspace(-WORLD_SIZE / 2, WORLD_SIZE / 2, N)   # will map row 0 -> -y

# pixel coords for each grid point (top row = +y convention)
col = (xs_w / WORLD_SIZE + 0.5) * (IMG - 1)
row = (0.5 - ys_w / WORLD_SIZE) * (IMG - 1)

c0 = np.clip(np.floor(col).astype(int), 0, IMG - 2)
r0 = np.clip(np.floor(row).astype(int), 0, IMG - 2)
fc = col - c0
fr = row - r0

Z = np.empty((N, N))
for i in range(N):
    for j in range(N):
        r, c, a, b = r0[i], c0[j], fr[i], fc[j]
        Z[i, j] = (H[r, c] * (1 - a) * (1 - b) + H[r + 1, c] * a * (1 - b)
                   + H[r, c + 1] * (1 - a) * b + H[r + 1, c + 1] * a * b)

# vertex normals from central differences (world units)
dx = WORLD_SIZE / (N - 1)
dzdy, dzdx = np.gradient(Z, dx)
NX, NY, NZ = -dzdx, -dzdy, np.ones_like(Z)
norm = np.sqrt(NX ** 2 + NY ** 2 + NZ ** 2)
NX, NY, NZ = NX / norm, NY / norm, NZ / norm

with open(OUT, "w") as f:
    f.write("# Low-poly SAR terrain generated from hilly_sar_heightmap\n")
    f.write(f"# {N}x{N} grid over {WORLD_SIZE} m\n")
    f.write("mtllib terrain.mtl\n")
    f.write("usemtl terrain_green\n")
    for i in range(N):
        for j in range(N):
            f.write(f"v {xs_w[j]:.3f} {ys_w[i]:.3f} {Z[i, j]:.4f}\n")
    for i in range(N):
        for j in range(N):
            f.write(f"vn {NX[i, j]:.4f} {NY[i, j]:.4f} {NZ[i, j]:.4f}\n")
    for i in range(N):
        for j in range(N):
            # planar UVs: 10 texture tiles across the 100 m terrain
            f.write(f"vt {xs_w[j] / 10.0:.4f} {ys_w[i] / 10.0:.4f}\n")
    def vid(i, j):
        return i * N + j + 1
    for i in range(N - 1):
        for j in range(N - 1):
            a, b = vid(i, j), vid(i, j + 1)
            c, d = vid(i + 1, j), vid(i + 1, j + 1)
            # counter-clockwise seen from above (+z) so faces point up
            f.write(f"f {a}/{a}/{a} {b}/{b}/{b} {d}/{d}/{d}\n")
            f.write(f"f {a}/{a}/{a} {d}/{d}/{d} {c}/{c}/{c}\n")

size_mb = os.path.getsize(OUT) / 1e6
print(f"wrote {OUT} ({(N-1)**2 * 2} triangles, {size_mb:.1f} MB)")
print(f"min z {Z.min():.2f}  max z {Z.max():.2f}")
for name, x, y in [("launch pad", 0, 0), ("victim_1", 12, -10),
                   ("victim_2", -15, 8), ("victim_3", 6, 4),
                   ("bush_1", 17, -3), ("bush_2", -9, 14),
                   ("bush_3", 22, -18), ("rock_1", 28, 22),
                   ("rock_2", -29, 28), ("debris_1", 10.5, -11.5),
                   ("debris_2", 13.8, -9.0), ("tarp", 4.6, 5.2)]:
    print(f"{name:<12} ({x:>6},{y:>6})  z={height_at(H, float(x), float(y)):.2f}")
