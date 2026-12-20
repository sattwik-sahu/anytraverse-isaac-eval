"""Shrink a Collada mesh with far too many triangles by merging vertices on a grid (visual meshes only).

    pixi run python tools/decimate_dae.py <in.dae> <out.dae> <cell size, mesh units>

Used once for the Go1's trunk.dae (734k triangles, 64 MB): Foxglove loads it over the websocket, and it is in Git LFS.
Expects one <triangles> list with VERTEX + NORMAL inputs. UVs are dropped; normals are computed anew.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

NS = "{http://www.collada.org/2005/11/COLLADASchema}"


def main(src: Path, dst: Path, cell: float) -> None:
    """Read src, cluster its vertices, write dst."""
    import xml.etree.ElementTree as ET

    ET.register_namespace("", NS[1:-1])
    tree = ET.parse(src)
    mesh = tree.getroot().find(f".//{NS}mesh")
    tri = mesh.find(f"{NS}triangles")
    inputs = {i.get("semantic"): i for i in tri.findall(f"{NS}input")}
    stride = 1 + max(int(i.get("offset")) for i in inputs.values())
    sources = {s.get("id"): s for s in mesh.findall(f"{NS}source")}
    pos_src = sources[mesh.find(f"{NS}vertices/{NS}input").get("source")[1:]]
    nrm_src = sources[inputs["NORMAL"].get("source")[1:]]
    v = np.array(pos_src.find(f"{NS}float_array").text.split(), float).reshape(-1, 3)
    f = np.array(tri.find(f"{NS}p").text.split(), int).reshape(-1, 3, stride)[:, :, int(inputs["VERTEX"].get("offset"))]

    _, label = np.unique(np.floor(v / cell).astype(np.int64), axis=0, return_inverse=True)
    label = label.ravel()
    count = np.bincount(label)
    nv = np.stack([np.bincount(label, v[:, k]) / count for k in range(3)], 1)
    nf = label[f]
    nf = nf[(nf[:, 0] != nf[:, 1]) & (nf[:, 1] != nf[:, 2]) & (nf[:, 0] != nf[:, 2])]
    nf = nf[np.unique(np.sort(nf, 1), axis=0, return_index=True)[1]]
    used, inv = np.unique(nf, return_inverse=True)
    nv, nf = nv[used], inv.reshape(-1, 3)
    n = np.cross(nv[nf[:, 1]] - nv[nf[:, 0]], nv[nf[:, 2]] - nv[nf[:, 0]])     # one flat normal per triangle
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)

    for s, a in ((pos_src, nv), (nrm_src, n)):
        arr = s.find(f"{NS}float_array")
        arr.text, arr.attrib["count"] = " ".join(f"{x:.5g}" for x in a.ravel()), str(a.size)
        s.find(f".//{NS}accessor").set("count", str(len(a)))
    for sem, i in inputs.items():
        if sem not in ("VERTEX", "NORMAL"):
            tri.remove(i)
            mesh.remove(sources[i.get("source")[1:]])
    inputs["VERTEX"].set("offset", "0"), inputs["NORMAL"].set("offset", "1")
    idx = np.stack([nf, np.repeat(np.arange(len(nf))[:, None], 3, 1)], -1)
    tri.find(f"{NS}p").text = " ".join(map(str, idx.ravel()))
    tri.set("count", str(len(nf)))
    tree.write(dst, encoding="utf-8", xml_declaration=True)
    print(f"{len(f)} -> {len(nf)} triangles, extent {np.ptp(v, 0).round(4)} -> {np.ptp(nv, 0).round(4)}, "
          f"{dst.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]), float(sys.argv[3]))
