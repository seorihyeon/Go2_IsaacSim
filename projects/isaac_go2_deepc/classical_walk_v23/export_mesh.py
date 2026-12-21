"""Collect local link geometry for offline playback. No physics state changes."""

from pxr import Usd, UsdGeom
import numpy as np


def export(stage, links, root):
    cache = UsdGeom.XformCache()
    result = {}
    for i, link in enumerate(links):
        part = stage.GetPrimAtPath(link)
        local = cache.GetLocalToWorldTransform(part).GetInverse()
        for prim in Usd.PrimRange(part, Usd.TraverseInstanceProxies()):
            if not prim.IsA(UsdGeom.Mesh) or "collision" in str(prim.GetPath()).lower():
                continue
            geo = UsdGeom.Mesh(prim)
            verts = np.asarray(geo.GetPointsAttr().Get())
            counts = np.asarray(geo.GetFaceVertexCountsAttr().Get())
            indices = np.asarray(geo.GetFaceVertexIndicesAttr().Get())
            if not len(verts):
                continue
            print("MESH", prim.GetPath(), len(verts), len(counts), flush=True)
            m = np.array(cache.GetLocalToWorldTransform(prim) * local)
            vertices = verts @ m[:3, :3] + m[3, :3]
            first = np.cumsum(counts) - counts
            tri = np.vstack(
                [
                    np.stack([indices[j], indices[j + k], indices[j + k + 1]], axis=1)
                    for k in range(1, int(counts.max()) - 1)
                    if len(j := first[counts > k + 1])
                ]
            )
            tag = f"{i}_{len(result)}"
            result["p" + tag] = vertices.astype("float32")
            result["i" + tag] = tri
    np.savez_compressed(root / "visuals.npz", **result)
