import tempfile
import zipfile
from pathlib import Path

import numpy as np
import trimesh
from pxr import Usd, UsdGeom, UsdUtils

import workbench as wb


def test_instrument():
    with tempfile.TemporaryDirectory() as tmp:
        old = wb.DATA
        try:
            wb.DATA = Path(tmp)
            wb.sample()
            root = wb.DATA / "sample"
            info = wb.load(root / "status.json")
            assert info["status"] == "完成" and "Rotor" in info["parts"]
            glb = trimesh.load_scene(str(root / "model.glb"))
            assert set(glb.geometry) == set(info["parts"])
            with zipfile.ZipFile(root / "asset.zip") as z:
                assert z.testzip() is None
                z.extractall(root / "unpacked")
            path = str(root / "unpacked" / "lab.usda")
            assert not UsdUtils.ComputeAllDependencies(path)[2]
            stage = Usd.Stage.Open(path)
            assert UsdGeom.GetStageMetersPerUnit(stage) == 1
            parts = set()
            for prim in stage.Traverse():
                if prim.IsA(UsdGeom.Mesh):
                    mesh = UsdGeom.Mesh(prim)
                    surface = trimesh.Trimesh(mesh.GetPointsAttr().Get(),
                        np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3), process=False)
                    assert surface.is_watertight and surface.is_winding_consistent
                    parts.add(prim.GetParent().GetName())
            assert parts == set(info["parts"])
            print(len(parts), "closed USD meshes, GLB and viewer sample OK")
        finally:
            wb.DATA = old


if __name__ == "__main__":
    test_instrument()
