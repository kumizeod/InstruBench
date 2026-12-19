"""Rebuild mesh-only USD parts using bd_warehouse==0.4.0 (separate CAD venv).
Derived from Gumyr's Apache-2.0 hardware. Tessellated and converted mm to m.
"""

from pathlib import Path
from bd_warehouse.fastener import (
    PlainWasher,
    SocketHeadCapScrew,
    ButtonHeadScrew,
    CheeseHeadScrew,
    HexHeadScrew,
)
from bd_warehouse.bearing import SingleRowDeepGrooveBallBearing

parts = dict(
    lid=SocketHeadCapScrew("M6-1", 12, "iso4762"),
    washer=PlainWasher("M10", "iso7089"),
    button=ButtonHeadScrew("M6-1", 12, "iso7380_1"),
    cam=CheeseHeadScrew("M10-1.5", 25, "iso1207"),
    pin=HexHeadScrew("M6-1", 25, "iso4017"),
    bearing=SingleRowDeepGrooveBallBearing("M6-19-6", "SKT"),
)
for name, part in parts.items():
    vertices, faces = part.tessellate(0.08, 0.32)
    top = max(p.Z for p in vertices)
    pts = [tuple(round(x * 0.001, 8) for x in (p.X, p.Y, p.Z - top)) for p in vertices]
    print(name, part.bounding_box())
    Path(__file__).with_name(name + ".usda").write_text(f"""#usda 1.0
(
    defaultPrim = "Part"
    metersPerUnit = 1
    upAxis = "Z"
)
def Mesh "Part" {{
    point3f[] points = {pts}
    int[] faceVertexCounts = {[3] * len(faces)}
    int[] faceVertexIndices = {[int(x) for f in faces for x in f]}
    uniform token subdivisionScheme = "none"
    color3f[] primvars:displayColor = [(0.56,0.64,0.72)]
}}
""")
