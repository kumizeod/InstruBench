"""Rebuild CT-G165R.usda Rotor bores and create measured 5 mL tube + verification."""
import math
import re
from pathlib import Path
import numpy as np
import manifold3d as md
import trimesh
import fcl
from scipy.spatial.transform import Rotation

DIR = Path(__file__).resolve().parent
USDA = DIR / "CT-G165R.usda"
ORIG_BACKUP = DIR / "CT-G165R.orig.usda"

# Measured geometry (mm)
ROTOR_CX = 0.0
ROTOR_CY = -93.43
MOUTH_R = 38.86
MOUTH_Z = 210.63
TILT_DEG = 30.0
BORE_DIAM = 13.55
BORE_R = BORE_DIAM / 2.0
BORE_DEPTH = 50.0

TUBE_BODY_DIAM = 12.50
TUBE_BODY_R = TUBE_BODY_DIAM / 2.0
TUBE_CAP_DIAM = 14.30
TUBE_CAP_R = TUBE_CAP_DIAM / 2.0
TUBE_CAP_THICK = 1.30
TUBE_PROTRUSION = 5.00
TUBE_UNDER_CAP = TUBE_PROTRUSION - TUBE_CAP_THICK  # 3.70 mm

# Exact UV affine map fitted from original CT-G165R.usda top deck onto Real2Sim/photo_fit/Rotor.png
UV_COEF = np.array([
    [3.46913227e-03, -1.53216013e-05],
    [2.27115935e-05,  4.74156978e-03],
    [5.63856418e-01,  5.19009274e-01],
], dtype=np.float64)
DARK_UV = (0.6953125, 0.51875)


def slot_azimuth_deg(slot_num: int) -> float:
    """Slot numbering 1..12 matching Real2Sim/photo_fit/Rotor.png printed labels."""
    return float((390 - 30 * slot_num) % 360)


def slot_transform_mm(slot_num: int) -> np.ndarray:
    """4x4 transform from slot frame (origin at bore mouth, +Z outward extraction axis) to Instrument frame (mm)."""
    az = math.radians(slot_azimuth_deg(slot_num))
    tilt = math.radians(TILT_DEG)
    # Bore goes radially outward & downward: (-Z_slot) = (+sin(tilt)*u_r, -cos(tilt)*u_z)
    # Extraction axis (+Z_slot) points radially inward & upward: (-sin(tilt)*u_r, +cos(tilt)*u_z)
    u_r = np.array([math.cos(az), math.sin(az), 0.0])
    u_t = np.array([-math.sin(az), math.cos(az), 0.0])
    u_z = np.array([0.0, 0.0, 1.0])
    z_axis = -math.sin(tilt) * u_r + math.cos(tilt) * u_z
    x_axis = math.cos(tilt) * u_r + math.sin(tilt) * u_z  # outward tangent perpendicular to bore axis
    y_axis = u_t
    mat = np.eye(4)
    mat[:3, 0] = x_axis
    mat[:3, 1] = y_axis
    mat[:3, 2] = z_axis
    mat[:3, 3] = np.array([ROTOR_CX + MOUTH_R * math.cos(az), ROTOR_CY + MOUTH_R * math.sin(az), MOUTH_Z])
    return mat


def lathe(points_rz, segments=192) -> md.Manifold:
    return md.CrossSection([points_rz], md.FillRule.EvenOdd).revolve(segments)


def build_rotor_manifold() -> md.Manifold:
    # Preserve exact top visible silhouette (z=200.83..220.83, r=0..60) from original CT-G165R.usda,
    # and smoothly flare lower skirt to r=73 mm (still 23 mm clear of Well r=96 mm) to enclose 50 mm bores.
    profile = [
        (0.0,   112.00),
        (50.00, 112.00),
        (51.00, 133.00),
        (66.00, 145.00),
        (73.00, 160.00),
        (73.00, 175.00),
        (63.00, 200.83),
        (60.00, 215.83),
        (59.60, 218.83),
        (58.00, 220.83),
        (55.00, 220.83),
        (53.00, 219.53),
        (51.00, 217.23),
        (49.00, 214.83),
        (38.74, 210.83),
        (25.75, 204.83),
        (20.75, 201.83),
        (15.75, 200.83),
        (0.0,   200.83),
    ]
    body = lathe(profile, segments=192).translate((ROTOR_CX, ROTOR_CY, 0.0))

    # Build round-bottom bore cutter in slot frame: hemispherical bottom tip at z=-50.0, straight wall to z=+18.0
    hemi_center = -BORE_DEPTH + BORE_R
    arc = [(BORE_R * math.sin(t), hemi_center - BORE_R * math.cos(t))
           for t in np.linspace(0.0, math.pi / 2.0, 24)]
    cutter_profile = [(0.0, -BORE_DEPTH)] + arc[1:] + [(BORE_R, 18.0), (0.0, 18.0)]
    cutter_local = lathe(cutter_profile, segments=72)

    cutters = []
    for k in range(1, 13):
        mat = slot_transform_mm(k)
        # manifold3d affine takes 3x4 row-major matrix
        cutters.append(cutter_local.transform(mat[:3, :4]))

    rotor = body - md.Manifold.batch_boolean(cutters, md.OpType.Add)
    assert rotor.status() == md.Error.NoError and rotor.volume() > 0
    return rotor


def build_tube_manifold() -> md.Manifold:
    # Origin at bore mouth plane (z=0), +Z along extraction axis.
    # Round bottom tip at z=-50.0, body Ø12.50 up to z=+3.70, cap Ø14.30 from z=+3.70 to z=+5.00.
    hemi_center = -BORE_DEPTH + TUBE_BODY_R
    arc = [(TUBE_BODY_R * math.sin(t), hemi_center - TUBE_BODY_R * math.cos(t))
           for t in np.linspace(0.0, math.pi / 2.0, 24)]
    profile = (
        [(0.0, -BORE_DEPTH)]
        + arc[1:]
        + [
            (TUBE_BODY_R, TUBE_UNDER_CAP),
            (TUBE_CAP_R,  TUBE_UNDER_CAP),
            (TUBE_CAP_R,  TUBE_PROTRUSION - 0.15),
            (TUBE_CAP_R - 0.15, TUBE_PROTRUSION),
            (0.0,         TUBE_PROTRUSION),
        ]
    )
    tube = lathe(profile, segments=96)
    assert tube.status() == md.Error.NoError and tube.volume() > 0
    return tube


def manifold_to_mesh_arrays(m: md.Manifold):
    raw = m.to_mesh()
    verts_mm = np.asarray(raw.vert_properties[:, :3], dtype=np.float64)
    faces = np.asarray(raw.tri_verts, dtype=np.int32)
    tm = trimesh.Trimesh(vertices=verts_mm, faces=faces, process=True)
    assert tm.is_watertight, "Mesh is not watertight"
    assert len(tm.split()) == 1, f"Expected 1 component, got {len(tm.split())}"
    if tm.volume < 0:
        tm.invert()
    verts_mm = np.asarray(tm.vertices, dtype=np.float64)
    faces = np.asarray(tm.faces, dtype=np.int32)
    v0, v1, v2 = verts_mm[faces[:, 0]], verts_mm[faces[:, 1]], verts_mm[faces[:, 2]]
    fn = np.cross(v1 - v0, v2 - v0)
    norms = np.linalg.norm(fn, axis=1, keepdims=True)
    fn = np.divide(fn, np.maximum(norms, 1e-12))
    # Face-varying normals (3 per triangle)
    fv_normals = np.repeat(fn, 3, axis=0)
    return verts_mm, faces, fn, fv_normals, tm


def format_vec3_list(arr: np.ndarray) -> str:
    return "[" + ", ".join(f"({x:.7g}, {y:.7g}, {z:.7g})" for x, y, z in arr) + "]"


def format_vec2_list(arr: np.ndarray) -> str:
    return "[" + ", ".join(f"({u:.7g}, {v:.7g})" for u, v in arr) + "]"


def format_int_list(arr: np.ndarray) -> str:
    return "[" + ", ".join(str(int(v)) for v in arr) + "]"


def compute_rotor_uvs(verts_mm: np.ndarray, faces: np.ndarray, fn: np.ndarray) -> np.ndarray:
    fv_pts = verts_mm[faces].reshape(-1, 3)
    fv_fn = np.repeat(fn, 3, axis=0)
    # Apply Real2Sim top photo projection to upward-facing deck & rim faces; dark metal UV inside bores/skirt
    r_xy = np.hypot(fv_pts[:, 0] - ROTOR_CX, fv_pts[:, 1] - ROTOR_CY)
    is_top = (fv_fn[:, 2] > 0.35) & (fv_pts[:, 2] >= 200.5) & (r_xy <= 58.2)
    uvs = np.tile(np.array(DARK_UV, dtype=np.float64), (len(fv_pts), 1))
    if np.any(is_top):
        A = np.c_[fv_pts[is_top, 0] - ROTOR_CX, fv_pts[is_top, 1] - ROTOR_CY, np.ones(is_top.sum())]
        uvs[is_top] = np.clip(A @ UV_COEF, 0.0, 1.0)
    return uvs


def slots_usda_block() -> str:
    lines = ['        def Xform "Slots"', '        {']
    for k in range(1, 13):
        mat = slot_transform_mm(k)
        xyz_m = mat[:3, 3] / 1000.0
        quat_xyzw = Rotation.from_matrix(mat[:3, :3]).as_quat()
        # USD orient is quatf(w, x, y, z)
        w, x, y, z = quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2]
        lines.extend([
            f'            def Xform "S{k:02d}"',
            '            {',
            f'                double3 xformOp:translate = ({xyz_m[0]:.7f}, {xyz_m[1]:.7f}, {xyz_m[2]:.7f})',
            f'                quatf xformOp:orient = ({w:.7f}, {x:.7f}, {y:.7f}, {z:.7f})',
            '                uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]',
            '            }',
        ])
    lines.append('        }')
    return "\n".join(lines)


def write_tube_usda(verts_mm: np.ndarray, faces: np.ndarray, fv_normals: np.ndarray):
    verts_m = verts_mm / 1000.0
    fvc = np.full(len(faces), 3, dtype=np.int32)
    fvi = faces.reshape(-1)
    content = f"""#usda 1.0
(
    defaultPrim = "Tube"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "Tube" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
)
{{
    float physics:mass = 0.0032
    custom double measured:body_diameter_mm = {TUBE_BODY_DIAM}
    custom double measured:cap_diameter_mm = {TUBE_CAP_DIAM}
    custom double measured:cap_thickness_mm = {TUBE_CAP_THICK}
    custom double measured:depth_in_bore_mm = {BORE_DEPTH}
    custom double measured:protrusion_mm = {TUBE_PROTRUSION}
    custom double measured:under_cap_clearance_mm = {TUBE_UNDER_CAP}

    def Mesh "Visual" (
        prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsMeshCollisionAPI", "PhysxCollisionAPI", "MaterialBindingAPI"]
    )
    {{
        int[] faceVertexCounts = {format_int_list(fvc)}
        int[] faceVertexIndices = {format_int_list(fvi)}
        rel material:binding = </Tube/Material>
        normal3f[] normals = {format_vec3_list(fv_normals)} (
            interpolation = "faceVarying"
        )
        uniform token physics:approximation = "convexDecomposition"
        float physxCollision:contactOffset = 0.0003
        float physxCollision:restOffset = 0
        point3f[] points = {format_vec3_list(verts_m)}
        color3f[] primvars:displayColor = [(0.78, 0.88, 0.92)]
        uniform token subdivisionScheme = "none"
    }}

    def Material "Material"
    {{
        token outputs:surface.connect = </Tube/Material/PBR.outputs:surface>

        def Shader "PBR"
        {{
            uniform token info:id = "UsdPreviewSurface"
            color3f inputs:diffuseColor = (0.78, 0.88, 0.92)
            float inputs:metallic = 0.0
            float inputs:opacity = 0.82
            float inputs:roughness = 0.25
            token outputs:surface
        }}
    }}
}}
"""
    (DIR / "Tube_5ml.usda").write_text(content)


def write_scene_with_tube_usda():
    content = """#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "World"
{
    def Xform "Instrument" (
        prepend references = @./CT-G165R.usda@
    )
    {
        over "Rotor"
        {
            over "Slots"
            {
                over "S01"
                {
                    def Xform "Tube" (
                        prepend references = @./Tube_5ml.usda@
                    )
                    {
                        double3 xformOp:translate = (0, 0, 0.00005)
                        uniform token[] xformOpOrder = ["xformOp:translate"]
                    }
                }
            }
        }
    }
}
"""
    (DIR / "CT-G165R_with_Tube.usda").write_text(content)


def extract_mesh_from_usda(txt: str, name: str) -> trimesh.Trimesh:
    pat = rf'    def Xform "{re.escape(name)}"(.*?)(?=\n    def Xform |\n\}}\s*$)'
    m = re.search(pat, txt, re.S)
    assert m, f"Missing {name}"
    block = m.group(1)
    mp = re.search(r'point3f\[\] points = \[(.*?)\]', block, re.S)
    mf = re.search(r'int\[\] faceVertexIndices = \[(.*?)\]', block, re.S)
    pts = np.array([[float(x) for x in t] for t in re.findall(r'\(([-0-9.e+]+),\s*([-0-9.e+]+),\s*([-0-9.e+]+)\)', mp.group(1))]) * 1000.0
    idx = np.fromstring(mf.group(1), sep=',', dtype=int).reshape(-1, 3)
    return trimesh.Trimesh(vertices=pts, faces=idx, process=True)


def to_fcl(tm: trimesh.Trimesh, mat_mm=None):
    bvh = fcl.BVHModel()
    bvh.beginModel(len(tm.vertices), len(tm.faces))
    bvh.addSubModel(np.asarray(tm.vertices, dtype=np.float64), np.asarray(tm.faces, dtype=np.int32))
    bvh.endModel()
    if mat_mm is None:
        return fcl.CollisionObject(bvh)
    return fcl.CollisionObject(bvh, fcl.Transform(mat_mm[:3, :3], mat_mm[:3, 3]))


def main():
    if not ORIG_BACKUP.exists():
        ORIG_BACKUP.write_text(USDA.read_text())
    orig_txt = ORIG_BACKUP.read_text()

    # 1. Build new rotor and tube
    rotor_md = build_rotor_manifold()
    r_verts, r_faces, r_fn, r_fv_normals, r_tm = manifold_to_mesh_arrays(rotor_md)
    r_uvs = compute_rotor_uvs(r_verts, r_faces, r_fn)
    print(f"New Rotor: {len(r_verts)} verts, {len(r_faces)} tris, watertight={r_tm.is_watertight}, vol={r_tm.volume/1000:.2f} cm3")

    tube_md = build_tube_manifold()
    t_verts, t_faces, t_fn, t_fv_normals, t_tm = manifold_to_mesh_arrays(tube_md)
    print(f"New Tube:  {len(t_verts)} verts, {len(t_faces)} tris, watertight={t_tm.is_watertight}, vol={t_tm.volume/1000:.2f} cm3")

    # 2. Patch Rotor block in CT-G165R.usda (preserving Material & all other prims verbatim)
    m = re.search(r'(    def Xform "Rotor"\n    \{)(.*?)(\n        def Material "Material".*?\n    \})(?=\n+    def Xform "RotorRim")', orig_txt, re.S)
    assert m, "Could not locate Rotor block"
    r_verts_m = r_verts / 1000.0
    fvc = np.full(len(r_faces), 3, dtype=np.int32)
    fvi = r_faces.reshape(-1)
    new_visual = f"""
        def Mesh "Visual" (
            apiSchemas = ["PhysxSDFMeshCollisionAPI", "PhysxCollisionAPI", "PhysicsCollisionAPI", "PhysicsMeshCollisionAPI", "MaterialBindingAPI"]
        )
        {{
            int[] faceVertexCounts = {format_int_list(fvc)}
            int[] faceVertexIndices = {format_int_list(fvi)}
            rel material:binding = </Instrument/Rotor/Material>
            normal3f[] normals = {format_vec3_list(r_fv_normals)} (
                interpolation = "faceVarying"
            )
            uniform token physics:approximation = "sdf"
            float physxCollision:contactOffset = 0.00025
            uniform int physxSDFMeshCollision:sdfResolution = 256
            uniform int physxSDFMeshCollision:sdfSubgridResolution = 6
            point3f[] points = {format_vec3_list(r_verts_m)}
            color3f[] primvars:displayColor = [(1, 1, 1)]
            texCoord2f[] primvars:st = {format_vec2_list(r_uvs)} (
                interpolation = "faceVarying"
            )
            uniform token subdivisionScheme = "none"
        }}

{slots_usda_block()}
"""
    updated_txt = orig_txt[:m.start(2)] + new_visual + orig_txt[m.start(3):]
    USDA.write_text(updated_txt)
    write_tube_usda(t_verts, t_faces, t_fv_normals)
    write_scene_with_tube_usda()

    # 3. Rigorous geometric & FCL verification
    print("\n=== Automated Verification ===")
    rotor_fcl = to_fcl(r_tm)

    # 3a. Verify Rotor vs static surroundings (Well, ChamberFloor, Housing, Lid, LidLiner, UpperSeal)
    for other_name in ("Well", "ChamberFloor", "Housing", "Lid", "LidLiner", "UpperSeal"):
        other_tm = extract_mesh_from_usda(updated_txt, other_name)
        d = fcl.distance(rotor_fcl, to_fcl(other_tm))
        # ChamberFloor touches Rotor bottom at z=112.0 (d=0), all others must have positive clearance
        print(f"  Rotor <-> {other_name:14s}: min_distance = {d:.3f} mm")
        if other_name == "Well":
            assert d >= 3.9, f"Too close to Well: {d} mm"
        elif other_name != "ChamberFloor":
            assert d > 5.0, f"Too close to {other_name}: {d} mm"

    # 3b. Verify bore centerline depth and diameter on all 12 slots via exact ray-triangle intersection
    tri_v0 = r_verts[r_faces[:, 0]]
    tri_e1 = r_verts[r_faces[:, 1]] - tri_v0
    tri_e2 = r_verts[r_faces[:, 2]] - tri_v0

    def ray_hit_distances(origin, direction):
        h = np.cross(direction, tri_e2)
        a = np.einsum("ij,ij->i", tri_e1, h)
        ok = np.abs(a) > 1e-12
        f = np.zeros_like(a)
        f[ok] = 1.0 / a[ok]
        s = origin - tri_v0
        u = f * np.einsum("ij,ij->i", s, h)
        q = np.cross(s, tri_e1)
        v = f * np.einsum("ij,j->i", q, direction)
        t = f * np.einsum("ij,ij->i", tri_e2, q)
        hits = ok & (u >= -1e-7) & (u <= 1.0 + 1e-7) & (v >= -1e-7) & (u + v <= 1.0 + 1e-7) & (t > 1e-6)
        return np.sort(t[hits])

    depths, diams = [], []
    for k in range(1, 13):
        mat = slot_transform_mm(k)
        mouth = mat[:3, 3]
        axis_in = -mat[:3, 2]  # inward along bore
        # Ray from +10 mm above mouth straight down bore centerline
        ts = ray_hit_distances(mouth - 10.0 * axis_in, axis_in)
        depths.append(float(ts[0] - 10.0))
        # Measure radial diameter at s = -25 mm
        p_mid = mouth + 25.0 * axis_in
        r_hits = [float(ray_hit_distances(p_mid, rd)[0]) for rd in (mat[:3, 0], -mat[:3, 0], mat[:3, 1], -mat[:3, 1])]
        diams.extend([r_hits[0] + r_hits[1], r_hits[2] + r_hits[3]])
    print(f"  12/12 bore depths (mm): min={min(depths):.3f}, max={max(depths):.3f} (target {BORE_DEPTH:.2f})")
    print(f"  12/12 bore diams  (mm): min={min(diams):.3f}, max={max(diams):.3f} (target {BORE_DIAM:.2f})")
    assert abs(min(depths) - BORE_DEPTH) < 0.05 and abs(max(depths) - BORE_DEPTH) < 0.05
    assert abs(min(diams) - BORE_DIAM) < 0.05 and abs(max(diams) - BORE_DIAM) < 0.05

    # 3c. Verify seated clearance + 0..60 mm straight extraction across ALL 12 slots against Rotor + static machine
    obstacles = [(n, to_fcl(extract_mesh_from_usda(updated_txt, n)))
                 for n in ("CentralHub", "HubTop", "RotorRim", "Well", "Housing", "Lid", "LidLiner", "UpperSeal", "LockPins")]
    min_seated_rotor_gap = 1e9
    min_sweep_obs_gap = 1e9
    for k in range(1, 13):
        mat = slot_transform_mm(k)
        # Seated with +0.05 mm lift so bottom doesn't touch at 0
        m_seat = mat.copy()
        m_seat[:3, 3] += 0.05 * mat[:3, 2]
        d_seat = fcl.distance(rotor_fcl, to_fcl(t_tm, m_seat))
        min_seated_rotor_gap = min(min_seated_rotor_gap, d_seat)
        assert d_seat > 0.0, f"Slot S{k:02d} seated tube collides with Rotor!"
        # Check radial wall gap at s = +5 mm lifted (no bottom contact, purely radial clearance!)
        m_rad = mat.copy()
        m_rad[:3, 3] += 5.0 * mat[:3, 2]
        d_rad = fcl.distance(rotor_fcl, to_fcl(t_tm, m_rad))
        assert abs(d_rad - (BORE_R - TUBE_BODY_R)) < 0.05, f"Slot S{k:02d} radial gap {d_rad} != {BORE_R - TUBE_BODY_R}"
        # Straight extraction sweep 0.05 .. 60.0 mm
        for s in np.linspace(0.05, 60.0, 25):
            ms = mat.copy()
            ms[:3, 3] += s * mat[:3, 2]
            tf = to_fcl(t_tm, ms)
            assert fcl.distance(rotor_fcl, tf) > 0.0, f"Slot S{k:02d} collides Rotor at s={s}"
            for oname, ofcl in obstacles:
                do = fcl.distance(ofcl, tf)
                min_sweep_obs_gap = min(min_sweep_obs_gap, do)
                assert do > 0.0, f"Slot S{k:02d} collides {oname} at s={s}"
    print(f"  12/12 seated tube (+0.05mm) min Rotor gap: {min_seated_rotor_gap:.3f} mm")
    print(f"  12/12 radial bore-body clearance (at s=5mm): {d_rad:.3f} mm (theoretical {(BORE_DIAM-TUBE_BODY_DIAM)/2:.3f} mm)")
    print(f"  12/12 full 0..60mm extraction min obstacle gap: {min_sweep_obs_gap:.2f} mm (ALL CLEAR!)")
    print("ALL GEOMETRIC & FCL CHECKS PASSED!")


if __name__ == "__main__":
    main()
