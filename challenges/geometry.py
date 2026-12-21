from pxr import UsdGeom as G, UsdPhysics as P, Gf, PhysxSchema as X
import numpy as np, math
from tool_eval.controller import pose


def path(c, *_):
    t = c["name"]
    single = t in ["H3", "I2"]

    def q(z, g):
        x = 0.48
        y = 0.00725 if single else 0.0
        a = pose(np.hypot(x, y), 0.24 + z / 1000, g / 1000)
        a[[0, 5]] += np.arctan2(-y, x)
        return a

    gap = dict(H1=3, H2=10, H3=1, I1=11, I2=1, I3=6)[t]
    points = [(112, 24), (92, 24), (58, gap), (24, gap), (-18, gap)]
    out = []
    for a, b, dt in zip(points, points[1:], [0.4, 0.55, 0.4, 0.65]):
        for u in np.linspace(0, 1, round(480 * dt)):
            v = u * u * (3 - 2 * u)
            out.append(q(*(np.array(a) * (1 - v) + v * np.array(b))))
    return out[0], out


def decorate(s, c):
    t = c["name"]
    counter = 0
    black = (0.016, 0.025, 0.037)
    graphite = (0.055, 0.08, 0.115)
    steel = (0.27, 0.35, 0.435)
    silver = (0.56, 0.64, 0.71)
    cream = (0.84, 0.77, 0.61)
    white = (0.75, 0.8, 0.84)
    gold = (0.88, 0.43, 0.075)
    orange = (0.95, 0.19, 0.02)
    dark = (0.024, 0.078, 0.096)

    def shape(
        pos,
        d,
        col,
        kind="box",
        phys=False,
        target=False,
        axis="Z",
        rot=0,
        rad=0,
        part="",
    ):
        nonlocal counter
        counter += 1
        name = (
            ("/World/Target/" if target else "/World/Housing/")
            + part
            + "p"
            + str(counter)
        )
        if kind == "box":
            g = G.Cube.Define(s, name)
            g.CreateSizeAttr(1)
            sc = np.array(d) / 1000.0
        else:
            g = G.Cylinder.Define(s, name)
            g.CreateRadiusAttr(d[0] * 0.001)
            g.CreateHeightAttr(d[1] * 0.001)
            g.CreateAxisAttr(axis)
            sc = None
        xyz = np.array(pos) * 0.001 + (np.array([0.48, 0, 0.24]) if not target else 0.0)
        g.AddTranslateOp().Set(Gf.Vec3d(*xyz))
        if rot:
            g.AddRotateZOp().Set(float(rot))
        if sc is not None:
            g.AddScaleOp().Set(Gf.Vec3f(*map(float, sc)))
        g.CreateDisplayColorAttr([col])
        if phys:
            P.CollisionAPI.Apply(g.GetPrim())
            X.PhysxCollisionAPI.Apply(g.GetPrim()).CreateContactOffsetAttr(0.00005)
        if rad:
            g.CreateVisibilityAttr("invisible")
            mesh = G.Mesh.Define(s, name + "Round")
            pts = []
            faces = []
            for i in range(3):
                for sign in [-1, 1]:
                    u = (i + 1) % 3
                    v = (i + 2) % 3
                    base = len(pts)
                    for h in range(10):
                        for k in range(10):
                            a = np.zeros(3)
                            a[i] = sign * d[i] / 2
                            for j, ind in [(u, h), (v, k)]:
                                a[j] = (-1 if ind < 5 else 1) * (
                                    d[j] / 2 - rad * min(ind, 9 - ind) / 4
                                )
                            b = np.clip(
                                a, -np.array(d) / 2 + rad, np.array(d) / 2 - rad
                            )
                            pts.append(
                                tuple(
                                    (b + rad * (a - b) / np.linalg.norm(a - b)) * 0.001
                                )
                            )
                            if h * k:
                                z = base + h * 10 + k
                                faces.extend([z - 11, z - 1, z, z - 10][::sign])
            mesh.CreatePointsAttr(pts)
            mesh.CreateFaceVertexCountsAttr([4] * (len(faces) // 4))
            mesh.CreateFaceVertexIndicesAttr(faces)
            mesh.CreateSubdivisionSchemeAttr("none")
            mesh.AddTranslateOp().Set(Gf.Vec3d(*xyz))
            mesh.CreateDisplayColorAttr([col])
        return g

    def cyl(p, r, h, col, **kw):
        return shape(p, (r, h), col, "cyl", **kw)

    def ring(x, y, z, r1, r2, h, col, n=36, **kw):
        for m in range(n):
            a = math.tau * m / n
            r = (r1 + r2) / 2
            shape(
                (x + r * math.cos(a), y + r * math.sin(a), z),
                (r2 - r1, 2 * r2 * math.tan(math.pi / n), h),
                col,
                rot=360 * m / n,
                **kw,
            )

    def screw(x, y, z, r=4):
        cyl((x, y, z), r, 0.7, steel)
        for a in (0, 90):
            shape((x, y, z + 0.38), (1.2 * r, 0.18 * r, 0.12), black, rot=a + 25)

    def walls(xsize, ysize, slot, depth, col, rr=0):
        for j in (-1, 1):
            shape(
                (0, j * (ysize + slot) / 4, -depth / 2),
                (xsize, (ysize - slot) / 2, depth),
                col,
                phys=True,
                rad=rr,
                part="front" if j < 0 else "rear",
            )

    def hole(xsize, ysize, w, h, col):
        walls(xsize, ysize, w, h, col)
        for j in (-1, 1):
            shape(
                (j * (xsize + w) / 4, 0, -h / 2),
                ((xsize - w) / 2, w, h),
                col,
                phys=True,
            )

    if t == "H1":
        fabric = (0.075, 0.285, 0.275)
        shape((0, 0, -162), (444, 474, 68), dark, rad=19)
        walls(400, 442, 8, 126, fabric, 16)
        for sign in [-1, 1]:
            shape((0, sign * 247, -62), (425, 52, 221), (0.045, 0.18, 0.18), rad=21)
            for y in [sign * 6, sign * 219]:
                cyl((0, y, -18), 2, 371, (0.015, 0.107, 0.103), axis="X")
            for x in [-150, 150]:
                cyl((x, sign * 184, -218), 19, 44, (0.20, 0.09, 0.04))
        shape((179, 0, 36), (82, 444, 205), (0.065, 0.24, 0.23), rad=35)
        for j in [-1, 1]:
            shape((111, j * 111, 52), (62, 208, 169), fabric, rad=27)
        shape((70, 135, 55), (42, 125, 129), (0.89, 0.46, 0.119), rad=18)
        cyl((0, 0, 0), 12, 2.3, gold, axis="Y", target=True, phys=True)
        cyl((0, -1.18, 0), 10, 0.18, (0.62, 0.26, 0.025), axis="Y", target=True)
        cyl((0, -1.31, 0), 8.7, 0.18, gold, axis="Y", target=True)
        shape((0, -1.5, 0), (2, 0.3, 10), cream, target=True)
        shape((0, -1.5, -5), (6, 0.3, 1), cream, target=True)
        shape((0, 0, -48), (70, 7, 4), dark)
    elif t == "H2":
        shape((0, 0, -132), (310, 222, 216), (0.48, 0.28, 0.14), rad=6)
        shape((0, 0, -241), (318, 232, 10), dark)
        shape((39, 0, -16), (184, 54, 16), black, rad=7)
        walls(67, 52, 16.4, 17, graphite, 1.1)
        for x, sz in [(-38, 10), (82, 97)]:
            shape((x, 0, -8.5), (sz, 52, 17), graphite, phys=True, rad=3)
        shape((0, 0, -17), (66, 16, 2), black)
        for j in range(6):
            shape((86 + j * 4, 0, 0.12), (1.6, 34, 0.25), black)
        for y in [-18, 18]:
            screw(114, y, 0.05, 2.2)
        shape((64, 0, 0.2), (38, 31, 0.5), black)
        for x in range(51, 78, 2):
            shape((x, 0, 0.55), (0.4 + (x % 3) * 0.25, 16, 0.16), silver)
        for j in range(5):
            cyl((-30 + j * 1.25, 0, -8), 5, 0.54, silver, axis="X")
        cyl((0, 0, 0), 7.15, 49, black, target=True, phys=True, axis="X")
        cyl((15, 0, 0), 7.21, 18.7, gold, target=True, axis="X")
        cyl((24.9, 0, 0), 2.8, 1.2, silver, target=True, axis="X")
        for j in [0, 90]:
            shape((14, 0, 7.26), (6, 1, 0.2), white, target=True, rot=j)
        shape((-16, 0, 7.2), (5, 1, 0.2), white, target=True)
        shape((24, 71, -21), (91, 47, 6), graphite, rad=2)
        for j in [-1, 1]:
            shape((24, 71 + j * 19, -17.4), (85, 1, 1.4), black)
    elif t == "H3":
        shape((0, 0, -144), (300, 254, 192), (0.36, 0.22, 0.145), rad=7)
        shape((23, 13, -29), (198, 140, 38), white, rad=10)
        shape((23, 13, -16), (196, 141, 6), graphite, rad=2)
        hole(192, 135, 5, 12, white)
        ring(0, 0, 0.1, 2.6, 5, 0.3, graphite, 20)
        cyl((0, 0, 0), 2, 2, orange, target=True, phys=True)
        for x in [-75, 75]:
            cyl((x, 67, 38), 5.2, 122, white)
            cyl((x, 67, 100), 4, 3, silver)
            cyl((x, 67, -1), 7.5, 13, steel)
        for i in range(13):
            for j in [-1, 1]:
                shape((j * (23 + i * 5), 18, 0.2), (2.2, 51, 0.46), (0.29, 0.35, 0.39))
        for j in range(6):
            cyl((-25 + j * 10, -52, 0.25), 1.6, 0.65, (0.02, 0.72, 0.31))
        for j in range(4):
            shape((j * 18 - 15, -57.6, -30), (16, 1.2, 13), black)
            shape((j * 18 - 15, -58.3, -30), (12, 0.8, 9), gold)
    else:
        shape((0, 0, -162), (347, 264, 156), (0.036, 0.103, 0.16), rad=7)
        shape((0, 0, -92), (353, 266, 16), black)
        shape((0, 0, -62), (340, 254, 46), steel, rad=4)
        for x in [-151, 151]:
            for y in [-105, 105]:
                screw(x, y, -39, 7)
        if t == "I1":
            walls(284, 196, 9, 18, steel)
            for j in [-1, 1]:
                shape(
                    (0, j * 55, -28.5),
                    (284, 86, 21),
                    graphite,
                    phys=True,
                    part="front" if j < 0 else "rear",
                )
                for yy in [38, 72]:
                    shape((0, j * yy, 0.1), (284, 6, 0.2), black)
                for xx in [-126, 126]:
                    screw(xx, 85 * j, 0, 5)
            shape((0, 0, -34), (284, 24, 10), black, phys=True)
            ring(0, 0, 0, 5.3, 9.8, 2.1, gold, 24, target=True, phys=True)
        elif t == "I2":
            hole(218, 134, 12, 19, steel)
            shape((0, 0, -29), (219, 135, 20), graphite)
            ring(0, 0, 0.25, 6.2, 9, 0.52, black, 28)
            cyl((0, 0, -3), 5.65, 4, gold, target=True, phys=True)
            for j in [-1, 1]:
                shape((0, j * 2.55, 0), (8.6, 3.5, 2), gold, target=True, phys=True)
            cyl((0, 0, -14), 3, 20, silver, target=True)
            for x in [-86, 86]:
                for y in [-46, 46]:
                    screw(x, y, 0, 6)
        elif t == "I3":
            hole(158, 115, 10, 23, graphite)
            shape((0, 0, -31), (163, 119, 16), steel)
            ring(0, 0, 0.1, 5.1, 15, 0.3, silver)
            ring(0, 0, 0.32, 12.2, 13, 0.2, black)
            cyl((0, 0, -10), 4, 21, gold, target=True, phys=True)
            cyl((0, 0, 0.56), 2.9, 0.14, (0.66, 0.31, 0.05), target=True)
            for x in [-56, 56]:
                for y in [-36, 36]:
                    screw(x, y, 0, 5)
            for x in [-108, 108]:
                shape((x, 0, -23), (25, 105, 32), (0.03, 0.19, 0.34), rad=3)
                for y in [-33, 33]:
                    cyl((x, y, -5), 6, 6, silver)
        for j in range(11):
            shape((-134 + 26 * j, -132.5, -129), (14, 1, 20), gold, rot=0)
