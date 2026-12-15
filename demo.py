"""Synthetic calibration fixture. No real site data."""

from capture import *
import sys

root = Path(sys.argv[1] if len(sys.argv) > 1 else "fixture")
src = root / "photos"
src.mkdir(parents=True, exist_ok=True)
c = dict(
    resolution=[1080, 760],
    K=[[1000, 0, 540], [0, 1000, 380], [0, 0, 1]],
    tag_m=0.105,
    tags={
        "0": [-0.41, -0.31],
        "1": [0.41, -0.31],
        "2": [0.41, 0.31],
        "3": [-0.41, 0.31],
    },
    table=[1.65, 0.98, 0.05],
    voxel_m=0.006,
    objects=[
        dict(
            id="Meter",
            description="single light gray benchtop measurement instrument with teal front and dark display, including its upper housing",
            bounds=[[-0.28, -0.26, 0], [0.28, 0.26, 0.4]],
        )
    ],
    robot=dict(
        asset="arm.urdf", xyz=[-0.58, 0.12, 0], rpy=[0, 0, 0], trajectory="joints.csv"
    ),
)
from fixture_arm import make

make(root / "test.usda")
c["robot"]["asset"] = "test.usda"
c.update(holdout=["view007"])
c["objects"][0].update(
    bounds=[[-0.198, -0.166, 0], [0.198, 0.166, 0.278]],
    check_size_m=[0.396, 0.332, 0.278],
)
save(root / "cell.json", c)
for i, angle in enumerate([0, 55, 110, 160, 205, 255, 305, 335]):
    a = np.deg2rad(angle)
    eye = np.array([1.2 * np.sin(a), -1.2 * np.cos(a), 0.78 + 0.24 * (i % 2)])
    z = np.array([0, 0, 0.09]) - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1])
    x /= np.linalg.norm(x)
    R = np.array([x, np.cross(z, x), z])

    def uv(pts):
        p = (np.array(pts) - eye) @ R.T @ np.array(c["K"]).T
        return (p[:, :2] / p[:, 2:]).astype(np.float32)

    im = np.full((760, 1080, 3), [180, 177, 170], np.uint8)
    mask = np.zeros(im.shape[:2], np.uint8)

    def paint(pts, col):
        p = np.rint(uv(pts)).astype(np.int32)
        cv.fillConvexPoly(im, p, col, cv.LINE_AA)
        cv.fillConvexPoly(mask, p, 255)

    for k, ps in markers(c).items():
        tile = cv.copyMakeBorder(
            cv.aruco.generateImageMarker(D, k, 300),
            42,
            42,
            42,
            42,
            cv.BORDER_CONSTANT,
            value=255,
        )
        H = cv.getPerspectiveTransform(
            np.float32([[42, 42], [342, 42], [342, 342], [42, 342]]), uv(ps)
        )
        cv.warpPerspective(
            cv.cvtColor(tile, cv.COLOR_GRAY2BGR),
            H,
            (1080, 760),
            dst=im,
            borderMode=cv.BORDER_TRANSPARENT,
        )

    def box(w, d, b, t):
        corners = np.array([[-w, -d], [w, -d], [w, d], [-w, d]])
        for j in range(4):
            p, q = corners[j - 1], corners[j]
            if (p + q) @ (eye[:2] - p) > 0:
                paint(
                    [[*p, b], [*q, b], [*q, t], [*p, t]],
                    [(193, 187, 181), (158, 117, 28), (202, 197, 189), (180, 172, 163)][
                        j
                    ],
                )
        paint([[*p, t] for p in corners], (241, 240, 233))

    box(0.198, 0.166, 0, 0.206)
    box(0.173, 0.143, 0.206, 0.278)

    def front(x1, x2, z1, z2, col):
        paint(
            [[x, -0.166, z] for x, z in [(x1, z1), (x2, z1), (x2, z2), (x1, z2)]], col
        )

    if eye[1] < -0.166:
        front(-0.16, 0.05, 0.048, 0.17, (52, 40, 30))
        for j in range(4):
            front(
                -0.14,
                -0.045 + j * 0.018,
                0.07 + j * 0.022,
                0.075 + j * 0.022,
                (185, 223, 120),
            )
        for j in range(3):
            front(0.089, 0.143, 0.055 + j * 0.038, 0.078 + j * 0.038, (220, 225, 222))
    cv.imwrite(str(src / f"{i}.png"), im)
    ref = root / "truth"
    ref.mkdir(exist_ok=True)
    cv.imwrite(str(ref / f"view{i:03}_Meter.png"), mask)
links = []
joints = []
for j, (size, pos) in enumerate(
    [
        (".15 .15 .16", "0 0 .08"),
        (".085 .085 .32", "0 0 .16"),
        (".28 .07 .07", ".14 0 0"),
        (".19 .06 .06", ".095 0 0"),
    ]
):
    g = f'<origin xyz="{pos}"/><geometry><box size="{size}"/></geometry>'
    links.append(
        f'<link name="link{j}"><visual>{g}<material name="shell{j}"><color rgba=".74 .8 .85 1"/></material></visual><collision>{g}</collision><inertial><origin xyz="{pos}"/><mass value="1"/><inertia ixx=".01" iyy=".01" izz=".01" ixy="0" ixz="0" iyz="0"/></inertial></link>'
    )
    if j:
        axis = "0 0 1" if j == 1 else "0 1 0"
        xyz = ["", "0 0 .16", "0 0 .32", ".28 0 0"][j]
        joints.append(
            f'<joint name="j{j}" type="revolute"><parent link="link{j - 1}"/><child link="link{j}"/><origin xyz="{xyz}"/><axis xyz="{axis}"/><limit lower="-2" upper="2" effort="70" velocity="2"/></joint>'
        )
(root / "arm.urdf").write_text(
    '<robot name="test_arm">' + "".join(links + joints) + "</robot>"
)
t = np.arange(121) / 30
np.savetxt(
    root / "joints.csv",
    np.c_[t, 0.6 * np.sin(t), -0.4 + 0.15 * np.sin(2 * t), 0.5 + 0.15 * np.cos(t)],
    delimiter=",",
    header="timestamp,j1,j2,j3",
    comments="",
)
out = root / "registered"
out.mkdir(exist_ok=True)
frames = prepare(src, c, out)
print(len(frames), flush=True)
if "--astra" in sys.argv:
    astra(out.resolve(), frames, c["objects"])
