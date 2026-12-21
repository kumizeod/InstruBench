from pathlib import Path
import math
import numpy as np
import omni.usd
from pxr import Gf, UsdPhysics as P, PhysxSchema as X, PhysicsSchemaTools as PT
from omni.physx import get_physx_simulation_interface
from isaacsim.core.utils.stage import open_stage, is_stage_loading
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation, RigidPrim
from isaacsim.core.api.objects import DynamicCuboid
from isaacsim.core.utils.types import ArticulationAction
from scipy.spatial.transform import Rotation as R
from tasks import TASKS, ASSETS, HOLD, setup, score
from mechanism import Door, support


def quat(q):
    return R.from_quat(q[[1, 2, 3, 0]])


def arr(x):
    return np.array([x], dtype=np.float32)


def limit(v, n):
    return v * min(1, n / max(np.linalg.norm(v), 1e-12))


def tube_colliders(stage):
    # Use faceted convex cylinders so 5.1 can resolve faces for triangle-mesh contact reports.
    from pxr import UsdGeom as G

    for part in ("Barrel", "Cap"):
        src = G.Cylinder(stage.GetPrimAtPath("/World/Tube01/" + part))
        h = src.GetHeightAttr().Get() / 2
        r = src.GetRadiusAttr().Get()
        z0 = src.GetPrim().GetAttribute("xformOp:translate").Get()[2]
        n = 48
        m = G.Mesh.Define(stage, "/World/Tube01/" + part + "Hull")
        m.CreatePointsAttr(
            [
                (r * math.cos(i * math.tau / n), r * math.sin(i * math.tau / n), z0 + z)
                for z in (-h, h)
                for i in range(n)
            ]
        )
        m.CreateSubdivisionSchemeAttr("none")
        m.CreateVisibilityAttr("invisible")
        m.CreateFaceVertexCountsAttr([n, n] + [4] * n)
        m.CreateFaceVertexIndicesAttr(
            list(reversed(range(n)))
            + list(range(n, n * 2))
            + [j for i in range(n) for j in (i, (i + 1) % n, n + (i + 1) % n, n + i)]
        )
        P.CollisionAPI.Apply(m.GetPrim())
        P.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr("convexHull")
        X.PhysxCollisionAPI.Apply(m.GetPrim()).CreateContactOffsetAttr(0.000035)
        src.GetPrim().SetActive(False)


class Env:
    def __init__(self, app, gui=False):
        self.app = app
        self.gui = gui
        self.world = None

    def close(self):
        if self.world:
            self.sub = None
            self.world.stop()
            self.world.clear_all_callbacks()
            World.clear_instance()
            self.world = None

    def reset(self, task, seed=0):
        self.close()
        self.t = task
        dev, _, self.horizon = TASKS[task]
        self.cfg = setup(task, seed)
        self.seed = seed
        self.hz = 480 if dev == "ct" else 240
        self.step_count = self.streak = self.click = 0
        self.done = False
        self.cmd = np.zeros(2 if task == "stage" else 1)
        self.lead = 0.0
        self.held = task in ["insert", "plate"]
        self.opening = False
        self.picked_outside = self.entered = False
        self.obj = self.arm = self.door = self.sub = None
        self.contacts = set()
        file = Path(__file__).parent / "assets" / ASSETS[dev]
        if not open_stage(str(file.resolve())):
            raise RuntimeError(str(file))
        while is_stage_loading():
            self.app.update()
        s = self.stage = omni.usd.get_context().get_stage()
        tube = task in ("insert", "remove")
        if dev == "ct" and task != "door":
            rad = math.radians(-64.475) / 2
            s.GetPrimAtPath("/World/Door").GetAttribute("xformOp:orient").Set(
                Gf.Quatf(math.cos(rad), math.sin(rad), 0, 0)
            )
            P.DriveAPI.Get(
                s.GetPrimAtPath("/World/Hinge"), "angular"
            ).GetTargetPositionAttr().Set(-64.475)
            support(s, 64.475)
        if tube:
            tube_colliders(s)
            s.GetPrimAtPath("/World/RotorLid").SetActive(False)
            slot = s.GetPrimAtPath(
                "/World/Instrument/Rotor/Slots/S%02d" % self.cfg["slot"]
            )
            q = slot.GetAttribute("xformOp:orient").Get()
            origin = np.array(slot.GetAttribute("xformOp:translate").Get()) * 1000
            self.axis = R.from_quat([*q.GetImaginary(), q.GetReal()]).apply([0, 0, 1])
            obj = s.GetPrimAtPath("/World/Tube01")
            self.cfg.update(
                origin_mm=origin.tolist(),
                axis=self.axis.tolist(),
                goal_mm=(origin + self.axis * (76 if task == "remove" else 0)).tolist(),
            )
            obj.GetAttribute("xformOp:orient").Set(q)
            obj.GetAttribute("xformOp:translate").Set(
                Gf.Vec3d(
                    *(
                        (
                            origin
                            + self.axis
                            * (
                                self.cfg["start_distance_mm"]
                                if task == "insert"
                                else 0.05
                            )
                            + (
                                np.cross([0, 0, 1], self.axis)
                                * self.cfg["offset_mm"]
                                * 2
                                if task == "insert"
                                else 0
                            )
                        )
                        / 1000
                    )
                )
            )
        if task == "stage":
            s.GetPrimAtPath("/World/Plate").SetActive(False)
        if task == "plate":
            s.GetPrimAtPath("/World/Plate").GetAttribute("xformOp:translate").Set(
                Gf.Vec3d(*(np.array(self.cfg["start_mm"]) / 1000))
            )
        w = self.world = World(
            physics_dt=1 / self.hz, rendering_dt=1 / 60, stage_units_in_meters=1
        )
        add = w.scene.add
        if task == "door":
            db = add(RigidPrim("/World/Door", name="door"))
        if task in ["stage", "plate", "lid", "pan"]:
            self.arm = add(
                SingleArticulation(
                    dict(
                        mi="/World/XY",
                        ct="/World/RotorLid",
                        bce="/World/Device/Links/chassis",
                    )[dev],
                    name="arm",
                )
            )
        if task == "pan":
            DynamicCuboid(
                "/World/Weight",
                position=np.array(self.cfg["start_mm"]) / 1000,
                size=0.020,
                mass=0.010,
                color=np.array([0.8, 0.44, 0.1]),
            )
        if tube or task in ("plate", "pan"):
            self.path = "/World/" + dict(ct="Tube01", mi="Plate", bce="Weight")[dev]
            obj = s.GetPrimAtPath(self.path)
            X.PhysxContactReportAPI.Apply(obj).CreateThresholdAttr(0.0)
            X.PhysxRigidBodyAPI.Apply(obj).CreateSleepThresholdAttr(0.0)
            self.obj = add(RigidPrim(self.path, name="object"))
            self.sub = get_physx_simulation_interface().subscribe_contact_report_events(
                self.contact
            )
        w.reset()
        if task == "door":
            self.door = Door(s, db)
        if task == "pan":
            self.arm.get_articulation_controller().set_gains(
                kps=np.full(3, 8000.0), kds=np.full(3, 110.0)
            )
            self.slides = np.zeros(len(self.arm.dof_names))
            self.right = self.arm.dof_names.index("right_door_slide")
            self.arm.set_joint_positions(self.slides)
            self.arm.apply_action(ArticulationAction(joint_positions=self.slides))
        if task in ("stage", "lid"):
            self.ids = np.array(
                [
                    self.arm.dof_names.index(k)
                    for k in (
                        ["LowerXTurn", "UpperYTurn"] if task == "stage" else ["Turn"]
                    )
                ]
            )
        if self.obj:
            self.mass = float(self.obj.get_masses()[0])
            self.inertia = self.obj.get_inertias()[0].reshape(3, 3)
            self.target, self.attitude = self.pose()
        if self.gui:
            from omni.kit.viewport.utility import get_active_viewport

            get_active_viewport().camera_path = (
                "/World/"
                + dict(
                    door="Front",
                    lid="Detail",
                    insert="Seat",
                    remove="Seat",
                    plate="Fit",
                    stage="Overview",
                    pan="Overview",
                )[task]
            )
        self.advance(72 if task == "remove" else 12)
        return self.observe()

    def contact(self, headers, data):
        for h in headers:
            if not h.num_contact_data:
                continue
            names = [str(PT.intToSdfPath(k)) for k in (h.collider0, h.collider1)]
            if any(p.startswith(self.path + "/") or p == self.path for p in names):
                if any(
                    np.linalg.norm(data[i].impulse) > 1e-10
                    for i in range(
                        h.contact_data_offset,
                        h.contact_data_offset + h.num_contact_data,
                    )
                ):
                    self.contacts.update(
                        p for p in names if not p.startswith(self.path)
                    )

    def pose(self):
        p, q = self.obj.get_world_poses()
        return p[0].astype(float) * 1000, quat(q[0])

    def grasp(self):
        p, r = self.pose()
        v = self.obj.get_velocities()[0]
        acc = (self.target - p) * 0.001 * 85**2 - 165 * v[:3] + [0, 0, 9.81]
        alpha = (self.attitude * r.inv()).as_rotvec() * 55**2 - 105 * v[3:]
        torque = r.apply(self.inertia @ r.inv().apply(limit(alpha, 400)))
        self.obj.apply_forces_and_torques_at_pos(
            forces=arr(self.mass * limit(acc, 45)), torques=arr(torque)
        )

    def advance(self, n, goal=None):
        self.contacts.clear()
        for _ in range(n):
            if self.door:
                self.door.step(1 / self.hz)
            if self.t == "pan" and self.opening:
                self.slides[self.right] = min(
                    0.138, self.slides[self.right] + 0.14 / self.hz
                )
                self.arm.apply_action(ArticulationAction(joint_positions=self.slides))
                self.opening = self.slides[self.right] < 0.138
            if self.held:
                if goal is not None:
                    self.target += limit(goal - self.target, 72 / self.hz)
                self.grasp()
            if self.t in ("stage", "lid") and goal is not None:
                self.cmd += np.clip(
                    goal - self.cmd,
                    -(240 if self.t == "stage" else 360) / self.hz,
                    (240 if self.t == "stage" else 360) / self.hz,
                )
                self.arm.apply_action(
                    ArticulationAction(
                        joint_indices=self.ids, joint_positions=np.deg2rad(self.cmd)
                    )
                )
            self.world.step(render=False)
        if self.t == "pan" and self.held and self.picked_outside:
            x, y, z = self.pose()[0]
            if abs(x) < 65 and abs(y - 49) < 55 and 110 < z < 230:
                self.entered = True
        if self.gui:
            if self.door:
                support(self.stage, self.door.angle)
            self.world.render()

    def observe(self):
        t = self.t
        o = dict(task=t, seed=self.seed, step=self.step_count, **self.cfg)
        if self.door:
            o.update(
                clicked=self.click, state=self.door.state, angle_deg=self.door.angle
            )
        if self.arm:
            q = dict(
                zip(self.arm.dof_names, self.arm.get_joint_positions().astype(float))
            )
            if t == "pan":
                o["doors_mm"] = {k: v * 1000 for k, v in q.items()}
            if t == "stage":
                o.update(
                    knobs_deg=np.rad2deg([q["LowerXTurn"], q["UpperYTurn"]]).tolist(),
                    xy_mm=[1000 * q["SlideX"], 1000 * q["SlideY"]],
                )
            if t == "lid":
                turns = q["Turn"] / math.tau
                lift = q["Lift"] * 1000
                self.lead = max(self.lead, abs(lift - turns * 2))
                o.update(turns=turns, lift_mm=lift, lead_error_mm=self.lead)
        if self.obj:
            p, r = self.pose()
            v = self.obj.get_velocities()[0]
            z = r.apply([0, 0, 1])
            ref = self.axis if t in ("insert", "remove") else np.array([0, 0, 1])
            expected = dict(
                insert="/Instrument/Rotor/",
                remove="/Instrument/Rotor/",
                pan="/weighing_pan/",
                plate="/Pocket/Shelf",
            )[t]
            o.update(
                held=self.held,
                xyz_mm=p.tolist(),
                delta_mm=(p - self.cfg["goal_mm"]).tolist(),
                tilt_deg=math.degrees(math.acos(np.clip(z @ ref, -1, 1))),
                yaw_deg=r.as_euler("xyz", degrees=True)[2],
                speed_mm_s=float(np.linalg.norm(v[:3]) * 1000),
                spin_deg_s=float(np.rad2deg(np.linalg.norm(v[3:]))),
                contacts=sorted(self.contacts),
                supported=any(expected in k for k in self.contacts),
            )
            if t == "pan":
                o.update(picked_outside=self.picked_outside, entered=self.entered)
            if t in ("insert", "remove"):
                d = p - self.cfg["origin_mm"]
                o.update(
                    axial_mm=d @ ref,
                    radial_mm=np.linalg.norm(d - ref * (d @ ref)),
                    bottom_mm=p[2] - 43.75 * z[2] - 6.25,
                )
        return o

    def step(self, action):
        if self.done:
            raise RuntimeError("reset required")
        t = self.t
        goal = None
        allowed = dict(
            door=["click"],
            lid=["turns"],
            stage=["knobs_deg"],
            remove=["move_mm"],
            insert=["move_mm", "release"],
            plate=["move_mm", "release"],
            pan=["open_right", "grasp", "move_mm", "release"],
        )
        if (
            not isinstance(action, dict)
            or len(action) > 1
            or not set(action) <= set(allowed[t])
        ):
            raise ValueError(action)
        if action:
            k, val = next(iter(action.items()))
            if k == "click":
                if type(val) != int or val not in range(1, 7):
                    raise ValueError(action)
                if not self.click:
                    self.click = val
                    if val == 4:
                        self.door.release()
            elif k == "open_right":
                if val is not True or self.held:
                    raise ValueError(action)
                self.opening = True
            elif k == "grasp":
                p, r = self.pose()
                if (
                    val is not True
                    or self.picked_outside
                    or p[0] < 160
                    or abs(p[2] - 10) > 0.5
                    or "/World/Table" not in self.contacts
                ):
                    raise ValueError(
                        "grasp requires a block resting outside on the table"
                    )
                self.target, self.attitude = p, r
                self.picked_outside = self.held = True
            elif k == "release":
                if val is not True:
                    raise ValueError(action)
                self.held = False
            else:
                goal = np.asarray(val, dtype=float)
                if (
                    not np.all(np.isfinite(goal))
                    or goal.shape != dict(move_mm=(3,), turns=(), knobs_deg=(2,))[k]
                ):
                    raise ValueError(action)
                if k == "turns":
                    goal = np.array([360 * np.clip(goal, 0, 3.5)])
                elif k == "knobs_deg":
                    goal = np.clip(goal, -150, 150)
                elif not self.held:
                    if t != "remove":
                        raise ValueError("released")
                    self.held = True
        self.advance(self.hz // 20, goal)
        self.step_count += 1
        o = self.observe()
        failed = score(t, o)
        self.streak = 0 if failed else self.streak + 1
        success = self.streak >= HOLD
        self.done = success or self.step_count >= self.horizon
        return o, int(success), self.done, dict(failed=failed, stable_steps=self.streak)
