"""
Bin-picking cell for the examples, after the "clutter clearing" demo of
lecture 5 (Bin Picking) of MIT's Robotic Manipulation course
(https://manipulation.csail.mit.edu/clutter.html), rebuilt with pydrake only.

A KUKA iiwa with a Schunk WSG gripper stands between two bins.  Random YCB
objects are dropped into bin A; six depth cameras (three per bin) look into
the bins.  On request, a GraspSelector turns the camera images into point
clouds and samples antipodal grasps in both bins.

The *orchestrator* (a state machine or a behaviour tree, see the examples)
decides everything else:

    orchestrator.X_target      (RigidTransform)  -> IK + joint-space move -> iiwa joint PD
    orchestrator.gripper_cmd   (float, m)        -> WSG position controller
    orchestrator.scan_request  (int)             -> GraspSelector: scan when it grows

and it gets back

    X_WE            measured grasp point (between the fingertip pads)
    gripper_width   measured finger opening [m]
    scan_done       the scan_request the grasps below belong to
    grasp_A, cost_A best grasp (pose of E) in bin A and its cost (inf = none)
    grasp_B, cost_B the same for bin B

Frames: W = world, G = WSG body, E = grasp point between the fingertip pads
with z_E pointing out of the gripper (the approach direction).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from pydrake.common import RandomGenerator
from pydrake.common.value import AbstractValue
from pydrake.geometry import (
    AddCompliantHydroelasticProperties,
    AddContactMaterial,
    AddRigidHydroelasticProperties,
    ProximityProperties,
    RoleAssign,
    Box,
    ClippingRange,
    Cylinder,
    DepthRange,
    DepthRenderCamera,
    MakeRenderEngineVtk,
    Meshcat,
    MeshcatVisualizer,
    MeshcatVisualizerParams,
    RenderCameraCore,
    RenderEngineVtkParams,
    Rgba,
    Role,
    Sphere,
)
from pydrake.manipulation import (
    MakeMultibodyStateToWsgStateSystem,
    SchunkWsgPositionController,
)
from pydrake.math import RigidTransform, RollPitchYaw, RotationMatrix
from pydrake.multibody.inverse_kinematics import InverseKinematics
from pydrake.solvers import Solve
from pydrake.multibody.math import SpatialVelocity
from pydrake.multibody.parsing import Parser
from pydrake.multibody.plant import (
    AddMultibodyPlantSceneGraph,
    CoulombFriction,
    MultibodyPlant,
)
from pydrake.multibody.tree import FixedOffsetFrame, JointActuatorIndex, PdControllerGains
from pydrake.perception import BaseField, Concatenate, DepthImageToPointCloud, Fields, PointCloud
from pydrake.math import UniformlyRandomRotationMatrix
from pydrake.systems.framework import DiagramBuilder, LeafSystem
from pydrake.systems.primitives import (
    ConstantValueSource,
    Demultiplexer,
    StateInterpolatorWithDiscreteDerivative,
)
from pydrake.systems.sensors import CameraInfo, PixelType, RgbdSensor

IIWA_URL = "package://drake_models/iiwa_description/sdf/iiwa14_no_collision.sdf"
WSG_URL = "package://drake_models/wsg_50_description/sdf/schunk_wsg_50_with_tip.sdf"
BIN_URL = "package://drake_models/manipulation_station/bin.sdf"
YCB = [  # as in the course; the cracker box is left out ("just too big")
    "004_sugar_box",
    "005_tomato_soup_can",
    "006_mustard_bottle",
    "009_gelatin_box",
    "010_potted_meat_can",
]

# iiwa link 7 -> WSG body (as in Drake's manipulation station)
X_7G = RigidTransform(RollPitchYaw(np.pi / 2, 0, np.pi / 2), [0, 0, 0.114])
# WSG body -> grasp point E between the fingertip pads, z_E along the fingers
X_GE = RigidTransform(RotationMatrix.MakeXRotation(-np.pi / 2), [0, 0.108, 0])
X_EG = X_GE.inverse()

Q_HOME = np.array([-0.8, 0.1, 0.0, -1.6, 0.0, 1.45, 0.0])  # between the bins
WSG_OPEN = 0.107

# bin poses (bin_base frame = centre of the floor)
BINS = {
    "A": RigidTransform(RollPitchYaw(0, 0, np.pi / 2), [0.50, 0.05, 0.0]),
    "B": RigidTransform(RollPitchYaw(0, 0, 0), [0.05, -0.55, 0.0]),
}
# floor inside the walls (bin frame); x stops short of the slanted wall, as in the course
BIN_INTERIOR = ((-0.185, 0.11), (-0.255, 0.255))  # 1 cm inside the walls
BIN_HEIGHT = 0.21
SHOULDER = np.array([0.0, 0.0, 0.36])  # iiwa joint 2


def _look_at(eye, target) -> RigidTransform:
    """Camera pose (Drake convention: z forward, y down) looking at target."""
    z = np.asarray(target, float) - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return RigidTransform(RotationMatrix(np.column_stack((x, y, z))), eye)


def camera_poses() -> dict[str, list[RigidTransform]]:
    """Three cameras per bin, on the side away from the robot."""
    out = {}
    for name, X_WB in BINS.items():
        c = X_WB.translation()
        away = np.arctan2(c[1], c[0])  # direction from the robot to the bin
        poses = []
        for da in (0.0, 1.9, -1.9):
            a = away + da
            eye = c + [0.55 * np.cos(a), 0.55 * np.sin(a), 0.55]
            poses.append(_look_at(eye, c + [0, 0, 0.05]))
        out[name] = poses
    return out


# =============================================================================
# Arm: inverse kinematics for a target pose of the grasp frame E
# =============================================================================
PREGRASP = RigidTransform([0, 0, -0.12])  # back off along the approach direction


class ArmIk:
    """Full IK (joint limits, SNOPT) for a pose of E, staying close to a seed."""

    def __init__(self):
        self.plant, self.frame_E = _control_plant()
        self._context = self.plant.CreateDefaultContext()

    def solve(self, X_WE: RigidTransform, q_seed, pos_tol=1e-3, rot_tol=0.01):
        ik = InverseKinematics(self.plant, self._context, with_joint_limits=True)
        q = ik.q()
        p = X_WE.translation()
        ik.AddPositionConstraint(
            self.frame_E, [0, 0, 0], self.plant.world_frame(), p - pos_tol, p + pos_tol
        )
        ik.AddOrientationConstraint(
            self.frame_E, RotationMatrix(), self.plant.world_frame(), X_WE.rotation(), rot_tol
        )
        prog = ik.get_mutable_prog()
        prog.AddQuadraticErrorCost(np.eye(7), q_seed, q)
        prog.AddQuadraticErrorCost(0.3 * np.eye(7), Q_HOME, q)  # prefer a natural posture
        prog.SetInitialGuess(q, q_seed)
        result = Solve(prog)
        return result.is_success(), result.GetSolution(q)

    # exact first, then with a looser orientation, then a looser position
    RELAXATIONS = ((1e-3, 0.01), (1e-3, 0.35), (0.02, 0.7), (0.08, 0.7))

    def solve_closest(self, X_WE: RigidTransform, q_seed):
        """(exact?, q): the exact solution, else the closest relaxed one, else None."""
        for k, (pos_tol, rot_tol) in enumerate(self.RELAXATIONS):
            # the current posture may be awkward (redundant arm): also try from home
            for seed in (q_seed, Q_HOME):
                ok, q = self.solve(X_WE, seed, pos_tol, rot_tol)
                if ok:
                    return k == 0, q
        return False, None


class ArmController(LeafSystem):
    """X_target -> joint position command.

    Each time the target pose changes, IK finds joint positions for it (close
    to the current command); the command then moves there in joint space with
    the joints synchronised: the fastest one ramps up to ``max_speed`` and
    back down with ``max_accel`` (smooth, so a held object does not slip).  If the pose
    cannot be reached exactly, the arm goes as close as it can (looser
    orientation, then position); if even that fails it stays where it is and
    the orchestrator's timeouts deal with it.
    """

    def __init__(self, max_speed=1.0, max_accel=2.0, period=0.01):
        super().__init__()
        self._ik = ArmIk()
        self._vmax, self._amax, self._dt = max_speed, max_accel, period
        self._x = self.DeclareAbstractInputPort("X_target", AbstractValue.Make(RigidTransform()))
        self._q = self.DeclareDiscreteState(Q_HOME)
        self._goal = self.DeclareAbstractState(
            AbstractValue.Make({"X": None, "q": Q_HOME.copy(), "ok": True, "speed": 0.0})
        )
        self.DeclareVectorOutputPort(
            "q_command", 7, lambda c, o: o.SetFromVector(c.get_discrete_state(self._q).value())
        )
        self.DeclareVectorOutputPort(
            "ik_ok", 1, lambda c, o: o.SetFromVector([float(self._goal_of(c)["ok"])])
        )
        self.DeclarePeriodicUnrestrictedUpdateEvent(period, 0.0, self._update)

    def _goal_of(self, context):
        return context.get_abstract_state(int(self._goal)).get_value()

    def _update(self, context, state):
        goal = self._goal_of(context)
        q = context.get_discrete_state(self._q).value().copy()
        X = self._x.Eval(context)
        if goal["X"] is None or not X.IsNearlyEqualTo(goal["X"], 1e-9):
            ok, q_goal = self._ik.solve_closest(X, goal["q"])
            q_new = q_goal if q_goal is not None else q.copy()
            goal = {"X": X, "q": q_new, "ok": ok, "speed": goal["speed"]}
        # trapezoidal speed profile along the straight joint-space line to the goal
        delta = goal["q"] - q
        dist = np.max(np.abs(delta))  # of the joint that has furthest to go
        target = min(self._vmax, np.sqrt(2 * self._amax * dist))
        dv = self._amax * self._dt
        speed = float(np.clip(target, goal["speed"] - dv, goal["speed"] + dv))
        if dist > 1e-9:
            q = q + delta * min(1.0, speed * self._dt / dist)
        else:
            speed = 0.0
        state.get_mutable_abstract_state(int(self._goal)).set_value(goal | {"speed": speed})
        state.get_mutable_discrete_state(self._q).set_value(q)


# =============================================================================
# Grasp selection (port of manipulation/clutter.py: GraspCandidateCost and
# GenerateAntipodalGraspCandidate, plus a reachability check)
# =============================================================================
class _GraspModel:
    """Gripper (free body) + bins, used for collision checks of candidates."""

    def __init__(self):
        builder = DiagramBuilder()
        plant, scene_graph = AddMultibodyPlantSceneGraph(builder, 0.0)
        parser = Parser(plant)
        parser.SetAutoRenaming(True)
        self.wsg = parser.AddModelsFromUrl(WSG_URL)[0]
        for X in BINS.values():
            b = parser.AddModelsFromUrl(BIN_URL)[0]
            plant.WeldFrames(plant.world_frame(), plant.GetFrameByName("bin_base", b), X)
        plant.Finalize()
        self.plant, self.scene_graph = plant, scene_graph
        self.diagram = builder.Build()
        self.context = self.diagram.CreateDefaultContext()
        self.plant_context = plant.GetMyMutableContextFromRoot(self.context)
        self.sg_context = scene_graph.GetMyContextFromRoot(self.context)
        self.body = plant.GetBodyByName("body", self.wsg)
        # fingers wide open
        plant.GetJointByName("left_finger_sliding_joint", self.wsg).set_translation(
            self.plant_context, -0.055
        )
        plant.GetJointByName("right_finger_sliding_joint", self.wsg).set_translation(
            self.plant_context, 0.055
        )

    def query(self, X_WG):
        self.plant.SetFreeBodyPose(self.plant_context, self.body, X_WG)
        return self.scene_graph.get_query_output_port().Eval(self.sg_context)


# region between the fingertip pads, in the gripper body frame G
_FINGER_MIN = np.array([-0.05, 0.095, -0.01])
_FINGER_MAX = np.array([0.05, 0.12, 0.01])
# rough box around the whole gripper (G frame), to pre-select cloud points
_HAND_MIN = np.array([-0.1, -0.05, -0.05])
_HAND_MAX = np.array([0.1, 0.14, 0.05])


def _in_box(p, lo, hi):
    return np.all((p >= lo[:, None]) & (p <= hi[:, None]), axis=0)


def grasp_candidate_cost(model: _GraspModel, xyz, normals, X_WG, adjust=True):
    """Lower is better; inf = invalid.  May slide X_WG along x_G to centre the
    points between the fingers (returned)."""
    p_GC = X_WG.inverse() @ xyz
    between = _in_box(p_GC, _FINGER_MIN, _FINGER_MAX)
    if adjust and between.any():
        cx = (p_GC[0, between].min() + p_GC[0, between].max()) / 2.0
        X_WG = RigidTransform(X_WG.rotation(), X_WG @ np.array([cx, 0, 0]))
        p_GC = X_WG.inverse() @ xyz
        between = _in_box(p_GC, _FINGER_MIN, _FINGER_MAX)
    if between.sum() < 5:
        return np.inf, X_WG
    # cheap reach check (IK checks the best candidates properly later)
    p_W7 = (X_WG @ X_7G.inverse()).translation()
    if np.linalg.norm(p_W7 - SHOULDER) > 0.82 or p_W7[2] < 0.12:
        return np.inf, X_WG
    q = model.query(X_WG)
    if q.HasCollisions():  # gripper vs bins
        return np.inf, X_WG
    near = _in_box(p_GC, _HAND_MIN, _HAND_MAX)
    for p in xyz[:, near].T:  # gripper vs the cloud
        if q.ComputeSignedDistanceToPoint(p, threshold=0.0):
            return np.inf, X_WG
    n_GC = X_WG.rotation().inverse().matrix() @ normals[:, between]
    # stay close to vertical, reward normals along the finger axis (antipodal)
    cost = 20.0 * X_WG.rotation().matrix()[2, 1] - np.sum(n_GC[0, :] ** 2)
    return cost, X_WG


def antipodal_candidate(model: _GraspModel, xyz, normals, rng):
    """Random point, gripper x along its normal, try a few rolls about it."""
    i = rng.integers(0, xyz.shape[1])
    p_WS, n_WS = xyz[:, i], normals[:, i]
    Gx = n_WS
    y = np.array([0.0, 0.0, -1.0])
    if abs(np.dot(y, Gx)) > 1 - 1e-6:
        return np.inf, None
    Gy = y - np.dot(y, Gx) * Gx
    Gy /= np.linalg.norm(Gy)
    Gz = np.cross(Gx, Gy)
    R_WG = RotationMatrix(np.column_stack((Gx, Gy, Gz)))
    p_GS_G = np.array([0.054 - 0.01, 0.10625, 0])
    for alpha in (0.5, 0.65, 0.35, 0.8, 0.2, 1.0, 0.0):
        theta = -np.pi / 3 + 2 * np.pi / 3 * alpha
        R = R_WG @ RotationMatrix.MakeXRotation(theta)
        X_WG = RigidTransform(R, p_WS - R @ p_GS_G)
        cost, X_WG = grasp_candidate_cost(model, xyz, normals, X_WG)
        if np.isfinite(cost):
            return cost, X_WG
    return np.inf, None


def _set_triad(meshcat: Meshcat, path: str, X: RigidTransform, length=0.08, radius=0.004):
    """x red, y green, z blue (z = approach direction of the grasp frame E)."""
    for axis, (R, rgba) in {
        "x": (RotationMatrix.MakeYRotation(np.pi / 2), Rgba(1, 0.1, 0.1, 1)),
        "y": (RotationMatrix.MakeXRotation(-np.pi / 2), Rgba(0.1, 0.9, 0.1, 1)),
        "z": (RotationMatrix(), Rgba(0.2, 0.3, 1, 1)),
    }.items():
        meshcat.SetObject(f"{path}/{axis}", Cylinder(radius, length), rgba)
        meshcat.SetTransform(f"{path}/{axis}", RigidTransform(R, R @ [0, 0, length / 2]))
    meshcat.SetTransform(path, X)


class GraspSelector(LeafSystem):
    """Point clouds of both bins -> best antipodal grasp per bin, on request.

    Scanning is expensive, so it only happens when the ``scan_request`` input
    becomes larger than ``scan_done``; the results are latched in state.

    With Meshcat, every scan also shows what the cameras saw (``/point_clouds``):
    ``cameras/<bin><i>`` each camera's cloud in colour, ``grasp_input/<bin>``
    the cropped and merged cloud grasps are sampled from (hidden at first;
    toggle it in Meshcat's scene tree), and ``/grasps/<bin>`` the chosen grasp.
    """

    def __init__(self, num_cameras: dict, num_samples=60, seed=None, period=0.05,
                 meshcat: Meshcat | None = None):
        super().__init__()
        self._meshcat = meshcat
        self._last_clouds = {}
        self._bins = list(num_cameras)
        self._clouds = {
            b: [
                self.DeclareAbstractInputPort(f"cloud_{b}{i}", AbstractValue.Make(PointCloud()))
                for i in range(n)
            ]
            for b, n in num_cameras.items()
        }
        self._request = self.DeclareVectorInputPort("scan_request", 1)
        self._cam_pos = {}
        self._model = _GraspModel()
        self._ik = ArmIk()
        self._rng = np.random.default_rng(seed)
        self._num_samples = num_samples
        init = {"done": 0} | {b: (np.inf, RigidTransform()) for b in self._bins}
        self._state = self.DeclareAbstractState(AbstractValue.Make(init))
        self.DeclareVectorOutputPort(
            "scan_done", 1, lambda c, o: o.SetFromVector([self._get(c)["done"]])
        )
        for b in self._bins:
            self.DeclareAbstractOutputPort(
                f"grasp_{b}",
                lambda: AbstractValue.Make(RigidTransform()),
                lambda c, o, b=b: o.set_value(self._get(c)[b][1]),
            )
            self.DeclareVectorOutputPort(
                f"cost_{b}", 1, lambda c, o, b=b: o.SetFromVector([self._get(c)[b][0]])
            )
        self.DeclarePeriodicUnrestrictedUpdateEvent(period, 0.0, self._update)
        self.crop = {}
        for b, X in BINS.items():
            (x0, x1), (y0, y1) = BIN_INTERIOR
            corners = np.array([X @ np.array([x, y, 0.0]) for x in (x0, x1) for y in (y0, y1)])
            lo, hi = corners.min(axis=0), corners.max(axis=0)
            self.crop[b] = (lo + [0, 0, 0.017], hi + [0, 0, BIN_HEIGHT + 0.08])

    def set_camera_positions(self, positions: dict):
        self._cam_pos = positions

    def _get(self, context):
        return context.get_abstract_state(int(self._state)).get_value()

    def _update(self, context, state):
        old = self._get(context)
        req = int(round(self._request.Eval(context)[0]))
        if req <= old["done"]:
            return
        new = {"done": req}
        for b in self._bins:
            new[b] = self.select(context, b)
        state.get_mutable_abstract_state(int(self._state)).set_value(new)
        if self._meshcat is not None:
            self._show(context, new)

    # workspace box: drops the far background and the no-return (inf) pixels
    _VIEW_LO, _VIEW_HI = np.array([-0.6, -1.2, -0.01]), np.array([1.2, 0.7, 0.8])

    def _show(self, context, result):
        m = self._meshcat
        for b in self._bins:
            for i, port in enumerate(self._clouds[b]):
                pc = port.Eval(context).Crop(self._VIEW_LO, self._VIEW_HI)
                pc = pc.VoxelizedDownSample(voxel_size=0.008)
                m.SetObject(f"/point_clouds/cameras/{b}{i}", pc, point_size=0.006)
            cloud = self._last_clouds.get(b)
            if cloud is not None and cloud.size():
                m.SetObject(
                    f"/point_clouds/grasp_input/{b}", cloud, 0.005, Rgba(0.1, 0.8, 1.0, 1)
                )
            cost, X_WE = result[b]
            m.SetProperty(f"/grasps/{b}", "visible", bool(np.isfinite(cost)))
            if np.isfinite(cost):
                _set_triad(m, f"/grasps/{b}", X_WE)
        if not getattr(self, "_shown_once", False):
            m.SetProperty("/point_clouds/grasp_input", "visible", False)
            self._shown_once = True

    def merged_cloud(self, context, b) -> PointCloud:
        lo, hi = self.crop[b]
        parts = []
        for i, port in enumerate(self._clouds[b]):
            pc = port.Eval(context).Crop(lo, hi)
            if pc.size() == 0:
                continue
            pc.EstimateNormals(radius=0.1, num_closest=30)
            pc.FlipNormalsTowardPoint(self._cam_pos[b][i])
            parts.append(pc)
        if not parts:
            return PointCloud(0, Fields(BaseField.kXYZs | BaseField.kRGBs | BaseField.kNormals))
        return Concatenate(parts).VoxelizedDownSample(voxel_size=0.005)

    def select(self, context, b):
        pc = self.merged_cloud(context, b)
        self._last_clouds[b] = pc
        if pc.size() < 20:
            return (np.inf, RigidTransform())
        xyz, normals = pc.xyzs(), pc.normals()
        ok = np.all(np.isfinite(normals), axis=0)
        xyz, normals = xyz[:, ok], normals[:, ok]
        candidates = []
        for _ in range(self._num_samples):
            cost, X_WG = antipodal_candidate(self._model, xyz, normals, self._rng)
            if np.isfinite(cost):
                candidates.append((cost, X_WG))
        candidates.sort(key=lambda c: c[0])
        x_home = home_pose().rotation().col(0)
        for cost, X_WG in candidates[:10]:
            X_WE = X_WG @ X_GE
            # the gripper is symmetric about z_E: take the flip that needs less wrist turn
            flip = X_WE @ RigidTransform(RotationMatrix.MakeZRotation(np.pi))
            if np.dot(flip.rotation().col(0), x_home) > np.dot(X_WE.rotation().col(0), x_home):
                X_WE = flip
            # can the arm get there (pre-grasp and grasp) at all?
            ok1, q1 = self._ik.solve(X_WE @ PREGRASP, Q_HOME)
            if ok1 and self._ik.solve(X_WE, q1)[0]:
                return (float(cost), X_WE)
        return (np.inf, RigidTransform())


# =============================================================================
# The cell
# =============================================================================
_FLOOR_SDF = """<?xml version="1.0"?>
<sdf version="1.7">
  <model name="floor">
    <link name="floor">
      <pose>0.2 -0.2 -0.05 0 0 0</pose>
      <visual name="v"><geometry><box><size>2.4 2.4 0.1</size></box></geometry>
        <material><diffuse>0.8 0.8 0.78 1</diffuse></material></visual>
      <collision name="c"><geometry><box><size>2.4 2.4 0.1</size></box></geometry></collision>
    </link>
    <joint name="weld" type="fixed"><parent>world</parent><child>floor</child></joint>
  </model>
</sdf>
"""


def _set_hydroelastic(plant, scene_graph, instance, modulus=None, friction=1.0):
    """Give every collision box/cylinder/mesh of ``instance`` hydroelastic
    properties: compliant with ``modulus`` [Pa], or rigid if it is None.  The
    YCB models' tiny corner spheres are left as point contacts."""
    inspector = scene_graph.model_inspector()
    source = plant.get_source_id()
    for b in plant.GetBodyIndices(instance):
        for g in plant.GetCollisionGeometriesForBody(plant.get_body(b)):
            shape = inspector.GetShape(g)
            if isinstance(shape, Sphere) and shape.radius() < 1e-3:
                continue
            props = ProximityProperties()
            AddContactMaterial(
                dissipation=3.0, friction=CoulombFriction(friction, friction), properties=props
            )
            if modulus is None:
                AddRigidHydroelasticProperties(0.01, props)
            else:
                AddCompliantHydroelasticProperties(0.01, modulus, props)
            scene_graph.AssignRole(source, g, props, RoleAssign.kReplace)


def bin_of(p) -> str | None:
    """Which bin a point is in ('A', 'B') or None."""
    for name, X in BINS.items():
        q = X.inverse() @ p
        if abs(q[0]) < 0.22 and abs(q[1]) < 0.29 and -0.02 < q[2] < BIN_HEIGHT + 0.15:
            return name
    return None
_HOME_CACHE = {}


def _control_plant():
    """iiwa-only plant with the grasp frame E, used by differential IK."""
    plant = MultibodyPlant(0.0)
    iiwa = Parser(plant).AddModelsFromUrl(IIWA_URL)[0]
    plant.WeldFrames(plant.world_frame(), plant.GetFrameByName("iiwa_link_0", iiwa))
    frame_E = plant.AddFrame(
        FixedOffsetFrame("grasp", plant.GetFrameByName("iiwa_link_7", iiwa), X_7G @ X_GE)
    )
    plant.Finalize()
    return plant, frame_E


def home_pose() -> RigidTransform:
    """Pose of the grasp frame E at Q_HOME."""
    if "X" not in _HOME_CACHE:
        plant, frame_E = _control_plant()
        ctx = plant.CreateDefaultContext()
        plant.SetPositions(ctx, Q_HOME)
        _HOME_CACHE["X"] = frame_E.CalcPoseInWorld(ctx)
    return _HOME_CACHE["X"]


class _Sensors(LeafSystem):
    """Body poses -> X_WE (grasp point)."""

    def __init__(self, wsg_body):
        super().__init__()
        self._poses = self.DeclareAbstractInputPort(
            "body_poses", AbstractValue.Make([RigidTransform()])
        )
        g = int(wsg_body.index())
        self.DeclareAbstractOutputPort(
            "X_WE",
            lambda: AbstractValue.Make(RigidTransform()),
            lambda ctx, out: out.set_value(self._poses.Eval(ctx)[g] @ X_GE),
        )


class _TargetMarker(LeafSystem):
    """Shows the commanded grasp pose in Meshcat (orange ball + stick)."""

    def __init__(self, meshcat: Meshcat, period=0.05):
        super().__init__()
        self._meshcat = meshcat
        self._x = self.DeclareAbstractInputPort(
            "X_target", AbstractValue.Make(RigidTransform())
        )
        meshcat.SetObject("/orchestrator/target/ball", Sphere(0.012), Rgba(1, 0.55, 0, 0.8))
        meshcat.SetObject(
            "/orchestrator/target/stick", Cylinder(0.003, 0.08), Rgba(1, 0.55, 0, 0.6)
        )
        meshcat.SetTransform("/orchestrator/target/stick", RigidTransform([0, 0, -0.04]))
        self.DeclarePeriodicPublishEvent(period, 0.0, self._publish)

    def _publish(self, context):
        self._meshcat.SetTransform("/orchestrator/target", self._x.Eval(context))


@dataclass
class BinPickingCell:
    plant: MultibodyPlant
    iiwa: object
    wsg: object
    objects: list
    arm: ArmController
    grasp_selector: GraspSelector
    ports_in: dict = field(default_factory=dict)  # orchestrator output name -> input port
    ports_out: dict = field(default_factory=dict)  # orchestrator input name -> output port
    marker: object = None
    heavy_systems: list = field(default_factory=list)  # don't probe these (rendering)

    def respawn_escaped(self, root_context, into: str, rng=np.random.default_rng()):
        """Objects lying outside the bins (knocked out, dropped) are put back by a
        helping hand: dropped into bin ``into``.  Returns how many."""
        pc = self.plant.GetMyMutableContextFromRoot(root_context)
        n = 0
        for body in self.objects:
            X = self.plant.EvalBodyPoseInWorld(pc, body)
            p = X.translation()
            on_floor = p[2] < 0.06 and bin_of(p) is None
            if on_floor or p[2] < -0.5 or np.linalg.norm(p) > 3:
                c = BINS[into].translation()
                X_new = RigidTransform(
                    X.rotation(),
                    [c[0] + rng.uniform(-0.05, 0.05), c[1] + rng.uniform(-0.05, 0.05), 0.35],
                )
                self.plant.SetFreeBodyPose(pc, body, X_new)
                self.plant.SetFreeBodySpatialVelocity(pc, body, SpatialVelocity.Zero())
                n += 1
        return n

    def initialize(self, root_context, seed=None):
        """Arm at home, objects dropped at random above bin A."""
        pc = self.plant.GetMyMutableContextFromRoot(root_context)
        self.plant.SetPositions(pc, self.iiwa, Q_HOME)
        self.plant.SetPositions(pc, self.wsg, [-WSG_OPEN / 2, WSG_OPEN / 2])
        rng = np.random.default_rng(seed)
        gen = RandomGenerator(int(rng.integers(0, 2**31)))
        c = BINS["A"].translation()
        z = 0.25
        for body in self.objects:
            X = RigidTransform(
                UniformlyRandomRotationMatrix(gen),
                [c[0] + rng.uniform(-0.08, 0.08), c[1] + rng.uniform(-0.1, 0.1), z],
            )
            self.plant.SetFreeBodyPose(pc, body, X)
            z += 0.1


def build_bin_picking_cell(
    builder: DiagramBuilder,
    meshcat: Meshcat | None,
    num_objects: int = 6,
    seed=None,
    time_step: float = 0.002,
    num_grasp_samples: int = 60,
) -> BinPickingCell:
    plant, scene_graph = AddMultibodyPlantSceneGraph(builder, time_step)
    parser = Parser(plant)
    parser.SetAutoRenaming(True)
    iiwa = parser.AddModelsFromUrl(IIWA_URL)[0]
    plant.WeldFrames(plant.world_frame(), plant.GetFrameByName("iiwa_link_0", iiwa))
    wsg = parser.AddModelsFromUrl(WSG_URL)[0]
    plant.WeldFrames(
        plant.GetFrameByName("iiwa_link_7", iiwa), plant.GetFrameByName("body", wsg), X_7G
    )
    bins = []
    for X in BINS.values():
        b = parser.AddModelsFromUrl(BIN_URL)[0]
        plant.WeldFrames(plant.world_frame(), plant.GetFrameByName("bin_base", b), X)
        bins.append(b)
    floor = parser.AddModelsFromString(_FLOOR_SDF, "sdf")[0]
    rng = np.random.default_rng(seed)
    objects, object_instances = [], []
    for _ in range(num_objects):
        name = YCB[rng.integers(0, len(YCB))]
        inst = parser.AddModelsFromUrl(f"package://drake_models/ycb/{name}.sdf")[0]
        objects += [plant.get_body(i) for i in plant.GetBodyIndices(inst)]
        object_instances.append(inst)

    # Hydroelastic contact: compliant objects and fingers, rigid bins and floor.
    # (Contact patches instead of single points: grasped objects do not spin.)
    for inst in object_instances:
        _set_hydroelastic(plant, scene_graph, inst, modulus=1e6)
    _set_hydroelastic(plant, scene_graph, wsg, modulus=5e6)
    for inst in bins + [floor]:
        _set_hydroelastic(plant, scene_graph, inst, modulus=None)

    # arm: built-in joint PD; no gravity on the robot so it tracks well
    plant.set_gravity_enabled(iiwa, False)
    plant.set_gravity_enabled(wsg, False)
    for i in range(plant.num_actuators()):
        act = plant.get_mutable_joint_actuator(JointActuatorIndex(i))
        if act.model_instance() == iiwa:
            act.set_controller_gains(PdControllerGains(p=1500, d=120))
    plant.Finalize()
    wsg_body = plant.GetBodyByName("body", wsg)

    # --- arm: X_target -> IK -> joint-space move -> joint PD ----------------------
    dt_arm = 0.01
    arm = builder.AddNamedSystem("arm_controller", ArmController(max_speed=1.0, period=dt_arm))
    to_state = builder.AddNamedSystem(
        "desired_state", StateInterpolatorWithDiscreteDerivative(7, dt_arm, True)
    )
    builder.Connect(arm.GetOutputPort("q_command"), to_state.get_input_port())
    builder.Connect(to_state.get_output_port(), plant.get_desired_state_input_port(iiwa))

    # --- gripper ----------------------------------------------------------------
    wsg_ctrl = builder.AddNamedSystem(
        "wsg_controller", SchunkWsgPositionController(default_force_limit=60.0)
    )
    builder.Connect(plant.get_state_output_port(wsg), wsg_ctrl.get_state_input_port())
    builder.Connect(
        wsg_ctrl.get_generalized_force_output_port(), plant.get_actuation_input_port(wsg)
    )
    wsg_state = builder.AddNamedSystem("wsg_state", MakeMultibodyStateToWsgStateSystem())
    builder.Connect(plant.get_state_output_port(wsg), wsg_state.get_input_port())
    width = builder.AddNamedSystem("wsg_width", Demultiplexer([1, 1]))
    builder.Connect(wsg_state.get_output_port(), width.get_input_port())

    sensors = builder.AddNamedSystem("sensors", _Sensors(wsg_body))
    builder.Connect(plant.get_body_poses_output_port(), sensors.get_input_port())

    # --- cameras -> point clouds -> grasp selection -----------------------------
    scene_graph.AddRenderer("vtk", MakeRenderEngineVtk(RenderEngineVtkParams()))
    core = DepthRenderCamera(
        RenderCameraCore(
            "vtk", CameraInfo(320, 240, np.pi / 4), ClippingRange(0.05, 3.0), RigidTransform()
        ),
        DepthRange(0.1, 2.0),
    )
    cams = camera_poses()
    selector = builder.AddNamedSystem(
        "grasp_selector",
        GraspSelector(
            {b: len(p) for b, p in cams.items()}, num_grasp_samples, seed, meshcat=meshcat
        ),
    )
    selector.set_camera_positions({b: [X.translation() for X in p] for b, p in cams.items()})
    heavy = ["grasp_selector"]
    for b, poses in cams.items():
        for i, X_WC in enumerate(poses):
            cam = builder.AddNamedSystem(
                f"camera_{b}{i}", RgbdSensor(scene_graph.world_frame_id(), X_WC, core)
            )
            builder.Connect(scene_graph.get_query_output_port(), cam.query_object_input_port())
            to_cloud = builder.AddNamedSystem(
                f"point_cloud_{b}{i}",
                DepthImageToPointCloud(
                    core.core().intrinsics(),
                    PixelType.kDepth32F,
                    fields=BaseField.kXYZs | BaseField.kRGBs,
                ),
            )
            builder.Connect(cam.depth_image_32F_output_port(), to_cloud.depth_image_input_port())
            builder.Connect(cam.color_image_output_port(), to_cloud.color_image_input_port())
            pose = builder.AddNamedSystem(
                f"camera_pose_{b}{i}", ConstantValueSource(AbstractValue.Make(X_WC))
            )
            builder.Connect(pose.get_output_port(), to_cloud.camera_pose_input_port())
            builder.Connect(
                to_cloud.point_cloud_output_port(), selector.GetInputPort(f"cloud_{b}{i}")
            )
            heavy += [f"camera_{b}{i}", f"point_cloud_{b}{i}"]
            if meshcat is not None:
                path = f"/cameras/{b}{i}"
                meshcat.SetObject(path, Box(0.04, 0.03, 0.06), Rgba(0.2, 0.2, 0.25, 1))
                meshcat.SetTransform(path, X_WC)

    marker = None
    if meshcat is not None:
        MeshcatVisualizer.AddToBuilder(
            builder, scene_graph, meshcat, MeshcatVisualizerParams(role=Role.kIllustration)
        )
        marker = builder.AddNamedSystem("target_marker", _TargetMarker(meshcat))

    cell = BinPickingCell(plant, iiwa, wsg, objects, arm, selector)
    cell.ports_in = {
        "X_target": arm.GetInputPort("X_target"),
        "gripper_cmd": wsg_ctrl.get_desired_position_input_port(),
        "scan_request": selector.GetInputPort("scan_request"),
    }
    cell.ports_out = {
        "X_WE": sensors.GetOutputPort("X_WE"),
        "gripper_width": width.get_output_port(0),
        "scan_done": selector.GetOutputPort("scan_done"),
    }
    for b in BINS:
        cell.ports_out[f"grasp_{b}"] = selector.GetOutputPort(f"grasp_{b}")
        cell.ports_out[f"cost_{b}"] = selector.GetOutputPort(f"cost_{b}")
    cell.marker = marker
    cell.heavy_systems = heavy
    return cell


def connect_orchestrator(builder: DiagramBuilder, cell: BinPickingCell, orch):
    """Wire an orchestrator with the standard signal names to the cell."""
    for name, port in cell.ports_in.items():
        builder.Connect(orch.GetOutputPort(name), port)
    if cell.marker is not None:
        builder.Connect(orch.GetOutputPort("X_target"), cell.marker.get_input_port())
    for name, port in cell.ports_out.items():
        if orch.HasInputPort(name):
            builder.Connect(port, orch.GetInputPort(name))
