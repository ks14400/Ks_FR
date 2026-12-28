"""
Pick a 96-well plate from one deck and place it on another.

The plate is managed as a MoveIt CollisionObject so it actually moves with the
gripper. URDF static plate must be OFF (include_plate:=false, which is now default).

Usage:
  ros2 run unchained_cell pick_place --source deck_9_10_pos1 --target deck_9_10_pos2
  ros2 run unchained_cell pick_place --source deck_9_10_pos1 --target deck_vortex_pos2 --hover 0.18

Sequence:
  1. Spawn plate at --source (if not already present)
  2. Open gripper
  3. Move arm to approach above source (hover)
  4. Descend to grasp height
  5. Close gripper (default nearly shut; force-controlled — stops on the plate)
  6. Attach plate to gripper
  7. Lift back to hover
  8. Transit to hover above target
  9. Descend to grasp height
 10. Open gripper
 11. Detach plate, re-spawn at target deck
 12. Retreat to hover above target
"""
import argparse
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import Pose, Point, Quaternion
from shape_msgs.msg import Mesh, MeshTriangle
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import (
    Constraints, PositionConstraint, OrientationConstraint, JointConstraint,
    CollisionObject, AttachedCollisionObject, PlanningScene,
    AllowedCollisionMatrix,
)
from moveit_msgs.srv import (
    ApplyPlanningScene, GetCartesianPath, GetPositionIK, GetPlanningScene,
)
from moveit_msgs.msg import PlanningSceneComponents
from shape_msgs.msg import SolidPrimitive


# Legacy single-box plate geometry (matches the old URDF macro). Kept ONLY
# for reference — the active plate is now a TYPE-PARAMETERIZED MESH, see
# PLATE_TYPES below. Nothing in the pick/place flow uses these box dims.
PLATE_X = 0.0855  # m  (along deck local X)          [legacy box, unused]
PLATE_Y = 0.025   # m  (vertical thickness, deck Y)  [legacy box, unused]
PLATE_Z = 0.1278  # m  (along deck local Z)          [legacy box, unused]
PLATE_DECK_Y_OFFSET = PLATE_Y / 2.0  # legacy box half-height lift [unused]

# ============================================================
# WELL-PLATE RACK TYPES (tall racks carrying OPEN vials)
# ============================================================
# The cell carries tall well-plate racks holding OPEN vials. Each rack type
# has its own height and collision mesh. All types share the same footprint:
#   X = 0.1275 m  x  Z = 0.0852 m
# Mesh conventions (all types):
#   - origin at the BOTTOM CENTER of the rack
#   - Y-up (matches the deck frames, which are CAD Y-up)
#   - native units are MILLIMETERS -> vertices are scaled by 0.001 on load
PLATE_TYPES = {
    # grip_center: pad center height above the rack bottom — must stay on the
    # FLAT BODY side face (measured from the accurate 2026-09-24 CAD):
    #   8ml body 0..44.5mm (vials +21.5 above it) -> grip HIGH at 34mm, which
    #        lifts the inner knuckles clear of the short vials (FCL-verified);
    #   20ml body 0..25.1mm (vials +40!)  -> grip 15mm, extensions likely needed;
    #   sd   body 0..29.0mm              -> grip 19mm.
    "sd":   {"height": 0.077,  "mesh": "wp_sd.stl",   "grip_center": 0.019},
    # 96:   plain 96-well plate (box, NO vials): body is grippable full-height
    #       0..46.2mm -> pads centered 23mm (above pocket fins + nest collar).
    "96":   {"height": 0.0462, "mesh": "wp_96.stl",   "grip_center": 0.023},
    "8ml":  {"height": 0.066,  "mesh": "wp_8ml.stl",  "grip_center": 0.030},
    "20ml": {"height": 0.0649, "mesh": "wp_20ml.stl", "grip_center": 0.015},
}
PLATE_FOOT_X = 0.1279     # m, footprint along deck local X (accurate CAD 2026-09-24)
PLATE_FOOT_Z = 0.0855     # m, footprint along deck local Z (accurate CAD 2026-09-24)
PLATE_MESH_SCALE = 0.001  # native mm -> m

# Active plate type — set once in main() via set_plate_type(args.plate_type).
PLATE_TYPE = "sd"
PLATE_HEIGHT = PLATE_TYPES[PLATE_TYPE]["height"]      # m, vertical (deck Y)
PLATE_MESH_FILE = PLATE_TYPES[PLATE_TYPE]["mesh"]


def set_plate_type(name):
    """Select the active plate type (updates PLATE_HEIGHT / PLATE_MESH_FILE)."""
    global PLATE_TYPE, PLATE_HEIGHT, PLATE_MESH_FILE
    if name not in PLATE_TYPES:
        raise ValueError(f"unknown plate type '{name}' "
                         f"(choices: {', '.join(PLATE_TYPES)})")
    PLATE_TYPE = name
    PLATE_HEIGHT = PLATE_TYPES[name]["height"]
    PLATE_MESH_FILE = PLATE_TYPES[name]["mesh"]
    global GRIP_CENTER_ABOVE_BOTTOM
    GRIP_CENTER_ABOVE_BOTTOM = PLATE_TYPES[name].get("grip_center", 0.024)


_PLATE_MESH_CACHE = {}  # filename -> shape_msgs/Mesh


def _load_plate_mesh(filename=None, scale=PLATE_MESH_SCALE):
    """Load a plate-rack collision mesh as a shape_msgs/Mesh (cached per file).

    Binary-STL reader (struct-based) with vertex dedup. The rack meshes are
    authored in MILLIMETERS with the origin at the bottom center, so vertices
    are scaled by `scale` (default 0.001) into meters on load.
    """
    if filename is None:
        filename = PLATE_MESH_FILE
    cached = _PLATE_MESH_CACHE.get(filename)
    if cached is not None:
        return cached
    import struct
    share = get_package_share_directory("unchained_cell")
    path = os.path.join(share, "meshes", filename)
    with open(path, "rb") as f:
        f.read(80)
        n = struct.unpack("<I", f.read(4))[0]
        vmap = {}; verts = []; tris = []
        for _ in range(n):
            d = f.read(50)
            if len(d) < 50:
                break
            v = struct.unpack("<12f", d[:48])
            idx = []
            for k in range(3):
                key = v[3+k*3:6+k*3]
                if key not in vmap:
                    vmap[key] = len(verts); verts.append(key)
                idx.append(vmap[key])
            t = MeshTriangle(); t.vertex_indices = [idx[0], idx[1], idx[2]]
            tris.append(t)
    m = Mesh()
    m.vertices = [Point(x=float(a) * scale, y=float(b) * scale,
                        z=float(c) * scale) for a, b, c in verts]
    m.triangles = tris
    _PLATE_MESH_CACHE[filename] = m
    return m


PLATE_ID = "the_plate"
REST_FLOAT = 0.005  # m — nest wall-base geometry blocks below bottom+4mm (measured); 5mm = clean + margin
# The holder/table have no such wall: plates must SEAT on the surface
# (user-flagged 2026-09-25: 5mm float left racks hovering on the holder).
# 0.5mm is visually flush but keeps FCL out of the ambiguous zero-gap case.
REST_FLOAT_OPEN = 0.0005


def rest_float_for(deck_name):
    """Per-deck rest float: instrument nests keep the measured 5mm stand-off;
    open surfaces (stand pockets, table) seat flush."""
    if deck_name.startswith("stand_pos") or deck_name == "table_top":
        return REST_FLOAT_OPEN
    return REST_FLOAT
HELD_BOTTOM_BELOW_TCP = None  # measured at rigid attach; used by the place
HELD_R_PG = None  # measured plate-in-gripper rotation; place orientation is computed from it
HELD_P_PG = None  # measured plate-in-gripper translation; taught-place lateral targeting uses it

# Gripper limits (URDF): -0.65 closed, 0 open.
GRIPPER_OPEN = 0.0
GRIPPER_CLOSED_JOINT = -0.65  # URDF lower limit = jaws fully closed

# AG-145 jaw opening at fully-open (100%), in mm. This is the calibration that
# converts a desired jaw width (mm) to the gripper_finger1_joint value.
# NOMINAL value — verify with:  ros2 run unchained_cell go_home --hardware --gripper-mm 70
# then measure the physical gap; if it differs, set this to (measured_gap /
# fraction_commanded) so the mm command matches reality.
GRIPPER_STROKE_MM = 145.0


# SIM APERTURE CALIBRATION (2026-09-24): the AG-145 model is a 4-bar linkage,
# so pad-face separation is NOT linear in the joint value. Measured by FK over
# the fixed URDF (pad-gap between finger_tip collision meshes), cubic fit
# residual < 0.05mm:  gap_mm(v) = c3 v^3 + c2 v^2 + c1 v + c0.
# The BRIDGE keeps its own linear rad<->pct map for hardware — the real
# gripper is force-controlled and stops on the plate, so the two conventions
# meet safely at the workpiece.
_APERTURE_POLY = (-86.982, -156.587, 164.124, 148.717)


def joint_to_grip_mm(joint):
    """gripper_finger1_joint value -> pad-face opening (mm), model-accurate."""
    c3, c2, c1, c0 = _APERTURE_POLY
    return ((c3 * joint + c2) * joint + c1) * joint + c0


def grip_mm_to_joint(mm):
    """Desired pad-face opening (mm) -> gripper_finger1_joint value
    (0.0 = fully open ~148.7mm, -0.65 = fully closed). Bisection on the
    calibrated cubic (monotonic over the joint range)."""
    mm = max(0.0, min(joint_to_grip_mm(0.0), mm))
    lo, hi = GRIPPER_CLOSED_JOINT, 0.0   # gap(lo)~0 < mm < gap(hi)
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if joint_to_grip_mm(mid) < mm:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


# ── REAL AG-145 aperture calibration (measured on hardware 2026-10-06) ──
# The physical pad gap differs from the model's: commanding a model gap of
# 128.5mm produced 123.5mm real; 86.1mm produced 87.3mm. Two-point linear
# map real->model (valid over the working range ~80-130mm):
#     model_cmd = 1.17127 * real_gap - 16.152
# On hardware, grip widths are specified as REAL gaps and converted through
# this map. The grip itself is FORCE-controlled (the jaws stop on the plate
# at gripper_force_pct), so HW targets sit HW_GRIP_SQUEEZE_MM tighter than
# the plate span — the force stop does the precision, the command just has
# to land tighter than the part without approaching the knuckle-vial zone.
HW_APERTURE_REAL_TO_MODEL = (1.17127, -16.152)
HW_GRIP_SQUEEZE_MM = 2.0


def hw_grip_mm_to_joint(real_mm):
    """REAL pad gap (mm, as measured on the physical AG-145) -> joint value."""
    m, c = HW_APERTURE_REAL_TO_MODEL
    return grip_mm_to_joint(m * real_mm + c)

# Gripper-down orientation, with a yaw compensation so the jaws meet the
# plate SQUARE on its sides.
#
# Why the compensation: the grasp orientation is expressed in base_link, and
# the robot base is bolted to the pedestal at -45deg (robot_mount_yaw_deg).
# A plain "gripper down" (180deg about base X) therefore lands the jaws 45deg
# off the plate — the plate sits world-aligned on the deck and didn't rotate.
# We pre-rotate by +45deg about base Z (vertical) to cancel the mount yaw.
# If robot_mount_yaw_deg changes, set GRASP_YAW_COMP_DEG = -robot_mount_yaw_deg
# and re-verify jaw alignment in rviz.
GRASP_YAW_COMP_DEG = 137.0  # = -(mount -135 + pedestal -2) — as-built 2026-10-28


def _quat_mul(a, b):
    """Hamilton product a ⊗ b (geometry_msgs Quaternion)."""
    return Quaternion(
        w=a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        x=a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y=a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        z=a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    )


def _rz_quat(deg):
    """Quaternion for a rotation of `deg` about Z."""
    h = math.radians(deg) / 2.0
    return Quaternion(x=0.0, y=0.0, z=math.sin(h), w=math.cos(h))


# 180° about base_link X = gripper pointing straight down (jaws referenced to
# base_link axes). Pre-rotate about base Z to align jaws with the plate.
_DOWN_BASE_Q = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)
DOWN_Q = _quat_mul(_rz_quat(GRASP_YAW_COMP_DEG), _DOWN_BASE_Q)

# When attached to the gripper, the plate's "thickness" axis should point
# along the gripper's approach (-Z of gripper_grasp_link), so we rotate the
# plate -90° about X. Quaternion: (-sin(45°), 0, 0, cos(45°))
ATTACH_Q = Quaternion(x=-0.7071068, y=0.0, z=0.0, w=0.7071068)

# === GRIPPER PAD GEOMETRY (estimated; tune visually) ===
# gripper_grasp_link is at gripper local Z = 0.143 from base_link of gripper.
# The actual fingertip pad center is ~69 mm further out along gripper +Z.
# (= fingertip joint origin 0.192 m + ~20 mm pad mesh extending toward workspace)
# Visually verify in rviz: at grasp pose, the pad surfaces should land on the
# plate's top 12 mm. If pads are too LOW (under plate), increase. If too HIGH
# (above plate top), decrease.
PAD_OFFSET_FROM_TCP = 0.069   # m, in gripper +Z direction

# === GRASP SPEC ===
# Gripper pads grip the TOP 12 mm of the plate. The remaining 13 mm hangs
# below the pads when the plate is attached. This matches a typical lab
# pick-and-place where the gripper grabs the plate by its top rim.
GRIP_DEPTH = 0.012   # m, height of pad contact on plate
# ── GRIP BAND: the FLAT BASE BODY of the rack, never the vial cylinders ──
# Measured flat-body tops: 20ml/sd ~30mm, 8ml ~45mm above the plate bottom.
# Vials protrude above the flat body — gripping there would crush them.
# Pads center 24mm above the bottom: inside the flat band on ALL types,
# above the vortex nest collar (19mm) and the stand rails (15.5mm).
# This makes the grasp height TYPE-INDEPENDENT.
GRIP_CENTER_ABOVE_BOTTOM = 0.024

# === DERIVED OFFSETS ===
# Legacy BOX derivation (center-origin box, kept for reference):
#   plate CENTER hangs below TCP in gripper +Z by
#     (PAD_OFFSET_FROM_TCP - half_grip)  ← plate top at pad's top edge
#     + plate_half_height                ← center is half a height below top
PLATE_CENTER_BELOW_TCP = PAD_OFFSET_FROM_TCP - GRIP_DEPTH / 2.0 + PLATE_Y / 2.0
# = 0.069 - 0.006 + 0.0125 = 0.0755 m   [legacy box, unused]


def plate_bottom_below_tcp(height=None):
    """Nominal plate-bottom hang below the TCP for the FLAT-BODY grip:
    pads at TCP+PAD_OFFSET grab GRIP_CENTER_ABOVE_BOTTOM above the bottom,
    so bottom = TCP + PAD_OFFSET + GRIP_CENTER (rack height irrelevant)."""
    return PAD_OFFSET_FROM_TCP + GRIP_CENTER_ABOVE_BOTTOM

# "Home" / "ready" joint config — wrist values (j4, j5, j6) chosen to match
# the IK family MoveIt picks for typical pick/place poses. That keeps the
# gripper-Z pointing world-DOWN (so the attached plate stays HORIZONTAL).
# Only j1 differs from working pickup IK — set to 0 for neutral face-forward.
#
# Reference IK (deck_9_10_pos1 approach, plate verified flat):
#   j1=-1.478, j2=-1.096, j3=+1.906, j4=-2.381, j5=-1.571, j6=+0.093
HOME_JOINTS = {
    # j1 = +0.785 (45deg) cancels the robot's -45deg pedestal mount yaw so the
    # folded home pose faces the workspace the same way it did before the
    # mount-orientation fix. If robot_mount_yaw_deg changes, set j1 = -mount_yaw
    # (in rad) and re-verify in rviz.
    "j1": 2.391,      # +137deg compensates -135 mount + -2 pedestal → home faces workspace
    "j2": -1.1,       # shoulder, matches pickup wrist family
    "j3": 1.9,        # elbow, matches pickup wrist family
    "j4": -2.4,       # wrist roll — KEY for plate-flat orientation
    "j5": -1.571,     # wrist pitch (gripper points down)
    "j6": 0.1,        # gripper roll, matches pickup
}

# ============================================================
# LAYER 1 — Trajectory budget thresholds (motion-quality gate)
# ============================================================
# After OMPL/joint-goal planning, before execution, the script verifies
# the trajectory against these budgets. If any check fails, the plan is
# REJECTED and the phase retries with a new OMPL seed (random). Caps the
# arm from ever executing a "crazy rotation" plan that slipped past the
# planner.
MAX_TRAVEL_PER_OMPL_PHASE = 6.0   # rad — total joint travel budget per phase
MAX_SINGLE_JOINT_TRAVEL   = 3.5   # rad — per-joint travel budget (no joint > 200°)
MAX_JOINT_DELTA           = 0.1   # rad — max single-step delta between waypoints
                                  #       (caps jerk; too high = jolty motion)

# For pick from a deck (and place on deck/table): TCP must be high enough
# that the pad center lands on the plate top minus half_grip.
#   pad_center_world_Z = deck_world_Z + plate_height - half_grip
#   TCP_world_Z = pad_center + PAD_OFFSET_FROM_TCP
# For sd (height 0.077): (0.077 - 0.006) + 0.069 = 0.140 m above the deck dot.
def default_grasp_offset(height=None):
    """TCP height above the deck dot at grasp/place.

    FLAT-BODY GRIP: pads pinch the rack's flat base at
    GRIP_CENTER_ABOVE_BOTTOM — NOT the top (vials live there). The offset is
    therefore independent of rack height:
        TCP = rest_float + grip_center + PAD_OFFSET_FROM_TCP.
    (REST_FLOAT is added by the caller via the deck rest pose.)"""
    return GRIP_CENTER_ABOVE_BOTTOM + PAD_OFFSET_FROM_TCP


# Legacy constant computed from the old 25 mm box [unused — the CLI default
# is now computed from the selected --plate-type at runtime].
DEFAULT_GRASP_OFFSET = (PLATE_Y - GRIP_DEPTH / 2.0) + PAD_OFFSET_FROM_TCP
# = 0.019 + 0.069 = 0.088 m

GRIPPER_LINKS = [
    "gripper_finger1_finger_tip_link", "gripper_finger2_finger_tip_link",
    "gripper_finger1_finger_link",     "gripper_finger2_finger_link",
    "gripper_finger1_inner_knuckle_link", "gripper_finger2_inner_knuckle_link",
    "gripper_finger1_knuckle_link",    "gripper_finger2_knuckle_link",
    "gripper_base_link",
]
ARM_LINKS = [
    "base_link", "shoulder_link", "upperarm_link",
    "forearm_link", "wrist1_link", "wrist2_link", "wrist3_link",
]
# Links the plate is always allowed to "touch". Includes the whole gripper
# (so the gripper can approach/grasp), the arm (so the arm can swing past),
# the device body (plate sits on it), the pedestal, and every deck (plate
# may be near any of them as it's moved). Real-world-equivalent.
# Links the plate may LEGITIMATELY touch: the gripper (fingers hold it),
# the instrument/decks it rests on, and the table/stand. NOT the arm links —
# the plate sweeping into the forearm/wrist mid-carry is a real self-collision
# (lesson from the pxrd cell, doubly critical carrying open vials).
# Plate-touchable gripper links: FINGERS ONLY. The plate mesh includes the
# vial cylinders; whitelisting the whole gripper would mask the palm or
# knuckles brushing vial tops (user safety requirement: grip the flat base
# without the gripper ever hitting the long vials).
PLATE_TOUCH_GRIPPER_LINKS = [
    "gripper_finger1_finger_tip_link", "gripper_finger2_finger_tip_link",
    "gripper_finger1_finger_link", "gripper_finger2_finger_link",
]
# HARDWARE-ONLY extension (2026-11-02, user decision): at a HUMAN-TAUGHT
# grasp the gripper<->plate interface is verified by direct observation and
# jaw-fit testing — a better sensor than the model's +-2mm meshes, whose
# sub-millimetre knuckle-vs-vial verdicts blocked three physically-clean
# lifts (0.9/0.56mm phantom contacts). On hardware runs the HELD plate may
# touch the whole gripper; plate<->instrument/world and arm<->everything
# stay fully strict, and SIM keeps the strict interface so validation
# matrices still catch real geometry errors (e.g. the sd-rack verdict).
PLATE_TOUCH_GRIPPER_LINKS_HW = PLATE_TOUCH_GRIPPER_LINKS + [
    "gripper_finger1_inner_knuckle_link", "gripper_finger2_inner_knuckle_link",
    "gripper_finger1_knuckle_link", "gripper_finger2_knuckle_link",
    "gripper_base_link",
]
HW_RUN = False  # set by main() from --hardware; used at gripper-attach time
DEFAULT_TOUCH_LINKS = PLATE_TOUCH_GRIPPER_LINKS + [
    # deck markers only (visual-only links, no collision geometry anyway).
    # Structural surfaces the plate legitimately RESTS on (unchained_junior,
    # plate_stand, table) are whitelisted per-attach via extra_touch in
    # attach_plate_to_deck — NOT here: a blanket instrument whitelist masked
    # a 90-deg-wrong placement overlapping the deck divider (2026-09-23).
    "deck_9_10_pos1", "deck_9_10_pos2", "deck_9_10_pos3",
    "deck_vortex_pos1", "deck_vortex_pos2", "deck_vortex_pos3",
    "deck_vacuum_filtration",
    "stand_pos1", "stand_pos2", "stand_pos3", "stand_pos4",
    "stand_pos5", "stand_pos6", "stand_pos7", "stand_pos8",
    "table_top",
]


def lookup_tf(node, buf, parent, child, timeout=5.0):
    """TF lookup. Executor is spinning in the background thread, so we don't
    spin here — just poll the buffer."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            return buf.lookup_transform(parent, child, rclpy.time.Time())
        except Exception:
            time.sleep(0.05)
    raise RuntimeError(f"TF {parent} -> {child} unavailable")


def _joint_travel(trajectory):
    """Sum of |Δjoint| across all waypoints, all joints — a rough smoothness
    metric. A wandering path has high travel; a direct one is low."""
    pts = trajectory.joint_trajectory.points
    if len(pts) < 2:
        return 0.0
    total = 0.0
    for i in range(1, len(pts)):
        for j in range(len(pts[i].positions)):
            total += abs(pts[i].positions[j] - pts[i - 1].positions[j])
    return total


def _trajectory_stats(trajectory):
    """Compute multiple metrics from a trajectory for diagnostic logging.
    Returns dict with: travel (rad), max_joint_delta (rad), n_pts,
    duration (sec), worst_joint (name of the joint that moved the most)."""
    pts = trajectory.joint_trajectory.points
    names = list(trajectory.joint_trajectory.joint_names)
    if len(pts) < 2:
        return {"travel": 0.0, "max_joint_delta": 0.0, "n_pts": len(pts),
                "duration": 0.0, "worst_joint": "-", "worst_travel": 0.0}
    n_joints = len(pts[0].positions)
    per_joint = [0.0] * n_joints
    max_single_delta = 0.0
    for i in range(1, len(pts)):
        for j in range(n_joints):
            d = abs(pts[i].positions[j] - pts[i - 1].positions[j])
            per_joint[j] += d
            if d > max_single_delta:
                max_single_delta = d
    total = sum(per_joint)
    worst_idx = max(range(n_joints), key=lambda i: per_joint[i])
    worst_name = names[worst_idx] if names else f"joint{worst_idx}"
    # duration from last waypoint's time_from_start
    last_t = pts[-1].time_from_start
    duration = last_t.sec + last_t.nanosec * 1e-9
    return {
        "travel": total,
        "max_joint_delta": max_single_delta,
        "n_pts": len(pts),
        "duration": duration,
        "worst_joint": worst_name,
        "worst_travel": per_joint[worst_idx],
    }


def _validate_budget(trajectory,
                     max_travel=MAX_TRAVEL_PER_OMPL_PHASE,
                     max_joint_travel=MAX_SINGLE_JOINT_TRAVEL,
                     max_delta=MAX_JOINT_DELTA):
    """Layer-1 gate: check a planned trajectory against motion-quality budgets.
    Returns (ok: bool, message: str). If ok=False, the plan should be
    discarded and the phase should retry with a new random seed."""
    s = _trajectory_stats(trajectory)
    if s["travel"] > max_travel:
        return False, (f"REJECTED budget: total travel {s['travel']:.2f} > "
                       f"{max_travel:.2f} rad")
    if s["worst_travel"] > max_joint_travel:
        return False, (f"REJECTED budget: {s['worst_joint']} travels "
                       f"{s['worst_travel']:.2f} > {max_joint_travel:.2f} rad "
                       "(one joint swinging too far)")
    if s["max_joint_delta"] > max_delta:
        return False, (f"REJECTED budget: max Δ {s['max_joint_delta']:.3f} > "
                       f"{max_delta:.3f} rad (path too jerky)")
    return True, (f"travel={s['travel']:.2f}rad "
                  f"({s['worst_joint']}={s['worst_travel']:.2f}, "
                  f"maxΔ={s['max_joint_delta']:.3f}), "
                  f"{s['n_pts']}pts, traj_dur={s['duration']:.1f}s")


def _send_plan_validate_execute(node, mg_client, exec_client, goal,
                                  timeout=90.0):
    """Plan-only via MoveGroup → validate against budgets → execute via
    ExecuteTrajectory if validated. This separates planning from execution
    so we can reject "crazy" trajectories BEFORE the arm moves."""
    # Force plan_only so we get the trajectory back without moving the arm
    goal.planning_options.plan_only = True

    fut = mg_client.send_goal_async(goal)
    deadline = time.time() + timeout
    while not fut.done() and time.time() < deadline:
        time.sleep(0.02)
    h = fut.result() if fut.done() else None
    if h is None or not h.accepted:
        return False, "plan rejected"
    rfut = h.get_result_async()
    deadline = time.time() + timeout
    while not rfut.done() and time.time() < deadline:
        time.sleep(0.02)
    if not rfut.done():
        return False, "plan timeout"
    result = rfut.result().result
    if result.error_code.val != 1:
        return False, f"MoveItErrorCode {result.error_code.val}"

    trajectory = result.planned_trajectory
    # Layer-1 budget check
    ok, info = _validate_budget(trajectory)
    if not ok:
        return False, info

    # Validated — execute via ExecuteTrajectory action
    exec_goal = ExecuteTrajectory.Goal()
    exec_goal.trajectory = trajectory
    fut = exec_client.send_goal_async(exec_goal)
    deadline = time.time() + timeout
    while not fut.done() and time.time() < deadline:
        time.sleep(0.02)
    h = fut.result() if fut.done() else None
    if h is None or not h.accepted:
        return False, "execute rejected"
    rfut = h.get_result_async()
    deadline = time.time() + timeout
    while not rfut.done() and time.time() < deadline:
        time.sleep(0.02)
    if not rfut.done():
        return False, "execute timeout"
    code = rfut.result().result.error_code.val
    if code != 1:
        return False, f"execute MoveItErrorCode {code}"
    return True, info


def _send_and_wait(node, client, goal, timeout=90.0):
    """Send a MoveGroup action goal and wait synchronously.
    Background executor handles the response callbacks while we block here.
    On success, returns details including joint_travel score."""
    fut = client.send_goal_async(goal)
    deadline = time.time() + timeout
    while not fut.done() and time.time() < deadline:
        time.sleep(0.02)
    h = fut.result() if fut.done() else None
    if h is None or not h.accepted:
        return False, "rejected"
    rfut = h.get_result_async()
    deadline = time.time() + timeout
    while not rfut.done() and time.time() < deadline:
        time.sleep(0.02)
    if not rfut.done():
        return False, "timeout"
    result = rfut.result().result
    code = result.error_code.val
    if code != 1:
        return False, f"MoveItErrorCode {code}"
    s = _trajectory_stats(result.planned_trajectory)
    return True, (
        f"score: travel={s['travel']:.2f}rad "
        f"({s['worst_joint']}={s['worst_travel']:.2f}, "
        f"maxΔ={s['max_joint_delta']:.3f}), "
        f"{s['n_pts']}pts, traj_dur={s['duration']:.1f}s")


def plan_arm_pose(node, mg, base, link, x, y, z, q,
                  group="fairino16_v6_group", vel=0.2, yaw_tol=0.15,
                  planning_attempts=20, planning_time=5.0,
                  keep_orientation_along_path=False,
                  path_tilt_tol=0.3,
                  planner_id="RRTstar",
                  exec_client=None):
    """Plan the arm to a pose goal with OMPL.

    `keep_orientation_along_path`: if True, also adds the gripper orientation
    as a PATH constraint — the gripper stays within ±0.2 rad of `q` for every
    point on the trajectory, not just the final pose. Use this when carrying
    a plate (or anything that must stay flat). Yaw is left free on the path
    so OMPL has room to find a solution; it tightens to `yaw_tol` at the goal.
    """
    goal = MoveGroup.Goal()
    req = goal.request
    req.group_name = group
    req.planner_id = planner_id            # asymptotically-optimal planner
    req.num_planning_attempts = planning_attempts
    req.allowed_planning_time = planning_time
    req.max_velocity_scaling_factor = vel
    req.max_acceleration_scaling_factor = vel

    pc = PositionConstraint()
    pc.header.frame_id = base
    pc.link_name = link
    box = SolidPrimitive(); box.type = SolidPrimitive.BOX
    box.dimensions = [0.01, 0.01, 0.01]
    pc.constraint_region.primitives.append(box)
    p = Pose(); p.position.x = x; p.position.y = y; p.position.z = z
    p.orientation = Quaternion(w=1.0)
    pc.constraint_region.primitive_poses.append(p)
    pc.weight = 1.0

    oc = OrientationConstraint()
    oc.header.frame_id = base
    oc.link_name = link
    oc.orientation = q
    oc.absolute_x_axis_tolerance = 0.1
    oc.absolute_y_axis_tolerance = 0.1
    oc.absolute_z_axis_tolerance = yaw_tol   # tight yaw → fingers locked in
    oc.weight = 1.0

    c = Constraints()
    c.position_constraints.append(pc)
    c.orientation_constraints.append(oc)
    req.goal_constraints.append(c)

    if keep_orientation_along_path:
        path_oc = OrientationConstraint()
        path_oc.header.frame_id = base
        path_oc.link_name = link
        path_oc.orientation = q
        # Tilt tolerance: configurable, default ±0.3 rad ≈ ±17°. Loose enough
        # for OMPL to plan with this constraint; tight enough for typical
        # capped vials. Tighten for open liquid containers, loosen if the
        # planner can't find a path.
        path_oc.absolute_x_axis_tolerance = path_tilt_tol
        path_oc.absolute_y_axis_tolerance = path_tilt_tol
        # Yaw is free along the path (plate is rotationally symmetric about
        # vertical anyway). Tight yaw only enforced at the goal.
        path_oc.absolute_z_axis_tolerance = 3.1416
        path_oc.weight = 1.0
        path_constraints = Constraints()
        path_constraints.orientation_constraints.append(path_oc)
        req.path_constraints = path_constraints

    # Layer-1 budget gate: if exec_client provided, validate before executing
    if exec_client is not None:
        return _send_plan_validate_execute(node, mg, exec_client, goal)
    goal.planning_options.plan_only = False
    return _send_and_wait(node, mg, goal)


def get_current_robot_state(node, scene_client):
    """Fetch the current robot state from the planning scene.
    Used as seed for IK so the solver picks a config near the current arm."""
    req = GetPlanningScene.Request()
    req.components.components = (
        PlanningSceneComponents.ROBOT_STATE
        | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
    )
    fut = scene_client.call_async(req)
    deadline = time.time() + 5.0
    while not fut.done() and time.time() < deadline:
        time.sleep(0.02)
    if not fut.done():
        return None
    return fut.result().scene.robot_state


def compute_ik(node, ik_cli, base_frame, link_name, x, y, z, q,
               current_state, group="fairino16_v6_group",
               avoid_collisions=True, timeout_s=2):
    """Compute IK at (x, y, z, q) biased by current_state.
    Returns dict {joint_name: position} for the arm joints (j1..j6), or None."""
    req = GetPositionIK.Request()
    req.ik_request.group_name = group
    req.ik_request.ik_link_name = link_name
    req.ik_request.avoid_collisions = avoid_collisions
    req.ik_request.timeout.sec = timeout_s
    req.ik_request.pose_stamped.header.frame_id = base_frame
    req.ik_request.pose_stamped.pose.position.x = x
    req.ik_request.pose_stamped.pose.position.y = y
    req.ik_request.pose_stamped.pose.position.z = z
    req.ik_request.pose_stamped.pose.orientation = q
    # Seed the IK with the current state — solver biases toward solutions
    # near here, which prevents OMPL from having to traverse the long way
    if current_state is not None:
        req.ik_request.robot_state = current_state

    fut = ik_cli.call_async(req)
    deadline = time.time() + 5.0
    while not fut.done() and time.time() < deadline:
        time.sleep(0.02)
    if not fut.done() or fut.result() is None:
        return None
    res = fut.result()
    if res.error_code.val != 1:
        return None
    return {n: p for n, p in zip(res.solution.joint_state.name,
                                  res.solution.joint_state.position)
            if n.startswith("j")}


def compute_ik_best_of_many(node, ik_cli, base, link, x, y, z, q,
                            current_state, group="fairino16_v6_group"):
    """Try MULTIPLE IK seeds (perturbed around current state) and return the
    joint config with smallest distance from current. KDL IK is iterative
    and converges to whichever local solution is nearest the seed — so by
    sampling several seeds, we explore the IK solution space and pick the
    closest valid one. Avoids the long-way-around branch problem.
    """
    import copy
    cur = {n: p for n, p in zip(
        current_state.joint_state.name, current_state.joint_state.position)}
    cur_j1 = cur.get("j1", 0.0)

    # Perturb j1 over several steps. We focus on j1 because base rotation is
    # the biggest contributor to "long way" paths. If your robot has other
    # multi-branch joints (j2/j3), add them here too.
    j1_offsets = [0.0, +1.0, -1.0, +2.0, -2.0, +3.0, -3.0]
    seed_configs = []
    for off in j1_offsets:
        s = copy.deepcopy(current_state)
        for i, n in enumerate(s.joint_state.name):
            if n == "j1":
                s.joint_state.position[i] = cur_j1 + off
        seed_configs.append((f"j1{off:+.1f}", s))

    best = None
    best_travel = float("inf")
    best_name = "none"
    n_tried = 0
    n_ok = 0
    for name, seed in seed_configs:
        result = compute_ik(node, ik_cli, base, link, x, y, z, q,
                            seed, group=group)
        n_tried += 1
        if result is None:
            continue
        n_ok += 1
        travel = sum(abs(result[k] - cur.get(k, 0.0)) for k in result)
        if travel < best_travel:
            best_travel = travel
            best = result
            best_name = name
    node.get_logger().info(
        f"   IK seed search: {n_ok}/{n_tried} valid → best seed '{best_name}' "
        f"with Δjoints = {best_travel:.2f} rad")
    return best, best_travel


def plan_arm_to_pose_via_ik(node, mg, ik_cli, scene_client,
                            base, link, x, y, z, q,
                            group="fairino16_v6_group", vel=0.2,
                            planning_time=10.0, planning_attempts=30,
                            planner_id="RRTstar",
                            exec_client=None,
                            keep_orientation_along_path=False,
                            path_tilt_tol=0.3):
    """Plan to a pose by FIRST searching multiple IK seeds for the joint
    config closest to current, THEN planning a joint-space goal to it.
    OMPL is given a deterministic goal that's by construction close to
    where the arm already is — avoiding long-way-around swings.

    `keep_orientation_along_path`: hold the gripper flat (within path_tilt_tol
    roll/pitch of `q`) for the whole trajectory so a carried plate can't swing.
    """
    current_state = get_current_robot_state(node, scene_client)
    if current_state is None:
        return False, "could not fetch current robot state"
    target_joints, ik_delta = compute_ik_best_of_many(
        node, ik_cli, base, link, x, y, z, q, current_state, group=group)
    if target_joints is None:
        return False, "IK failed (no collision-free solution at the requested pose)"
    return plan_arm_to_joints(node, mg, target_joints, vel=vel,
                              planning_time=planning_time,
                              planning_attempts=planning_attempts,
                              planner_id=planner_id,
                              exec_client=exec_client,
                              keep_orientation_along_path=keep_orientation_along_path,
                              orient_q=q, base_frame=base, link=link,
                              path_tilt_tol=path_tilt_tol)


def plan_arm_to_joints(node, mg, joint_values, vel=0.2, planning_time=5.0,
                       planning_attempts=10, planner_id="RRTstar",
                       exec_client=None,
                       keep_orientation_along_path=False, orient_q=None,
                       base_frame="base_link", link="gripper_grasp_link",
                       path_tilt_tol=0.3):
    """Plan the arm group to a specific joint configuration (deterministic).

    Use this for "go to home" or any time you want the arm in a known config
    regardless of previous state.

    joint_values: dict {joint_name: target_position_rad}

    `keep_orientation_along_path`: if True and `orient_q` is given, the gripper
    is held within ±path_tilt_tol rad of `orient_q` (roll/pitch) for EVERY
    point on the trajectory — keeps a carried plate flat so it can't swing
    while the arm reconfigures. Yaw is left free so OMPL can still plan.
    """
    goal = MoveGroup.Goal()
    req = goal.request
    req.group_name = "fairino16_v6_group"
    req.planner_id = planner_id
    req.num_planning_attempts = planning_attempts
    req.allowed_planning_time = planning_time
    req.max_velocity_scaling_factor = vel
    req.max_acceleration_scaling_factor = vel

    c = Constraints()
    for jname, jval in joint_values.items():
        jc = JointConstraint()
        jc.joint_name = jname
        jc.position = jval
        jc.tolerance_above = 0.01
        jc.tolerance_below = 0.01
        jc.weight = 1.0
        c.joint_constraints.append(jc)
    req.goal_constraints.append(c)

    if keep_orientation_along_path and orient_q is not None:
        path_oc = OrientationConstraint()
        path_oc.header.frame_id = base_frame
        path_oc.link_name = link
        path_oc.orientation = orient_q
        path_oc.absolute_x_axis_tolerance = path_tilt_tol
        path_oc.absolute_y_axis_tolerance = path_tilt_tol
        path_oc.absolute_z_axis_tolerance = 3.1416   # yaw free along path
        path_oc.weight = 1.0
        path_constraints = Constraints()
        path_constraints.orientation_constraints.append(path_oc)
        req.path_constraints = path_constraints

    if exec_client is not None:
        return _send_plan_validate_execute(node, mg, exec_client, goal)
    goal.planning_options.plan_only = False
    return _send_and_wait(node, mg, goal)


def plan_gripper(node, mg, joint_value, vel=0.5):
    goal = MoveGroup.Goal()
    req = goal.request
    req.group_name = "gripper"
    req.num_planning_attempts = 5
    req.allowed_planning_time = 2.0
    req.max_velocity_scaling_factor = vel
    req.max_acceleration_scaling_factor = vel

    jc = JointConstraint()
    jc.joint_name = "gripper_finger1_joint"
    jc.position = joint_value
    jc.tolerance_above = 0.01
    jc.tolerance_below = 0.01
    jc.weight = 1.0

    c = Constraints()
    c.joint_constraints.append(jc)
    req.goal_constraints.append(c)
    goal.planning_options.plan_only = False
    return _send_and_wait(node, mg, goal)


def _apply_scene(node, scene_client, ps, timeout=5.0, quiet_failure=False):
    """Push a PlanningScene diff via the /apply_planning_scene SERVICE.

    Synchronous (blocks until MoveIt applies the change). Relies on a
    MultiThreadedExecutor spinning the node in a background thread, so the
    service response callback can run concurrently with our blocking wait.
    quiet_failure: expected-failure diffs (e.g. purge detaching from links
    that hold nothing on a fresh scene) log at debug, not ERROR.
    """
    req = ApplyPlanningScene.Request()
    req.scene = ps
    future = scene_client.call_async(req)
    deadline = time.time() + timeout
    while not future.done() and time.time() < deadline:
        time.sleep(0.01)
    if not future.done():
        node.get_logger().error("apply_planning_scene timed out")
        return False
    result = future.result()
    if result is None or not result.success:
        if quiet_failure:
            node.get_logger().debug(
                "apply_planning_scene returned failure (expected: no-op diff)")
        else:
            node.get_logger().error("apply_planning_scene returned failure")
        return False
    return True


def spawn_obstacle_plates(node, scene_client, deck_names):
    """Spawn plates as STATIC CollisionObjects (not attached) at the given
    decks. These act as obstacles the planner avoids. They have unique IDs
    so they don't conflict with `the_plate` (which is what pick_place picks).
    """
    if not deck_names:
        return True
    for i, spec in enumerate(deck_names):
        # spec = "deck" (obstacle is the run's own plate type) or
        # "deck:type" (e.g. deck_9_10_pos1:8ml — a DIFFERENT rack parked
        # there; real collision observed with the carried plate 2026-11-19).
        deck, _, _ptype = spec.partition(":")
        _mesh_file = None
        if _ptype:
            if _ptype not in PLATE_TYPES:
                raise ValueError(f"unknown obstacle plate type '{_ptype}' "
                                 f"in --also-spawn-at '{spec}'")
            _mesh_file = PLATE_TYPES[_ptype]["mesh"]
        obstacle_id = f"obstacle_plate_at_{deck}"
        co = CollisionObject()
        co.header.frame_id = deck
        co.id = obstacle_id
        # Type-parameterized rack MESH (same loader/type as the carried
        # plate unless the spec names one). Mesh origin = bottom center,
        # deck frames are Y-up; float by the per-deck rest float.
        co.meshes.append(_load_plate_mesh(_mesh_file))
        p = Pose()
        p.position.y = rest_float_for(deck)
        p.orientation = Quaternion(w=1.0)
        co.mesh_poses.append(p)
        co.operation = CollisionObject.ADD

        # Allow this obstacle to touch the deck/unchained surfaces it sits on
        acm = AllowedCollisionMatrix()
        acm.default_entry_names = [obstacle_id]
        acm.default_entry_values = [True]

        ps = PlanningScene(); ps.is_diff = True
        ps.world.collision_objects.append(co)
        ps.allowed_collision_matrix = acm
        _apply_scene(node, scene_client, ps)
        node.get_logger().info(
            f"   spawned obstacle plate '{obstacle_id}' at {deck}")
    return True


def purge_obstacle_plates(node, scene_client, deck_names):
    """Remove obstacle plates spawned by spawn_obstacle_plates."""
    for deck in deck_names:
        obstacle_id = f"obstacle_plate_at_{deck}"
        rm = CollisionObject(); rm.id = obstacle_id
        rm.operation = CollisionObject.REMOVE
        ps = PlanningScene(); ps.is_diff = True
        ps.world.collision_objects.append(rm)
        _apply_scene(node, scene_client, ps)
    return True


ALL_DECKS = [
    "deck_9_10_pos1", "deck_9_10_pos2", "deck_9_10_pos3",
    "deck_vortex_pos1", "deck_vortex_pos2", "deck_vortex_pos3",
    "deck_vacuum_filtration",
    "stand_pos1", "stand_pos2", "stand_pos3", "stand_pos4",
    "stand_pos5", "stand_pos6", "stand_pos7", "stand_pos8",
    "table_top",
]


def purge_plate(node, scene_client):
    """Remove `the_plate` AND all obstacle plates from the scene. Idempotent;
    call at script startup to wipe leftover state from a previous run.

    ORDER MATTERS (MoveIt semantics): removing an AttachedCollisionObject
    RE-INSERTS the object into the world scene. So detach from every
    candidate link FIRST, and only THEN remove from the world — the old
    world-remove-first order left the detached plate in the world forever
    ("purge reports success but removes nothing", ghost plates poisoning
    every back-to-back run).
    """
    # 1. Detach from every link the plate could plausibly be attached to
    #    (each detach may drop a copy into the world).
    for parent in ["gripper_grasp_link"] + ALL_DECKS:
        rm = AttachedCollisionObject()
        rm.link_name = parent
        rm.object.id = PLATE_ID
        rm.object.operation = CollisionObject.REMOVE
        ps = PlanningScene(); ps.is_diff = True
        ps.robot_state.is_diff = True
        ps.robot_state.attached_collision_objects.append(rm)
        _apply_scene(node, scene_client, ps, quiet_failure=True)

    # 2. NOW remove from the world: the plate (possibly just dropped there by
    #    a detach) and every obstacle plate any previous run may have spawned
    #    (a later run without --also-spawn-at wouldn't know about them).
    ps2 = PlanningScene(); ps2.is_diff = True
    ids = [PLATE_ID] + [f"obstacle_plate_at_{d}" for d in ALL_DECKS]
    for oid in ids:
        rm_world = CollisionObject(); rm_world.id = oid
        rm_world.operation = CollisionObject.REMOVE
        ps2.world.collision_objects.append(rm_world)
    _apply_scene(node, scene_client, ps2, quiet_failure=True)
    return True


def _attach_plate(node, scene_client, link_name, pose, current_parent=None,
                  extra_touch=None):
    """Attach the plate to `link_name` with the given pose-in-link.
    If `current_parent` is given, first detach from there.

    Always uses AttachedCollisionObject — the plate is never a free world
    object, so we never depend on ACM diffs for non-URDF links. touch_links
    handles all the collision whitelisting cleanly.
    """
    # Detach from previous parent first (if any)
    if current_parent is not None:
        rm = AttachedCollisionObject()
        rm.link_name = current_parent
        rm.object.id = PLATE_ID
        rm.object.operation = CollisionObject.REMOVE
        ps_rm = PlanningScene(); ps_rm.is_diff = True
        ps_rm.robot_state.is_diff = True
        ps_rm.robot_state.attached_collision_objects.append(rm)
        if not _apply_scene(node, scene_client, ps_rm):
            return False

    # Attach to new link — the type-parameterized rack MESH (single source
    # of truth; the legacy box is gone from the flow).
    aco = AttachedCollisionObject()
    aco.link_name = link_name
    aco.object.id = PLATE_ID
    aco.object.header.frame_id = link_name
    aco.object.meshes.append(_load_plate_mesh())
    aco.object.mesh_poses.append(pose)
    aco.object.operation = CollisionObject.ADD
    touch = DEFAULT_TOUCH_LINKS + [link_name] + (extra_touch or [])
    # HW: the gripper<->plate interface whitelist applies at the GRASP
    # INSTANT too (plate still deck-attached) — a force-limited close is
    # commanded past the plate surface (e.g. 80mm vs 85.5mm skirt), so the
    # rigid model's knuckle-vs-plate verdicts are the same phantom class as
    # the held-carry ones. Everything vs instrument/world stays strict.
    if HW_RUN:
        touch = touch + PLATE_TOUCH_GRIPPER_LINKS_HW
    aco.touch_links = touch

    ps = PlanningScene(); ps.is_diff = True
    ps.robot_state.is_diff = True
    ps.robot_state.attached_collision_objects.append(aco)
    return _apply_scene(node, scene_client, ps)


def _deck_rest_touch(deck_name):
    """Structural links the plate legitimately contacts while RESTING on this
    deck — whitelisted only for the deck attach, never for the carry."""
    if deck_name.startswith("stand_pos"):
        return ["plate_stand", "table", "table_top"]
    if deck_name == "table_top":
        return ["table"]
    return ["unchained_junior"]     # instrument decks: plate sits in its nest


_LAST_REST_POSE = {}  # deck -> deck-frame rest pose last applied by attach


def attach_plate_to_deck(node, scene_client, deck_name, current_parent=None,
                         offset_deck=None):
    """Attach plate to a deck link, bottom flush at the deck origin (Y-up).

    The rack mesh origin is at its BOTTOM CENTER, so unlike the legacy
    center-origin box (which needed a half-height lift), the mesh sits flush
    with y = 0 in the deck frame.

    offset_deck: optional (x, y, z) in the DECK frame — used to place the
    virtual plate at the TAUGHT real position instead of the model marker,
    so grasp collision checks see the true relative geometry.
    """
    pose = Pose()
    # Per-deck float: nests keep the measured 5mm stand-off; stand/table
    # seat flush (0.5mm — visually touching, keeps FCL out of the
    # ambiguous zero-gap case at the grasp instant).
    pose.position.y = rest_float_for(deck_name)
    if offset_deck is not None:
        pose.position.x += offset_deck[0]
        pose.position.y += offset_deck[1]
        pose.position.z += offset_deck[2]
    _LAST_REST_POSE[deck_name] = (pose.position.x, pose.position.y,
                                  pose.position.z)
    return _attach_plate(node, scene_client, deck_name, pose, current_parent,
                         extra_touch=_deck_rest_touch(deck_name))


import numpy as _np


def _quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x*x + y*y + z*z + w*w) or 1.0
    x, y, z, w = x/n, y/n, z/n, w/n
    return _np.array([
        [1-2*(y*y+z*z),   2*(x*y-z*w),   2*(x*z+y*w)],
        [2*(x*y+z*w),   1-2*(x*x+z*z),   2*(y*z-x*w)],
        [2*(x*z-y*w),     2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def _R_to_quat(R):
    t = _np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    else:
        i = int(_np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
        if i == 0:
            s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
            w = (R[2, 1] - R[1, 2]) / s; x = 0.25 * s
            y = (R[0, 1] + R[1, 0]) / s; z = (R[0, 2] + R[2, 0]) / s
        elif i == 1:
            s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
            w = (R[0, 2] - R[2, 0]) / s; x = (R[0, 1] + R[1, 0]) / s
            y = 0.25 * s; z = (R[1, 2] + R[2, 1]) / s
        else:
            s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
            w = (R[1, 0] - R[0, 1]) / s; x = (R[0, 2] + R[2, 0]) / s
            y = (R[1, 2] + R[2, 1]) / s; z = 0.25 * s
    return Quaternion(x=float(x), y=float(y), z=float(z), w=float(w))


def _tf_to_T(tf):
    M = _np.eye(4)
    M[:3, :3] = _quat_to_R(tf.transform.rotation)
    M[:3, 3] = [tf.transform.translation.x,
                tf.transform.translation.y,
                tf.transform.translation.z]
    return M


def attach_plate_to_gripper(node, scene_client, current_parent, buf=None,
                            source_deck=None):
    """Attach the plate to gripper_grasp_link as a RIGID grasp (pxrd pattern).

    Instead of a hand-derived fixed pose (which silently desyncs whenever the
    mesh axis convention changes — exactly what happened when the wp meshes
    were rotated to the deck convention), read the ACTUAL TF at grasp time:
    the plate rests on `source_deck` at the rest pose, so
        plate_in_gripper = inv(T(base<-gripper)) @ T(base<-deck) @ T(rest).
    The plate stays exactly where it physically is.
    """
    if buf is not None and source_deck is not None:
        T_grip = _tf_to_T(lookup_tf(node, buf, "base_link", "gripper_grasp_link"))
        T_deck = _tf_to_T(lookup_tf(node, buf, "base_link", source_deck))
        # The hold must be measured against the SAME rest pose the deck
        # attach used (taught XY + nest shift included). Measuring against
        # the raw model marker folded the SOURCE deck's taught offset into
        # every place — the long-lived "place off more than pick" ghost.
        T_rest = _np.eye(4)
        T_rest[:3, 3] = _LAST_REST_POSE.get(
            source_deck, (0.0, rest_float_for(source_deck), 0.0))
        T_pg = _np.linalg.inv(T_grip) @ T_deck @ T_rest
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = T_pg[:3, 3]
        pose.orientation = _R_to_quat(T_pg[:3, :3])
        # Record the MEASURED hang: plate origin (bottom center) distance
        # below the TCP along gripper +Z. The place descend must target
        # deck + THIS + float — targeting the nominal grasp_offset drives
        # the plate pick_lift-deep into the nest floor (the old snap-attach
        # silently hid exactly this).
        global HELD_BOTTOM_BELOW_TCP, HELD_R_PG, HELD_P_PG
        HELD_BOTTOM_BELOW_TCP = float(T_pg[2, 3])
        HELD_R_PG = T_pg[:3, :3].copy()
        HELD_P_PG = T_pg[:3, 3].copy()
        node.get_logger().info(
            f"   rigid hold: plate bottom {HELD_BOTTOM_BELOW_TCP*1000:.1f}mm "
            f"below TCP (nominal {plate_bottom_below_tcp(PLATE_HEIGHT)*1000:.1f}mm), "
            f"lateral ({T_pg[0,3]*1000:+.1f}, {T_pg[1,3]*1000:+.1f})mm in gripper frame")
        return _attach_plate(node, scene_client, "gripper_grasp_link", pose,
                             current_parent)
    # legacy fallback (fixed pose — only used if TF unavailable)
    pose = Pose()
    pose.position.z = plate_bottom_below_tcp(PLATE_HEIGHT)
    pose.orientation = ATTACH_Q
    return _attach_plate(
        node, scene_client, "gripper_grasp_link", pose, current_parent)


VISION_REFS_FILE = os.path.expanduser("~/Ks_FR/unchained_ui/vision_refs.yaml")
NEST_REF_FILE = os.path.expanduser("~/Ks_FR/unchained_ui/nest_ref.yaml")
NEST_CACHE_FILE = "/tmp/unchained_nest_cache.yaml"


def _nest_measure(node, buf, timeout=6.0, min_n=5):
    """Median base-frame positions of the nest-tracker ArUco markers.

    Returns {marker_id_str: [x, y, z] in base_link} (all configured markers
    present) or None. Needs the nest_tracker node and the hand-eye TF.
    """
    import json as _json
    from std_msgs.msg import String as _String
    got = []

    def _cb(m):
        d = _json.loads(m.data)
        if d.get("found"):
            got.append(d["markers"])

    sub = node.create_subscription(_String, "/nest_tracker/status", _cb, 10)
    t0 = time.time()
    while len(got) < min_n and time.time() - t0 < timeout:
        time.sleep(0.05)
    node.destroy_subscription(sub)
    if len(got) < 3:
        return None
    try:
        T = _tf_to_T(lookup_tf(node, buf, "base_link",
                               "camera_color_optical_frame"))
    except RuntimeError:
        node.get_logger().warning(
            "nest-track: no camera TF — hand-eye publisher running?")
        return None
    ids = sorted(got[0].keys())
    out = {}
    for mid in ids:
        pcam = _np.median(_np.array([g[mid]["xyz"] for g in got]), axis=0)
        out[mid] = [float(v) for v in (T @ _np.append(pcam, 1.0))[:3]]
    return out


def _nest_delta(ref, now):
    """Planar rigid transform (R(theta), via centroids) from two marker
    pairs. Returns dict(theta_rad, c_ref, c_now, dz_mm, apply(v)->v')."""
    ids = sorted(ref.keys())
    p = _np.array([ref[i][:2] for i in ids])
    q = _np.array([now[i][:2] for i in ids])
    a_ref = math.atan2(*(p[1] - p[0])[::-1])
    a_now = math.atan2(*(q[1] - q[0])[::-1])
    th = (a_now - a_ref + math.pi) % (2 * math.pi) - math.pi
    c_p, c_q = p.mean(axis=0), q.mean(axis=0)
    dz = float(_np.mean([now[i][2] - ref[i][2] for i in ids])) * 1000.0
    R = _np.array([[math.cos(th), -math.sin(th)],
                   [math.sin(th), math.cos(th)]])

    def apply(v):          # v: base-frame (x, y) -> corrected (x, y)
        w = R @ (_np.asarray(v[:2]) - c_p) + c_q
        return float(w[0]), float(w[1])

    return {"theta": th, "c_ref": c_p, "c_now": c_q, "dz_mm": dz,
            "shift_mm": [float(x) * 1000.0 for x in (c_q - c_p)],
            "apply": apply}


def _vision_measure(node, buf, timeout=6.0, min_n=6):
    """Median plate pose from the D405 localizer, in base_link.

    Returns {"base_xyz": [m], "yaw_deg": float, "n": int} or None when the
    localizer isn't detecting / camera TF missing. Camera-frame points go
    through base_link <- camera_color_optical_frame, which exists only
    while the hand-eye static TF publisher is up.
    """
    import json as _json
    from std_msgs.msg import String as _String
    got = []

    def _cb(m):
        d = _json.loads(m.data)
        if d.get("found"):
            got.append((d["grasp"]["center_xyz_m"], d["yaw_deg"]))

    sub = node.create_subscription(_String, "/plate_localizer/status", _cb, 10)
    t0 = time.time()
    while len(got) < min_n and time.time() - t0 < timeout:
        time.sleep(0.05)
    node.destroy_subscription(sub)
    if len(got) < 3:
        return None
    try:
        T = _tf_to_T(lookup_tf(node, buf, "base_link",
                               "camera_color_optical_frame"))
    except RuntimeError:
        node.get_logger().warning(
            "vision: no base_link<-camera_color_optical_frame TF — is the "
            "hand-eye static TF publisher running?")
        return None
    pcam = _np.median(_np.array([g[0] for g in got]), axis=0)
    pb = (T @ _np.append(pcam, 1.0))[:3]
    return {"base_xyz": [float(v) for v in pb],
            "yaw_deg": float(_np.median([g[1] for g in got])),
            "n": len(got)}


def load_taught_calib():
    """Taught per-deck calibration ledger (written by the UI teach panel)."""
    path = os.path.expanduser("~/Ks_FR/unchained_ui/deck_calib.yaml")
    if not os.path.exists(path):
        return {}
    import yaml as _yaml
    with open(path) as f:
        return _yaml.safe_load(f) or {}


def taught_offset_deck_frame(node, buf, deck, calib_entry):
    """Convert a taught base_link-frame (dx,dy,dz) mm delta into the deck's
    local frame, for placing the VIRTUAL plate at the taught real position."""
    # Z is ZERO: the resting plate sits on the model pocket floor. It
    # briefly borrowed the deck's PLACE dz as "true floor error", but
    # taught place_dz encodes the user's release preference (fins, hover
    # style; +8..16mm observed) — borrowing it floated a phantom plate
    # that blocked the pos3 20ml pick descend and silently shrank measured
    # holds / lowered releases (2026-11-23). place_dz now acts ONLY when
    # the deck is the place TARGET; pick-time geometry is model + pick XY.
    _xy = calib_entry.get("dxy_mm_by_type", {}).get(
        PLATE_TYPE) or [calib_entry.get("dx_mm", 0.0),
                        calib_entry.get("dy_mm", 0.0)]
    d_base = _np.array([_xy[0], _xy[1], 0.0]) / 1000.0
    R_deck = _quat_to_R(lookup_tf(node, buf, "base_link", deck).transform.rotation)
    return (R_deck.T @ d_base).tolist()


def goto_above_deck(node, mg, buf, deck, hover, vel, yaw_tol):
    tf = lookup_tf(node, buf, "base_link", deck)
    return plan_arm_pose(node, mg, "base_link", "gripper_grasp_link",
                         tf.transform.translation.x,
                         tf.transform.translation.y,
                         tf.transform.translation.z + hover,
                         DOWN_Q, vel=vel, yaw_tol=yaw_tol)


def goto_at_deck(node, mg, buf, deck, grasp_offset, vel, yaw_tol):
    tf = lookup_tf(node, buf, "base_link", deck)
    return plan_arm_pose(node, mg, "base_link", "gripper_grasp_link",
                         tf.transform.translation.x,
                         tf.transform.translation.y,
                         tf.transform.translation.z + grasp_offset,
                         DOWN_Q, vel=vel, yaw_tol=yaw_tol)


def cartesian_move(node, cart_client, exec_client, base_frame, link,
                   x, y, z, q, vel=0.2, max_step=0.005):
    """Plan + execute a straight-line Cartesian move from current pose to (x,y,z,q).

    Collision-checked every `max_step` (5 mm). Returns (ok, fraction, n_pts, details).
    `ok` is True only if fraction >= 0.99 AND execution succeeded.
    """
    target = Pose()
    target.position.x = x; target.position.y = y; target.position.z = z
    target.orientation = q

    # ----- Plan -----
    req = GetCartesianPath.Request()
    req.header.frame_id = base_frame
    req.group_name = "fairino16_v6_group"
    req.link_name = link
    req.max_step = max_step
    req.jump_threshold = 0.0          # no joint-jump check (we trust IK continuity)
    req.avoid_collisions = True
    req.waypoints = [target]

    fut = cart_client.call_async(req)
    deadline = time.time() + 10.0
    while not fut.done() and time.time() < deadline:
        time.sleep(0.02)
    if not fut.done():
        return False, 0.0, 0, "cartesian-plan: service timed out"
    res = fut.result()
    fraction = res.fraction
    traj = res.solution
    n_pts = len(traj.joint_trajectory.points) if traj.joint_trajectory.points else 0
    if fraction < 0.99:
        return False, fraction, n_pts, (
            f"cartesian-plan: only {fraction*100:.1f}% reachable as a straight line "
            f"(blocked by collision or singularity beyond that point)")

    # ----- Execute -----
    goal = ExecuteTrajectory.Goal()
    goal.trajectory = traj
    fut = exec_client.send_goal_async(goal)
    deadline = time.time() + 10.0
    while not fut.done() and time.time() < deadline:
        time.sleep(0.02)
    if not fut.done():
        return False, fraction, n_pts, "cartesian-exec: send timeout"
    h = fut.result()
    if h is None or not h.accepted:
        return False, fraction, n_pts, "cartesian-exec: rejected"
    rfut = h.get_result_async()
    deadline = time.time() + 60.0
    while not rfut.done() and time.time() < deadline:
        time.sleep(0.02)
    if not rfut.done():
        return False, fraction, n_pts, "cartesian-exec: result timeout"
    code = rfut.result().result.error_code.val
    if code != 1:
        return False, fraction, n_pts, f"cartesian-exec: MoveItErrorCode {code}"

    s = _trajectory_stats(traj)
    return True, fraction, n_pts, (
        f"frac=1.0, {n_pts}pts, travel={s['travel']:.2f}rad "
        f"({s['worst_joint']}={s['worst_travel']:.2f}), "
        f"traj_dur={s['duration']:.1f}s")


# ============================================================================
# Phase-logged step runner. Prints planner, target, duration, outcome for every
# phase so a failure tells you WHAT failed and HOW LONG it took, no guessing.
# ============================================================================

def _run_phase(node, phases, name, planner, fn, max_retries=4, **details):
    """Run a phase function, log start/end, append to phases list.

    On failure, automatically retries up to `max_retries` times. OMPL planning
    has random sampling — a phase that fails once may succeed on retry with a
    different seed. Real-cobot pick-and-place loops do the same thing.
    """
    bar = "=" * 64
    node.get_logger().info(bar)
    node.get_logger().info(f"PHASE: {name}   [{planner}]")
    for k, v in details.items():
        node.get_logger().info(f"   {k}: {v}")

    t0 = time.time()
    last_detail_str = ""
    for attempt in range(max_retries + 1):
        attempt_t0 = time.time()
        ok, *extra = fn()
        attempt_dur = time.time() - attempt_t0
        last_detail_str = extra[-1] if extra else ""
        if ok:
            total_dur = time.time() - t0
            note = f" (succeeded on retry {attempt})" if attempt > 0 else ""
            phases.append((name, planner, total_dur, True, last_detail_str + note))
            node.get_logger().info(f"   [OK]   {total_dur:.2f}s   {last_detail_str}{note}")
            return True
        # Failed this attempt
        node.get_logger().warning(
            f"   attempt {attempt+1}/{max_retries+1} failed in {attempt_dur:.2f}s: "
            f"{last_detail_str}")

    # All attempts exhausted
    total_dur = time.time() - t0
    phases.append((name, planner, total_dur, False, last_detail_str))
    node.get_logger().error(f"   [FAIL] {total_dur:.2f}s   {last_detail_str}")
    return False


def _print_config(node, args):
    """Print all run parameters at the start so logs are self-documenting."""
    bar = "=" * 64
    node.get_logger().info(bar)
    node.get_logger().info("RUN CONFIG")
    node.get_logger().info(bar)
    for k, v in sorted(vars(args).items()):
        node.get_logger().info(f"  {k:24s} = {v}")
    node.get_logger().info(bar)


def _extract_travel(info_str):
    """Pull the 'travel=X.XX' number out of a phase info string for aggregating."""
    import re
    m = re.search(r"travel=([\d.]+)", info_str)
    return float(m.group(1)) if m else 0.0


def _clean_exit(code):
    """Deterministic process exit. rclpy.shutdown() + interpreter teardown
    races the daemon MultiThreadedExecutor thread inside the rcl C layer
    ('terminate called without an active exception', abort, rc 250) on an
    otherwise clean run — seen intermittently since the first sim sessions.
    Flush output (the log is the interface) and use os._exit to skip the
    racy teardown entirely."""
    sys.stdout.flush()
    sys.stderr.flush()
    try:
        rclpy.try_shutdown()
    except Exception:
        pass
    os._exit(code)


def _print_summary(node, phases):
    bar = "=" * 64
    node.get_logger().info(bar)
    node.get_logger().info("PHASE SUMMARY")
    node.get_logger().info(bar)
    total_dur = 0.0
    total_travel = 0.0
    n_retried = 0
    n_failed = 0
    for name, planner, dur, ok, info in phases:
        mark = "OK  " if ok else "FAIL"
        node.get_logger().info(
            f"  [{mark}] {name:35s} {planner:11s} {dur:6.2f}s   {info}")
        total_dur += dur
        total_travel += _extract_travel(info)
        if "retry" in info: n_retried += 1
        if not ok: n_failed += 1
    node.get_logger().info(bar)
    node.get_logger().info(f"  TOTAL motion time:  {total_dur:6.2f} s")
    node.get_logger().info(f"  TOTAL joint travel: {total_travel:6.2f} rad   "
                           f"(lower = smoother across whole cycle)")
    node.get_logger().info(f"  Phases retried:     {n_retried}")
    node.get_logger().info(f"  Phases failed:      {n_failed}")
    node.get_logger().info(bar)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--source", required=True)
    p.add_argument("--target", required=True)
    p.add_argument("--hover", type=float, default=0.15,
                   help="Height (m) above deck for approach/lift (default 0.15)")
    p.add_argument("--plate-type", choices=sorted(PLATE_TYPES),
                   default="sd",
                   help="Well-plate rack type being carried. Sets the rack "
                        "height and collision mesh: "
                        + "; ".join(f"{k}: h={v['height']*1000:.1f}mm "
                                    f"({v['mesh']})"
                                    for k, v in PLATE_TYPES.items())
                        + ". All share a 127.5 x 85.2 mm footprint. "
                          "Default sd.")
    p.add_argument("--grasp-offset", type=float, default=None,
                   help="TCP height above the deck/table dot at grasp & place. "
                        "Default is computed from the selected --plate-type: "
                        "(height - GRIP_DEPTH/2) + PAD_OFFSET_FROM_TCP, which "
                        "puts the gripper pads on the top 12 mm of the rack, "
                        "with the rest hanging below. Tune PAD_OFFSET_FROM_TCP "
                        "in pick_place.py if the pads don't visually align.")
    p.add_argument("--pick-lift", type=float, default=0.004,
                   help="Extra height (m) added to --grasp-offset for the DECK "
                        "PICK only (not the table place). Raises where the gripper "
                        "closes so the fingertips don't bottom out on the deck. "
                        "Default 0.020 = grip 20 mm higher than the place height.")
    p.add_argument("--grip-value", type=float, default=-0.64,
                   help="Gripper joint target when gripping (default -0.64, "
                        "nearly fully closed). The AG-145 is FORCE-controlled: "
                        "it closes toward this target and STOPS on the plate when "
                        "it meets resistance (force = gripper_force_pct on the "
                        "bridge). So this just needs to be tighter than the plate; "
                        "the force sensor decides the real grip. Use --grip-mm to "
                        "command a specific width instead.")
    p.add_argument("--grip-mm", type=float, default=None,
                   help="Jaw opening (mm) to close to when gripping the plate. "
                        "Overrides --grip-value. E.g. --grip-mm 70. Uses the "
                        "GRIPPER_STROKE_MM calibration in pick_place.py.")
    p.add_argument("--source-z-trim", type=float, default=0.0,
                   help="mm. Raise (+) or lower (-) the SOURCE deck height "
                        "for this run only — hardware Z calibration. Once a "
                        "trim is proven, bake it into the deck marker (xacro).")
    p.add_argument("--target-z-trim", type=float, default=0.0,
                   help="mm. Same as --source-z-trim for the TARGET deck.")
    p.add_argument("--vel", type=float, default=0.2,
                   help="Arm velocity scaling (default 0.2 for sim). In "
                        "hardware mode, clamped to <=0.10 unless explicitly "
                        "overridden with --vel.")
    p.add_argument("--hardware", action="store_true",
                   help="Hardware-safe defaults: clamps --vel to 0.10 max "
                        "and sets it to 0.05 if not otherwise specified. "
                        "Set this flag whenever running against the real "
                        "robot (bridge.launch.py is active).")
    p.add_argument("--no-gripper", action="store_true",
                   help="Skip all gripper open/close phases. Required when "
                        "running on real hardware until a gripper bridge "
                        "(separate from the arm bridge) is implemented. "
                        "Useful for testing the arm motion sequence in "
                        "isolation. Plate attach/detach (visual only) still "
                        "happens for sim consistency.")
    p.add_argument("--pre-release-lift", type=float, default=0.015,
                   help="Cartesian lift before opening at place (m, default 0.015). "
                        "Gives the fingertips clearance from the table/deck before "
                        "they spread — canonical industrial release behavior.")
    p.add_argument("--path-tilt-tol", type=float, default=0.035,
                   help="Tilt tolerance (rad) for the gripper on every OMPL "
                        "phase executed while carrying the plate. Default "
                        "0.035 (~2°) — a HARD limit, because the racks carry "
                        "OPEN vials. Loosen only if constrained transit "
                        "planning genuinely cannot find a path.")
    p.add_argument("--keep-plate-flat", action=argparse.BooleanOptionalAction,
                   default=True,
                   help="Hold the grasp orientation as a PATH constraint "
                        "(gripper within --path-tilt-tol of the grasp "
                        "orientation for the entire trajectory) on every "
                        "carried OMPL phase (via-home and transit-above-"
                        "target; Cartesian phases keep a fixed orientation "
                        "by construction). ON by default — the racks carry "
                        "OPEN vials. Disable with --no-keep-plate-flat only "
                        "for diagnostics with an empty rack.")
    p.add_argument("--transit-time", type=float, default=15.0,
                   help="OMPL planning time for the constrained transit phase "
                        "(seconds). Path constraints make planning slower, so "
                        "this is longer than the default 5s used for other "
                        "OMPL phases (default 15.0).")
    p.add_argument("--planner", default="RRTstar",
                   help="OMPL planner ID. RRTstar = asymptotically optimal "
                        "(keeps refining path as long as planning time allows). "
                        "RRTConnect = fast but greedy. PRMstar / BITstar also "
                        "available (depends on moveit config). Default RRTstar.")
    p.add_argument("--planning-time", type=float, default=10.0,
                   help="OMPL planning time per attempt for non-transit phases "
                        "(seconds). Longer time on RRTstar = smoother path. "
                        "Default 10.0.")
    p.add_argument("--num-attempts", type=int, default=30,
                   help="OMPL number of independent planning attempts. MoveIt "
                        "picks the best (shortest) result among all attempts. "
                        "More attempts = higher chance of a clean path but "
                        "slower wall-clock. Default 30.")
    p.add_argument("--yaw-tol", type=float, default=0.4,
                   help="Yaw tolerance (rad) for gripper orientation. ~0.4 (≈23°) "
                        "keeps fingers along the plate's short side but gives IK "
                        "room. Tighten to 0.15 if grip is rotating too far; loosen "
                        "to 1.0 if a deck refuses to plan")
    p.add_argument("--hover-only", action="store_true",
                   help="Stop at the hover above the source with the jaws "
                        "open — identical phases to a real pick (home, "
                        "IK-seeded approach, trims+taught calib applied) "
                        "minus descend/close. Used by the teach workflow.")
    p.add_argument("--vision-trim", action="store_true",
                   help="HARDWARE+camera: at the pick hover, measure the "
                        "plate with the D405 localizer and apply the small "
                        "dx/dy/dyaw delta vs this deck+type's stored vision "
                        "reference (unchained_ui/vision_refs.yaml). Gated by "
                        "--vision-trim-max; fails OPEN to taught behavior "
                        "with a warning if no detection/reference/TF.")
    p.add_argument("--vision-trim-max", type=float, default=8.0,
                   help="Max |dx|,|dy| (mm) and dyaw*2 (deg) a vision trim "
                        "may apply; larger deltas are refused (no trim).")
    p.add_argument("--vision-ref-capture", action="store_true",
                   help="Capture mode: run the pick pipeline to the hover, "
                        "measure the (verified well-seated) plate with the "
                        "camera, store it as this deck+type's vision "
                        "reference, and exit. No descend, no grip.")
    p.add_argument("--nest-track", action="store_true",
                   help="HARDWARE+camera: correct taught values at decks "
                        "listed in unchained_ui/nest_ref.yaml using the "
                        "ArUco markers on the instrument face (the unchained "
                        "creeps on its wheels; the markers measure its rigid "
                        "planar drift). Applies at the source hover and/or "
                        "after the transit to the target. Gated; soft-fails "
                        "to taught-only with a warning.")
    p.add_argument("--nest-survey-ttl", type=float, default=30.0,
                   help="Minutes a nest-survey measurement stays valid. "
                        "Within the TTL, runs reuse the cached measurement "
                        "and SKIP the survey detour (the instrument drifts "
                        "over days, not minutes). 0 = survey every run. "
                        "Cache dies on reboot and on reference re-capture.")
    p.add_argument("--nest-track-max", type=float, default=15.0,
                   help="Max |shift| (mm) and theta*7.5 (deg) a nest-track "
                        "correction may apply; beyond that it is refused "
                        "(instrument moved too much — re-teach/reseat).")
    p.add_argument("--nest-ref-capture", action="store_true",
                   help="Capture mode: run the pick pipeline to the hover "
                        "over --source (a nest deck with VERIFIED-GOOD "
                        "taught values), measure the ArUco markers, store "
                        "them as that deck's nest reference, and exit.")
    p.add_argument("--pick-only", action="store_true",
                   help="Stop after the carry reaches the via-home pose: the "
                        "plate stays in the gripper (and attached in the "
                        "scene). Pair with a later --place-held run.")
    p.add_argument("--place-held", action="store_true",
                   help="Place a plate that is ALREADY in the gripper "
                        "(recovery / second half of --pick-only). Skips all "
                        "source-side phases; attaches the plate at the "
                        "NOMINAL hold; --source is ignored (pass any deck). "
                        "Place orientation falls back to DOWN_Q.")
    p.add_argument("--place-hover-only", action="store_true",
                   help="Full pick + carry, then STOP hovering above the "
                        "target with the plate held — PLACE teaching: drag "
                        "the plate to its seat, then Capture PLACE.")
    p.add_argument("--no-plate", action="store_true",
                   help="Diagnostic: skip spawning the plate entirely. Lets us "
                        "isolate whether the descent failure is caused by the "
                        "plate's presence in the planning scene")
    p.add_argument("--also-spawn-at", default="",
                   help="Comma-separated list of additional deck names to spawn "
                        "static plate obstacles at, BEFORE the pick. Lets you "
                        "simulate scenarios like 'plate already on deck_9_10_pos1, "
                        "now pick from deck_9_10_pos2'. The arm will plan around "
                        "those plates. Example: "
                        "--also-spawn-at deck_9_10_pos1,deck_9_10_pos3")
    args = p.parse_args()

    # ── Plate type: sets rack height + collision mesh for every attach ──
    set_plate_type(args.plate_type)
    print(f"[plate] type '{PLATE_TYPE}': height {PLATE_HEIGHT*1000:.1f}mm, "
          f"mesh {PLATE_MESH_FILE}", file=sys.stderr)

    # ── Grasp offset: default follows the selected plate type ──
    # (height - GRIP_DEPTH/2) + PAD_OFFSET_FROM_TCP
    if args.grasp_offset is None:
        args.grasp_offset = default_grasp_offset(PLATE_HEIGHT)
        print(f"[plate] --grasp-offset defaulted to "
              f"{args.grasp_offset:.4f} m for type '{PLATE_TYPE}'",
              file=sys.stderr)

    # ── Pick grasp height: deck pick stops --pick-lift higher than place ──
    # so the fingertips clear the deck. Place still uses plain grasp_offset.
    pick_offset = args.grasp_offset + args.pick_lift

    # ── Hover must be GRASP-RELATIVE, not absolute ──
    # With tall racks (sd = 77mm) a fixed hover 0.15 sits BELOW the grasp
    # height (0.140+0.020): the "approach above" pose dangled the splayed-open
    # fingertips at rail-top height beside deck_9_10_pos1 (~1mm interference,
    # deterministic contact) and the same low carry grazed the rail mid-swing
    # en route to vortex_pos2. Clamp hover to grasp + pick_lift + clearance.
    HOVER_CLEARANCE = 0.06
    min_hover = args.grasp_offset + args.pick_lift + HOVER_CLEARANCE
    if args.hover < min_hover:
        print(f"[hover] raising --hover {args.hover:.3f} -> {min_hover:.3f} "
              f"(grasp {args.grasp_offset:.3f} + lift {args.pick_lift:.3f} "
              f"+ clearance {HOVER_CLEARANCE:.3f}) for plate '{PLATE_TYPE}'",
              file=sys.stderr)
        args.hover = min_hover

    # ── Gripper width: --grip-mm overrides --grip-value ──
    # On hardware, --grip-mm means the REAL measured pad gap (converted via
    # the two-point hardware calibration); in sim it is the model gap.
    if args.grip_mm is not None:
        if args.hardware:
            args.grip_value = hw_grip_mm_to_joint(args.grip_mm)
            print(f"[gripper] --grip-mm {args.grip_mm} REAL (hw-cal) -> "
                  f"grip-value {args.grip_value:.3f}", file=sys.stderr)
        else:
            args.grip_value = grip_mm_to_joint(args.grip_mm)
            print(f"[gripper] --grip-mm {args.grip_mm} -> grip-value "
                  f"{args.grip_value:.3f} (stroke {GRIPPER_STROKE_MM:.0f}mm)",
                  file=sys.stderr)

    global HW_RUN
    HW_RUN = bool(args.hardware)

    # ── Hardware velocity clamp ──
    # When running against real hardware, refuse to use sim-typical fast speeds.
    # NOTE: the EFFECTIVE arm speed is also gated by the bridge's
    # `movej_vel_pct` (default 3%), so --vel here is a planning scaling only.
    if args.hardware:
        HARDWARE_VEL_CEIL = 0.50
        HARDWARE_VEL_DEFAULT_SAFE = 0.05
        if args.vel > HARDWARE_VEL_CEIL:
            print(f"[hardware] --vel {args.vel} exceeds safety ceiling "
                  f"{HARDWARE_VEL_CEIL}; clamping.", file=sys.stderr)
            args.vel = HARDWARE_VEL_CEIL
        elif args.vel == 0.2:   # user left at sim default
            print(f"[hardware] using safe default --vel "
                  f"{HARDWARE_VEL_DEFAULT_SAFE} instead of sim default 0.2",
                  file=sys.stderr)
            args.vel = HARDWARE_VEL_DEFAULT_SAFE

    rclpy.init()
    node = Node("pick_place")
    _print_config(node, args)
    buf = Buffer(); TransformListener(buf, node)

    # MultiThreadedExecutor spinning in the background so service-call responses
    # arrive even while we're blocked waiting for them. TF callbacks and the
    # service-response callback can run concurrently on different threads.
    cb_group = ReentrantCallbackGroup()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    mg = ActionClient(node, MoveGroup, "/move_action", callback_group=cb_group)
    exec_client = ActionClient(node, ExecuteTrajectory, "/execute_trajectory",
                               callback_group=cb_group)
    scene_client = node.create_client(
        ApplyPlanningScene, "/apply_planning_scene", callback_group=cb_group)
    cart_client = node.create_client(
        GetCartesianPath, "/compute_cartesian_path", callback_group=cb_group)
    ik_client = node.create_client(
        GetPositionIK, "/compute_ik", callback_group=cb_group)
    get_scene_client = node.create_client(
        GetPlanningScene, "/get_planning_scene", callback_group=cb_group)

    node.get_logger().info("Waiting for /move_action ...")
    if not mg.wait_for_server(timeout_sec=15.0):
        node.get_logger().error("move_group not available")
        _clean_exit(1)

    node.get_logger().info("Waiting for /execute_trajectory ...")
    if not exec_client.wait_for_server(timeout_sec=15.0):
        node.get_logger().error("execute_trajectory not available")
        _clean_exit(1)

    node.get_logger().info("Waiting for /apply_planning_scene service ...")
    if not scene_client.wait_for_service(timeout_sec=15.0):
        node.get_logger().error("apply_planning_scene service not available")
        _clean_exit(1)

    node.get_logger().info("Waiting for /compute_cartesian_path service ...")
    if not cart_client.wait_for_service(timeout_sec=15.0):
        node.get_logger().error("compute_cartesian_path not available")
        _clean_exit(1)

    node.get_logger().info("Waiting for /compute_ik service ...")
    if not ik_client.wait_for_service(timeout_sec=15.0):
        node.get_logger().error("compute_ik not available")
        _clean_exit(1)

    node.get_logger().info("Waiting for /get_planning_scene service ...")
    if not get_scene_client.wait_for_service(timeout_sec=15.0):
        node.get_logger().error("get_planning_scene not available")
        _clean_exit(1)

    phases = []  # phase log for the end-of-run summary

    def fail(msg):
        node.get_logger().error(msg)
        _print_summary(node, phases)
        _clean_exit(1)

    # ── NEST REFERENCE CAPTURE: no motion at all. The operator has
    # positioned the camera (drag/jog) so both markers are visible and the
    # taught values are verified good. Measure here, store markers + the
    # current joints as this deck's survey pose, exit.
    if args.nest_ref_capture:
        time.sleep(2.0)
        _nm = _nest_measure(node, buf, timeout=10.0)
        if _nm is None:
            node.get_logger().error(
                "nest-ref-capture: markers not measured (nest_tracker up? "
                "both markers in view? hand-eye TF?)")
            _clean_exit(1)
        _rs = get_current_robot_state(node, get_scene_client)
        _jnow = dict(zip(_rs.joint_state.name, _rs.joint_state.position))
        _sj = {k: float(round(_jnow[k], 5))
               for k in ("j1", "j2", "j3", "j4", "j5", "j6")}
        import yaml as _yaml3
        _nrefs = {}
        if os.path.exists(NEST_REF_FILE):
            with open(NEST_REF_FILE) as _f:
                _nrefs = _yaml3.safe_load(_f) or {}
        _nrefs[args.source] = {
            "markers": _nm, "survey_joints": _sj,
            "captured": time.strftime("%Y-%m-%dT%H:%M:%S")}
        with open(NEST_REF_FILE, "w") as _f:
            _yaml3.safe_dump(_nrefs, _f, sort_keys=False)
        node.get_logger().warning(
            f"NEST REFERENCE stored for {args.source} (markers + survey "
            "joints at the CURRENT pose)")
        _clean_exit(0)

    # ============================================================
    # PHASE 0a: purge any stale plate state  (idempotent reset)
    # ============================================================
    _run_phase(node, phases, "purge stale plate state", "scene-diff",
               lambda: (purge_plate(node, scene_client), "ok"))

    # ============================================================
    # PHASE 0a': spawn extra obstacle plates  (multi-plate scenarios)
    # ============================================================
    extra_decks = [d.strip() for d in args.also_spawn_at.split(",") if d.strip()]
    if extra_decks:
        _run_phase(node, phases,
                   f"spawn obstacle plates at: {', '.join(extra_decks)}",
                   "scene-diff",
                   lambda: (spawn_obstacle_plates(node, scene_client, extra_decks),
                            f"{len(extra_decks)} obstacle(s)"))

    # ============================================================
    # PHASE 0b: go to home pose  (deterministic starting state)
    # ============================================================
    if args.place_held:
        node.get_logger().warning(
            "--place-held: SKIPPING the unconstrained go-home (real plate is "
            "in the gripper; the tilt-constrained via-home will carry it)")
    elif not _run_phase(node, phases, "go to home", "OMPL",
                      lambda: plan_arm_to_joints(node, mg, HOME_JOINTS, vel=args.vel,
                                                  exec_client=exec_client),
                      target_joints=", ".join(f"{k}={v:+.2f}" for k, v in HOME_JOINTS.items())):
        fail("go-to-home failed")

    # ── NEST SURVEY: one detour to the stored survey pose, one marker
    # measurement, stashed for the source/target corrections later. The
    # markers face away from the operating hovers, so a dedicated pose is
    # the only reliable viewpoint. Soft-fail: any problem -> taught-only.
    _NEST_MEAS = {"m": None}
    if args.nest_track and not args.place_held and os.path.exists(NEST_REF_FILE):
        import yaml as _yaml4
        with open(NEST_REF_FILE) as _f:
            _nrefs_all = _yaml4.safe_load(_f) or {}
        _tracked = [d for d in (args.source, args.target) if d in _nrefs_all]
        if _tracked:
            # cache: skip the survey swing when a fresh measurement exists
            _cache = None
            _ref_stamp = _nrefs_all[_tracked[0]].get("captured", "")
            if args.nest_survey_ttl > 0 and os.path.exists(NEST_CACHE_FILE):
                try:
                    with open(NEST_CACHE_FILE) as _f:
                        _c = _yaml4.safe_load(_f) or {}
                    _age_min = (time.time() - _c.get("t", 0)) / 60.0
                    if (_c.get("ref_stamp") == _ref_stamp
                            and _age_min <= args.nest_survey_ttl
                            and _c.get("markers")):
                        _cache = _c
                        node.get_logger().info(
                            f"nest survey SKIPPED: cached measurement "
                            f"{_age_min:.0f} min old (ttl "
                            f"{args.nest_survey_ttl:.0f}) — no detour")
                except Exception:
                    _cache = None
            if _cache:
                _NEST_MEAS["m"] = _cache["markers"]
            elif not _nrefs_all[_tracked[0]].get("survey_joints"):
                node.get_logger().warning(
                    "nest survey: reference has no survey_joints — taught-only")
            else:
                _sj = _nrefs_all[_tracked[0]]["survey_joints"]
                node.get_logger().info(
                    f"nest survey: visiting survey pose for {_tracked[0]}")
                _ok_sv, _info_sv = plan_arm_to_joints(
                    node, mg, _sj, vel=args.vel,
                    planning_time=args.planning_time, planning_attempts=15,
                    planner_id=args.planner, exec_client=exec_client)
                if _ok_sv:
                    time.sleep(1.0)
                    _NEST_MEAS["m"] = _nest_measure(node, buf)
                    if _NEST_MEAS["m"] is None:
                        node.get_logger().warning(
                            "nest survey: markers not measured — taught-only")
                    else:
                        with open(NEST_CACHE_FILE, "w") as _f:
                            _yaml4.safe_dump(
                                {"markers": _NEST_MEAS["m"],
                                 "t": time.time(),
                                 "ref_stamp": _ref_stamp}, _f)
                else:
                    node.get_logger().warning(
                        f"nest survey: could not reach survey pose "
                        f"({_info_sv}) — taught-only")

    plate_parent = None  # tracks the link the plate is currently attached to
    if args.place_held:
        node.get_logger().warning(
            "--place-held: plate assumed IN THE GRIPPER; attaching at the "
            "NOMINAL hold, skipping all source-side phases")
        ok = _run_phase(node, phases, "attach HELD plate to gripper (nominal)",
                        "scene-diff",
                        lambda: (attach_plate_to_gripper(node, scene_client, None),
                                 "ok"))
        if not ok: fail("scene-diff failed")
        plate_parent = "gripper_grasp_link"
    elif args.no_plate:
        node.get_logger().warning("--no-plate: skipping plate spawn (diagnostic)")
    else:
        _src_off = None
        if args.hardware:
            _tc = load_taught_calib().get(args.source)
            if _tc:
                _src_off = taught_offset_deck_frame(node, buf, args.source, _tc)
                node.get_logger().warning(
                    f"virtual plate at TAUGHT position for {args.source}: "
                    f"deck-frame offset {[round(v*1000,1) for v in _src_off]} mm")
        ok = _run_phase(node, phases,
                        f"attach plate to {args.source}", "scene-diff",
                        lambda: (attach_plate_to_deck(node, scene_client, args.source,
                                                      offset_deck=_src_off),
                                 "ok"),
                        link=args.source)
        if not ok: fail("scene-diff failed")
        plate_parent = args.source

    # Resolve source/target deck poses once
    src_tf = lookup_tf(node, buf, "base_link", args.source)
    tgt_tf = lookup_tf(node, buf, "base_link", args.target)
    sx, sy, sz = (src_tf.transform.translation.x,
                  src_tf.transform.translation.y,
                  src_tf.transform.translation.z)
    tx, ty, tz = (tgt_tf.transform.translation.x,
                  tgt_tf.transform.translation.y,
                  tgt_tf.transform.translation.z)
    if args.source_z_trim:
        sz += args.source_z_trim / 1000.0
        node.get_logger().warning(
            f"SOURCE Z-TRIM {args.source_z_trim:+.1f}mm (hardware calibration)")
    if args.target_z_trim:
        tz += args.target_z_trim / 1000.0
        node.get_logger().warning(
            f"TARGET Z-TRIM {args.target_z_trim:+.1f}mm (hardware calibration)")

    # Grasp orientation starts at the mount-compensated down pose; taught
    # per-deck ANGLES (below) may rotate it. Must be defined BEFORE the
    # calib block (first angles-capture deck crashed here, 2026-11-13).
    grasp_q = DOWN_Q

    # ── TAUGHT PER-DECK CALIBRATION (drag-teach overlay, base_link mm) ──
    # Written by the teach panel in unchained_ui: the user hand-guides the
    # gripper to the perfect hover/grasp on the REAL deck and captures the
    # delta vs the model. Applied on top of the model + trims. HARDWARE-ONLY:
    # these are real-world deltas; the sim world is already exact.
    if args.hardware:
        import yaml as _yaml
        _calib_file = os.path.expanduser("~/Ks_FR/unchained_ui/deck_calib.yaml")
        if os.path.exists(_calib_file):
            with open(_calib_file) as _f:
                _calib = _yaml.safe_load(_f) or {}
            for _name, _is_src in ((args.source, True), (args.target, False)):
                _c = _calib.get(_name)
                if not _c:
                    continue
                _xy_t = _c.get("dxy_mm_by_type", {}).get(PLATE_TYPE)
                if _xy_t:
                    # per-type XY: plates seat slightly differently in the
                    # same pocket. Deck dx/dy = untaught-type fallback.
                    _dx = _xy_t[0] / 1000.0; _dy = _xy_t[1] / 1000.0
                else:
                    _dx = _c.get("dx_mm", 0.0) / 1000.0
                    _dy = _c.get("dy_mm", 0.0) / 1000.0
                _dz = _c.get("dz_mm_by_type", {}).get(
                    PLATE_TYPE, _c.get("dz_mm", 0.0)) / 1000.0
                # PLACE dz: the deck's true pocket-floor error, applied when
                # this deck is the TARGET. The pick dz must NOT be applied
                # there — the measured hold already carries grip height, so
                # it would double-count and release too high (2026-11-17).
                _pdz = _c.get("place_dz_mm_by_type", {}).get(
                    PLATE_TYPE, _c.get("place_dz_mm", 0.0)) / 1000.0
                _drpy = _c.get("drpy_deg")
                if _is_src and not args.place_held:
                    sx += _dx; sy += _dy; sz += _dz
                    # A taught Z is ABSOLUTE: the user put the jaws exactly
                    # where they belong. The pipeline grasps pick_lift above
                    # the deck height, but Capture Z does not include it, so
                    # replay sat pick_lift (~4mm) HIGH at every taught deck
                    # (user-observed 2026-11-18). Remove it here so taught
                    # decks grasp at the taught height; auto decks keep it.
                    if ("dz_mm_by_type" in _c and PLATE_TYPE
                            in _c["dz_mm_by_type"]) or "dz_mm" in _c:
                        sz -= args.pick_lift
                        node.get_logger().warning(
                            f"taught Z is absolute: pick_lift "
                            f"{args.pick_lift*1000:+.1f}mm removed from "
                            "grasp height")
                    if _drpy and any(abs(a) > 0.05 for a in _drpy):
                        _r, _p, _yw = [math.radians(a) for a in _drpy]
                        _cr,_sr,_cp,_sp,_cy,_sy2=(math.cos(_r),math.sin(_r),
                            math.cos(_p),math.sin(_p),math.cos(_yw),math.sin(_yw))
                        _Rd=(_np.array([[_cy,-_sy2,0],[_sy2,_cy,0],[0,0,1]])
                             @_np.array([[_cp,0,_sp],[0,1,0],[-_sp,0,_cp]])
                             @_np.array([[1,0,0],[0,_cr,-_sr],[0,_sr,_cr]]))
                        grasp_q = _R_to_quat(_Rd @ _quat_to_R(grasp_q))
                        node.get_logger().warning(
                            f"TAUGHT ANGLES {_name}: rpy={_drpy} deg applied to grasp")
                elif not _is_src:
                    # Per-SOURCE place (each pocket's grasp settles the
                    # plate slightly differently): exact route first, then
                    # the generic per-type place as fallback.
                    _psrc = _c.get("place_by_source", {}).get(
                        args.source, {}).get(PLATE_TYPE)
                    if _psrc:
                        _pxy = list(_psrc[:2])
                        _pdz = _psrc[2] / 1000.0
                        node.get_logger().warning(
                            f"TAUGHT PLACE (route {args.source} -> {_name}) "
                            f"xy=({_psrc[0]:+.1f}, {_psrc[1]:+.1f}) "
                            f"dz={_psrc[2]:+.1f} mm")
                    else:
                        _pxy = _c.get("place_dxy_mm_by_type", {}).get(PLATE_TYPE)
                    if _pxy:
                        # Taught PLACE XY: where the PLATE must seat,
                        # captured from a real carried plate. Supersedes
                        # the deck dx/dy; the lateral hold offset is
                        # corrected at execution time via _place_xy().
                        tx += _pxy[0] / 1000.0; ty += _pxy[1] / 1000.0
                        globals()["__place_lateral_fix"] = True
                        node.get_logger().warning(
                            f"TAUGHT PLACE XY {_name}: ({_pxy[0]:+.1f}, "
                            f"{_pxy[1]:+.1f}) mm — plate-seat targeting ON")
                    else:
                        tx += _dx; ty += _dy
                    tz += _pdz
                    if _drpy and any(abs(a) > 0.05 for a in _drpy):
                        _r, _p, _yw = [math.radians(a) for a in _drpy]
                        _cr,_sr,_cp,_sp,_cy,_sy2=(math.cos(_r),math.sin(_r),
                            math.cos(_p),math.sin(_p),math.cos(_yw),math.sin(_yw))
                        _Rd=(_np.array([[_cy,-_sy2,0],[_sy2,_cy,0],[0,0,1]])
                             @_np.array([[_cp,0,_sp],[0,1,0],[-_sp,0,_cp]])
                             @_np.array([[1,0,0],[0,_cr,-_sr],[0,_sr,_cr]]))
                        globals()["__taught_tgt_Rd"] = _Rd
                        node.get_logger().warning(
                            f"TAUGHT ANGLES {_name}: rpy={_drpy} deg will apply to place")
                node.get_logger().warning(
                    f"TAUGHT CALIB {_name}: dx={_dx*1000:+.1f} dy={_dy*1000:+.1f} "
                    + (f"pick-dz={_dz*1000:+.1f} mm applied (source)" if _is_src
                       else f"place-dz={_pdz*1000:+.1f} mm applied (target)"))
    node.get_logger().info(f"Source deck in base_link: ({sx:+.3f}, {sy:+.3f}, {sz:+.3f})")
    node.get_logger().info(f"Target deck in base_link: ({tx:+.3f}, {ty:+.3f}, {tz:+.3f})")

    # ── GRASP WIDTH — AUTO PER DECK (2026-09-24). The jaw yaw is fixed
    # (DOWN_Q), but decks orient the plate differently: at the stand the
    # jaws straddle the LONG axis (127.9mm), at the vortex nest the SHORT
    # axis (85.5mm). Closing to the wrong width either grips air or drives
    # the pads THROUGH the plate (invisible: pad<->plate is whitelisted for
    # the grasp) with the knuckles into the vial tops. So: project the pad
    # axis onto the source marker's axes and close to that span + 0.6mm.
    # An explicit --grip-mm / non-default --grip-value still overrides.
    # (grasp_q already set above — and possibly rotated by taught angles;
    # the pad-axis projection uses the NOMINAL down pose on purpose.)
    _pad_axis = _quat_to_R(DOWN_Q)[:, 0]          # pad-separation axis
    _Rsrc = _quat_to_R(src_tf.transform.rotation)
    _along_long = abs(float(_pad_axis @ _Rsrc[:, 2]))   # marker Z = long axis
    _along_short = abs(float(_pad_axis @ _Rsrc[:, 0]))  # marker X = short axis
    _span = PLATE_FOOT_X if _along_long >= _along_short else PLATE_FOOT_Z
    if args.grip_mm is None and args.grip_value == -0.64 and not args.place_held:
        if args.hardware:
            # REAL target: squeeze past the span so the force stop lands ON
            # the plate (the real close halts at the part, never tighter).
            auto_grip_mm = _span * 1000.0 - HW_GRIP_SQUEEZE_MM
            args.grip_value = hw_grip_mm_to_joint(auto_grip_mm)
            which = "REAL (hw-cal, force-stop grips the plate)"
        else:
            # sim: geometric close to just-touch (validated matrix widths)
            auto_grip_mm = _span * 1000.0 + 0.6
            args.grip_value = grip_mm_to_joint(auto_grip_mm)
            which = "model"
        node.get_logger().info(
            f"grip width AUTO: jaws across the "
            f"{'LONG' if _span == PLATE_FOOT_X else 'SHORT'} axis at "
            f"{args.source} -> {auto_grip_mm:.1f}mm {which} "
            f"(grip-value {args.grip_value:+.3f})")

    # ── PLACE ORIENTATION — MEASURED, never hand-derived. The rigid attach
    # records R_pg (plate-in-gripper). For the plate to land aligned with the
    # target deck frame: R_gripper_place = R_target_deck @ R_pg^T.
    # (Hand-derived frame deltas were wrong twice — Y-up pitch-slot
    # handedness. Measured matrices cannot be.) Computed lazily after the
    # grasp; before it, fall back to DOWN_Q (only pick phases use it).
    _R_tgt = _quat_to_R(tgt_tf.transform.rotation)
    if "__taught_tgt_Rd" in globals():
        _R_tgt = globals().pop("__taught_tgt_Rd") @ _R_tgt
    place_q = None  # resolved post-grasp via _resolve_place_q()

    def _resolve_place_q():
        nonlocal place_q
        if place_q is not None:
            return place_q
        if HELD_R_PG is not None:
            _Rg = _R_tgt @ HELD_R_PG.T
            place_q = _R_to_quat(_Rg)
            node.get_logger().info("place orientation: computed from measured hold")
        else:
            place_q = DOWN_Q
            node.get_logger().warning("place orientation: fallback DOWN_Q (no measured hold)")
        return place_q

    def _place_xy():
        # TCP lateral target for the place phases. With a taught PLACE XY,
        # (tx, ty) is where the PLATE must seat — subtract the measured
        # lateral hold (plate origin minus TCP, rotated into base at the
        # place orientation). Without one: legacy centered-hold behavior.
        if (globals().get("__place_lateral_fix") and HELD_P_PG is not None
                and HELD_R_PG is not None):
            _off = (_R_tgt @ HELD_R_PG.T) @ HELD_P_PG
            return tx - float(_off[0]), ty - float(_off[1])
        return tx, ty


    def _is_instrument_deck(d):
        return not (d.startswith("stand_pos") or d == "table_top")

    # ============================================================
    # PHASE: approach above source  (OMPL — free-space routing)
    # ============================================================
    if not args.place_held and not _run_phase(node, phases, f"approach above {args.source}", "OMPL+IK",
                      lambda: plan_arm_to_pose_via_ik(
                          node, mg, ik_client, get_scene_client,
                          "base_link", "gripper_grasp_link",
                          sx, sy, sz + args.hover,
                          grasp_q, vel=args.vel,
                          planning_time=args.planning_time,
                          planner_id=args.planner,
                          planning_attempts=args.num_attempts,
                          exec_client=exec_client),
                      target=f"({sx:+.3f}, {sy:+.3f}, {sz+args.hover:+.3f}) gripper-down",
                      method="IK-seeded joint goal (avoids long-way swings)",
                      ompl=f"{args.planner}, {args.planning_time:.0f}s × {args.num_attempts}",
                      budget=f"≤{MAX_TRAVEL_PER_OMPL_PHASE:.1f}rad total, "
                             f"≤{MAX_SINGLE_JOINT_TRAVEL:.1f}rad per joint"):
        fail("approach failed")

    # ============================================================
    # PHASE: open gripper AT THE HOVER (visible over the rack;
    # jaws open only here — never swung wide through the cell)
    # ============================================================
    if args.no_gripper or args.place_held:
        node.get_logger().warning(
            "SKIPPING 'open gripper' phase (arm-only or place-held)")
    else:
        if not _run_phase(node, phases, "open gripper", "OMPL",
                          lambda: plan_gripper(node, mg, GRIPPER_OPEN),
                          target_joint=GRIPPER_OPEN):
            fail("open gripper failed")

    if args.hover_only:
        node.get_logger().warning(
            "--hover-only: stopped at the hover, jaws open — ready for "
            "drag-teach (enable drag from the Teach panel)")
        _print_summary(node, phases)
        node.get_logger().info("DONE (hover-only)")
        _clean_exit(0)

    # ── VISION (D405 wrist camera): per-pocket reference / pick trim ──
    # Measured at the SAME hover the pick always uses, compared against a
    # reference captured at this deck+type with a verified well-seated
    # plate — systematic camera/detector bias is common-mode and cancels;
    # only the plate's true displacement survives. Soft-fail everywhere:
    # any missing piece logs a warning and the pick proceeds taught-only.
    _vm = (_vision_measure(node, buf)
           if (args.vision_ref_capture or args.vision_trim) else None)

    if args.vision_ref_capture:
        if _vm is None:
            node.get_logger().error(
                "vision-ref-capture: no detection (localizer running? "
                "plate seated? hand-eye TF up?)")
            _clean_exit(1)
        import yaml as _yaml2
        _refs = {}
        if os.path.exists(VISION_REFS_FILE):
            with open(VISION_REFS_FILE) as _f:
                _refs = _yaml2.safe_load(_f) or {}
        _refs.setdefault(args.source, {})[PLATE_TYPE] = {
            "base_xyz": _vm["base_xyz"], "yaw_deg": _vm["yaw_deg"],
            "n": _vm["n"],
            "captured": time.strftime("%Y-%m-%dT%H:%M:%S")}
        with open(VISION_REFS_FILE, "w") as _f:
            _yaml2.safe_dump(_refs, _f, sort_keys=False)
        node.get_logger().warning(
            f"VISION REFERENCE stored {args.source}/{PLATE_TYPE}: "
            f"xyz={[round(v, 4) for v in _vm['base_xyz']]} "
            f"yaw={_vm['yaw_deg']:+.2f} (n={_vm['n']})")
        _print_summary(node, phases)
        node.get_logger().info("DONE (vision-ref-capture)")
        _clean_exit(0)

    if args.vision_trim:
        if _vm is None:
            node.get_logger().warning(
                "VISION TRIM skipped: no detection/TF — pick runs taught-only")
        else:
            import yaml as _yaml2
            _refs = {}
            if os.path.exists(VISION_REFS_FILE):
                with open(VISION_REFS_FILE) as _f:
                    _refs = _yaml2.safe_load(_f) or {}
            _ref = (_refs.get(args.source) or {}).get(PLATE_TYPE)
            if not _ref:
                node.get_logger().warning(
                    f"VISION TRIM skipped: no reference for "
                    f"{args.source}/{PLATE_TYPE} — run --vision-ref-capture "
                    "once with a well-seated plate")
            else:
                _dxm = (_vm["base_xyz"][0] - _ref["base_xyz"][0]) * 1000.0
                _dym = (_vm["base_xyz"][1] - _ref["base_xyz"][1]) * 1000.0
                _dwd = (_vm["yaw_deg"] - _ref["yaw_deg"] + 90.0) % 180.0 - 90.0
                _lim = args.vision_trim_max
                if abs(_dxm) > _lim or abs(_dym) > _lim or abs(_dwd) > _lim / 2:
                    node.get_logger().warning(
                        f"VISION TRIM REFUSED (gate {_lim:.0f}mm/"
                        f"{_lim/2:.0f}deg): dx={_dxm:+.1f} dy={_dym:+.1f} "
                        f"dyaw={_dwd:+.1f} — pick runs taught-only")
                else:
                    sx += _dxm / 1000.0
                    sy += _dym / 1000.0
                    # yaw deadband 1.5deg: localizer yaw noise is
                    # ~0.5-0.8deg/frame; applying it as 'correction' hurts
                    # (observed +1.4deg phantom trim, 2026-12-25)
                    if abs(_dwd) >= 1.5:
                        _r = math.radians(_dwd)
                        _Rz = _np.array([
                            [math.cos(_r), -math.sin(_r), 0.0],
                            [math.sin(_r), math.cos(_r), 0.0],
                            [0.0, 0.0, 1.0]])
                        grasp_q = _R_to_quat(_Rz @ _quat_to_R(grasp_q))
                    # Shift the VIRTUAL resting plate by the same delta so
                    # the measured hold — and therefore the place target —
                    # carries the trim through the whole cycle. (Yaw of the
                    # rest pose is left alone: <=2deg residual at the place,
                    # absorbed by fins/nest lead-ins.)
                    _tc2 = load_taught_calib().get(args.source)
                    _off0 = (taught_offset_deck_frame(
                                node, buf, args.source, _tc2)
                             if _tc2 else [0.0, 0.0, 0.0])
                    _Rdk = _quat_to_R(lookup_tf(
                        node, buf, "base_link",
                        args.source).transform.rotation)
                    _dd = _Rdk.T @ _np.array([_dxm / 1000.0,
                                              _dym / 1000.0, 0.0])
                    attach_plate_to_deck(
                        node, scene_client, args.source,
                        current_parent=args.source,
                        offset_deck=[_off0[0] + float(_dd[0]),
                                     _off0[1] + float(_dd[1]),
                                     _off0[2] + float(_dd[2])])
                    node.get_logger().warning(
                        f"VISION TRIM applied: dx={_dxm:+.1f}mm "
                        f"dy={_dym:+.1f}mm dyaw={_dwd:+.1f}deg "
                        f"(n={_vm['n']}, gate {_lim:.0f}mm)")

    # ── NEST TRACK (ArUco on the instrument face): the unchained creeps
    # on its locked wheels; two markers measure its rigid planar drift
    # (dx, dy, theta) vs a reference captured over verified-good taught
    # values. One correction fixes picks AND places at that deck.
    def _nest_correction_for(deck):
        """Gated planar drift for `deck`, or None (with the reason logged).
        Soft everywhere: any missing piece means taught-only behavior."""
        import yaml as _yaml3
        if not args.nest_track or not os.path.exists(NEST_REF_FILE):
            return None
        with open(NEST_REF_FILE) as _f:
            _nrefs = _yaml3.safe_load(_f) or {}
        _ref = _nrefs.get(deck)
        if not _ref:
            return None            # deck simply not nest-tracked
        _nm = _NEST_MEAS.get("m")  # measured once at the survey pose
        if _nm is None:
            node.get_logger().warning(
                f"NEST TRACK skipped at {deck}: no survey measurement — "
                "running taught-only")
            return None
        if sorted(_nm.keys()) != sorted(_ref["markers"].keys()):
            node.get_logger().warning(
                f"NEST TRACK skipped at {deck}: marker set mismatch")
            return None
        _d = _nest_delta(_ref["markers"], _nm)
        _shift = math.hypot(*_d["shift_mm"])
        _thd = math.degrees(_d["theta"])
        _lim = args.nest_track_max
        if _shift > _lim or abs(_thd) > _lim / 7.5 or abs(_d["dz_mm"]) > 5.0:
            node.get_logger().error(
                f"NEST TRACK REFUSED at {deck}: shift={_shift:.1f}mm "
                f"theta={_thd:+.2f}deg dz={_d['dz_mm']:+.1f}mm exceeds "
                f"gate ({_lim:.0f}mm/{_lim/7.5:.1f}deg/5mm) — instrument "
                "moved too much or measurement implausible. Re-seat or "
                "re-teach + re-capture the nest reference. Taught-only.")
            return None
        node.get_logger().warning(
            f"NEST TRACK at {deck}: shift=({_d['shift_mm'][0]:+.1f},"
            f"{_d['shift_mm'][1]:+.1f})mm theta={_thd:+.2f}deg "
            f"dz={_d['dz_mm']:+.1f}mm — correction applied")
        return _d

    _nd_src = _nest_correction_for(args.source) if not args.place_held else None
    if _nd_src:
        _nsx, _nsy = _nd_src["apply"]((sx, sy))
        _ndx, _ndy = _nsx - sx, _nsy - sy
        sx, sy = _nsx, _nsy
        if abs(_nd_src["theta"]) >= math.radians(0.3):
            _c, _s = math.cos(_nd_src["theta"]), math.sin(_nd_src["theta"])
            _Rz = _np.array([[_c, -_s, 0.0], [_s, _c, 0.0], [0.0, 0.0, 1.0]])
            grasp_q = _R_to_quat(_Rz @ _quat_to_R(grasp_q))
        _tc3 = load_taught_calib().get(args.source)
        _off0 = (taught_offset_deck_frame(node, buf, args.source, _tc3)
                 if _tc3 else [0.0, 0.0, 0.0])
        _Rdk = _quat_to_R(lookup_tf(node, buf, "base_link",
                                    args.source).transform.rotation)
        _dd = _Rdk.T @ _np.array([_ndx, _ndy, 0.0])
        attach_plate_to_deck(node, scene_client, args.source,
                             current_parent=args.source,
                             offset_deck=[_off0[0] + float(_dd[0]),
                                          _off0[1] + float(_dd[1]),
                                          _off0[2] + float(_dd[2])])

    if _is_instrument_deck(args.source) and not args.place_held:
        set_nest_window(node, get_scene_client, scene_client, True)

    # ============================================================
    # PHASE: descend to grasp  (Cartesian — straight vertical)
    # ============================================================
    if not args.place_held and not _run_phase(node, phases, f"descend to grasp at {args.source}", "Cartesian",
                      lambda: cartesian_move(
                          node, cart_client, exec_client,
                          "base_link", "gripper_grasp_link",
                          sx, sy, sz + pick_offset,
                          grasp_q, vel=args.vel, max_step=0.005),
                      from_z=f"{sz+args.hover:+.3f}",
                      to_z=f"{sz+pick_offset:+.3f}",
                      pick_lift=f"+{args.pick_lift*1000:.0f}mm above place height",
                      max_step="5 mm"):
        fail("descend failed")

    # ============================================================
    # PHASE: close gripper  (OMPL joint goal)
    # ============================================================
    if args.no_gripper or args.place_held:
        node.get_logger().warning(
            "SKIPPING 'close gripper' phase (arm-only or place-held)")
    else:
        if not _run_phase(node, phases, "close gripper", "OMPL",
                          lambda: plan_gripper(node, mg, args.grip_value),
                          target_joint=args.grip_value):
            fail("close gripper failed")

    # ============================================================
    # PHASE: attach plate to gripper  (scene-diff)
    # ============================================================
    if not args.no_plate and not args.place_held:
        if not _run_phase(node, phases, "attach plate to gripper", "scene-diff",
                          lambda: (attach_plate_to_gripper(
                              node, scene_client, plate_parent,
                              buf=buf, source_deck=args.source), "ok"),
                          from_parent=plate_parent,
                          to_parent="gripper_grasp_link"):
            fail("attach-to-gripper failed")
        plate_parent = "gripper_grasp_link"

    # ============================================================
    # PHASE: lift  (Cartesian — straight vertical, plate attached)
    # ============================================================
    if not args.place_held and not _run_phase(node, phases, f"lift above {args.source}", "Cartesian",
                      lambda: cartesian_move(
                          node, cart_client, exec_client,
                          "base_link", "gripper_grasp_link",
                          sx, sy, sz + args.hover,
                          grasp_q, vel=args.vel, max_step=0.005),
                      from_z=f"{sz+pick_offset:+.3f}",
                      to_z=f"{sz+args.hover:+.3f}",
                      max_step="5 mm"):
        fail("lift failed")

    if _is_instrument_deck(args.source) and not args.place_held:
        set_nest_window(node, get_scene_client, scene_client, False)

    # ============================================================
    # PHASE: via-point at home  (with plate held)
    # ------------------------------------------------------------
    # Industrial-canonical "via point" pattern: instead of trying to plan
    # one big motion from above-source straight to above-target, fold the
    # arm back to the home/ready pose first. Two short, clean motions are
    # much easier to plan smoothly than one long swing through awkward
    # joint configs.
    # Gripper stays pointing down throughout, plate held horizontal.
    # TILT HARD LIMIT: the plate is attached to the gripper from here until
    # release, and the racks carry OPEN vials — so every OMPL phase in the
    # carried window holds the grasp orientation (DOWN_Q, which includes the
    # grasp yaw comp) as a PATH constraint within ±--path-tilt-tol (~2°).
    # Cartesian phases (lift/descend/pre-release) keep a fixed orientation
    # by construction and need no extra constraint.
    # ============================================================
    if not _run_phase(node, phases, "via home (carrying plate)", "OMPL",
                      lambda: plan_arm_to_joints(
                          node, mg, HOME_JOINTS, vel=args.vel,
                          planning_time=args.planning_time,
                          planning_attempts=args.num_attempts,
                          planner_id=args.planner,
                          exec_client=exec_client,
                          keep_orientation_along_path=args.keep_plate_flat,
                          orient_q=grasp_q, base_frame="base_link",
                          link="gripper_grasp_link",
                          path_tilt_tol=args.path_tilt_tol),
                      via=("home: " + ", ".join(
                          f"{k}={v:+.2f}" for k, v in HOME_JOINTS.items())),
                      tilt_limit=(f"±{args.path_tilt_tol:.3f} rad along path"
                                  if args.keep_plate_flat else "OFF"),
                      note="splits the big transit into two cleaner segments"):
        fail("via-home failed")

    if args.pick_only:
        node.get_logger().warning(
            "--pick-only: stopping at via-home WITH THE PLATE IN THE GRIPPER "
            "(scene keeps the attachment; continue with --place-held)")
        _print_summary(node, phases)
        node.get_logger().info("DONE (pick-only)")
        _clean_exit(0)

    # ============================================================
    # PHASE: transit above target  (OMPL — now from home, much shorter swing)
    # Plate is in the gripper during this phase. The via-home segment
    # above has already moved the arm into a neutral config, so this
    # transit is a short joint-space hop, not a workspace-spanning swing.
    # ============================================================
    if not _run_phase(node, phases, f"transit above {args.target}", "OMPL+IK",
                      lambda: plan_arm_to_pose_via_ik(
                          node, mg, ik_client, get_scene_client,
                          "base_link", "gripper_grasp_link",
                          *_place_xy(), tz + args.hover,
                          _resolve_place_q(), vel=args.vel,
                          planning_time=args.transit_time,
                          planner_id=args.planner,
                          planning_attempts=args.num_attempts,
                          exec_client=exec_client,
                          keep_orientation_along_path=args.keep_plate_flat,
                          path_tilt_tol=args.path_tilt_tol),
                      target=f"({tx:+.3f}, {ty:+.3f}, {tz+args.hover:+.3f}) gripper-down",
                      method="IK-seeded joint goal"
                             + (" + plate-flat path" if args.keep_plate_flat
                                else " (no long swing)"),
                      tilt_limit=(f"±{args.path_tilt_tol:.3f} rad along path"
                                  if args.keep_plate_flat else "OFF"),
                      ompl=f"{args.planner}, {args.transit_time:.0f}s × {args.num_attempts}",
                      budget=f"≤{MAX_TRAVEL_PER_OMPL_PHASE:.1f}rad total, "
                             f"≤{MAX_SINGLE_JOINT_TRAVEL:.1f}rad per joint"):
        fail("transit failed")

    if args.place_hover_only:
        node.get_logger().warning(
            "--place-hover-only: holding the plate above the target. "
            "Drag ON, seat the plate by hand (jaws stay closed), then "
            "Capture PLACE from the Teach panel.")
        _print_summary(node, phases)
        node.get_logger().info("DONE (place-hover-only)")
        _clean_exit(0)

    # NEST TRACK at the target: measured from the hover we just reached
    # (markers on the instrument face stay visible while carrying). Only
    # the lateral target moves — descend/pre-release/retreat lambdas
    # late-bind tx/ty. Theta <=2deg is left to the nest lead-ins.
    _nd_tgt = _nest_correction_for(args.target)
    if _nd_tgt:
        tx, ty = _nd_tgt["apply"]((tx, ty))

    # The descend target must put the PLATE BOTTOM at deck + per-deck float
    # using the MEASURED hold from the rigid attach (the plate hangs
    # pick_lift lower than nominal because the jaws closed pick_lift high).
    place_hang = (HELD_BOTTOM_BELOW_TCP if HELD_BOTTOM_BELOW_TCP is not None
                  else args.grasp_offset + args.pick_lift)
    place_float = rest_float_for(args.target)
    if args.hardware and place_float == REST_FLOAT_OPEN:
        # Hardware stand/table places: the rigid attach records the REAL
        # lateral grasp offset (encoders settle ~1-2mm off-plan), and the
        # pocket has only 0.05mm/side clearance — so the VIRTUAL plate can
        # never thread the virtual pocket (final-step collision, measured
        # 2026-10-27: 96-plate place blocked at 92.9%). Release ABOVE the
        # 5mm corner fins and let them seat the plate — their design job.
        place_float = 0.008
        node.get_logger().info("   hardware: place float raised to 8mm "
                               "(release above the pocket fins; fins seat the plate)")
    node.get_logger().info(
        f"place height: deck + {place_hang*1000:.1f}mm (measured hold) "
        f"+ {place_float*1000:.1f}mm float")

    if _is_instrument_deck(args.target):
        set_nest_window(node, get_scene_client, scene_client, True)

    # ============================================================
    # PHASE: descend to place  (Cartesian — straight vertical)
    # ============================================================
    if not _run_phase(node, phases, f"descend to place at {args.target}", "Cartesian",
                      lambda: cartesian_move(
                          node, cart_client, exec_client,
                          "base_link", "gripper_grasp_link",
                          *_place_xy(), tz + place_hang + place_float,
                          _resolve_place_q(), vel=args.vel, max_step=0.005),
                      from_z=f"{tz+args.hover:+.3f}",
                      to_z=f"{tz+args.grasp_offset:+.3f}",
                      max_step="5 mm"):
        fail("place descend failed")

    # ============================================================
    # PHASE: pre-release lift  (Cartesian — clears fingertips from the surface)
    # ============================================================
    # At instrument nests on hardware the plate hangs at the float height —
    # it never rests, so the pre-release lift unloads nothing and only adds
    # drop height (10mm total felt too hard, 2026-11-18). Release right at
    # the float: 5mm above the nest floor. Stand/table keep the lift (fins).
    _skip_prelift = args.hardware and _is_instrument_deck(args.target)
    if _skip_prelift:
        node.get_logger().info(
            "   nest release: pre-release lift SKIPPED — release at "
            f"float height ({place_float*1000:.0f}mm above nest floor)")
    if not _skip_prelift and not _run_phase(node, phases, "pre-release lift", "Cartesian",
                      lambda: cartesian_move(
                          node, cart_client, exec_client,
                          "base_link", "gripper_grasp_link",
                          *_place_xy(), tz + place_hang + place_float + args.pre_release_lift,
                          _resolve_place_q(), vel=args.vel, max_step=0.005),
                      from_z=f"{tz+args.grasp_offset:+.3f}",
                      to_z=f"{tz+args.grasp_offset+args.pre_release_lift:+.3f}",
                      max_step="5 mm"):
        fail("pre-release lift failed")

    # ============================================================
    # PHASE: open gripper (release)  (OMPL joint goal)
    # ============================================================
    if args.no_gripper:
        node.get_logger().warning(
            "--no-gripper: SKIPPING 'open gripper (release)' phase")
    else:
        if not _run_phase(node, phases, "open gripper (release)", "OMPL",
                          lambda: plan_gripper(node, mg, GRIPPER_OPEN),
                          target_joint=GRIPPER_OPEN):
            fail("release failed")

    # ============================================================
    # PHASE: re-attach plate to target deck  (scene-diff)
    # ============================================================
    if not args.no_plate:
        if not _run_phase(node, phases, f"re-attach plate to {args.target}", "scene-diff",
                          lambda: (attach_plate_to_deck(
                              node, scene_client, args.target, plate_parent),
                              "ok"),
                          from_parent=plate_parent,
                          to_parent=args.target):
            fail("re-attach failed")
        plate_parent = args.target

    # ============================================================
    # PHASE: retreat  (Cartesian — straight vertical)
    # ============================================================
    if not _run_phase(node, phases, f"retreat above {args.target}", "Cartesian",
                      lambda: cartesian_move(
                          node, cart_client, exec_client,
                          "base_link", "gripper_grasp_link",
                          *_place_xy(), tz + args.hover,
                          _resolve_place_q(), vel=args.vel, max_step=0.005),
                      from_z=f"{tz+args.grasp_offset:+.3f}",
                      to_z=f"{tz+args.hover:+.3f}",
                      max_step="5 mm"):
        fail("retreat failed")

    if _is_instrument_deck(args.target):
        set_nest_window(node, get_scene_client, scene_client, False)

    _print_summary(node, phases)
    node.get_logger().info("DONE")
    _clean_exit(0)


if __name__ == "__main__":
    main()


# ════════════════════════════════════════════════════════════════
# NEST INSERTION WINDOW — scoped finger-vs-instrument permission.
# The flat-body grip (vial safety) necessarily puts the fingertips inside
# the instrument nest collar during the final descend. Real nests accept
# the blades (hardware-proven, June 2026); the scan models the collar as
# solid. Allow ONLY gripper finger links vs the instrument, ONLY while the
# insertion window is open (final place/pick descend at instrument decks),
# and restore immediately after. Plate & arm stay fully checked; stand and
# table decks never use this (they pass fully strict).
# ════════════════════════════════════════════════════════════════
# The held PLATE is part of the window too: inside the nest the plate is
# GUIDED by the nest walls (real contact by design), and at taught decks
# the virtual plate rides at the taught offset while the virtual nest stays
# at the model position — without this, the lift start-state is "plate in
# nest wall" (measured 2026-10-30: lift 0.0% after a successful grasp).
_NEST_WINDOW_LINKS = [
    "the_plate",
    "gripper_finger1_finger_tip_link", "gripper_finger2_finger_tip_link",
    "gripper_finger1_finger_link", "gripper_finger2_finger_link",
]


def set_nest_window(node, get_scene_client, apply_scene_client, allow):
    """Open/close the insertion window via an ACM diff."""
    from moveit_msgs.msg import PlanningScene as PS
    from moveit_msgs.msg import PlanningSceneComponents as PSC
    from moveit_msgs.srv import GetPlanningScene
    req = GetPlanningScene.Request()
    req.components.components = PSC.ALLOWED_COLLISION_MATRIX
    fut = get_scene_client.call_async(req)
    deadline = time.time() + 5.0
    while not fut.done() and time.time() < deadline:
        time.sleep(0.01)
    if not fut.done() or fut.result() is None:
        node.get_logger().warning("nest window: could not fetch ACM")
        return False
    acm = fut.result().scene.allowed_collision_matrix
    names = list(acm.entry_names)
    for n in _NEST_WINDOW_LINKS + ["unchained_junior"]:
        if n not in names:
            names.append(n)
            for row in acm.entry_values:
                row.enabled.append(False)
            from moveit_msgs.msg import AllowedCollisionEntry
            new_row = AllowedCollisionEntry()
            new_row.enabled = [False] * len(names)
            acm.entry_values.append(new_row)
    # pad rows to square (defensive)
    for row in acm.entry_values:
        while len(row.enabled) < len(names):
            row.enabled.append(False)
    ui = names.index("unchained_junior")
    for link in _NEST_WINDOW_LINKS:
        li = names.index(link)
        acm.entry_values[li].enabled[ui] = allow
        acm.entry_values[ui].enabled[li] = allow
    acm.entry_names = names
    ps = PS(); ps.is_diff = True
    ps.allowed_collision_matrix = acm
    ok = _apply_scene(node, apply_scene_client, ps)
    node.get_logger().info(
        f"   nest insertion window: {'OPEN (fingers-vs-instrument allowed)' if allow else 'closed (strict)'}")
    return ok
