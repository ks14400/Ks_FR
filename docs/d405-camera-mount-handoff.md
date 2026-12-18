# D405 camera mount — handoff to the unchained-cell agent

For the Claude agent (or human) working on the robot PC. This branch
(`d405-camera-mount`) adds an OPTIONAL wrist-camera mount to the unchained
cell model. **It is OFF by default and has not been validated in sim yet —
that validation is your first job.** Written 2026-12-18 on the Windows dev
machine; the physical bracket is being printed, the camera itself is not on
the arm yet.

## What this is

A RealSense D405 goes on the FR16 wrist to measure plate positions and feed
corrections (same dx/dy/drpy form as `unchained_ui/deck_calib.yaml`).
The mount is a 6 mm one-piece plate sandwiched between the robot flange and
the AG-145 (ISO 9409-1-50-4-M6 pattern on both sides), with a 15-degree arm
holding the camera on the gripper's thin side. CAD and the perception code
live in the companion repo: https://github.com/ks14400/D405_Robotic_arm
(see its CLAUDE.md; the plate localizer there is working on the desk).

## What this branch changes (6 files, nothing else)

| File | Change |
|---|---|
| `urdf/d405_mount_macro.xacro` | NEW: macro `d405_camera_mount` — plate link (real STL visual+collision) + `d405_link` (camera optical frame, box collision 46x46x27 padded) |
| `urdf/unchained_full.urdf.xacro` | args `camera_mount` (default **false**) and `camera_plate_thickness` (0.006). When true: gripper origin shifts +6 mm along the flange axis, mount instantiated at the old gripper origin (flange = wrist3 +0.105) |
| `launch/unchained_full.launch.py` | launch arg `camera_mount:=true|false`, passed to xacro; picks the SRDF |
| `config/unchained_full_cam.srdf` | NEW: duplicate of hardware-proven `unchained_full.srdf` (repo rule 7 — original untouched) + collision disables for the two new links vs wrist2/wrist3/gripper_base only. Finger-vs-camera and table/nest-vs-camera checks are deliberately **kept ON** |
| `setup.py` | installs `meshes/d405_mount/` |
| `meshes/d405_mount/d405_mount_plate.STL` | the user's actual printed-part geometry (mm units, scaled 0.001 in the macro) |

With `camera_mount:=false` (the default) the generated URDF is byte-identical
to main's — verified by expanding both. Existing launches, taught poses and
the validation matrix are unaffected until someone opts in.

## Key numbers (CAD-nominal, from the user's Part9.STL)

- Flange face: wrist3 +0.105 m. Plate adds 0.006 m; gripper now at +0.111.
- Camera optical center in the flange frame: `(0, -0.0796, +0.0283)` m,
  pitched 15 deg toward the tool axis. `d405_link` +Z = optical axis.
- View center crosses the tool axis ~176 mm below the fingertips
  (ideal D405 range 70-500 mm, so a ~250-300 mm standoff looks at plates
  comfortably).
- **This transform is an initial guess.** Hand-eye calibration
  (easy_handeye2, eye-in-hand, ChArUco) will replace it later; do not tune
  grasp offsets against the CAD transform.

## Your tasks, in order

1. `git fetch && git checkout d405-camera-mount` then `colcon build`
   (package `unchained_cell`).
2. Launch the sim **unchanged** (no args) once — confirm nothing differs.
3. Launch with `camera_mount:=true`. In RViz check:
   - plate sits between flange and gripper; gripper/fingers 6 mm further out
   - camera box on the gripper's thin (67 mm) side, lens facing the
     workspace, tilted toward the tool axis
   - no permanent self-collision flags; wrist motion near the deck doesn't
     clip the camera through the nest walls
4. Re-run the pick validation matrix with `camera_mount:=true` (sim only).
   Expect reach/clearance changes from the +6 mm TCP shift and the camera
   volume, especially wrist-rolled poses over pockets 1/5 (pedestal side).
   Report failures rather than weakening any collision check (repo rule).
5. If the matrix passes, merge-worthiness is a user decision — leave the
   branch up and report.

## Physical assembly checks (when the printed plate arrives)

- The FR16 flange dowel must land on the plate's dowel hole such that the
  camera arm points along the gripper's THIN side, toward the workspace.
  If the arm ends up over the finger-travel axis it will foul finger sweep.
- Camera screw holes are drilled 2.5 mm (M3 tap size): use thread-forming
  M3 screws gently in PETG, or reprint with heat-set insert bosses.

## What comes after (not this branch)

- `realsense-ros` on the robot PC (aligned depth on), domain 42.
- Hand-eye calibration + touch test (<2 mm), then a static TF publisher for
  the measured camera transform.
- A thin ROS node wrapping the companion repo's `plate_localizer.py`
  (ROS-free core; its `/pose` JSON already carries center/yaw/size/sanity
  checks + multi-plate target selection). Dry-run first: publish and
  visualise corrections in RViz only — no motion from new nodes without a
  dry-run mode (both repos' rule).
