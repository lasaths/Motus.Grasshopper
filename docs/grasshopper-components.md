# Grasshopper Components

All components live under the **Motus** tab. Motus.Grasshopper is **thin wiring** — solvers, units, and provenance live in [Motus.NET](https://github.com/lasaths/Motus.NET).

**Ribbon panels:** Model · Legged · Urdf · Plan · Collision · Preview · Export (Params hidden). Advanced / niche components use Grasshopper **secondary** exposure (dropdown under the panel).

## At a glance

| You want… | Use |
|-----------|-----|
| Bundled UR10e + Robotiq | **Motus UR10e Robotiq** |
| Load a URDF / xacro | **Motus Robot** |
| Parametric serial arm / rail | **Motus Serial Chain** |
| Stewart platform (leg lengths in **m**) | **Motus Stewart** → Plan TCP planes |
| Walking / N-leg gait (radians) | **Motus Body** + **Motus Leg** → **Motus Mechanism** → **Motus Walk** (Path/Planes/`Tn` → `Tr`); tip-path from Walk `Rb` without Path; or Walk `Rb` + **Motus Plan** ≥2 planes → body-path gait `Tr` |
| Branched tree / tip-path Plan | **Motus Joint Table** (optional **SE2** mobility) |
| Plan one or more goals | **Motus Plan** (nick **Quick**) |
| Obstacles | **Col\*** → **ColScene** → Plan `Collision` |
| Animate | **Motus Preview** (+ optional **Scrub**) |
| Controller handoff | **Motus Waypoints** `Q` (joint MoveJ). JSON/CSV → **Motus Export** |
| PTP/LIN/CIRC program | **Motus Move** → **Motus Program** |
| Pick-and-place / destack | **C# layout script** → **Motus Collision Boxes** + **Motus Pick Place** → one **Motus Program** (Attach/Detach mid-program); plan **ColScene** = table only — see `examples/10_pick_place.ghx` |
| Author URDF in GH | **Urdf Link / Joint / Assemble / Attach** → optional **Export URDF** |
| Robotic assembly sequence (bamboo canes) | **Motus Assembly Structure** + **Assembly Site** → **Assembly Plan** → **Assembly Preview** (experimental; see [Assembly](#assembly)) |

```
Model / Legged / Urdf ──► Plan ──► Preview
           │                │         │
         Tool           ColScene   Waypoints / Export
```

**Units:** joints default **radians** (toggle ° on Joint State `J`); geometry **meters**. Stewart plan `Q` = meters; serial/legged = radians. See [AGENTS.md](../AGENTS.md) for Family handoff.

Product tiers (Supported / Advanced / Experimental) toward Yak GA **2.0.0**: [supported-surface.md](supported-surface.md).

**Experimental (Motus.NET tip, not GH GA):** `HolonomicSE3` free-flyer mobility and Unitree H2 meshless fixture live on Motus.NET master ahead of some NuGet cuts. Motus.Grasshopper has **no** Aerial / H2 GA components — optional Motus Robot URDF load via `-UseLocal` only; Status must stay experimental. See [regression-matrix.md](regression-matrix.md).

## Assembly

Experimental: compiled with `MOTUS_CONSTRUCTION` — NuGet builds reference the `Motus.Construction` **2.1.0** package; `-UseLocal` builds use the sibling Motus.NET `src/Motus.Construction`. Thin wrappers over Motus.NET `AssemblyPlanner.Plan` — the structure is input data (no Warren-specific code in GH). Planning / preview only. Example: `examples/12_bamboo_truss_assembly.ghx`.

| Component | Inputs | Outputs |
|-----------|--------|---------|
| **Motus Assembly Structure** (`AStruct`) | `M` member lines (m; list order = default build order), `N` node points (optional, default line ends), `Nm` node names (optional), `L` cane length per member (optional) | `S` structure, `Id` member ids (start + end node name) |
| **Motus Assembly Site** (`ASite`) | `Sp` support points on nodes (first = start support), `O` obstacle Breps/Meshes, `G` ground pads, `St` stock point, `Ch` clamp height (m), `Hd` clamp heading per support (deg) — all but `Sp` optional | `Si` site |
| **Motus Assembly Plan** (`APlan`) | `S`, `Si`, `U` robot URDF (path or XML), `Cm` clearance margin (m, 0.002), `Sh` use the embedded plan when the layout matches, `R` Run; opt-in (default off): `St` stability-checked build search, `Kg` robot mass (kg, 1.0), `Cs` certified moves, `Ly` planning layer, `Lg` optional outcome log (JSONL) | `P` plan, `T` tasks, `V` verdict, `Ok` all built and collision-free |
| **Motus Assembly Preview** (`APrev`) | `P`, `t` normalised time 0..1 | `R` robot meshes, `C` placed canes, `A` active cane, `L` task label, `H` holding |

Assembly Plan runs in the background while `R` is true and re-plans only when the inputs change; check `Ok` / `V` before use. A live plan (no embedded match) can take minutes. `St` / `Ly` search the build order live and `Cs` plans live, so they skip the embedded plan and are slower; collision checks stay exact. They need Motus.NET 2.3.0 (the NuGet pin) or newer.

## Model

Primary: serial loaders + tool + joint/TCP helpers. Secondary (panel dropdown): Serial Chain, Stewart, Joint Table, Load Mesh, Robot Info.

| Component | Inputs | Outputs |
|-----------|--------|---------|
| Motus UR10e Robotiq | *(none)* | Bundled UR10e + Robotiq 2F-85 robot |
| Motus Robot | Path to `.urdf` / `.xacro`; optional BaseLink / TipLink; optional Base plane; optional **Tool** | Robot model with URDF kinematics chain |
| Motus Serial Chain | **Lengths** list (m); optional Base, Home `Q`, **Rail**, Types, TCP | Same Robot goo — parametric serial / rail+arm (concept sizing) |
| Motus Stewart | Optional JSON Path; **Base** / **Plat** (6 points each); classic BaseRadius / PlatformRadius / MinStroke / MaxStroke / PairSep / Name | Same Robot goo — Stewart/Gough hexapod (`Family=stewart`; `Q` = leg lengths in **meters**) |
| Motus Joint Table | Parent / Child / Type / Ox; optional Oy,Oz, Name, **Tip**, Base, Home, **SE2**, **AllDrivers** | Same Robot goo — default tip path; AllDrivers promotes side branches (Motus Robot parity) |
| Motus Tool | Name, TCP; **Cap** face dropdown (`None` \| `Robotiq2F85` \| `Custom`); optional G/L/Rd/Bd + Custom Wmin/Wmax/Cd | Tool definition |
| Motus Tool State | Optional Tool; **Preset** face dropdown; Width (used when Custom); Speed, Force | End-effector state (`EndEffectorStateGoo`) |
| Motus Load Mesh | Path to `.stl`, optional plane | Triangle mesh (wire to Motus Tool `Geometry`) |
| Motus Joint State | Joint list (right-click **J** input → toggle °) | Joint state |
| Motus TCP Pose | Robot, Joint state | TCP plane (FK position + orientation in base frame) |
| Motus Robot Info | Robot | Joint names, units, collision body names, Family |

## Legged

Primary: Leg → Body → Mechanism → Walk. Secondary: Body Pose, Terrain Patch.

| Component | Inputs | Outputs |
|-----------|--------|---------|
| Motus Leg | Lengths (m), optional Name / Tip | `Leg` goo — 3R → LegIk3R; longer → numerical IK |
| Motus Body | N / BodyR / BodyZ or custom hip Planes | `Bdy` hip frames → Mechanism |
| Motus Mechanism | Bdy + Leg (clone) or Leg list; Dyn; Tip; stance | `Mech` → Walk (auto `GaitSchedule.Auto`) |
| Motus Body Pose | Mode PathFollow \| TerrainSupport; Clearance | Optional `Pose` → Walk |
| Motus Walk | Required `Mech`, optional Pose, Path/Planes, Speed, Step, Lift, Terrain | Gait `Tr` (full drivers), Robot, Meshes, Support — **not** Stewart |
| Motus Terrain Patch | Origin, Size, Amp | Outdoor heightfield mesh → Walk `Tn` |

## Urdf

Authoring panel (Link / Joint / Assemble / Attach / From Description). Secondary: Explode. Export URDF lives under **Export** (secondary).

| Component | Inputs | Outputs |
|-----------|--------|---------|
| Motus Urdf Link | Name; Visual (Box/Mesh/Brep list); optional Collision list | `UrdfLink` |
| Motus Urdf Joint | Name; Type (Revolute/Continuous/Prismatic/Fixed or R/C/P/F); Parent/Child link names; Axis (Line: Start = origin, direction = joint axis); optional Lower/Upper, MimicJoint/Mult/Offset | `UrdfJoint` |
| Motus Urdf Assemble | Name; Links list; Joints list; optional Tip | `RobotDescription` (validated tree; debounced ~120 ms) |
| Motus Urdf Explode | Description | Links list, Joints list |
| Motus Urdf Attach | Parent/Child `RobotDescription`; ParentLink; optional Plane (origin only), JointName | Merged `RobotDescription` |
| Motus Robot From Description | Description; optional Tip / BaseLink / Base / AllDrivers | Robot goo → Plan / Program |

`Motus UR10e Robotiq` is the zero-config bundled robot (`resources/robots/ur10e_robotiq/`). It previews at the UR10e home pose on placement.

`Motus Robot` loads any serial-chain URDF via `UrdfRobotLoader`. Optional `Base` overrides the robot base frame; optional `Tool` overrides the end-effector. Optional **AllDrivers** promotes tip-path + side-branch drivers into Plan/Joint State DOF (e.g. DKP beside the arm; tip-descendant tool knuckles stay off Plan). Optional **Attach** (Box/Mesh/Brep/…) / **AttachLink** / **AttachOrigin** grafts fixture geometry onto a named parent link (TreeFK + preview) — e.g. a GH Center Box on `turntable_link`. Previews at home when the path resolves (UR10e heuristic or zeros). Right-click **Show TCP** draws the home TCP triad; **Preview collision meshes** shows planning hulls. Meshless experimental fixtures (free-flyer / Unitree H2 / Go2 path or model name, or `Family=urdf` with `AxisCount=0`) emit a **Remark** that TreeFK / Preview scrub only — not Walk, not biped balance, not HolonomicSE3 flight GA.

**Motus Stewart** builds a Stewart/Gough platform (`Family=stewart`) via Motus.NET. Priority: JSON Path → **Base**+**Plat** (exactly 6 Rhino points each, meters) → classic hex (`Br`/`Pr`/`Sep`). Wire TCP plane goals into **Motus Plan** — IK yields six **leg lengths in meters**. Do **not** hand Stewart `Q` to UR MoveJ. See [ADR 0003](adr/0003-parallel-kinematics-stewart.md). Stewart TCP-LIN now passes the wired collision scene/checker into Motus.NET; collided LIN paths report collision, and when goal IK succeeds Plan can fall back to RRT in leg-length space (not a straight TCP platform path). TCP planes use plate mapping (`FrameConversion.FromPlanePlate`) — Rhino Z is platform normal, not serial tool-approach. Example `08_stewart_tcp_path.ghx` exposes Br/Pr/Lmin/Lmax sliders like Body N on the walking example.

**Motus Body** + **Motus Leg** + **Motus Mechanism** → **Motus Walk** cover N-leg walkers (`Family=legged`, joint `Q` in **radians**) — **not** Stewart. Assemble hips + leg recipe into `Mech`, then Path/Planes + optional Terrain (`Tn` / Motus Terrain Patch) → foot-target gait `Tr` → Preview / Export / Waypoints. Walk runs `LeggedGait.ValidateForPlan` as a Status gate: SSM dips on hills/odd-N stay named **warnings** (trajectory still emits); other validation failures remain errors. Optional **Motus Body Pose** overrides Auto (TerrainSupport if `Tn`, else PathFollow).

**Motus Plan** (0.14+): Walk always attaches `LeggedMechanism` + stance on `Rb`. Wire `Rb` + ≥2 **plane** goals → `LeggedGait.PlanBodyPath` (origins = body path, not tip TCP LIN; PathFollow; flat Z=0; **hard SSM** fail). Joint goals or a single plane stay tip-path LIN/RRT. Mixed plane+joint goals and plane goals without Mechanism fail named. Walk remains the rich UI for Path/Terrain/Speed/Step/Lift/Pose. Motus Hex was removed in 0.13 — see [ADR 0005](adr/0005-general-legged-mechanism.md) and [CHANGELOG](../CHANGELOG.md). Example: `09_walking_hexapod.ghx` (Walk-primary).

`Motus Tool` defines the end-effector **TCP** in the flange frame (Z = tool axis, matching KUKA|prc / Robots conventions). **Cap** is an on-component dropdown (`None` \| `Robotiq2F85` \| `Custom`) for the **parameter schema** used by Tool State / export — not ToolMode, not mesh choice, not bindings. `None` means no schema. Cap=`Custom` builds a width schema from optional **Wmin** / **Wmax** (m); **Cd** is the closed driver value at Wmin. Pins stay stable (G/L/Rd/Bd/Wmin/Wmax/Cd always present, optional) so example wires survive Cap changes; Rd+G both wired → warning, ignore G.

Optional `Geometry` is collision + preview volume in TCP-local coordinates (legacy static tool — jaw-width squash when Bindings empty). Box/sphere tools use the fast collision path; **mesh** tool geometry disables native FCL and falls back to the mesh checker. UR presets with non-zero TCP use numerical IK (analytic IK requires flange-equivalent tool). Custom Serial Chain / Joint Table tip IK is numerical PoE; Plan Status names `IK NoConvergence` / `SingularJacobian` / `InvalidInput` on failure (`Family=serial`).

Optionally wire a **Description** (`RobotDescription`, e.g. from **Motus Urdf Assemble**) for an *actuated* mechanism instead of a static mesh: **Motus Robot** grafts it onto the arm's kinematic tree at the tip link (`KinematicTree.Attach`, rotation-aware) so TreeFK drives real mechanism links, not a squashed mesh. Leave **TCP** unwired to derive it from the mechanism's `TipTcp()`. **Binding** names the driver joint that Cap's `width` parameter maps to (defaults to `robotiq_left_knuckle` when Cap = Robotiq2F85 and Binding is unwired; **required** when Cap=`Custom` + Rd). Cap=`None` rejects Bd. Tool goo persists Cap/Bindings/Mechanism (Motus.NET `UrdfWriter` inline XML) across Internalise/save. This is the fast path when the arm itself is a URDF/xacro load (**Motus Robot**); for composing an arm *and* mechanism from scratch, the Urdf authoring family's **Motus Urdf Attach** + `RobotDescriptionSession.Project` below remains the structural, from-scratch route.

`Motus Tool State` builds an `EndEffectorState` for motion program segments. **Preset** (Open/Closed/Custom) is on-component; **Width** is used when Preset=Custom. Wire **Tool** (or Robot with bundled Cap) — a wired Tool/Robot with Cap=None errors (no silent Robotiq invent). Unwired Tool State warns and assumes Robotiq for zero-config demos. Cap ≠ Motus Move **ToolMode** (Hold/Ramp/Instant export timing).

`Motus Load URDF` was removed; use **Motus Robot** instead.

### Urdf authoring detail

Use native Grasshopper geometry (e.g. **Center Box**, Mesh, Brep) into **Motus Urdf Link** — there is no Motus geom component. Ribbon panel: **Urdf**.

This is a **typed** authoring path, not a return to bare-number Link×N/Joint×N spaghetti: every
node is a validated Motus.NET goo (`UrdfLinkGoo` → `UrdfJointGoo` → `RobotDescriptionGoo`), and
**Motus.NET owns assemble/attach** (`RobotDescription.TryAssemble` / `.Attach` / `.Explode`) —
Grasshopper only collects per-node inputs and hands them to Motus.NET. See
[ADR 0002](adr/0002-kinematic-tree-in-motus-net.md) for the policy and rationale.

Use this family to author a driven mechanism (gripper, turntable, rail) with **no URDF file on
disk** — e.g. **Motus Urdf Assemble** the tool mechanism, **Motus Urdf Attach** it onto the arm's
description at a parent link, then **Motus Robot From Description** (or Export URDF → Motus Robot)
for FK/planning the same way a URDF load or **Motus Serial Chain** would. **Motus Urdf Attach**'s
`Plane` carries origin only — rotate the child's own links/axes for a tilted mount, not the attach
frame.

This is a different, structural role from **Motus Tool** above, which stays a **thin** wrapper
around a TCP frame plus optional collision geometry or an attached mechanism — it never assembles
or validates a kinematic tree itself. When the arm is authored from scratch (not a URDF/xacro file),
wire a driven gripper's actuated fingers through this Urdf authoring family; when the arm is a
URDF/xacro load (**Motus Robot**), wiring the mechanism straight into **Motus Tool**'s `Description`
pin is simpler and grafts onto the loaded tree directly (see above).

`Motus Joint Table` `BaseSE2` stores a `HolonomicSE2` mobile-base goal and also uses the same pose as the preview/base-frame override. Joint goals with `BaseSE2` route through Motus.NET sampling with `PlanningOptions.Mobility`; without `BaseSE2`, Joint Table remains a fixed-base tip-path planner.

`Motus Joint State` expects joint values in **URDF chain order** when the robot has `JointNames` metadata (bundled UR presets and URDF loads).

`Motus TCP Pose` runs forward kinematics for a joint state and outputs the TCP as a **Plane** in the robot base frame. Wire it before **Motus Plan** or **Motus Move** (LIN/CIRC) when you have joint targets but need a Cartesian goal.

### Joint order

| Source | Order |
|--------|--------|
| Bundled UR presets | `shoulder_pan` → `wrist_3` (see preset `jointNames`) |
| URDF load | Actuated joints along the chain from `BaseLink` to `TipLink` |
| Joint list without robot wired | Positional only — wire `Robot` to catch count mismatches |

### Home pose

`Motus Plan` optional `Start` accepts a **Plane** (IK → joints) or **Joint State**. Unwired, it defaults to UR10e home (hardcoded) when the robot matches UR10e, otherwise all zeros.

## Plan

| Component | Notes |
|-----------|-------|
| Motus Plan (nick **Quick**) | Quick single/multi-goal planner. Plane = TCP LIN; joint = joint-linear or RRT with collision. Click **Plan**, or **Auto Plan** from the right-click menu. |
| Motus Sampling Settings | Tune sampling planners (`MaxIter`, `TimeLimit`, `Planner`, `GoalBias`, `Step`) → wire `Settings` to **Motus Plan** `RrtSettings`. Secondary exposure. |
| Motus Move | One PTP/LIN/CIRC/SET/WAIT program line. Type (± ToolMode) are Arup-style on-component dropdowns; pins morph by type. |
| Motus Program | Plan a Motus Move list via `IndustrialMotionPlanner` (click **Plan**; wire order = program order). |
| Motus Planning Group | Build or forward a planning group (manual joints or SRDF-derived). Secondary. |
| Motus Attach Body | Build an attached body from a collision object in TCP-local frame → Plan `Attach`. Secondary (Plan panel, not Collision). |

`Motus Plan` inputs:

- `Robot`
- `Goal` (**list** of **Plane** and/or **Joint State** — visited in order; each segment starts from the previous end pose)
- optional `Start`
- optional `Step` (m, plane goals only; default 0.005 — TCP LIN discretization)
- optional `Collision` (scene — **required** for obstacle-aware planning; without it, red obstacle previews are display-only)
- optional `Group` (`PlanningGroup`)
- optional `Attach` (list of attached bodies)
- optional `RrtSettings` (**Motus RRT Settings** output — joint goals + collision only)

- Each `Goal` item is either a **Plane** (Cartesian TCP LIN) or a **Joint State**. Wire multiple sources into the list input (or use **Merge**) to chain waypoints; see `examples/01_quick_plan.ghx`.
- `Start` is optional (Plane or Joint State); unwired it uses the viewer home pose or zeros.
- `Step` applies only to plane goals. Long TCP moves auto-scale step size (max ~150 waypoints) so planning stays bounded.
- `Group` applies `PlanningContext.ForGroup(...)` so non-group joints stay locked.
- `Attach` applies `PlanningContext.Attach(...)` so grasped geometry participates in collision checks.
- The planner is inferred from the inputs:
  - `Goal` is a plane → workspace check, goal IK, then Cartesian LIN (TCP straight line, IK per step, retimed duration in seconds). If LIN fails on collision with a wired scene → IK goal + RRT (uses Motus RRT Settings when present). Stewart plane goals pass collision options into Motus.NET and may RRT in leg-length meters after a collided LIN.
  - `Goal` is joints + `Collision` wired, or Joint Table has `BaseSE2` mobility → sampling planner via **Motus RRT Settings** → `Plan.RrtSettings` (default RRT-Connect).
  - Optional **Motus RRT Settings** → `RrtSettings`: `MaxIter` (default 4000), `TimeLimit` (s, 0 = none), `Planner` (registry `ShortName`, e.g. `RrtConnect`; unavailable planners hidden), `GoalBias` (0–1), `Step` (radians for serial/legged; meters for `Family=stewart`). Ignored for fixed-base free-space joint-linear plans.
  - `Goal` is joints, no collision → joint-linear plan.
- Plane goal **Status** errors distinguish: outside reach, goal IK failed, or LIN path failed at intermediate poses.
- Plane goals run a **workspace + IK reachability check on every solve** (no Plan click). Unreachable targets set Status/errors immediately and clear any cached trajectory.
- Trajectory output preserves robot chain and frame overrides for preview/export. If any requested goal fails, the Trajectory output is empty and Status identifies the failed goal. A successful subset is not sent to Preview, Waypoints or Export.
- **Manual mode (default):** toggling inputs does not replan; press **Plan** again. Unreachable plane goals still report immediately.
- **Auto Plan** (right-click menu): replans when inputs change, debounced ~400 ms. Button shows **Replan** (amber) and skips debounce when clicked. Locked components never auto-replan. Status suffixes: `(auto)`, `(auto, cached)`, or `Planning…`. When inputs change or a new plan is pending, the Trajectory output is empty and Duration is zero. Only a completed result for the current inputs is sent to Preview, Waypoints or Export.
- `Status` reports success, errors, or validation warnings.
- `Warnings` includes runtime capability text from `MotusCapabilities.Describe()` (managed/native OMPL/FCL status).
- When `Collision` is unwired, a component remark notes that obstacle previews are visual only.
- Plane goals with collision wired validate **link envelopes** along the LIN path; the TCP polyline may still pass through obstacles that do not intersect link geometry.

### Troubleshooting: TCP path through a sphere

The white **TCP Path** in **Motus Preview** is an FK polyline between trajectory waypoints. It is not a collision-safe Cartesian sweep, and Preview does not flag obstacle hits unless you wire the same **ColScene** into Preview **Collision** (orange segments).

| Symptom | Likely cause | Fix |
|---------|--------------|-----|
| Red sphere visible, plan ignores it | `ColScene` not wired to **Motus Plan** `Collision` | `ColSphere` → `ColScene` → `Plan.Collision` |
| Plane goal, Status Success, TCP pierces sphere | LIN validates **link capsules**, not the TCP point | Expected when envelopes clear; if LIN collides Motus Plan RRTs instead (warning on Status) |
| Warning: RRT joint path / joint-space fallback | LIN blocked or failed; path is not a straight TCP line | Accept the joint path, or use a nearer `Start` / clearer corridor for LIN |
| Joint goal, no avoidance | No collision scene on `Plan` | Wire `ColScene`; without it joint goals use joint-linear interpolation only |

**Goal type vs collision behavior**

| Goal | `Collision` wired | Planner behavior |
|------|-------------------|------------------|
| Plane | Yes | TCP-linear (LIN) + validate; on collision failure → IK goal + RRT (not a straight TCP line) |
| Plane | No | TCP-linear in free space |
| Joint State | Yes | RRT-Connect (tries to avoid obstacles) |
| Joint State | No | Joint-linear interpolation |

`Motus Program` LIN segments still validate-only (no RRT reroute).

Wire **Motus Preview** `Collision` to the same scene to highlight TCP segments that fail link-envelope checks (orange viewport lines). Red `Invalid` output remains joint/velocity/acceleration limits only.

### Motion programs (0.6)

| Component | GUID |
|-----------|------|
| Motus RRT Settings | `11d59b15-ffe2-488e-83b8-52eddf772025` |
| Motus Move | `7c4e9a2f-1b3d-4e8a-9f6c-2d8b5a7e9c31` |
| Motus Pick Place | `b5c6d7e8-f9a0-4123-c456-789abcdef012` |
| Motus Program | `8d5f0b3e-2c4e-4f9b-0a7d-3e9c6b8f0d42` |

`Motus Move` uses **on-component** Type (± ToolMode) dropdowns (Arup-style attributes — not a floating GH Value List). Pins morph to the active type:

| Type | Required | Optional |
|------|----------|----------|
| PTP | `Goal` (Joint State) | `Blend` (m), `ToolState` |
| LIN | `Goal` (Plane, TCP pose) | `Step` (m, default 0.005), `Blend`, `ToolState` |
| CIRC | `Via` + `Goal` (Planes) | `Samples` (default 16), `Blend`, `ToolState` |
| SET | `ToolState` | `Duration` (s ramp; 0 = instant) |
| WAIT | `Duration` (s) | — |

**ToolMode** (face dropdown on PTP/LIN/CIRC): `Hold`, `Ramp`, `Instant`. Execution hints for downstream adapters; Motus does not command hardware.

Exported trajectories include optional `toolState` per waypoint and `toolCapabilities` in JSON (see `examples/04_motion_program.ghx`).

`Motus Program` shows the active segment type and index plus elapsed seconds while planning; its button shows completed/total segments. Timing and tool checks are reported after segment planning. These counts describe work completed, not a remaining-time estimate. `Motus Plan` also shows the active planning method, goal index, and elapsed seconds.

`Motus Program` inputs match `Motus Plan` collision/group/attach semantics. Tool state on moves is validated against the robot's wired **Tool** capabilities when present. Mid-program **Attach** / **Detach** segments (from **Motus Pick Place**) mutate the planning scene and stamp per-cycle `AttachSpans` on the trajectory for Preview.

**Motus Pick Place** expands Grasp / Place / Objects lists into LIN → SET close → Attach → lift → place → SET open → Detach → retract cycles (`PickPlaceCycle` in Motus.NET). Wire `Seg` into **Motus Program**. Open/Close are jaw widths in meters (example 10: open `0.085`, close `0.04` = brick short side). Set **Touch** to the gripper collision body name(s) (example 10: `robotiq_2f85`) — Detach-at-place restores the brick into the jaws; **empty Touch is an Error** (no `Seg` emitted) so Program cannot plan a null-`Tr` cycle. Do not use Preset Closed `0` for pinch-through. SET jaws ≠ Attach payload.

`Motus Preview` outputs optional **ToolState** and **Width** at the playhead. Robotiq finger meshes follow URDF/PickNik joint kinematics from jaw width (not a flattened scale).

**Motus Export** JSON includes `contractVersion`, `diagnostics`, optional `provenance`, and tool metadata (`toolState`, `toolCapabilities`) for downstream consumers.

## Collision

| Component | Notes |
|-----------|-------|
| Motus Collision Sphere | Center point + radius (m) |
| Motus Collision Box | Plane + half extents (m) |
| Motus Collision Boxes | Plane list + half extents + name prefix → object list (`b00`…) |
| Motus Collision Plane | Infinite half-space floor/wall; **+Z free**. Default **Offset** 2 mm sinks the plane. Scene auto-ignores proximal `link:-1..1` vs planes (robot+floor at origin). |
| Motus Collision Mesh | Mesh or Brep obstacle (meters); plane bakes world pose into vertices |
| Motus Collision Scene | Merge collision objects; optional **Srdf** path for allowed pairs (`link:N` or obstacle names). Outputs scene plus optional SRDF groups/end-effector map. |

`Motus Collision Scene` outputs:

- `Scene` collision scene
- `Groups` SRDF planning groups (when an SRDF is provided and parsed)
- `EndEffectors` `name=parent_link` entries from SRDF

## Preview

| Component / parameter | Notes |
|-----------------------|-------|
| Motus Preview | Animated FK preview with a built-in **Play / Stop** button; right-click for **Override / URDF / Custom** mesh colours |
| Motus Scrub | Resizable **0–1** canvas slider; wire to Preview **Position** for manual scrubbing |
| Motus Reach Samples | TCP sample points for reach overlay (secondary) |

`Motus Preview` takes a `Trajectory`, optional `ShowStart`, optional **Position** (0–1), and optional **Collision** (same `ColScene` as Plan). Right-click to choose **Override**, **URDF**, or **Custom** viewport mesh colours; expose the hidden **Custom Colours** list input from the menu when using Custom mode (one colour per **Meshes** slot); **Show TCP** draws the playhead TCP triad in the viewport. **Show path** toggles the white path in the viewport (saved with the component, on by default); the TCP Path output remains available. It outputs link `Meshes` and `Links` at the current playback frame, the full `TCP Path` polyline (FK between waypoints — not a collision-safe sweep), the `State` / `Time` / `Index` at the playhead, and `Invalid` TCP segments (joint/velocity/acceleration limits only). When **Collision** is wired, obstacle hits along the TCP polyline draw in **orange** in the viewport.

`Motus Scrub` is a floating parameter (no inputs) with a single numeric output locked to 0–1. Resize the control horizontally for finer scrub precision on long trajectories. Dragging scrubs preview-only until release; manual scrub **pauses** Play. During Play, the scrub thumb syncs to the current position.

Playback interpolates joint angles between waypoints by elapsed time via `AtTime` (not discrete index stepping). FK uses `KinematicsResolver` (DH presets or URDF chain). Base and tool frames come from the trajectory context (preset or robot overrides).

For URDF robots, preview shows mesh visuals (`.stl` / `.dae`) loaded from the URDF folder. Preset capsule collision is used for planning only, not drawn in the viewport.

## Export

| Component | Output |
|-----------|--------|
| Motus Waypoints | Controller-oriented trees: `Joints` (`Q`) as `{waypoint → q}`, TCP `Planes`, `Times` (default GH plane fans on `P` hidden; path viz on Motus Preview) |
| Motus Export | `Json` and `Csv` strings; warns for `Family=stewart` meters, `Family=legged` non-UR MoveJ, and `Family=aerial` bodyPose ≠ MoveJ |
| Motus Export URDF | `RobotDescription` (Assemble/Attach); Folder; optional Name — click **Write** → Motus.NET `UrdfWriter` |

**Motus Waypoints** reshapes a planned trajectory for live controllers (e.g. UR Write). It does not connect to or command robots.

- `Q` — data tree, **one branch per waypoint**, `AxisCount` joint values (radians). Wire to joint MoveJ-style inputs.
- `P` — TCP planes via FK (same length as `Q` after decimate).
- `Tm` — waypoint times (seconds); metadata for downstream graphs.
- `D` (Decimate) — keep every Nth waypoint; **always keeps first and last**. Default `1` = all points.

Dense Motus paths executed as discrete MoveJ segments are stop-and-go; use Decimate to thin. Prefer `Q` → joint moves for planned path fidelity. Use `P` → linear TCP moves only for Cartesian-intent (LIN) paths — FK planes from joint-space / RRT trajectories are not a safe MoveL path (TCP re-interpolation can diverge). Warns when `AxisCount ≠ 6`. **`Family=aerial`:** HolonomicSE3 body poses — do **not** wire `Q` to UR MoveJ; prefer Export bodyPose / Preview body scrub. **`Family=urdf` with `AxisCount=0`:** empty Q — experimental free-flyer / meshless (not the dishonest “UR expect 6” warning). Controller handoff notes: [AGENTS.md](../AGENTS.md).

Multi-robot timelines are for **Preview** and **Scrub**. Give Waypoints and Export a separate trajectory for each robot. Same-robot sequential plans may share an input when the model definition and joint order agree, and each trajectory starts at the preceding trajectory’s final joint and base pose. Replan a disconnected transition or hand off the trajectories separately.

On **Motus Export**, `Validate` checks joint limits and timing after preparation. If the check fails, the **Validation** output explains why and JSON, CSV and **Prepared Trajectory** stay empty. With `Validate` off, the status reads **Not checked**. This option does not run another collision check.

JSON export includes `jointNames` when the robot model provides them. Point count is the length of `Times`; duration is the last `Times` value (native Grasshopper list ops). `Retime` stays a boolean; optional `Retimer` selects `TotgLite` (default), `Totg`, `SegmentTrapezoid`, or `Bottleneck` when Motus.NET supports it. The algorithms and references are documented in [motus-net/METHODS.md](motus-net/METHODS.md) and [citation-audit.md](citation-audit.md).

**Motus Export URDF** is a thin wrapper over Motus.NET `UrdfWriter.Write`: wire a
`RobotDescription` from **Motus Urdf Assemble** / **Attach**, set Folder (+ optional Name), click
**Write**. Writes `.urdf` plus `meshes/` sidecars when mesh buffers are present. Normal solves only
re-report the last path — no disk IO until Write.

## Units

Joint inputs: **radians** by default. Right-click the **J** input on **Motus Joint State** and toggle **Degrees** for degree input (persisted in the `.gh`/`.ghx`). Planes and preview geometry use **meters**.

## Algorithms & citations

Planner/retimer/family methods and DOIs: [motus-net/METHODS.md](motus-net/METHODS.md), [citation-audit.md](citation-audit.md). Manual Rhino checks: [regression-matrix.md](regression-matrix.md).
