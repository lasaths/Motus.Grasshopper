# AGENTS.md

Notes for AI agents and maintainers working on Motus.Grasshopper.

## Engineering bar (NASA-quality)

Strive for **NASA-grade engineering** on kinematics, planning, and handoff surfaces — not perfection theater, but no silent failures or unit lies.

- **Clear contracts** — explicit units (rad vs m), `RobotPreset.Family`, and Status strings that name the real failure (stroke, singular, FK diverge, invalid input).
- **No silent failures** — reject NaN/Inf at load boundaries; solvers return structured reason codes; never ship garbage poses/meshes.
- **Deterministic solvers** — documented tolerances, iteration caps, seeded numerical FK; verified FK↔IK round-trips before GH wiring.
- **Trust boundaries** — validate limits, schema versions, and size caps on external mechanism descriptions.
- **Docs before new families** — ADR + component reference + example when adding a kinematics family (see [0003](docs/adr/0003-parallel-kinematics-stewart.md) for Stewart, [0004](docs/adr/0004-legged-mobile-preview.md) for legged preview gait).
- Prefer correctness and reviewability over clever shortcuts. Serial UR10e paths must stay green when parallel families land.

## Boundaries

- **Planning / preview / export only** — no RTDE, no live robot commands, no project reference to UR.RTDE.Grasshopper.
- Execution (Session, Run, waits, ServoJ) lives in downstream control plugins.
- User component reference: [docs/grasshopper-components.md](docs/grasshopper-components.md).
- ADR: [docs/adr/0001-urdf-only-robots.md](docs/adr/0001-urdf-only-robots.md) — serial GH robots are URDF-only (path or bundled UR10e Robotiq). [0002](docs/adr/0002-kinematic-tree-in-motus-net.md) — kinematic tree lives in Motus.NET. [0003](docs/adr/0003-parallel-kinematics-stewart.md) — Stewart/Gough (`Family=stewart`) is a Motus.NET sibling stack, not a serial tip chain. [0004](docs/adr/0004-legged-mobile-preview.md) — walking/legged preview (`Family=legged`, radians) in Motus.NET with DOI-cited methods. [0005](docs/adr/0005-general-legged-mechanism.md) — N-leg `LeggedMechanism` + Walk; GH is thin Motus Body + Leg + Mechanism → Walk (+ Terrain Patch); **no Motus Hex**. [0006](docs/adr/0006-aerial-arm-pass-off-example.md) — Motus 2.1 free-flyer HolonomicSE3 hover (`11_aerial_hover`; arm pass-off deferred; Motus.NET [aerial](https://github.com/lasaths/Motus.NET/blob/master/docs/aerial.md)).

## Layout

```
src/Motus.GH/
  Components/     # Plan, Preview, Export (incl. Motus Waypoints), Collision, …
  Data/ Params/   # TrajectoryGoo, Param_Motus*
  Preview/ UI/    # Scrub, ButtonAttributes, FK preview
  Resources/icons/# Phosphor duotone PNGs (embedded)
examples/         # 01–10 GHX + assets/ (URDF/SRDF); 10 Cassis-authored
packaging/yak/    # Package Manager manifest + icon (motus 2.4.0 live)
scripts/          # generate-examples, fetch/, verify/, pack-yak, qa-smoke
```

Build: `./build.sh` (macOS) / `./build.ps1` (Windows). QA: `./scripts/verify/verify-qa.ps1 -Configuration Release -Install`.

After code changes: `graphify update .` (AST graph in `graphify-out/`).

## Motus.NET

Pinned **2.5.0** via [`build/MotusNetPackages.props`](build/MotusNetPackages.props) — Motus.NET **2.5.0** (incl. Motus.Construction) is live on nuget.org. Default build restores NuGet; optional `-p:UseMotusNetProjectReference=true` / `./build.ps1 -UseLocal` ([`build/MotusNetLocal.props`](build/MotusNetLocal.props)) for sibling tip. CI NuGet jobs use the props pin; Prefer UseLocal jobs still checkout `lasaths/Motus.NET`. Yak `motus` **2.4.0** is live on Rhino Package Manager (first public 2.0.0); pack with `-Yak` / `./scripts/pack-yak.sh` for local rebuilds.

| Package | Role |
|---------|------|
| `Motus.Core` | Models, planners, validation, PlanBundle export |
| `Motus.Geometry` | FK/IK, collision, LIN / industrial motion |
| `Motus.OMPL.NET` | `SamplingPlanner` + registry |
| `Motus.Presets` | URDF/xacro/SRDF loaders |
| `Motus.Native` / `Motus.OMPL.Native` | Optional OMPL/FCL P/Invoke |

Managed (no full native): JointLinear, Cartesian LIN, IndustrialMotion, managed RRT-Connect, C# collision. Stub/NuGet builds often show **only `RrtConnect`** in Motus RRT Settings — expected. Extra sampling planners need Motus.NET native full build. Check Plan `Warnings` → `MotusCapabilities.Describe()`.

Algorithm references and DOI traceability live in Motus.NET [`docs/METHODS.md`](Motus.NET/docs/METHODS.md) (Stewart, legged gait/SSM, mobility, retiming, sampling planners).

## Safety / Plan gate

- Motus Plan defaults to **manual Plan button** (cached re-emit on input edits). **Auto Plan** = debounced replan (~400 ms); verify Status before handing off to controllers.
- `SET` / `WAIT` / `ToolMode` / tool-state = **export hints**, not hardware IO.

## Controller handoff (Motus Waypoints)

Controllers like UR Write MoveJ need `{waypoint → q[n]}` from **Motus Waypoints**.

**Motus Waypoints** (`src/Motus.GH/Components/MotusComponents.cs`):

| Pin | Role |
|-----|------|
| `Tr` | Trajectory (list concatenates) |
| `D` | Decimate every Nth; **keeps first + last** |
| `Q` | Waypoint-major joint tree → MoveJ |
| `P` | FK TCP planes → MoveL only for Cartesian-intent |
| `Tm` | Times (metadata) |

Primary (serial 6R): Plan → Waypoints `Q` → UR Write MoveJ → Run.  
Do **not** MoveL FK planes from joint-space RRT. Gate handoff on **`Preset.Family`**, not bare `AxisCount == 6` — Stewart (`Family=stewart`) `Q` is **leg lengths in meters**, not UR MoveJ radians; legged (`Family=legged`) `Q` is joint **radians** (tip-path or full-driver gait — not UR MoveJ for the whole mechanism); aerial (`Family=aerial`) is HolonomicSE3 body poses (m + RPY) — Waypoints/Export warn **not** UR MoveJ (prefer Export bodyPose). No Play/Session on Motus side.

**Motus Export** JSON/CSV stays for scripts and PlanBundle-style handoff.

## README media

The README has a short looping animation of robot motion. Record it in Rhino and Grasshopper. Do not reuse the web-viewer animation of Motus.NET. Use the Dark studio look (`#111214` background, matte Signal Vermilion `#E64A19` accents).

## Icons

Phosphor 24×24 duotone PNGs in `src/Motus.GH/Resources/icons/`; tinted in `MotusIcon.cs` / `MotusPalette` by subcategory (Model `#00DB87`, Legged emerald→periwinkle, Urdf quieter emerald, Plan `#787DFA`, Collision peach, Preview lavender, Export `#AFFC41`; chrome `#0A2E33`). Fetch via `.agents/skills/phosphor-icons` CLI:

```bash
node ../phosphor-icons-mcp/dist/cli.js icon path --weight duotone --format png --size 24 --dir src/Motus.GH/Resources/icons
```

Icon name in component ctor maps to `{name}-duotone.png` (e.g. Waypoints → `path`). No Phosphor `mesh` — Collision Mesh uses `polygon`.

## Manual Rhino checks (not covered by qa-smoke)

GitHub-hosted CI **compiles** qa-smoke but **skips the run** (no Rhino 8). Before release / merge of Rhino-touching changes, run locally:

`./scripts/verify/verify-qa.ps1 -Configuration Release -Install`

Also check in Rhino (full list: [docs/regression-matrix.md](docs/regression-matrix.md)):

- Motus tab visible; Plan button vs Auto Plan; unreachable plane Status
- Preview meshes + Scrub/Play handoff
- Waypoints `Q` tree wires into UR Write MoveJ without GH transpose (serial only)
- Motus Stewart → Plan TCP plane list → Preview scrub; Waypoints warns meters ≠ MoveJ; drag Br/Pr sliders on `08_stewart_tcp_path`
- Joint Table: Tip path Plan works; branching warns preview-only unless AllDrivers; AllDrivers tip+side Plan DOF
- Serial Chain + Reach + Robotiq scrub (TreeFK + ToolParameterBinding)
- `06_turntable_group`: UR beside 1-DOF turntable; GH Center Box → Motus Robot Attach on `turntable_link` (TreeFK); AllDrivers multi-waypoint TCP tracks spoke
- `07_urdf_gripper_tool`: Boxes→ULink→Tool Rd (Cap+Bd)→Robot Tl→PTP Ramp; scrub shows authored fingers pinch
- `09_walking_hexapod`: Body+Leg+Mechanism→Walk; Number Slider `N` (4–12, default 6); Terrain Patch → `Tn`; omit `Tn` = flat Z=0
- `10_pick_place`: UR10e fingers-down home (Rhino TCP Z = world −Z); C# layout script (5×4 rotating destack → 5 columns × 4) + Collision Boxes + Pick Place → one Program (Auto Plan); SET open `0.085` / close `0.04`; Pick Place `Touch=robotiq_2f85` (**required** — empty Touch Errors, no Seg); plan ColScene = **empty** (Robotiq closed-envelope hull intersects the table at grasp — preview ColScene still has table+bricks); Cassis-authored (not `generate-examples.mjs --only=10`)
- `11_aerial_hover`: free-flyer HolonomicSE3 Start→Goal (WorldXY body planes); Preview scrub + Export bodyPose; `assets/aerial/free_flyer_box.urdf`; generate with `--only=11`; Motus.NET HolonomicSE3 / `AerialExportTests` (arm pass-off deferred)
- Legged Plan gait: Walk `Rb` (Mechanism handle) + Motus Plan ≥2 planes → `PlanBodyPath` full-driver `Tr` (hard SSM); tip joint / 1-plane LIN unchanged
- `12_bamboo_truss_assembly` (`-UseLocal`): toggle **Run** → Assembly Plan `Ok` true, `V` 7/7 built; drag `t` → robot + canes animate; generate with `--only=12`
- Example **logic** (not .ghx solve): Motus.NET `Example09_WalkingHexapod_ArcAndBoxTerrain` + qa-smoke “Example 09 walking hex logic”; Motus.NET `Example10_PickAndPlace_Box` for example 10 attach/SET contract; Motus.NET HolonomicSE3 / `AerialExportTests` for example 11 hover

## Example layout (agents)

Canonical glossary + band layout rules live in [examples/README.md](examples/README.md) (Example layout). Edit `scripts/generate-examples.mjs` only — never hand-save `.ghx` as source of truth (exception: `10_pick_place.ghx`). Close stale open example tabs before Cassis reload.
