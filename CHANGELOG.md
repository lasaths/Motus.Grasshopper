# Changelog

## Unreleased — Grasshopper 2 port, batches 1–4

### Added

- GH2 batch 4: Plan, Move, Program, Preview and Assembly Structure / Site / Plan / Preview, with migration rules. `MOTUS_CONSTRUCTION` is defined for the GH2 project. Plan and Program plan inside GH2 background solving. GH1-only members of `GhExtract` moved to `GhExtract.Gh1.cs`. Motus Scrub Slider and the 14 Motus typed params stay GH1-only (GH2 native slider and generic params) and get no migration rule.

- GH2 batch 3: Serial Chain, Stewart, Tool, Load Mesh, Tool State, Joint Table, Joint State, TCP Pose, Leg, Body, Mechanism, Body Pose, Walk, Reach Samples, Collision Boxes, Pick Place, Sampling Settings, Waypoints and Export, with migration rules. Face dropdowns and the Joint State Degrees option became inputs after the GH1 inputs. Motus Robot grafts a Motus Tool Description mechanism. Stewart and Walk mesh outputs carry the GH1 preview colours as meta data.

- GH2 batch 2: Robot, UR10e Robotiq, Robot Info, Robot From Description, Urdf Link / Joint / Assemble / Explode / Attach and Export URDF, with migration rules. Robot sources output their home-pose preview meshes on a `Mesh` output; Export URDF writes while its `Write` input is true.

### Changed

- GH1-only members of `TerrainHeightRhino` (batch 3) moved to `TerrainHeightRhino.Gh1.cs`, same as the batch 2 split.
- GH1-only members of `RrtPlanSettings`, `UrdfPathResolver`, `PlanInputSnapshot`, `TrajectoryMerge` and `RobotViewportPreview` moved to `*.Gh1.cs` partial files so the GH2 plug-in can link the rest. No GH1 behaviour change.

- `src/Motus.Grasshopper2`: Grasshopper 2 plug-in beside the unchanged GH1 one (net8.0, `Grasshopper2` 9.0.26300.9401, version 3.0.0-alpha.1). Ports Collision Sphere / Plane / Box / Mesh / Scene, Planning Group, Attach Body and Terrain Patch, with GH1 to GH2 migration rules, interim GH1 PNG icons and `tests/Motus.Grasshopper2.Tests`. Plan and inventory: [docs/gh2-port.md](docs/gh2-port.md). Not yet loaded in Rhino 9.
## 2.7.0 - Motus.NET 2.7.0

- Updates the Motus.NET package pin and the GH1 plugin version to 2.7.0 (GH2 alpha stays at `3.0.0-alpha.1`).
- Adds the opt-in **Assembly Bracing** component (GH1 and GH2, with GH1-to-GH2 migration) for temporary-support screening and optimisation, surfacing both `PassesDisplacementScreen` and `PassesEngineeringLimits` / `OtherLimitFailureNote`, and bumps the `Assembly Plan` `RobotMass` default to `15.0` kg to match Motus.NET.
- Fixes motion preview playback for concurrent and repeated workpiece pickups, release-mesh reuse, and mobile base transforms during playback and scrubbing.
- Applies the Motus 05B mark to Grasshopper and Yak icons and centers the ultramarine README badge.

## 2.5.0 - Motus.NET 2.5.0

- Updates the Motus.NET package pin and the plugin version to 2.5.0. Motus.NET 2.5.0 adds an experimental, opt-in structural analysis in the core. This plugin has no structural components yet.
- The GH2 port (batches 1 to 4, see Unreleased above) is in this release as an alpha beside the GH1 plugin.
- Docs: Yak "motus" 2.4.0 is the current Package Manager release (was stated as 2.1.0).

## 2.4.0 - Motus.NET 2.4.0

- Updates the Motus.NET package pin to 2.4.0.
- Waypoints and Export reject disconnected joint or base poses and multi-robot playback inputs. Preview and Scrub still support multi-robot playback.
- Export suppresses JSON, CSV and the prepared trajectory when requested limits or timing validation fails. It does not recheck collision.


## 2.3.0 — Motus.NET 2.3.0

### Changed

- Motus.NET NuGet pin and plugin version **2.2.0 → 2.3.0**. Yak `motus` on Package Manager is still **2.1.0**.

## 2.2.0 — Assembly Plan options · Motus.NET 2.2.0 — unreleased (Yak `motus` still 2.1.0)

### Added

- **Motus Assembly Plan** opt-in inputs (appended; defaults keep current behaviour): `St` stability-checked build search + `Kg` robot mass (1.0 kg), `Cs` certified moves, `Ly` planning layer + `Lg` outcome log path. Needs Motus.NET with `AssemblyPlanRequest.Search` (Motus.NET 2.2.0).

### Changed

- Motus.NET NuGet pin 2.1.0 → 2.2.0 (`build/MotusNetPackages.props`, `verify-motus-net-pin`, docs) so the NuGet CI jobs get `AssemblyPlanRequest.Search`, certified segments, stability and TAMP options.
- Plugin / yak manifest version **2.1.0 → 2.2.0** to match the pin; `verify-yak-packaging` again requires plugin version == Motus.NET pin. Not pushed to Yak.
- Motus Plan nickname `Quick` → `Plan`; button shows `Cancel` while planning; start-ghost hint names Preview `SS`.
- Icon de-collisions: Collision Mesh, RRT Settings, Program and related components get distinct Phosphor icons.
- README: removed the Motus.NET web-viewer GIF.

### Fixed

- Motus Program clears stale `Tr` output on invalid inputs.
- Motus Tool State remarks that `Width` is ignored unless Preset is `Custom`.
- Motus Joint Table: mismatched Parent/Child/Type/Ox list lengths are an Error, not a Remark.

## 2.1.0 — Assembly planner · Motus.NET 2.1.0 — 2026-10-28

### Added

- Assembly (experimental): **Motus Assembly Structure / Site / Plan / Preview** wrap Motus.NET `Motus.Construction` `AssemblyPlanner` (compiled with `MOTUS_CONSTRUCTION`: NuGet builds reference the `Motus.Construction` 2.1.0 package; `-UseLocal` uses the sibling). Example `12_bamboo_truss_assembly.ghx` (Warren truss, `assets/icd/bamboo_icd.urdf`) replaces `12_bamboo_mobile_robot.ghx`; qa-smoke checks 7/7 collision-free.

### Changed

- `MotusNetVersion` pin **2.0.0 → 2.1.0** ([Motus.NET 2.1.0](https://www.nuget.org/packages/Motus.Core/2.1.0) on nuget.org); NuGet mode adds the `Motus.Construction` package reference. Plugin / yak manifest version **2.0.0 → 2.1.0** to match the pin (`verify-yak-packaging`); Yak `motus` **2.1.0** live on Package Manager.

### Fixed

- qa-smoke: Example 12 block no longer references undefined `examples` / missing types (PR #36 smoke compile failure).
- CI smoke: `.ghx` regen diff check and planner-only fence now actually fail on Windows (bash shell; `git grep` instead of the missing `rg`). `generate-examples.mjs` emits deterministic GUIDs / date so regenerating is a no-op; example `.ghx` regenerated once.
- `fetch-robotiq-2f85-assets.mjs` no longer adds a blank line to `ur10e_robotiq.urdf` on every run.
- `pack-yak.sh` / `build.ps1 -Yak`: drop the stale "do not push until 2.0.0" gate; production push stays a manual `yak push`.
- `10_pick_place.ghx` library metadata 2.0.0 → 2.1.0.

## 2.0.0 — Public product · Yak GA — 2026-09-20

Aligned with **Motus.NET 2.0.0** on [nuget.org](https://www.nuget.org/packages/Motus.Core/2.0.0). CI `build-*-nuget` uses the props pin (no last-published override). **Yak `motus` 2.0.0 is live** on Rhino Package Manager (`yak search --all motus`). Pack rebuilds: `./build.ps1 -Yak` or `./scripts/pack-yak.sh`.

### Added

- Docs: [supported-surface.md](docs/supported-surface.md) — Supported (Yak GA) / Advanced / Experimental / Out.

### Changed

- Plugin / yak manifest / `MotusNetVersion` pin aligned to **2.0.0**.
- Docs (AGENTS, README, examples, regression matrix) describe **2.0.0** cut; CI NuGet jobs drop `MotusNetVersion=1.9.0` override.
- Ribbon panels: **Legged** and **Urdf** split out of Model; **Attach Body** moved to Plan. Advanced helpers use secondary exposure (Serial Chain, Stewart, Joint Table, Sampling Settings, Planning Group, Reach, Load Mesh, Robot Info, Terrain Patch, Urdf Explode, Export URDF).
- Repo hygiene: example assets under `examples/assets/`; fetch/verify scripts under `scripts/{fetch,verify}`; obsolete 0.7.0 patches/scripts removed.

### Motus.NET pin

`MotusNetVersion` = **2.0.0** ([`build/MotusNetPackages.props`](build/MotusNetPackages.props)). Default = NuGet; Prefer UseLocal optional for tip.

## 1.9.0 — Host product · Pick Place touch gate — 2026-09-19

Aligned with **Motus.NET 1.9.0** (NuGet publish pending — build with `-UseLocal` / `-p:UseMotusNetProjectReference=true` until nuget.org has **1.9.0**). Motus.Core **1.8.0** remains the last published NuGet (CI `build-*-nuget` overrides to **1.8.0**). Yak still unpublished (Package Manager target **2.0.0**).

### Fixed

- Motus Pick Place: empty **Touch** is an Error and emits no `Seg` (fail-closed; avoids Program `Tr` null after Detach-at-place). qa-smoke covers `PickPlaceTouchContract`.
- Motus Program: keep prior `Tr` on planning re-entry and empty Seg; Auto Plan fingerprint includes Group / Attach / Robot / Tool / Prior.
- Motus Robot: experimental Remark for free-flyer / H2 / Go2 (and `Family=urdf` AxisCount=0) URDF loads.
- Motus Waypoints / Export: shared `FamilyHandoffWarnings` (incl. `Family=urdf` AxisCount=0 ≠ MoveJ).

### Changed

- Plugin / yak manifest / `MotusNetVersion` pin aligned to **1.9.0**.
- Docs (AGENTS, README, examples, regression matrix) describe **1.9.0** cut + UseLocal until Motus.NET **1.9.0** NuGet publish.

### Motus.NET pin

`MotusNetVersion` = **1.9.0** ([`build/MotusNetPackages.props`](build/MotusNetPackages.props)). UseLocal until nuget.org lists Motus.Core **1.9.0**.

## 1.8.0 — Trust & polish · SemVer jump — 2026-09-19

Aligned with **Motus.NET 1.8.0** on [nuget.org](https://www.nuget.org/packages/Motus.Core/1.8.0). Public package SemVer jumps **0.17.0 → 1.8.0** (no empty 1.0–1.7 line); Yak still unpublished (Package Manager target **2.0.0**).

### Added

- CI `build-*-nuget` jobs alongside Prefer UseLocal (host-readiness for NuGet-default restore).
- Cap `ToolCapContract.TryValidateBinding` extraction + qa-smoke Cap block; regression matrix points at Motus.NET `RegressionMatrixLogicTests`.
- `scripts/verify/verify-motus-net-pin.mjs` — pin/docs/nuget.org honesty check.

### Changed

- Plugin / yak manifest / `MotusNetVersion` pin aligned to **1.8.0**.
- Docs (AGENTS, README, examples, regression matrix) describe **1.8.0** with NuGet default after publish.

### Motus.NET pin

`MotusNetVersion` = **1.8.0** ([`build/MotusNetPackages.props`](build/MotusNetPackages.props)). Local default = NuGet after publish; Yak `motus` still unpublished (Package Manager target is **2.0.0**).

## 0.17.0 — Pick/place transfers + attachment timelines — 2026-09-19

Aligned with **Motus.NET 0.17.0** on [nuget.org](https://www.nuget.org/packages/Motus.Core/0.17.0). Default Release restores NuGet; `-UseLocal` remains for Motus.NET tip / CI.

### Added

- Pick Place optional `RRT` and `Touch` inputs for sampled hover transfers and explicit gripper contact names. Existing inputs keep their order.
- Program uses RRT-Connect for Transfer segments with the current scene/attached-body checker. Contact edits invalidate cached plans.
- Example **10** sets Pick Place `Touch=robotiq_2f85` so Detach-at-place does not null Program `Tr`.

### Fixed

- Attachment timelines remain on core trajectories during concatenation and export; placed objects detach before retraction.
- Motus Program keeps the previous `Tr` while Auto Plan replans (no null flicker).
- Preview / mesh leak and helper consolidation for pick-place scrub stability.

### Motus.NET pin

`MotusNetVersion` = **0.17.0** ([`build/MotusNetPackages.props`](build/MotusNetPackages.props)). Local default = NuGet; CI continues UseLocal against sibling Motus.NET. Yak `motus` still unpublished (Package Manager target is **2.0.0**).

## 0.16.0 — Tower destack / pick-place cycles

Aligned with **Motus.NET 0.16.0**.

### Added

- **Motus Collision Boxes** — plane list → named box objects.
- **Motus Pick Place** — grasp/place/object lists → LIN/SET/Attach/Detach segments (`PickPlaceCycle`).
- **Motus Program** stamps per-cycle `AttachSpans` from planner attach/detach windows.
- Example **10** tower layout is a **C# Script** on the canvas (not a Motus component).

### Fixed

- Preview keeps placed bricks at Detach `ReleaseWorldPose` while the next cycle is attached.
- Motus Program Auto Plan replans when segment/start/scene fingerprint changes.

### Motus.NET pin

`MotusNetVersion` = **0.16.0** ([`build/MotusNetPackages.props`](build/MotusNetPackages.props)).

## 0.15.0 — Custom tool / kinematics close-out

Aligned with **Motus.NET 0.15.0**.

### Added

- Motus Tool Cap=`Custom` with Wmin/Wmax/Cd pins; Cap-agnostic width→driver bindings.
- Motus Joint Table **AllDrivers** pin (shared `PlanDofComposer` with Motus Robot).
- ToolGoo persists Cap/Bindings/Mechanism via Motus.NET `UrdfWriter` inline XML (TL-009).

### Changed

- Numerical IK Plan Status names `NoConvergence` / `SingularJacobian` / `InvalidInput`; ADR 0002 AllDrivers amendment.

### Motus.NET pin

`MotusNetVersion` = **0.15.0** ([`build/MotusNetPackages.props`](build/MotusNetPackages.props)). CI UseLocal until NuGet publishes 0.15.0.

## 0.14.0 — Legged Plan body-path gait

Aligned with **Motus.NET 0.14.0**.

### Added

- **Motus Plan** synthesizes Family=legged full-driver gait when Walk `Rb` carries `LeggedMechanism` and Goal is ≥2 planes (origins = body path). Uses `LeggedGait.PlanBodyPath` (PathFollow, Walk defaults, hard SSM). Tip-path joint goals and single-plane TCP LIN unchanged.
- Walk always attaches Mechanism + stance angles on emitted `Rb`.
- Status honesty: body-path ≠ TCP LIN; Q full-driver radians ≠ UR MoveJ; mixed plane+joint / no-Mechanism plane goals fail named.

### Motus.NET pin

`MotusNetVersion` = **0.14.0** ([`build/MotusNetPackages.props`](build/MotusNetPackages.props)). CI UseLocal until NuGet publishes 0.14.0.

## 0.13.2 — UR+DKP AllDrivers ceilings

Aligned with **Motus.NET 0.13.2**.

### Added / fixed

- Example `06_turntable_group` (UR + 1-DOF 8-spoke turntable); Motus Robot `AllDrivers` Plan DOF = tip + side branches
- Synced joint goals: arm TCP tracks turntable fixture as `turntable_yaw` rotates
- Planning collision via TreeFK so turntable geometry participates in RRT (not tip-chain only)
- Plane/LIN on AllDrivers: tip-chain IK; side branches held at start and re-embedded
- URDF box/cylinder preview uses `ToPlanePlate` (Motus XYZ ≡ Rhino XYZ)
- **Motus Tool Cap rethink:** Cap is face dropdown schema only (`None` \| `Robotiq2F85`); no name-sneak Cap; Tool State face Preset; wired Cap-less Tool → Error (unwired still warns + Robotiq). Pins stay stable (no VariableParameter morph — GHX wires survive). Examples `03`/`04`/`07` regenerated.

### Motus.NET pin

`MotusNetVersion` = **0.13.2** ([`build/MotusNetPackages.props`](build/MotusNetPackages.props)).

## 0.13.0 — N-leg Walk (ADR 0005)

Aligned with **Motus.NET 0.13.1**.

### Changed

- **Motus Stewart**: optional `Base`/`Plat` (6 points each) and `PairSep`; priority JSON → anchors → classic Br/Pr. Example `08_stewart_tcp_path` exposes Br/Pr/Lmin/Lmax sliders + multi-waypoint TCP path (09-style modular knobs).

### Breaking

- **Motus Hex removed** (`c7a02fcb-2562-4540-9f44-5cc9e99293ec`). `Param_MotusHex` / `HexLayoutGoo` removed.
- **Motus Walk Hex → Motus Walk** (GUID kept `236f9a53-c07b-4663-bf27-950e20fb59ab`). Input `Hx` → required `Mech` (`Param_MotusMechanism`).

### Migration

```
Motus Body (N/Br/Bz) + Motus Leg (L) → Motus Mechanism → Motus Walk (Mech, Path/Planes, Tn)
```

Optional **Motus Body Pose** (`PathFollow` | `TerrainSupport`) → Walk `Pose`. Omit Pose: Auto = TerrainSupport when `Tn` wired, else PathFollow.

### Added

| Component | GUID |
|-----------|------|
| Motus Leg | `9a49a661-ff4c-4b96-bb57-c977ee6f9da2` |
| Motus Body | `92f0d969-c8ef-47c5-9ec7-514bebbd8441` |
| Motus Mechanism | `aa18b783-9a1c-44f8-bd2b-e508c3d372ac` |
| Motus Body Pose | `76051f49-2641-4530-8b79-c5635a8e6eaf` |

Params: `Param_MotusLeg`, `Param_MotusBody`, `Param_MotusMechanism`, `Param_MotusBodyPose`.

See [ADR 0005](docs/adr/0005-general-legged-mechanism.md). Family=legged Waypoints warnings unchanged (radians, not UR MoveJ).

### Motus.NET pin

`MotusNetVersion` = **0.13.1** ([`build/MotusNetPackages.props`](build/MotusNetPackages.props)). CI still UseLocal against sibling Motus.NET; repo variable `MOTUS_NET_REF` (default `master`) selects the checkout ref.
