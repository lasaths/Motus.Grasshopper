<p align="center">
  <img src="resources/brand/motus-readme-badge.svg" width="112" height="112" alt="Motus logo">
</p>

# Motus.Grasshopper

Plan robot motion, preview it in Rhino, and export trajectories from Grasshopper. Motus.Grasshopper connects Rhino geometry and Grasshopper definitions to the planners and kinematics in [Motus.NET](https://github.com/lasaths/Motus.NET).

**Planning and preview only.** Motus does not connect to or command a robot. MIT licensed ([LICENSE](LICENSE)).

[Architecture](#architecture-diagrams) · [Install](#install) · [First plan](#first-plan) · [Components](docs/grasshopper-components.md) · [Examples](#examples) · [Build from source](#install-from-source)

## Architecture diagrams

### Plugin and package architecture

```mermaid
flowchart TB
    subgraph Hosts["Rhino / Grasshopper Hosts"]
        GH1["src/Motus.GH (Motus.GH.gha, Rhino 8.19+)"]
        TFMWin["net8.0-windows (Windows)"]
        TFMMac["net8.0 (macOS)"]
        GH2["src/Motus.Grasshopper2 (Motus.Grasshopper2.rhp, Rhino 9 alpha, net8.0)"]
    end

    subgraph Deps["Motus.NET Dependency Modes"]
        NuGet["NuGet default (build/MotusNetPackages.props -> Motus.NET 2.7.0)"]
        Local["UseLocal (-p:UseMotusNetProjectReference=true -> ../Motus.NET)"]
        Pkgs["Motus.Core, Motus.Geometry, Motus.Presets, Motus.OMPL.NET, Motus.Construction"]
    end

    subgraph Dist["Distribution"]
        Yak["packaging/yak/manifest.yml -> Rhino 8 Yak (.yak)"]
        Lib["Local Grasshopper/Libraries/Motus"]
    end

    GH1 --> TFMWin
    GH1 --> TFMMac
    GH1 --> NuGet
    GH1 -.-> Local
    GH2 --> NuGet
    GH2 -.-> Local
    NuGet --> Pkgs
    Local --> Pkgs
    GH1 --> Yak
    GH1 --> Lib
```

### Grasshopper component categories and data-flow graph

```mermaid
flowchart LR
    subgraph Model["Model & URDF"]
        M1["UR10e Robotiq / Robot / Serial Chain"]
        M2["Stewart / Joint Table / Tool"]
        M3["Joint State / TCP Pose / Robot Info"]
        M4["URDF Link / Joint / Assemble / Attach"]
    end

    subgraph Collision["Collision"]
        C1["ColSphere / ColBox / ColPlane / ColMesh"]
        C2["ColScene (+ optional SRDF)"]
        C3["Attach Body"]
    end

    subgraph Plan["Plan & Legged & Assembly"]
        P1["Plan / RRT Settings / Planning Group"]
        P2["Move / Program / Pick Place"]
        P3["Body / Leg / Mechanism / Terrain Patch / Walk"]
        P4["Assembly Structure / Site / Bracing / Plan"]
    end

    subgraph Output["Preview & Export"]
        O1["Preview / Assembly Preview / Reach Samples"]
        O2["Waypoints (Q, P, Tm)"]
        O3["Export (JSON / CSV PlanBundle) & Export URDF"]
    end

    M1 --> P1
    M1 --> P2
    M2 --> P1
    M3 --> P1
    M4 --> M1
    C1 --> C2
    C2 --> P1
    C2 --> P2
    C3 --> P1
    P1 --> O1
    P1 --> O2
    P1 --> O3
    P2 --> O1
    P2 --> O2
    P2 --> O3
    P3 --> O1
    P3 --> O2
    P4 --> O1
```

### Geometry, units, and type conversion bridge

```mermaid
flowchart LR
    subgraph Rhino["RhinoCommon / Grasshopper"]
        RGeom["Plane, Mesh, Brep, Line (document units)"]
        RGoo["RobotModelGoo, MotusGoo, MotusUrdfGoo, RrtPlanSettingsGoo"]
    end

    subgraph Bridge["src/Motus.GH Conversion Layer"]
        Conv["FrameConversion & JointCoordinateInput"]
        ColBuild["CollisionMeshBuilder & UrdfGeometryFromGoo"]
        AsmBridge["AssemblyRhino & AssemblyBracingCore"]
        Ext["GhExtract & TrajectoryMerge"]
    end

    subgraph Core["Motus.NET Core (SI Units)"]
        SI["Frame (meters), JointState (radians, or meters for Stewart)"]
        MCore["RobotModel, CollisionScene, PlanningRequest, Trajectory"]
    end

    RGeom --> Conv
    RGeom --> ColBuild
    RGeom --> AsmBridge
    RGoo --> Ext
    Conv --> SI
    ColBuild --> MCore
    AsmBridge --> MCore
    Ext --> MCore
    MCore -->|"preview & waypoints"| Conv
    Conv --> RGeom
```

### Async planning, preview, and animation loop

```mermaid
sequenceDiagram
    participant GH as Grasshopper UI (MotusAsyncComponentBase)
    participant Snap as PlanInputSnapshot & PlanInputFingerprint
    participant Worker as PlanWorker (WorkerInstance)
    participant Exec as PlanExecutor (Motus.NET)
    participant Prev as MotusPreviewComponent

    GH->>Snap: Capture Robot, Goals, CollisionScene, RrtPlanSettings
    Snap->>Worker: Queue background solve if fingerprint changed
    Worker->>Exec: Run JointLinear / CartesianLinear / SamplingPlanner
    Exec-->>Worker: Trajectory + PlanPhaseTimings + Warnings
    Worker-->>GH: Post result if PlanResultFreshness matches
    GH->>Prev: Pass Trajectory + Attachments
    Prev->>Prev: ScrubTimeline & RobotViewportPreview / AttachmentPlayback
```

## Install

| Channel | Requirements | Start here |
|---------|--------------|------------|
| **Package Manager (recommended)** | Rhino 8.19+ with Grasshopper, Windows or macOS | In Rhino, run `_PackageManager`, search **motus**, and install **2.4.0**. Restart Rhino, then open Grasshopper. Use the [examples from the v2.4.0 tag](https://github.com/lasaths/Motus.Grasshopper/tree/v2.4.0/examples). |
| **Current source (2.7.0)** | Rhino 8.19+, plus the .NET 8 SDK to build | [Build and install from source](#install-from-source). Use the examples in this checkout. |
| **Grasshopper 2 alpha** | Rhino 9. See the port notes for the SDK and migration limits. | [Build and load the GH2 port](docs/gh2-port.md#layout). This is separate from the Rhino 8 Yak package. |

The Package Manager release is separate from this source checkout. The first public Yak release was 2.0.0.

## First plan

- **Package Manager install:** Download the [v2.4.0 source archive](https://github.com/lasaths/Motus.Grasshopper/archive/refs/tags/v2.4.0.zip), extract it, and open `examples/01_quick_plan.ghx` from that folder. Wait for the trajectory, then click **Play** on **Motus Preview**. This example uses **Auto Plan**.
- **Source install:** Open [`00_first_plan.ghx`](examples/00_first_plan.ghx). Click **Plan** on **Motus Plan**, then **Play** on **Motus Preview**. This example starts at the bundled robot's home pose and does not check obstacles.

To wire the source example yourself, connect **Motus UR10e Robotiq** to **Motus Plan** and **Motus Joint State** to its **Goal** input. Wire the resulting trajectory to **Motus Preview**. If Grasshopper shows unrecognized objects, check that you installed the plug-in, restarted Rhino, and opened an example from the matching version.

## What the Motus tab does

<img src="src/Motus.GH/Resources/brand/motus-tab.png" width="16" height="16" alt="" /> Builds from this source use the 05B mark on a transparent background for the **Motus** tab. Grasshopper 1 shows this icon when you enable category icons on the ribbon. Each component keeps its own pictogram and category color.

See the [component reference](docs/grasshopper-components.md) for inputs, outputs, and planner behavior.

<details>
<summary><strong>Model</strong> — robots, tools, joints (click to expand)</summary>

| | Component | What it does |
|:-:|-----------|--------------|
| <img src="src/Motus.GH/Resources/icons/robot-duotone.png" width="24" alt="" /> | **UR10e Robotiq** | Bundled UR10e + Robotiq 2F-85 (zero-config) |
| <img src="src/Motus.GH/Resources/icons/file-duotone.png" width="24" alt="" /> | **Robot** | Load `.urdf` / `.xacro`, with optional Base and Tool |
| <img src="src/Motus.GH/Resources/icons/path-duotone.png" width="24" alt="" /> | **Serial Chain** | Parametric serial or rail+arm from link lengths |
| <img src="src/Motus.GH/Resources/icons/stack-duotone.png" width="24" alt="" /> | **Stewart** | Stewart/Gough hexapod (`Family=stewart`, `Q` = leg lengths in **m**) |
| <img src="src/Motus.GH/Resources/icons/polygon-duotone.png" width="24" alt="" /> | **Body / Leg / Mechanism / Walk** | N-leg gait (`Family=legged`, Path → `Tr`) — not Stewart |
| <img src="src/Motus.GH/Resources/icons/tree-structure-duotone.png" width="24" alt="" /> | **Joint Table** | Branched tree, Plan = tip path, optional **SE2** mobility |
| <img src="src/Motus.GH/Resources/icons/circles-three-plus-duotone.png" width="24" alt="" /> | **Reach Samples** | TCP reach overlay samples |
| <img src="src/Motus.GH/Resources/icons/wrench-duotone.png" width="24" alt="" /> | **Tool** | TCP + Cap schema (face dropdown) + optional G/L or Rd+Bd |
| <img src="src/Motus.GH/Resources/icons/sliders-horizontal-duotone.png" width="24" alt="" /> | **Tool State** | Cap-driven presets (Open/Closed/Custom on-component) |
| <img src="src/Motus.GH/Resources/icons/download-simple-duotone.png" width="24" alt="" /> | **Load Mesh** | STL for Tool geometry |
| <img src="src/Motus.GH/Resources/icons/gear-six-duotone.png" width="24" alt="" /> | **Joint State** | Joint vector (rad, toggle ° on `J`) |
| <img src="src/Motus.GH/Resources/icons/crosshair-duotone.png" width="24" alt="" /> | **TCP Pose** | FK joints → TCP plane |
| <img src="src/Motus.GH/Resources/icons/list-plus-duotone.png" width="24" alt="" /> | **Robot Info** | Planning joint order, per-axis units, collision body names (for Touch) |
| | **Terrain Patch** | Heightfield mesh (m) for Walk terrain `Tn` (Legged panel) |

**Urdf authoring** (same Model palette): Link, Joint, Assemble, Explode, and Attach use `stack`, `gear-six`, `tree-structure`, `list-plus`, and `paperclip`. Build a mechanism without a file on disk, then use **Export URDF** to write it out.

</details>

<details>
<summary><strong>Plan</strong> — Quick, RRT, Move, Program (click to expand)</summary>

| | Component | What it does |
|:-:|-----------|--------------|
| <img src="src/Motus.GH/Resources/icons/flow-arrow-duotone.png" width="24" alt="" /> | **Plan** (Quick) | Multi-goal planner — Plane = TCP LIN, joints = joint-linear or RRT |
| <img src="src/Motus.GH/Resources/icons/faders-duotone.png" width="24" alt="" /> | **RRT Settings** | MaxIter / Planner / Step → Plan `RrtSettings` |
| <img src="src/Motus.GH/Resources/icons/line-segments-duotone.png" width="24" alt="" /> | **Move** | One PTP / LIN / CIRC / SET / WAIT line |
| <img src="src/Motus.GH/Resources/icons/stack-duotone.png" width="24" alt="" /> | **Program** | Plan a Motus Move list (industrial motion) |
| <img src="src/Motus.GH/Resources/icons/list-plus-duotone.png" width="24" alt="" /> | **Planning Group** | Lock non-group joints (SRDF / manual) |
| | **Pick Place** | Pick/place targets → one Program with Attach/Detach (`10_pick_place.ghx`) |

| Goal type | Planner |
|-----------|---------|
| Plane | TCP-linear LIN (may fall back to RRT if collision blocks LIN) |
| Joint State, no Collision | Joint-linear |
| Joint State + Collision (or SE2 mobility) | Sampling (RRT-Connect by default) |

</details>

<details>
<summary><strong>Collision</strong> — obstacles and attach (click to expand)</summary>

| | Component | What it does |
|:-:|-----------|--------------|
| <img src="src/Motus.GH/Resources/icons/sphere-duotone.png" width="24" alt="" /> | **ColSphere** | Sphere obstacle (m) |
| <img src="src/Motus.GH/Resources/icons/bounding-box-duotone.png" width="24" alt="" /> | **ColBox** | Box obstacle (half extents, m) |
| <img src="src/Motus.GH/Resources/icons/intersect-square-duotone.png" width="24" alt="" /> | **ColPlane** | Floor / wall half-space |
| <img src="src/Motus.GH/Resources/icons/polygon-duotone.png" width="24" alt="" /> | **ColMesh** | Mesh / Brep obstacle |
| <img src="src/Motus.GH/Resources/icons/bounding-box-duotone.png" width="24" alt="" /> | **Collision Boxes** | Box obstacles from a plane list |
| <img src="src/Motus.GH/Resources/icons/circles-three-plus-duotone.png" width="24" alt="" /> | **ColScene** | Merge obstacles (+ optional SRDF) → Plan `Collision` |
| <img src="src/Motus.GH/Resources/icons/paperclip-duotone.png" width="24" alt="" /> | **Attach Body** | Grasped volume in TCP frame → Plan `Attach` |

</details>

<details>
<summary><strong>Preview &amp; Export</strong> — animate and hand off (click to expand)</summary>

| | Component | What it does |
|:-:|-----------|--------------|
| <img src="src/Motus.GH/Resources/icons/eye-duotone.png" width="24" alt="" /> | **Preview** | FK animation — **Play** / Scrub |
| <img src="src/Motus.GH/Resources/icons/path-duotone.png" width="24" alt="" /> | **Waypoints** | `Q` joint trees for controllers (MoveJ), `P` planes, `Tm` times |
| <img src="src/Motus.GH/Resources/icons/export-duotone.png" width="24" alt="" /> | **Export** | JSON / CSV PlanBundle |

**Family handoff:** serial `Q` = radians (UR MoveJ OK). Stewart `Q` = **leg lengths in meters** (not MoveJ). Legged `Q` = radians for the mechanism — not a UR arm MoveJ. Aerial `Family=aerial` = HolonomicSE3 body poses — not MoveJ (Export bodyPose).

</details>

<details>
<summary><strong>Assembly</strong> — Structure, Site, Bracing, Plan, Preview (experimental, click to expand)</summary>

These components are thin wrappers over Motus.NET [`Motus.Construction`](https://www.nuget.org/packages/Motus.Construction/2.7.0) `AssemblyPlanner.Plan`. The structure is input data, and Grasshopper adds no truss-specific logic.

| | Component | What it does |
|:-:|-----------|--------------|
| <img src="src/Motus.GH/Resources/icons/line-segments-duotone.png" width="24" alt="" /> | **Assembly Structure** | Member lines (m) → structure (list order = default build order) |
| <img src="src/Motus.GH/Resources/icons/bounding-box-duotone.png" width="24" alt="" /> | **Assembly Site** | Supports on nodes (first = start), obstacles, ground pads, stock point |
| <img src="src/Motus.GH/Resources/icons/flow-arrow-duotone.png" width="24" alt="" /> | **Assembly Plan** | Pick, carry, place, walk, replay-checked for collisions, runs in the background while **Run** is true |
| <img src="src/Motus.GH/Resources/icons/eye-duotone.png" width="24" alt="" /> | **Assembly Preview** | Robot meshes, placed and active canes, task label at `t` (0..1) |

Check `Ok` / `V` before using a plan. A live plan (no embedded match) can take minutes. Pins: [docs/grasshopper-components.md#assembly](docs/grasshopper-components.md#assembly).

</details>

## Experimental surface

These features are not GA and may change: **Assembly** components and `Motus.Construction`, `Family=aerial` (free-flyer, `11_aerial_hover.ghx`), and humanoid (H2) and quadruped (Go2) URDF loads. See [docs/supported-surface.md](docs/supported-surface.md).

## Algorithms and references

Solvers live in Motus.NET. Grasshopper only selects and wires them. Full catalog: Motus.NET [`docs/METHODS.md`](https://github.com/lasaths/Motus.NET/blob/master/docs/METHODS.md) · [`REFERENCES.bib`](https://github.com/lasaths/Motus.NET/blob/master/docs/REFERENCES.bib) · snapshot [docs/motus-net/METHODS.md](docs/motus-net/METHODS.md).

<details>
<summary><strong>Method catalog</strong> — area, behavior, citations (click to expand)</summary>

| Area | What Motus does | References |
|------|-----------------|------------|
| URDF / xacro | In-process xacro subset → kinematic tree (`LoadTreeXacro`) | Motus.NET `docs/urdf-import.md` |
| Joint LIN | Free-space joint interpolation and optional collision | Deterministic managed |
| Cartesian LIN | TCP-linear path, IK per sample | Deterministic managed |
| PoE FK / numerical IK | Modern Robotics screws and body Jacobian for URDF serial | Lynch & Park, *Modern Robotics* |
| TOTG retime | Managed TOPP-RA-style retiming (`RetimerAlgorithm.Totg`) | Pham & Pham 2018, DOI [10.1109/TRO.2018.2819195](https://doi.org/10.1109/TRO.2018.2819195) |
| Path constraints | MoveIt-shaped position/orientation checks | Sucan et al. 2012, DOI [10.1109/MRA.2012.2205651](https://doi.org/10.1109/MRA.2012.2205651) |
| RRT-Connect | Default sampling planner (managed, native OMPL optional) | Kuffner & LaValle, ICRA 2000, [OMPL](https://ompl.kavrakilab.org/) |
| PRM* | Managed roadmap sampling | Karaman & Frazzoli 2011, DOI [10.1177/0278364911406761](https://doi.org/10.1177/0278364911406761) |
| CHOMP-lite | Post-process smoother | Zucker et al. 2013, DOI [10.1177/0278364913488805](https://doi.org/10.1177/0278364913488805) |
| Stewart / Gough | Leg-length IK/FK, stroke-space collision/RRT (`Family=stewart`, **meters**) | Merlet, Dasgupta & Mruthyunjaya (see METHODS) |
| Group / tree planning | `PlanningGroup` / `GroupMap` over named drivers | ADR [0002](docs/adr/0002-kinematic-tree-in-motus-net.md) |
| Holonomic SE(2) | Base x/y/yaw appended to sampling (`Joint Table` SE2) | LaValle, *Planning Algorithms* (2006) |
| Legged gait | Duty-cycle gait and SSM gate (`Walk`, `Family=legged`, **radians**) | Lynch & Park, Song & Waldron, McGhee & Frank (see METHODS) |

Stub and NuGet builds often list only **RrtConnect** in Motus RRT Settings. Extra planners need a Motus.NET native full build. Check Plan `Warnings` → `MotusCapabilities.Describe()`.

</details>

## Install from source

For Grasshopper 1, use Rhino 8.19+ on Windows or macOS and the .NET 8 SDK. The RhinoCommon and Grasshopper API floor is `8.19.25132.1001`.

Two build modes exist. **NuGet** (default) restores Motus.NET **2.7.0** packages from nuget.org via [`build/MotusNetPackages.props`](build/MotusNetPackages.props). **UseLocal** references a sibling `../Motus.NET` checkout (tip / CI).

### Build, CI, and Yak release flow

```mermaid
flowchart LR
    Src["Repository Source"]
    Win["Windows CI (net8.0-windows, NuGet 2.7.0 & UseLocal + GH2 tests)"]
    Mac["macOS CI (net8.0, NuGet 2.7.0 & UseLocal)"]
    Checks["Checks (generate-examples.mjs, validate-ghx.mjs, verify-motus-net-pin.mjs)"]
    Pack["Pack Yak (./build.ps1 -Yak or ./scripts/pack-yak.sh)"]
    VerifyYak["verify-yak-packaging.mjs (manifest & identity)"]
    Release["Rhino 8 Package Manager (.yak) / Local Libraries"]

    Src --> Win
    Src --> Mac
    Src --> Checks
    Win --> Pack
    Mac --> Pack
    Checks --> Pack
    Pack --> VerifyYak
    VerifyYak --> Release
```

**Windows**

Build and install with `./build.ps1 -Install` from the repository root, then restart Rhino.

```powershell
./build.ps1                      # Release (NuGet Motus.NET 2.7.0)
./build.ps1 -UseLocal            # sibling Motus.NET project refs (tip / CI)
./build.ps1 -Zip                 # dist/Motus.Grasshopper-Release.zip
./build.ps1 -Yak                 # pack → dist/motus-*-rh8_*-any.yak
./build.ps1 -Install             # %APPDATA%\Grasshopper\Libraries\Motus
```

**macOS**

Build and install with `INSTALL=1 ./build.sh` from the repository root, then restart Rhino.

```bash
./build.sh              # Release → src/Motus.GH/bin/Release/net8.0/
INSTALL=1 ./build.sh
# Dual-TFM + Yak pack (needs both TFMs built; pwsh preferred):
#   pwsh ./build.ps1 -Configuration Release -Yak
#   # or without pwsh after a dual-TFM Release build:
#   ./scripts/pack-yak.sh
node scripts/verify/verify-yak-packaging.mjs   # identity + manifest anatomy (no Rhino)
```

The Libraries folder needs `Motus.GH.gha`, `Motus.*.dll`, and `resources/robots/`. Check the Windows install with `./scripts/verify/verify-install.ps1`.

| Variable | Purpose |
|----------|---------|
| `RhinoCommonPackageVersion` | RhinoCommon/Grasshopper NuGet floor |
| `Rhino8Dir` / `Rhino8App` | Rhino 8 install hints |
| `MotusNetVersion` | Override NuGet pin (default `2.7.0`) |

## Common workflows

**Collision-aware:** ColSphere/Box/Mesh → **ColScene** → Plan `Collision` (right-click Plan → **Show Collision** if hidden). Prefer ColMesh over raw Mesh into Plan. Example: `examples/02_collision_srdf.ghx`.

**Motion programs:** Motus Move (PTP/LIN/CIRC/SET/WAIT) → Motus Program → Preview/Export. `SET`/`WAIT`/tool-state are **export hints**, not hardware IO. Example: `examples/04_motion_program.ghx`.

**Tools / attach / groups:** Wire Motus Tool on Robot, Attach Body and Planning Group on Plan, and SRDF on ColScene. Examples: `03_urdf_tool_frames.ghx`, `02_collision_srdf.ghx`.

**Parallel / walking:** Wire Motus Stewart to Plan TCP planes (`08_stewart_tcp_path.ghx`). Wire Motus Body, Leg, and Mechanism to Walk (`09_walking_hexapod.ghx`, Number Slider `N`) instead of full-mechanism Motus Plan.

## Examples

Definitions live in [`examples/`](examples/README.md). **Never hand-edit generated `.ghx` files.** Edit `scripts/generate-examples.mjs` and regenerate (`10_pick_place.ghx` is hand-authored).

<details>
<summary><strong>Example index</strong> (00–12)</summary>

| File | Demo |
|------|------|
| `00_first_plan.ghx` | Bundled robot → one joint goal → Plan / Preview |
| `01_quick_plan.ghx` | Multi-goal Plan → Preview / Export / Waypoints |
| `02_collision_srdf.ghx` | ColScene + SRDF + Attach + RRT |
| `03_urdf_tool_frames.ghx` | URDF + Tool frames |
| `04_motion_program.ghx` | PTP/LIN/CIRC/SET Program |
| `05_serial_reach.ghx` | Serial Chain + Reach Samples |
| `06_turntable_group.ghx` | UR + turntable: GH fixture → Robot Attach on turntable_link, TCP tracks spoke |
| `07_urdf_gripper_tool.ghx` | Actuated gripper as Tool Description |
| `08_stewart_tcp_path.ghx` | Stewart TCP Plan (meters) |
| `09_walking_hexapod.ghx` | Walk graph + N slider (default 6, range 4–12) |
| `10_pick_place.ghx` | UR10e destack: Collision Boxes + Pick Place → one Program |
| `11_aerial_hover.ghx` | Free-flyer HolonomicSE3 Start → Goal (experimental) |
| `12_bamboo_truss_assembly.ghx` | Warren truss: Assembly Structure / Site → Plan → Preview (experimental), static web viewer `12_bamboo_mobile_robot_viewer.html` |

</details>

```bash
node scripts/generate-examples.mjs
node scripts/verify/validate-ghx.mjs
```

Before Rhino-touching releases, run `./scripts/verify/verify-qa.ps1 -Configuration Release -Install` ([AGENTS.md](AGENTS.md) checklist).

## External plugins and safety

Exports are neutral trajectories. Prefer **Motus Waypoints** `Q` → joint MoveJ for planned paths. Use `P` → MoveL only for Cartesian-intent LIN. Motus does not connect to or command robots.

## Further docs

| Doc | Contents |
|-----|----------|
| [Grasshopper 2 port](docs/gh2-port.md) | Rhino 9 alpha build, install, and migration notes |
| [Motus brand assets](resources/brand/README.md) | Canonical mark and derived icons |
| [docs/regression-matrix.md](docs/regression-matrix.md) | Host-readiness checklist (NuGet + Rhino + experimental) |
| [docs/grasshopper-components.md](docs/grasshopper-components.md) | Every component, pins, planner rules |
| [docs/supported-surface.md](docs/supported-surface.md) | Supported / advanced / experimental / out |
| [docs/motus-net/METHODS.md](docs/motus-net/METHODS.md) | Full methods table (API + units + DOI) |
| [docs/citation-audit.md](docs/citation-audit.md) | Citation coverage audit |
| [examples/README.md](examples/README.md) | Example coverage matrix |
| [AGENTS.md](AGENTS.md) | Maintainer / CI / handoff contracts |
| [docs/adr/](docs/adr/) | URDF-only, tree-in-NET, Stewart, legged |
