# Grasshopper 2 port

**Alpha, batch 4.** The headless examples below describe the earlier build at 7cfa9b1. Recheck migrations in Rhino 9 before distributing a new build.

The two-plugin check (kept in the repository of the second plug-in) ran in Rhino 9.1.26315 on Windows. Plan produced a 33-point route. Enabling validation on the next solve cleared all three export payloads because joint acceleration exceeded its limit. The check also rejected a malformed goal list and blocked an unreviewed Joint State. Saved-definition migration still needs interactive checks.

| Component | GH2 behavior | Migration check |
|---|---|---|
| Joint State | Degrees is an explicit input | Match GH1 units before enabling GH1 Reviewed |
| Plan and Move | Native inputs replace dynamic pins | Inspect all wires and modes before enabling GH1 Reviewed |
| Plan | Invalid or incomplete routes have no handoff | Test a failed middle goal and a settings change during planning |
| Export | A failed validation suppresses payloads | Solve a valid route followed by an invalid one |
| Preview | Native Position slider and generic parameters | GH1 Scrub Slider and typed parameters remain GH1-only |

Use one aerial goal per solve. For a sequence, pass the terminal body pose to the next start. The native slider replaces playback controls.

## Layout

- `src/Motus.GH/` stays the GH1 plug-in. Batch 2 split the GH1-only members of five mixed helpers into `*.Gh1.cs` partial files, batch 3 one more (`TerrainHeightRhino`); no behaviour change (see below).
- `src/Motus.Grasshopper2/` is the GH2 plug-in (`Motus.Grasshopper2.rhp`, namespace `Motus.Gh2`, assembly Guid `516a2778-90f4-450e-bf55-4ee6048ca058`). Output goes to `bin/gh2/<Configuration>/net8.0/`.
- Grasshopper-free helpers (`Rhino/*`, `CollisionMeshBuilder`, `OutdoorTerrainMesh`, `MotusIcon`, and from batch 2 `RobotContext`, `ExperimentalUrdfLoad`, `Loaders/*`, the URDF loaders and the GH-free halves of `UrdfPathResolver` and `RobotViewportPreview`) are compiled into the GH2 plug-in as links, so there is one copy of the logic.
- `tests/Motus.Grasshopper2.Tests/` checks the GH2 rules that compile but fail in Rhino (unique `IoId`, IReader constructor, icon present, migration ids real), that no linked GH1 file uses the GH1 API, and that the GH2 robot carrier has every member of the GH1 one.
- net8.0 only: Motus.NET ships net8.0 packages, and Rhino 9 loads net8.0 plug-ins on Windows and Mac.

Build: `dotnet build src/Motus.Grasshopper2/Motus.Grasshopper2.csproj -c Release`; test: `dotnet test tests/Motus.Grasshopper2.Tests`.
In Rhino 9: drag the `.rhp` in (or `_PlugInManager`), then run `GH2Plugins` to check for invalid types.

## Plug-in icon and component categories

GH2 uses the Motus 05B mark through [`Plugin.Icon`](https://developer.rhino3d.com/api/gh2/type/grasshopper2.framework.plugin/#icon). Motus components set their tab/category name through [`Nomen.Chapter`](https://developer.rhino3d.com/api/gh2/type/grasshopper2.ui.nomen/#chapter); the SDK's [`CompositionChapter`](https://developer.rhino3d.com/api/gh2/type/grasshopper2.ui.tabbedpanel.compositionchapter/) does not expose a tab icon slot. The separate `AddCategoryIcon` registration is specific to GH1. GH2 component pictograms still identify each component's function.


## How GH1 concepts map

| GH1 | GH2 |
|-----|-----|
| `*Goo` wrappers, `Param_Motus*` | Raw Motus.NET objects on generic parameters; no goo, no typed params for now |
| `DrawViewportMeshes` collision preview | A `Mesh` output after the GH1 outputs (GH2 previews outputs) |
| `Params.Input[i].SourceCount` to tell wired from default | Inputs without a default use `Requirement.MayBeMissing`; missing = not wired |
| Component menus, dropdown and button attributes | Boolean or enum inputs (planned) |
| `GH_AsyncComponent` worker + timers | GH2 solves in the background already; use `access.Solution.Token` (planned) |
| `Grasshopper.Instances.ActiveCanvas.Document.FilePath` | `Document.File` (`HasPath`, `Path`) |
| `RobotModelGoo` (a `GH_Goo`) carrying the robot | `Support/RobotModelGoo.cs`: same name, namespace and members, no `GH_Goo` base or `GH_IO`, so the linked loaders compile unchanged |
| Robot white-ghost `DrawViewportMeshes`, collision / TCP menu toggles | Home-pose meshes on a `Mesh` output; the toggles are not ported yet |
| Export URDF Write button | `Write` boolean input (wire a Button); writes on each solve while true |
| `ToolGoo`, `TrajectoryGoo` (+ `AttachPreviewSpan`, `TrajectorySequenceAgent`), `LeggedBodyGoo`, `LeggedMechanismGoo` | `Support/*.cs` copies with the same names and members, no `GH_Goo`; tests check the members match. Leg, Body Pose, Joint State, End-effector State, Motion Segment, Sampling Settings, Collision Object travel as raw Motus.NET values |
| Tool Cap, Tool State Preset face dropdowns | `Cap` / `Preset` text inputs after the GH1 inputs; the GH1 dropdown value is not migrated (defaults None / Open) |
| Joint State `J` parameter Degrees option | `Degrees` input copies GH1 UseDegrees when available. Confirm it before enabling GH1 Reviewed |
| Sampling Settings auto-attached Planner Value List | Text input; the planners in this build are listed in a remark |
| Stewart / Walk coloured `DrawViewportMeshes` | Mesh outputs whose items carry the GH1 colour as `Display.Colour` meta data; Walk leg wires and contact rings are not drawn |
| Waypoints `GH_Structure<GH_Number>` | `Garden.TreeFromTwigs` (one twig per waypoint) |
| `TrajectoryMerge.TryResolve(IGH_DataAccess, …)` | `Support/TrajectoryMerge.Gh2.cs` partial reading a GH2 twig; the merge rules are the linked GH1 code |
| PNG icons tinted by `MotusIcon` | Same PNGs via `AbstractIcon.FromBitmap` (interim; draw `.ghicon` or SVG icons later) |

Migration: `Migration/Gh1Migrations.cs` maps each ported GH1 `ComponentGuid` to its GH2 `IoId` using positional rules for static layouts and named inputs for Plan, Move and Joint State. Components not yet ported open as GH1 interop components.

## Inventory and plan

Batch: 1, 2 and 3 = done (every row with an IoId); 4 = async planning; 5 = Preview/Play/scrub. Joint Table, Joint State, TCP Pose, Sampling Settings, Waypoints and Export moved from batch 2 to batch 3.

| GH1 component | GH1 Guid | GH2 IoId / plan | Batch |
|---|---|---|---|
| Motus Collision Sphere | c1a2b3c4-d5e6-4789-a012-3456789abcde | 94fcf1d7-cf4a-4e02-9fba-a90aa978adbd, + Mesh output | 1 |
| Motus Collision Plane | 7187b866-deb7-47b7-86a7-44b368af21d1 | 91ccb9c9-e22c-49c2-af0d-106e8d755737, + Mesh output | 1 |
| Motus Collision Box | d2b3c4d5-e6f7-4890-b123-456789abcdef | 5878ac7e-ebc4-401c-8b47-7017aff3c9f2, + Mesh output | 1 |
| Motus Collision Mesh | f4d5e6f7-a8b9-4012-d345-6789abcdef01 | ca964fd3-0534-4577-8832-45f1d3ad0604, + Mesh output | 1 |
| Motus Collision Scene | e3c4d5e6-f7a8-4901-c234-56789abcdef0 | 6cb36c64-a3ae-411b-8991-64b674d24409, + Mesh output | 1 |
| Motus Planning Group | 91e2a9db-cfb4-4a6c-99a3-305ba27fdf1e | c64f4bd4-0f30-4123-8349-00e72f90244c | 1 |
| Motus Attach Body | 0c464ac8-0e1d-4c7a-9c8c-0a21f1046314 | c2f1cbcc-01dd-4ad7-a861-b2cbca22a491 | 1 |
| Motus Terrain Patch | 86e87c03-366b-4de3-9448-3b154cd28f24 | 8ce8d29e-1221-4ab2-bbea-0251c97c95e9 | 1 |
| Motus Robot | aa3e8488-943e-426f-b205-e8db5f684998 | 35cb849a-2fa8-4cb9-beea-320853ed6f03, + Mesh output; Tool takes a ToolDefinition (no mechanism graft until Motus Tool is ported); preview menus not ported | 2 |
| Motus UR10e Robotiq | 84b06a7d-8a3d-46ec-968f-25e74c249ad1 | dcca1008-7f08-47ad-904e-2ffbc87a87c6, + Mesh output | 2 |
| Motus Robot From Description | 5ecb9136-f695-46d7-9d36-5ee05628761e | 82a8a593-5a6c-4c5a-ad8d-52434162ae21, + Mesh output | 2 |
| Motus Robot Info | 99b5f4ba-b62b-40d4-9ff2-89398b728af8 | 0d2d8931-20ff-4e5b-8a90-74438381b0eb | 2 |
| Motus Joint Table | d9e3b2c1-5f4a-4b8d-9e2f-3c7a1d0b6f82 | 8e7fece4-05b3-4dd4-a322-a1bcfc336303, + Mesh output | 3 |
| Motus Joint State | 380f17c2-5d5f-4f77-a251-8309f25ef61e | 1ece996d-1e22-4c1b-953d-5d6b44283a2b, + Degrees input | 3 |
| Motus TCP Pose | f1a2b3c4-d5e6-4789-a123-4567890abcde | 2f275784-5a6c-4aac-a641-96d9a9a9d058 | 3 |
| Motus Sampling Settings | 11d59b15-ffe2-488e-83b8-52eddf772025 | 802e16ef-0779-4884-bb1a-9ffe8c960699; Planner text input, no Value List | 3 |
| Motus Waypoints | 133ba1e0-5b0e-46f7-92e8-31aaa7e60a55 | bf9bf13d-030e-474b-b14d-5a26977ccc17; Planes preview not hidden | 3 |
| Motus Export | 0a443b6f-605b-48e3-843c-cd0a709f8379 | 6d125dd0-7861-49b8-b46e-fc05709dd2d3 | 3 |
| Motus Urdf Link / Joint / Assemble / Explode / Attach | 2b3c4d5e-6f7a-4b2c-9d3e-4f5a6b7c8d92 / 3c4d5e6f-7a8b-4c3d-ae4f-5a6b7c8d9ea3 / 4d5e6f7a-8b9c-4d4e-bf5a-6b7c8d9eafb4 / 5e6f7a8b-9c0d-4e5f-ca6b-7c8d9eafb0c5 / 6f7a8b9c-0d1e-4f60-db7c-8d9eafb0c1d6 | 227ce326-8f93-4c57-a5db-04482cc6ce10 / d06a9259-1e0c-4934-9566-bfe67ad77757 / 0b464dbb-ccd6-4eb3-9a18-077c93af7ea7 (no 120 ms debounce) / 2fefb2ed-f7c3-4ca8-bfcc-d23068bae3ec / bbb954eb-da9a-4bd6-ae84-8fcea0058f0f | 2 |
| Motus Export URDF | 2f6c1d3a-9b7e-4c5a-8e2d-6a1f4b3c7d90 | 646c6e06-409f-45ab-ad02-bcd5d69cdb36; button to `Write` input | 2 |
| Motus Serial Chain | c8f2a1d0-4e3b-4a7c-9d1e-2b6f8a0c5e71 | bfea1972-10dc-482e-88db-24aef81572df, + Mesh output | 3 |
| Motus Stewart | a9e1c3f0-7b2d-4e8a-9c1f-6d4b2a0e8f73 | 21881f3d-019e-4e5e-a0d1-446fab9440b3, + coloured Mesh output | 3 |
| Motus Tool | b7c4e2a1-9f3d-4b6e-8c1d-2a5f9e0b3d71 | 599e5d04-1562-439a-a2be-88152ad7cbfb, + Cap input, + Mesh output; Motus Robot now grafts its Description mechanism | 3 |
| Motus Load Mesh | c3d4e5f6-a7b8-4901-c234-56789abcdef2 | acb8ccfa-6484-4626-83bc-9a5646eb985b | 3 |
| Motus Tool State | a1b2c3d4-e5f6-7890-abcd-ef1234567890 | cd0c7c9c-01ea-4abb-b88e-62e6d8fc3293, + Preset input | 3 |
| Motus Leg / Body / Mechanism / Body Pose | 9a49a661-ff4c-4b96-bb57-c977ee6f9da2 / 92f0d969-c8ef-47c5-9ec7-514bebbd8441 / aa18b783-9a1c-44f8-bd2b-e508c3d372ac / 76051f49-2641-4530-8b79-c5635a8e6eaf | 965bf3d3-d748-443a-8bb4-4c384c4860a9 / 2bd85ec0-cc7e-4538-a2ce-569f02297d59 / ec100425-bdb9-414b-ba30-5d1f9190b9dd / 675429a7-8e4e-40a1-bd93-628dac8aa1f9 | 3 |
| Motus Walk | 236f9a53-c07b-4663-bf27-950e20fb59ab | 4acec085-067f-445a-8963-143ea2b09d47; Meshes output carries colours; leg wires and contact rings not drawn | 3 |
| Motus Reach Samples | a1b2c3d4-5e6f-7081-92a3-b4c5d6e7f809 | bbd18bcd-84dc-4aba-a51e-d6cf59f30c69 | 3 |
| Motus Collision Boxes | a4b5c6d7-e8f9-4012-b345-6789abcdef01 | e2a73cd8-f130-4915-ba31-b4028877cb1e, + Mesh output | 3 |
| Motus Pick Place | b5c6d7e8-f9a0-4123-c456-789abcdef012 | 9a519660-abcc-46ec-9ce0-dc45e8a8819b | 3 |
| Motus Plan | 8bb0bae3-527f-4e80-a8a4-c8a88b7276de | Rewrite on GH2 background solving + `Solution.Token`; Plan button and Auto Plan to inputs | 4 |
| Motus Move | 7c4e9a2f-1b3d-4e8a-9f6c-2d8b5a7e9c31 | Port | 4 |
| Motus Program | 8d5f0b3e-2c4e-4f9b-0a7d-3e9c6b8f0d42 | Rewrite like Plan (threads, menus, attributes) | 4 |
| Motus Assembly Structure / Site / Plan / Preview | 8585f8a2-f9c2-46a2-8216-959233e54b3d / d627c341-a801-4299-9c9e-dfe45d11a642 / dacb82c2-aaaa-4703-a074-ce482518c24f / edc2b97a-2acb-461b-95af-0530cd3c983d | Port; Plan uses `Task.Run` + `ExpireSolution` today | 4 |
| Motus Preview | d4a8f1c2-3e5b-4a7d-9c1e-8f2b6d4e0a91 | Rewrite: `PopulateDisplay`/`DisplayBag` for robot meshes; Play via `DelayedExpire`; no `RhinoDoc` redraw from solve | 5 |
| Motus Scrub Slider (param) | e1f2a3b4-c5d6-4789-a012-3456789abc01 | Drop; migrate to a standard GH2 number slider wired to Preview `t` | 5 |
| 14 `Param_Motus*` (hidden) | Robot a11e8488-943e-426f-b205-e8db5f684901, Trajectory b22e8488-943e-426f-b205-e8db5f684902, State c33e8488-943e-426f-b205-e8db5f684903, Scene d44e8488-943e-426f-b205-e8db5f684904, Segment e55e8488-943e-426f-b205-e8db5f684905, Tool f66e8488-943e-426f-b205-e8db5f684906, ToolState a77e8488-943e-426f-b205-e8db5f684907, Leg b7a9381b-cbce-4df0-8e74-46d7ca62cea1, Body accf652b-0591-4d03-84ac-811a510cb2ef, Mechanism 4a2b9635-a730-4ee5-9272-266d1ce9bef4, BodyPose 03e55c53-15d4-4b46-9927-33803788db85, Urdf Link 011bd2b8-344d-40d9-ab9a-18c7ac7aece9, Urdf Joint 04f9c4ba-dda4-4484-8f67-ad1df5bee83a, Robot Description 852f43a0-23c2-4993-b26e-70b8ba67a1a7 | Not ported: GH2 carries raw objects. Add `IMigrateParameter` rules to generic params only if users placed them floating | 5 |

## What breaks on GH2 (and the fix)

- **Goo wrappers and casts** (`GhExtract`, 20 `*Goo` types, `CastFrom`): GH2 stores raw values; components read `object` and pattern-match Motus types.
- **Viewport overrides** (`DrawViewportMeshes/Wires`, `ClippingBox`) in Collision, Tool, Stewart, Walk, Preview: outputs or `PopulateDisplay`.
- **Custom attributes** (`ButtonAttributes`, `DropDownAttributes`, `MotusScrubSliderAttributes`, a `GH_NumberSlider` subclass): no GH2 equivalent; inputs instead (or a GH2 `ComponentAttributes` subclass in Eto).
- **Async and timers** (`GH_AsyncComponent`, `WorkerInstance`, `PlanWorker`, Preview timers, `ExpireSolution`/`ScheduleSolution`): GH2 already solves off the UI thread with a cancellation token.
- **Document and canvas access** (`GhValueList.AttachDropdown` adds a Value List to the canvas from `AddedToDocument`; `RhinoDoc.ActiveDoc` redraws in Preview; `ActiveCanvas.Document.FilePath`): no document writes from `Process`; use `Document.File` for paths.
- **Persistence** (`Write`/`Read` overrides for menu state in 8 components): GH2 `Store`/IReader, or inputs that persist by themselves.
- **Mixed helpers**: `RrtPlanSettings`, `UrdfPathResolver`, `PlanInputSnapshot`, `TrajectoryMerge`, `RobotViewportPreview` mixed GH1 types into otherwise GH-free code. Batch 2 made them `partial` and moved the GH1-only members verbatim to `*.Gh1.cs` (`UrdfPathResolver` keeps a partial method that GH2 implements with the GH2 editor document). `BundledToolLoader` only names a GH1 type in a comment and needed no split. Proof: the diff is move-only, and `Motus.GH.gha` types, members, signatures and IL sizes match the build before (closure numbering aside).
- Batch 3 split `TerrainHeightRhino` the same way: `CollectFromGoos` moved to `TerrainHeightRhino.Gh1.cs`; GH2 adds `CollectFromObjects` in `Support/TerrainHeightRhino.Gh2.cs`. `Motus.GH.gha` again matches the build before (3901 entries, both TFMs).
- **Still mixed**: `RobotModelGoo` (splitting it is not approved), the goo types in `Data/MotusGoo.cs`, `UrdfGeometryFromGoo`, `GhExtract`, `CollisionViewportPreview`. GH2 has its own copies for now: robot, tool, trajectory and legged carriers, geometry-to-URDF, `RrtPlanSettings.TryRead` (GH2 overload), and the private helpers of the ported components (Serial Chain capsules, Stewart anchors, Tool bindings, Joint Table limits, Walk terrain probe, Waypoints decimation, Export retimer parse).

## UI decisions

Lassie set these rules on 4 Dec 2026. They apply to every GH2 component.

- Use the native GH2 widgets, settings, menus and icons. Do not build custom UI.
- Plan, Program and Assembly Plan have no custom Plan or Cancel button. GH2 solves in the background and has its own cancel. Body Path and Run are plain inputs.
- Move has no face dropdown. Type and Tool Mode are text inputs. Check `AddEnum` for a native enum input later.
- Preview has no Play or Stop button, no HUD and no colour menus. A native GH2 number slider (0 to 1) drives the Position input.
- Do not port the Scrub Slider subclass. The keyframe ticks and the snap are lost. This is only cosmetic. Say so in the component help.
- Typed parameters stay raw values on generic parameters. Add a custom `Parameter<T>` only if you must.
- Group a component by its GH1 exposure slot. GH1 secondary maps to GH2 slot 1, not to `Rank.Obscure`.
- Do not dispose the stream of an icon PNG. Eto can read the stream later.

## Next step that needs a decision

The GH2 robot carrier is a copy of the GH-free part of GH1 `RobotModelGoo` (a test checks the members match). Splitting `RobotModelGoo` the same way (GH-free partial + `*.Gh1.cs` with the `GH_Goo` base and `GH_IO`) would remove the copy; it is outside the files approved for batch 2.

## Batch 4 (15 Dec 2026)

Batch 4 is done for Plan, Move, Program, Preview and the four Assembly components. The `gh2` branch was merged into `master` (5e70fd7, merged in 2c2941f).

| GH1 component | GH1 Guid | GH2 IoId | Inputs/outputs mapped | Notes |
|---|---|---|---|---|
| Motus Plan | 8bb0bae3-527f-4e80-a8a4-c8a88b7276de | 6b7d3064-30c2-4897-b67c-e7da34860249 | up to 8/4 | Plans inside `Process` and uses GH2 background solving; cancel with `access.Solution.Token`. No Plan button or Auto Plan. `Body Path` is a boolean input that replaces the GH1 menu item. Adds nothing else: outputs Trajectory (twig), Status, Warnings, Duration |
| Motus Move | 7c4e9a2f-1b3d-4e8a-9f6c-2d8b5a7e9c31 | 9cbc41cd-3903-46a5-9ee1-5b65a0b171d5 | variable/1 | Fixed pins: Type, Goal, Blend, ToolState, Step, Via, Samples, Duration, Tool Mode. `Tool Mode` is a native GH2 enum input. `Type` stays text so GH1 text wires migrate |
| Motus Program | 8d5f0b3e-2c4e-4f9b-0a7d-3e9c6b8f0d42 | beccd265-9efa-4d25-8fe3-413dfd7f5126 | 8/3 | Synchronous IndustrialMotionPlanner; the token is checked between steps |
| Motus Assembly Structure | 8585f8a2-f9c2-46a2-8216-959233e54b3d | a53efc99-ffe9-40f8-86fb-cac5ae68aab6 | 4/2 | Needs `MOTUS_CONSTRUCTION`, now defined for the GH2 project |
| Motus Assembly Site | d627c341-a801-4299-9c9e-dfe45d11a642 | 0456d50b-0d5e-46bb-b202-6d15c478afc7 | 6/1 | |
| Motus Assembly Plan | dacb82c2-aaaa-4703-a074-ce482518c24f | a1320c12-ed63-4f55-a51a-b553a5e567a4 | 11/4 | `Run` input replaces the GH1 button. The planner cannot be cancelled mid-run |
| Motus Assembly Preview | edc2b97a-2acb-461b-95af-0530cd3c983d | 60f83ab2-b4b7-4952-b4cb-3d6fba0506db | 2/5 | Meshes on outputs |
| Motus Preview | d4a8f1c2-3e5b-4a7d-9c1e-8f2b6d4e0a91 | 0c46e70b-2c4a-4a08-af64-82be7c9cd26a | 4/6 | Robot at a 0-1 `Position` driven by a native GH2 slider. No Play/Stop, HUD or colour menus. Adds `Start Meshes` and `Obstacles`. Multi-agent sequences preview the last agent only |

Headless check (RhinoCore without a window, GH2 document solved in-process), on the master build 7cfa9b1:
- Example 12 Warren truss: Structure, Site, Assembly Plan and Assembly Preview all completed. Verdict `7/7 built, collision-free`, 21 tasks, Preview at t=1 gave 19 robot meshes and 7 placed meshes.
- Example 01: Plan with a joint goal gave 33 points, `Success 1/1 (auto).`; with a plane goal it gave 151 points. Preview, Waypoints (33 and 151 planes) and Export (JSON, CSV) accepted the Plan trajectory.
- Example 04: Move PTP, LIN and SET into Program gave 183 points, `Success.`; Preview, Waypoints and Export accepted it.

**Intentionally GH1-only (Lassie, 15 Dec 2026):** Motus Scrub Slider (e1f2a3b4-c5d6-4789-a012-3456789abc01) and the 14 Motus typed params (`Param_Motus*`). GH2's native number slider (wired to Preview `Position`) and generic params replace them, so they get no GH2 port and no migration rule. The same note is next to the migration table in `Migration/Gh1Migrations.cs`.

**Custom UI kept in batch 4:** none. Icons reuse the existing Motus PNG names (flow-arrow, line-segments, circles-three-plus, eye, bounding-box).

**Migration checks.** Plan and Move map by GH1 input name. Unknown or repeated names stop migration. Joint State, Plan and Move start with GH1 Reviewed disabled. Verify joint units, Body Path, move type and Tool Mode before enabling that input. Confirm that advanced Plan wires still connect to Group, Attach and RRT Settings, circular moves use Via and Samples, and SET uses ToolState and Duration.

Run `dotnet test tests/Motus.Grasshopper2.Tests -c Release` to check the mapping against saved GHX inputs, including `02_collision_srdf.ghx` and `04_motion_program.ghx`. Test opening those documents separately inside Rhino 9. The headless smoke test loads both GH2 plugins but cannot verify the GH1 import bridge or compare live wires.

**GH1 split:** batch 4 moved the GH1-only members of `GhExtract` to `GhExtract.Gh1.cs` (58e20e0). Against the c94645a build, `Motus.GH.gha` matches for both TFMs once lambda ordinals are normalised (22 entries renumbered). Master later changed GH1 `GhExtract.cs` status text (Plan completeness), so master no longer matches c94645a.
