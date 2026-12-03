# Grasshopper 2 port (branch `gh2`)

Status: **alpha, batch 2 of 5.** Compiles against `Grasshopper2` 9.0.26300.9401; not yet loaded in Rhino 9.

## Layout

- `src/Motus.GH/` stays the GH1 plug-in. Batch 2 split the GH1-only members of five mixed helpers into `*.Gh1.cs` partial files (no behaviour change; see below).
- `src/Motus.Grasshopper2/` is the GH2 plug-in (`Motus.Grasshopper2.rhp`, namespace `Motus.Gh2`, assembly Guid `516a2778-90f4-450e-bf55-4ee6048ca058`). Output goes to `bin/gh2/<Configuration>/net8.0/`.
- Grasshopper-free helpers (`Rhino/*`, `CollisionMeshBuilder`, `OutdoorTerrainMesh`, `MotusIcon`, and from batch 2 `RobotContext`, `ExperimentalUrdfLoad`, `Loaders/*`, the URDF loaders and the GH-free halves of `UrdfPathResolver` and `RobotViewportPreview`) are compiled into the GH2 plug-in as links, so there is one copy of the logic.
- `tests/Motus.Grasshopper2.Tests/` checks the GH2 rules that compile but fail in Rhino (unique `IoId`, IReader constructor, icon present, migration ids real), that no linked GH1 file uses the GH1 API, and that the GH2 robot carrier has every member of the GH1 one.
- net8.0 only: Motus.NET ships net8.0 packages, and Rhino 9 loads net8.0 plug-ins on Windows and Mac.

Build: `dotnet build src/Motus.Grasshopper2/Motus.Grasshopper2.csproj -c Release`; test: `dotnet test tests/Motus.Grasshopper2.Tests`.
In Rhino 9: drag the `.rhp` in (or `_PlugInManager`), then run `GH2Plugins` to check for invalid types.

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
| PNG icons tinted by `MotusIcon` | Same PNGs via `AbstractIcon.FromBitmap` (interim; draw `.ghicon` or SVG icons later) |

Migration: `Migration/Gh1Migrations.cs` maps each ported GH1 `ComponentGuid` to its GH2 `IoId` with `Gh1MigrationRule.Identity`. Components not yet ported open as GH1 interop components.

## Inventory and plan

Batch: 1 = done; 2 = done for the rows that list an IoId, the rest of batch 2 is next; 3 = more inputs/preview work; 4 = async planning; 5 = Preview/Play/scrub.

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
| Motus Joint Table | d9e3b2c1-5f4a-4b8d-9e2f-3c7a1d0b6f82 | Port | 2 |
| Motus Joint State | 380f17c2-5d5f-4f77-a251-8309f25ef61e | Port | 2 |
| Motus TCP Pose | f1a2b3c4-d5e6-4789-a123-4567890abcde | Port | 2 |
| Motus Sampling Settings | 11d59b15-ffe2-488e-83b8-52eddf772025 | Port; planner as enum/text input (GH1 auto-attached a Value List) | 2 |
| Motus Waypoints | 133ba1e0-5b0e-46f7-92e8-31aaa7e60a55 | Port; `DataTree` to `Garden.TreeFromTwigs` | 2 |
| Motus Export | 0a443b6f-605b-48e3-843c-cd0a709f8379 | Port; menu to inputs | 2 |
| Motus Urdf Link / Joint / Assemble / Explode / Attach | 2b3c4d5e-6f7a-4b2c-9d3e-4f5a6b7c8d92 / 3c4d5e6f-7a8b-4c3d-ae4f-5a6b7c8d9ea3 / 4d5e6f7a-8b9c-4d4e-bf5a-6b7c8d9eafb4 / 5e6f7a8b-9c0d-4e5f-ca6b-7c8d9eafb0c5 / 6f7a8b9c-0d1e-4f60-db7c-8d9eafb0c1d6 | 227ce326-8f93-4c57-a5db-04482cc6ce10 / d06a9259-1e0c-4934-9566-bfe67ad77757 / 0b464dbb-ccd6-4eb3-9a18-077c93af7ea7 (no 120 ms debounce) / 2fefb2ed-f7c3-4ca8-bfcc-d23068bae3ec / bbb954eb-da9a-4bd6-ae84-8fcea0058f0f | 2 |
| Motus Export URDF | 2f6c1d3a-9b7e-4c5a-8e2d-6a1f4b3c7d90 | 646c6e06-409f-45ab-ad02-bcd5d69cdb36; button to `Write` input | 2 |
| Motus Serial Chain | c8f2a1d0-4e3b-4a7c-9d1e-2b6f8a0c5e71 | Port | 3 |
| Motus Stewart | a9e1c3f0-7b2d-4e8a-9c1f-6d4b2a0e8f73 | Port; DrawViewport to outputs / `PopulateDisplay` | 3 |
| Motus Tool | b7c4e2a1-9f3d-4b6e-8c1d-2a5f9e0b3d71 | Port; dropdown attributes to enum input | 3 |
| Motus Load Mesh | c3d4e5f6-a7b8-4901-c234-56789abcdef2 | Port | 3 |
| Motus Tool State | a1b2c3d4-e5f6-7890-abcd-ef1234567890 | Port; dropdown to enum input | 3 |
| Motus Leg / Body / Mechanism / Body Pose | 9a49a661-ff4c-4b96-bb57-c977ee6f9da2 / 92f0d969-c8ef-47c5-9ec7-514bebbd8441 / aa18b783-9a1c-44f8-bd2b-e508c3d372ac / 76051f49-2641-4530-8b79-c5635a8e6eaf | Port | 3 |
| Motus Walk | 236f9a53-c07b-4663-bf27-950e20fb59ab | Port; DrawViewport to outputs | 3 |
| Motus Reach Samples | a1b2c3d4-5e6f-7081-92a3-b4c5d6e7f809 | Port | 3 |
| Motus Collision Boxes | a4b5c6d7-e8f9-4012-b345-6789abcdef01 | Port, + Mesh output | 3 |
| Motus Pick Place | b5c6d7e8-f9a0-4123-c456-789abcdef012 | Port | 3 |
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
- **Still mixed**: `RobotModelGoo` and `TrajectoryGoo.ApplyTool`, `UrdfGeometryFromGoo`, `GhExtract`. GH2 has its own small copies for now (robot carrier, geometry-to-URDF).

## Next step that needs a decision

The GH2 robot carrier is a copy of the GH-free part of GH1 `RobotModelGoo` (a test checks the members match). Splitting `RobotModelGoo` the same way (GH-free partial + `*.Gh1.cs` with the `GH_Goo` base and `GH_IO`) would remove the copy; it is outside the files approved for batch 2.
