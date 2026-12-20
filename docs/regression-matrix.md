# P8 / Milestone 1.9 Regression Matrix

Host-readiness checklist for Motus.Grasshopper against Motus.NET **2.5.0** (nuget.org live).

**Default path:** NuGet pin (`build/MotusNetPackages.props`). **CI tip path:** `-UseLocal` sibling Motus.NET (Prefer UseLocal jobs; NuGet CI jobs use props **2.5.0**). **Yak:** `motus` **2.4.0** live on Rhino Package Manager (first public 2.0.0).

## Non-Rhino (automatable)

CI smoke already covers GHX regenerate/validate, planner-only fence, `verify-motus-net-pin.mjs`, and QaSmoke **compile**. Also run:

- [ ] `node scripts/verify/verify-motus-net-pin.mjs` — props pin = **2.5.0**; Motus.Core **2.5.0** on nuget.org; docs must not claim UseLocal-only / publish-pending.
- [ ] `node scripts/verify/verify-yak-packaging.mjs` — csproj / `MotusGhPlugin` / manifest agree, Motus.NET pin matches the plugin; icon + dual-TFM pack path present; docs state Yak live on Package Manager (first public **2.0.0**, current **2.4.0**).
- [ ] Default NuGet restore/build (no UseLocal): `dotnet build src/Motus.GH/Motus.GH.csproj -c Release` (local / release gate; CI `build-*-nuget` jobs).
- [ ] UseLocal still builds: `dotnet build src/Motus.GH/Motus.GH.csproj -c Release -p:UseMotusNetProjectReference=true` (CI does this).
- [ ] Motus.NET tip: `RegressionMatrixLogicTests` (serial / Stewart / SE2 / PlanBodyPath / Example 10 / export TotgLite) + Cap `ToolCapContract.TryValidateBinding` + Pick Place `PickPlaceTouchContract.TryRequireTouch` + `FamilyHandoffWarnings` / `ExperimentalUrdfLoad` via qa-smoke.
## Rhino (manual — required before Rhino-touching release)

- [ ] GH1 branding: load the current build, enable **Show tab icons** under **Interface → Ribbon**, and confirm the cobalt 05B mark on the Motus category in the active theme. The text-tab mode should still show **Motus**. Confirm that the component pictograms remain distinct.
- [ ] GH2 branding: on a compatible Rhino 9 build, load the alpha RHP and check the plug-in icon separately from the chapter name. Check the Rhino Plug-in Manager icon as well.

- [ ] Serial UR10e quick plan: plane LIN, joint-linear, and joint goal + collision RRT still succeed.
- [ ] Stewart: TCP plane LIN passes collision options; collided LIN reports collision or falls back to leg-length RRT; Waypoints/Export warn that `Q` is meters, not MoveJ radians.
- [ ] RRT Settings: `Step` tooltip/docs state radians for serial/legged and meters for `Family=stewart`; invalid step error is not radians-only.
- [ ] Joint Table: `BaseSE2` still previews as base override; AllDrivers promotes tip+side Plan DOF; joint goals with SE2 route through `PlanningOptions.Mobility=HolonomicSE2`.
- [ ] Motus Tool: Cap=`Custom` + Rd + Bd; Internalise Tool keeps Mechanism; Cap=`None` rejects Bd.
- [ ] Custom serial / Joint Table far plane Status names `IK NoConvergence` (or Singular/InvalidInput).
- [ ] Motus Walk: Path/Planes gait emits `Tr` for Preview/Export/Waypoints; `LeggedGait.ValidateForPlan` hard failures surface as errors and soft provenance/SSM messages remain remarks.
- [ ] Motus Plan legged: Walk `Rb` (Mechanism) + ≥2 planes → full-driver gait `Tr` (`PlanBodyPath`, hard SSM, not TCP LIN); tip joint / 1-plane LIN unchanged; mixed plane+joint fails named.
- [ ] Export: family warnings mirror Waypoints; `Retime` remains bool and optional `Retimer` defaults to `TotgLite`.
- [ ] Export: with `Validate` on, replace a valid input with a trajectory that fails joint-limit or timing validation. Confirm JSON, CSV and Prepared Trajectory clear and the Validation output names the failure. A passing input restores all outputs. With validation off, status reads Not checked.
- [ ] Preview/Scrub: two loaded robot instances (including the same model at different bases) can share playback. The same combined input to Waypoints or Export is rejected with no trajectory outputs. Separate robot inputs and a same-robot sequence still resolve.
- [ ] Waypoints/Export: for the same robot, reject two routes whose adjoining joint or base poses differ, before retiming, even with validation off. A continuous sequence still resolves. At a matching join, preserve tool and attachment events. Check valid → disconnected → valid clears and restores outputs without changing Preview/Scrub.
- [ ] Example 10: Pick Place → one Program Auto Plan; SET 0.085/0.04; Preview holds Detach poses between cycles; plan ColScene = table only.
- [ ] Docs/examples: component reference, README, AGENTS, and generated `.ghx` metadata reflect Motus.NET pin **2.5.0** (plugin **2.5.0**); Package Manager install documents `motus` **2.4.0** live.

## Experimental mobility (Motus.NET tip — not GA)

Experimental mobility (`HolonomicSE3`, Unitree H2/Go2 fixtures, catalog fixtures) ships in Motus.NET **2.0.0** package identity but remains **not** Motus.Grasshopper GA — do not market as Package Manager / 2.0 features.

- [ ] Motus.NET tests green on tip: catalog robot smoke, `UnitreeH2FixtureTests`, HolonomicSE3 / aerial fixture (sibling UseLocal).
- [ ] Optional Motus Robot load of meshless H2 / free-flyer URDF from Motus.NET fixtures via UseLocal — Status / remarks must say **experimental** (LoadTree + FK scrub only; no Walk, no biped, no flight controller).
- [ ] Waypoints + Export: `Family=aerial` runtime warning — body SE(3) / bodyPose, not UR MoveJ (string Family gate; works on NuGet 0.17.0 and UseLocal tip).
- [ ] **Motus 2.1 aerial hover:** Motus.NET HolonomicSE3 / `AerialExportTests`; GH `11_aerial_hover.ghx` (generate `--only=11`) — Start→Goal WorldXY body planes; ADR 0006. Still experimental (not Yak GA). Rhino: Auto Plan Status OK; Preview scrub moves hull; Waypoints/Export warn bodyPose ≠ MoveJ. (Arm pass-off deferred.)
- [ ] **No** Motus GH “Aerial” / “H2” / SE3 mobility components claiming GA until a Motus.NET pin ships those types and a later milestone wires honest experimental Status.

See Motus.NET [`docs/aerial.md`](https://github.com/lasaths/Motus.NET/blob/master/docs/aerial.md), ADR holonomic-se3-aerial, and H2 fixture README.
