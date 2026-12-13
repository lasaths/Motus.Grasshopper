using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Motus.Core;
using Motus.Geometry;
using Motus.GH.Data;
using Motus.GH.Planning;
using Motus.GH.Rhino;
using Motus.GH.Urdf;
using Motus.OMPL.NET;
using Rhino.Geometry;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;

namespace Motus.GH;

internal static class GhExtract
{
    public static bool TryRobotGoo(IGH_DataAccess da, int index, out RobotModelGoo goo)
    {
        goo = null!;
        RobotModelGoo? g = null;
        if (!da.GetData(index, ref g) || g?.Value is null) return false;
        g.EnsureChainFromPath();
        goo = g;
        return true;
    }

    public static bool TryRobot(IGH_DataAccess da, int index, out RobotModel robot)
    {
        robot = null!;
        if (!TryRobotGoo(da, index, out var goo)) return false;
        robot = goo.Value!;
        return true;
    }

    public static bool TryRobotContext(IGH_DataAccess da, int index, out RobotContext ctx)
    {
        ctx = default;
        if (!TryRobotGoo(da, index, out var goo)) return false;
        ctx = RobotContext.FromGoo(goo);
        return true;
    }

    public static bool TryGoal(IGH_DataAccess da, int index, out JointState? joints, out Plane? plane)
    {
        joints = null;
        plane = null;
        if (index < 0) return false;
        IGH_Goo? goo = null;
        if (!da.GetData(index, ref goo) || goo is null) return false;
        if (goo is JointStateGoo js && js.Value is not null) { joints = js.Value; return true; }
        if (goo.CastTo<Plane>(out var pl)) { plane = pl; return true; }
        return false;
    }

    /// <summary>Reject dof mismatch and non-finite joint values before planners run.</summary>
    public static bool ValidateJointStateForPlan(
        JointState js,
        RobotModel robot,
        string label,
        out string? error)
    {
        error = null;
        var expected = robot.Preset.AxisCount;
        if (js.AxisCount != expected)
        {
            error = $"{label}: joint count {js.AxisCount} != robot AxisCount {expected}.";
            return false;
        }

        for (var i = 0; i < js.AxisCount; i++)
        {
            if (!double.IsFinite(js.Positions[i]))
            {
                error = $"{label}: non-finite joint value at index {i} (NaN/Inf).";
                return false;
            }
        }

        return true;
    }

    public static bool TryGoals(
        IGH_DataAccess da,
        int index,
        out List<(JointState? joints, Plane? plane)> goals,
        out List<string> errors)
    {
        goals = new List<(JointState? joints, Plane? plane)>();
        errors = new List<string>();
        var rawGoals = new List<IGH_Goo>();
        if (!da.GetDataList(index, rawGoals) || rawGoals.Count == 0)
        {
            errors.Add("Goal list is empty.");
            return false;
        }

        for (var i = 0; i < rawGoals.Count; i++)
        {
            var goo = rawGoals[i];
            if (goo is null)
            {
                errors.Add($"Goal[{i}] is null. Provide a Plane or a Joint State.");
                continue;
            }

            if (goo is JointStateGoo js && js.Value is not null)
            {
                goals.Add((js.Value, null));
                continue;
            }

            if (goo.CastTo<Plane>(out var plane))
            {
                goals.Add((null, plane));
                continue;
            }

            errors.Add($"Goal[{i}] is not supported. Provide a Plane or a Joint State.");
        }

        return goals.Count > 0;
    }

    public static JointState StartOrHome(IGH_DataAccess da, int index, RobotModel robot) =>
        StartOrHome(da, index, robot, out _);

    public static JointState StartOrHome(
        IGH_DataAccess da,
        int index,
        RobotModel robot,
        out bool usedDefaultHome)
    {
        usedDefaultHome = true;
        if (index < 0)
            return HomePoseLookup.HomeOrZeros(robot);

        JointStateGoo? goo = null;
        if (da.GetData(index, ref goo) && goo?.Value is not null)
        {
            usedDefaultHome = false;
            return goo.Value;
        }

        return HomePoseLookup.HomeOrZeros(robot);
    }

    /// <summary>
    /// Start as Joint State, Plane (IK → joints), or unwired home/zeros.
    /// Plane IK seeds from home — same multi-seed path as plane goals.
    /// </summary>
    public static bool TryStartOrHome(
        IGH_DataAccess da,
        int index,
        RobotContext ctx,
        out JointState start,
        out bool usedDefaultHome,
        out string? error)
    {
        var session = ctx.EffectiveModel;
        start = ctx.Stewart is not null
            ? ctx.Stewart.HomeLengths()
            : HomePoseLookup.HomeOrZeros(session);
        usedDefaultHome = true;
        error = null;
        if (index < 0)
            return true;

        IGH_Goo? goo = null;
        if (!da.GetData(index, ref goo) || goo is null)
            return true;

        usedDefaultHome = false;

        if (goo is JointStateGoo js && js.Value is not null)
        {
            if (!ValidateJointStateForPlan(js.Value, session, "Start", out error))
                return false;
            start = js.Value;
            return true;
        }

        if (goo.CastTo<Plane>(out var plane))
        {
            // HolonomicSE3 free-flyer: Start plane = body pose (not serial TCP IK).
            if (Units.IsAerial(session.Preset) || Units.IsAerial(ctx.Model.Preset) || session.Preset.AxisCount == 0)
            {
                if (!MobilityModel.HolonomicSE3.TryFromFrame(
                        FrameConversion.FromPlanePlate(plane), out _, out var se3Status))
                {
                    error = $"Start: {se3Status ?? "HolonomicSE3 invalid (RPY singularity or non-finite)."}";
                    return false;
                }
                start = new JointState(Array.Empty<double>());
                return true;
            }

            if (ctx.IsStewart || Units.IsStewart(session.Preset))
            {
                if (ctx.Stewart is null)
                {
                    error = "Stewart robot missing StewartPlatform handle. Use Motus Stewart.";
                    return false;
                }
                var stewartPose = new CartesianPose(FrameConversion.FromPlanePlate(plane));
                var stewartIk = new StewartInverseKinematics(ctx.Stewart).TrySolveDetailed(stewartPose);
                if (!stewartIk.Success || stewartIk.JointState is null)
                {
                    error = $"Start: {stewartIk}";
                    return false;
                }
                start = stewartIk.JointState;
                return true;
            }

            if (!KinematicsResolver.SupportsModel(session.Preset, ctx.Chain))
            {
                error = $"No kinematics profile for '{session.Preset.ModelName}'.";
                return false;
            }

            var so = plane.Origin;
            if (!double.IsFinite(so.X) || !double.IsFinite(so.Y) || !double.IsFinite(so.Z))
            {
                error = "Start: plane origin NaN/Inf (m).";
                return false;
            }

            var pose = new CartesianPose(FrameConversion.FromPlane(plane));
            var workspace = CartesianWorkspace.CheckReach(session.Preset, pose, startPose: null);
            if (!workspace.IsWithinReach)
            {
                error = $"Start: {workspace.Reason ?? "Start TCP is outside robot reach."}";
                return false;
            }

            var seed = HomePoseLookup.HomeOrZeros(session);
            var reach = CartesianGoalSolver.TryReachFromStart(session, pose, seed, ctx.Chain);
            if (!reach.Success || reach.Solution is null)
            {
                error = reach.Errors.Count > 0
                    ? $"Start: {string.Join("; ", reach.Errors)}"
                    : "Start: TCP is not reachable (IK failed).";
                return false;
            }

            start = reach.Solution;
            return true;
        }

        error = "Start is not supported. Provide a Plane or a Joint State.";
        return false;
    }

    public static void RemarkIfDefaultStart(GH_Component owner, bool usedDefaultHome)
    {
        if (usedDefaultHome)
        {
            owner.AddRuntimeMessage(
                GH_RuntimeMessageLevel.Remark,
                "Start not wired — using home/zeros.");
        }
    }

    public static bool TryCollisionObject(IGH_Goo goo, out CollisionObject obj)
    {
        obj = null!;
        if (goo is CollisionObjectGoo cog && cog.Value is not null)
        {
            obj = cog.Value;
            return true;
        }
        return false;
    }

    internal readonly struct CollisionInputParse
    {
        public CollisionScene? Scene { get; init; }
        public bool Wired { get; init; }
        public string? Error { get; init; }
        public string? Warning { get; init; }
    }

    public static CollisionInputParse ParseCollisionInput(IGH_DataAccess da, int index)
    {
        if (index < 0)
            return new CollisionInputParse { Wired = false };

        IGH_Goo? goo = null;
        if (!da.GetData(index, ref goo) || goo is null)
            return new CollisionInputParse { Wired = false };

        if (goo is CollisionSceneGoo sceneGoo && sceneGoo.Value is { } scene)
        {
            if (scene.Objects.Count == 0)
            {
                return new CollisionInputParse
                {
                    Wired = true,
                    Scene = scene,
                    Warning = "Collision scene is empty — ColScene received no valid collision objects."
                };
            }

            return new CollisionInputParse { Wired = true, Scene = scene };
        }

        if (TryCollisionObject(goo, out var obj))
        {
            return new CollisionInputParse
            {
                Wired = true,
                Scene = new CollisionScene(new[] { obj }),
                Warning = "Single collision object wired to Plan — use ColScene when merging multiple obstacles."
            };
        }

        if (TryCollisionObjectFromGeometry(goo, out obj))
        {
            return new CollisionInputParse
            {
                Wired = true,
                Scene = new CollisionScene(new[] { obj! }),
                Warning = "Raw mesh/Brep wired to Collision — prefer ColMesh → ColScene → Plan for explicit control."
            };
        }

        return new CollisionInputParse
        {
            Wired = true,
            Error = "Collision input not recognized. Wire ColScene (ColMesh/ColSphere → ColScene → Plan.Collision)."
        };
    }

    public static CollisionScene? OptionalCollisionScene(IGH_DataAccess da, int index) =>
        ParseCollisionInput(da, index).Scene;

    // Cache raw Mesh/Brep → CollisionObject so Plan idle solves don't remesh every tick.
    private static readonly ConditionalWeakTable<object, CollisionObject> GeometryCollisionCache = new();

    private static bool TryCollisionObjectFromGeometry(IGH_Goo goo, out CollisionObject? obj)
    {
        obj = null;
        if (goo is not IGH_GeometricGoo) return false;

        object? key = null;
        if (goo is GH_Mesh ghm && ghm.Value is { IsValid: true } mesh)
            key = mesh;
        else if (goo is GH_Brep ghb && ghb.Value is { IsValid: true } brep)
            key = brep;
        if (key is null) return false;

        if (GeometryCollisionCache.TryGetValue(key, out var cached))
        {
            obj = cached;
            return true;
        }

        if (key is Mesh m)
            obj = CollisionMeshBuilder.FromMesh(m, Plane.WorldXY, "obstacle");
        else if (key is Brep b)
            obj = CollisionMeshBuilder.FromBrep(b, Plane.WorldXY, "obstacle");

        if (obj is null) return false;
        GeometryCollisionCache.Add(key, obj);
        return true;
    }

    public static PlanningContext BuildPlanningContext(
        RobotModel robot,
        IGH_DataAccess da,
        int collisionIndex,
        int groupIndex,
        int attachIndex,
        CollisionScene? collisionScene = null)
    {
        var scene = collisionScene ?? OptionalCollisionScene(da, collisionIndex);
        var planningContext = PlanningContext.Create(robot, scene);
        PlanningGroupGoo? groupGoo = null;
        if (groupIndex >= 0 && da.GetData(groupIndex, ref groupGoo) && groupGoo?.Value is not null)
            planningContext = planningContext.ForGroup(groupGoo.Value);

        if (attachIndex >= 0)
        {
            var attachedBodies = new List<AttachedBodyGoo>();
            if (da.GetDataList(attachIndex, attachedBodies))
            {
                foreach (var body in attachedBodies)
                {
                    if (body.Value is not null)
                        planningContext = planningContext.Attach(body.Value);
                }
            }
        }

        return planningContext;
    }

    public static bool TryMotionSegments(
        IGH_DataAccess da,
        int index,
        out List<MotionSegment> segments,
        out List<string> errors)
    {
        segments = new List<MotionSegment>();
        errors = new List<string>();
        var raw = new List<MotionSegmentGoo>();
        if (!da.GetDataList(index, raw) || raw.Count == 0)
        {
            errors.Add("Segments list is empty.");
            return false;
        }

        for (var i = 0; i < raw.Count; i++)
        {
            var goo = raw[i];
            if (goo?.Value is null)
            {
                errors.Add($"Segment[{i}] is null.");
                continue;
            }

            segments.Add(goo.Value);
        }

        return segments.Count > 0;
    }

    public enum PlanStatusKind
    {
        Manual,
        ManualCached,
        Auto,
        AutoCached,
        Planning
    }

    public static string BuildStatusMessage(IReadOnlyList<PlanningResult>? results, PlanStatusKind kind, string? activity = null)
    {
        if (kind == PlanStatusKind.Planning)
            return activity ?? "Planning…";
        if (kind == PlanStatusKind.Manual && results is null)
            return "Press Plan to compute.";

        if (results is null || results.Count == 0)
        {
            return kind switch
            {
                PlanStatusKind.ManualCached => "No results (cached).",
                PlanStatusKind.AutoCached => "No results (auto, cached).",
                _ => "No results."
            };
        }

        var successCount = results.Count(r => r.Success);
        var suffix = kind switch
        {
            PlanStatusKind.ManualCached => " (cached).",
            PlanStatusKind.Auto => " (auto).",
            PlanStatusKind.AutoCached => " (auto, cached).",
            _ => "."
        };
        if (PlanOutputCompleteness.IsComplete(results)) return $"Success {successCount}/{results.Count}{suffix}";

        var failedDetails = results
            .Select((result, index) => (result, index))
            .Where(x => !x.result.Success || x.result.Trajectory is not { Points.Count: > 0 })
            .Select(x => $"Goal {x.index + 1}: {(x.result.Success ? "no trajectory" : FormatFailure(x.result))}");
        return $"No trajectory. {string.Join(" | ", failedDetails)}";
    }

    public static string BuildStatusMessage(IReadOnlyList<PlanningResult> results, bool cached) =>
        BuildStatusMessage(results, cached ? PlanStatusKind.ManualCached : PlanStatusKind.Manual);

    public static List<string> BuildWarnings(IReadOnlyList<PlanningResult> results)
    {
        var warnings = new List<string>();
        for (var i = 0; i < results.Count; i++)
        {
            foreach (var warning in ExtractWarnings(results[i]))
                warnings.Add($"Goal[{i}]: {warning}");
        }

        AppendCapabilities(warnings);
        return warnings;
    }

    /// <summary>Joint goals with obstacles or attached bodies route through the sampling planner.</summary>
    public static bool GoalsNeedSamplingPlanner(
        IReadOnlyList<(JointState? joints, Plane? plane)> goals,
        PlanningContext context) =>
        goals.Any(g => g.joints is not null) &&
        (PlanningCollision.SceneHasObstacles(context.Scene) || context.Attached.Count > 0);

    public static string DescribePlanningActivity(
        IReadOnlyList<(JointState? joints, Plane? plane)> goals,
        PlanningContext context,
        bool collisionWired,
        RrtPlanSettings? rrtSettings = null)
    {
        rrtSettings ??= RrtPlanSettings.Defaults;
        var rrt = rrtSettings.Value;
        if (goals.Count == 0) return "Planning…";

        var parts = new List<string>(goals.Count);
        for (var i = 0; i < goals.Count; i++)
        {
            var goal = goals[i];
            if (goal.plane is not null)
            {
                var collision = PlanningCollision.SceneHasObstacles(context.Scene) || context.Attached.Count > 0;
                parts.Add(collision
                    ? $"Goal[{i}]: TCP-LIN + link collision check"
                    : $"Goal[{i}]: TCP-LIN");
                continue;
            }

            if (PlanningCollision.SceneHasObstacles(context.Scene) || context.Attached.Count > 0)
            {
                var obstacleCount = context.Scene.Objects.Count;
                var attachCount = context.Attached.Count;
                var scene = obstacleCount > 0
                    ? $"{obstacleCount} obstacle{(obstacleCount == 1 ? "" : "s")}"
                    : attachCount > 0
                        ? $"{attachCount} attached body{(attachCount == 1 ? "" : "ies")}"
                        : "collision scene";
                parts.Add($"Goal[{i}]: {rrt.PlannerLabel} ({scene})");
                continue;
            }

            parts.Add($"Goal[{i}]: joint-linear");
        }

        return "Planning… " + string.Join("; ", parts);
    }

    public static string BuildProgramStatusMessage(PlanningResult result, bool cached)
    {
        var suffix = cached ? " (cached)." : ".";
        if (result.Success) return $"Success{suffix}";
        var detail = result.Errors.Count > 0 ? string.Join("; ", result.Errors) : "Failed.";
        return $"Failed{suffix} {detail}";
    }

    public static List<string> BuildProgramWarnings(PlanningResult result)
    {
        var warnings = ExtractWarnings(result).ToList();
        AppendCapabilities(warnings);
        return warnings;
    }

    private static void AppendCapabilities(List<string> warnings)
    {
        var capabilities = MotusCapabilities.Describe();
        if (!warnings.Contains(capabilities))
            warnings.Add(capabilities);
    }

    private static string FormatFailure(PlanningResult result)
    {
        var codedErrors = result.Messages
            .Where(m => m.Severity == PlanningMessageSeverity.Error)
            .Select(m => $"{m.Code}: {m.Message}")
            .ToList();
        if (codedErrors.Count > 0)
            return string.Join("; ", codedErrors);
        return result.Errors.Count > 0 ? string.Join("; ", result.Errors) : "Failed.";
    }

    private static IEnumerable<string> ExtractWarnings(PlanningResult result)
    {
        var codedWarnings = result.Messages
            .Where(m => m.Severity == PlanningMessageSeverity.Warning)
            .Select(m => $"{m.Code}: {m.Message}")
            .ToList();
        return codedWarnings.Count > 0 ? codedWarnings : result.Warnings;
    }

    public static PlanningOptions BuildOptions(
        RobotModel robot,
        SerialJointChain? chain,
        double maxStep,
        CollisionScene? scene,
        IReadOnlyList<AttachedBody>? attached = null) =>
        new()
        {
            MaxJointStepRadians = maxStep,
            CollisionScene = scene,
            CollisionChecker = scene is not null || (attached?.Count ?? 0) > 0
                ? TryCollisionChecker(robot, chain, scene, attached)
                : null,
            AttachedBodies = attached
        };

    public static ICollisionChecker? TryCollisionChecker(
        RobotModel robot,
        SerialJointChain? chain = null,
        CollisionScene? scene = null,
        IReadOnlyList<AttachedBody>? attached = null,
        RobotContext? ctx = null)
    {
        try
        {
            if (!KinematicsResolver.SupportsModel(robot.Preset, chain)) return null;
            var tipN = chain?.Joints.Length ?? 0;
            if (ctx is { Tree: { } tree }
                && robot.Preset.AxisCount > tipN
                && robot.CollisionModel is { Links.Count: > 0 })
            {
                return CollisionCheckerFactory.GetOrCreate(
                    robot,
                    tree,
                    chain,
                    robot.JointNames,
                    ctx.Value.TreeDriverHome?.Positions,
                    attached,
                    scene);
            }

            var checker = CollisionCheckerFactory.GetOrCreate(robot, chain, attached, scene);
            // AllDrivers fallback if tree missing: tip-slice serial checker.
            if (tipN > 0 && robot.Preset.AxisCount > tipN)
                return new TipPathCollisionChecker(checker, tipN);
            return checker;
        }
        catch (Exception e) when (e is InvalidOperationException or ArgumentException)
        {
            // AxisCount=0 aerial free-flyer — sphere/mesh factory cannot build; use hull.
            if (Units.IsAerial(robot.Preset) || robot.Preset.AxisCount == 0)
            {
                IBaseFrameCollisionChecker hull = FreeFlyerHullCollisionChecker.ForFreeFlyerBox(robot.Preset.BaseFrame);
                if (attached is { Count: > 0 })
                    hull = new BaseFrameAttachCollisionChecker(hull, attached, robot.Preset.BaseFrame);
                return hull;
            }
            return null;
        }
    }

    /// <summary>Forwards collision queries with tip-path joint slice (AllDrivers side branches omitted).</summary>
    private sealed class TipPathCollisionChecker : ICollisionChecker
    {
        private readonly ICollisionChecker _inner;
        private readonly int _tipCount;

        public TipPathCollisionChecker(ICollisionChecker inner, int tipCount)
        {
            _inner = inner;
            _tipCount = tipCount;
        }

        public bool IsCollisionFree(JointState state, CollisionScene scene) =>
            _inner.IsCollisionFree(KinematicsPreview.TipJointState(state, _tipCount), scene);

        public bool SegmentCollisionFree(JointState from, JointState to, CollisionScene scene, double stepRadians) =>
            _inner.SegmentCollisionFree(
                KinematicsPreview.TipJointState(from, _tipCount),
                KinematicsPreview.TipJointState(to, _tipCount),
                scene,
                stepRadians);
    }

    /// <summary>
    /// Immediate plane-goal reachability (workspace + IK). Safe to call on every solve —
    /// no path planning. Joint goals are skipped.
    /// </summary>
    public static List<string> CollectPlaneGoalReachErrors(
        RobotContext ctx,
        JointState start,
        IReadOnlyList<(JointState? joints, Plane? plane)> goals,
        bool bodyPathMode = false)
    {
        var errors = new List<string>();
        var session = ctx.EffectiveModel;
        if (!goals.Any(g => g.plane is not null))
            return errors;

        if (ctx.IsStewart || Units.IsStewart(session.Preset))
        {
            if (ctx.Stewart is null)
            {
                errors.Add("Stewart robot missing StewartPlatform handle. Use Motus Stewart.");
                return errors;
            }
            var ik = new StewartInverseKinematics(ctx.Stewart);
            for (var i = 0; i < goals.Count; i++)
            {
                if (goals[i].plane is not { } plane)
                    continue;
                var result = ik.TrySolveDetailed(new CartesianPose(FrameConversion.FromPlanePlate(plane)));
                if (!result.Success)
                    errors.Add($"Goal[{i}]: {result}");
            }
            return errors;
        }

        // Family=aerial / AxisCount=0 free-flyer: HolonomicSE3 Plan — no serial tip IK preflight.
        if (Units.IsAerial(session.Preset) || Units.IsAerial(ctx.Model.Preset) || session.Preset.AxisCount == 0)
        {
            for (var i = 0; i < goals.Count; i++)
            {
                if (goals[i].plane is not { } plane)
                    continue;
                var o = plane.Origin;
                if (!double.IsFinite(o.X) || !double.IsFinite(o.Y) || !double.IsFinite(o.Z))
                    errors.Add($"Goal[{i}]: plane origin NaN/Inf (m).");
                else if (!MobilityModel.HolonomicSE3.TryFromFrame(
                             FrameConversion.FromPlanePlate(plane), out _, out var status))
                    errors.Add($"Goal[{i}]: {status ?? "HolonomicSE3 invalid (RPY singularity or non-finite)."}");
            }
            return errors;
        }

        // Family=legged body-path (≥2 planes + Mechanism): origins only — skip tip TCP IK.
        var isLegged = Units.IsLegged(session.Preset) || Units.IsLegged(ctx.Model.Preset) || ctx.Mechanism is not null;
        if (isLegged && bodyPathMode)
        {
            var planeCount = 0;
            for (var i = 0; i < goals.Count; i++)
            {
                if (goals[i].plane is not { } plane)
                    continue;
                planeCount++;
                var o = plane.Origin;
                if (!double.IsFinite(o.X) || !double.IsFinite(o.Y) || !double.IsFinite(o.Z))
                    errors.Add($"Goal[{i}]: plane origin NaN/Inf (m).");
            }

            if (ctx.Mechanism is not null && planeCount >= 2 && goals.All(g => g.joints is null))
                return errors; // PlanExecutor synthesizes gait; no tip TCP reach check.

            if (ctx.Mechanism is null && planeCount > 0)
            {
                errors.Add(
                    "Legged plane goals need Mechanism handle (Motus Mechanism → Walk → Rb).");
                return errors;
            }
            // Single plane / tip path: fall through to tip TCP IK when Chain supports it.
        }

        if (!KinematicsResolver.SupportsModel(session.Preset, ctx.Chain))
        {
            errors.Add($"No kinematics profile for '{session.Preset.ModelName}'.");
            return errors;
        }

        CartesianPose? startPose = null;
        var tipN = ctx.Chain?.Joints.Length ?? 0;
        var allDrivers = tipN > 0 && session.Preset.AxisCount > tipN;
        var reachRobot = allDrivers ? TipPathModel(session, tipN) : session;
        var reachStart = allDrivers ? KinematicsPreview.TipJointState(start, tipN) : start;
        try
        {
            var fk = KinematicsResolver.CreateFkSolver(reachRobot.Preset, ctx.Chain);
            startPose = fk.ComputeTcp(reachStart, ctx.Base, ctx.Tool);
        }
        catch (InvalidOperationException)
        {
            // Workspace check still works without start pose.
        }

        for (var i = 0; i < goals.Count; i++)
        {
            if (goals[i].plane is not { } plane)
                continue;

            var o = plane.Origin;
            if (!double.IsFinite(o.X) || !double.IsFinite(o.Y) || !double.IsFinite(o.Z))
            {
                errors.Add($"Goal[{i}]: plane origin NaN/Inf (m).");
                continue;
            }

            var goal = new CartesianPose(FrameConversion.FromPlane(plane));
            var workspace = CartesianWorkspace.CheckReach(reachRobot.Preset, goal, startPose);
            if (!workspace.IsWithinReach)
            {
                errors.Add($"Goal[{i}]: {workspace.Reason ?? "Goal TCP is outside robot reach."}");
                continue;
            }

            var reach = CartesianGoalSolver.TryReachFromStart(reachRobot, goal, reachStart, ctx.Chain);
            if (!reach.Success)
            {
                var detail = reach.Errors.Count > 0
                    ? string.Join("; ", reach.Errors)
                    : "Goal TCP is not reachable (IK failed).";
                errors.Add($"Goal[{i}]: {detail}");
            }
        }

        return errors;
    }

    /// <summary>Tip-path RobotModel when Plan DOF includes side branches (AllDrivers).</summary>
    public static RobotModel TipPathModel(RobotModel full, int tipN)
    {
        if (tipN <= 0 || full.Preset.AxisCount <= tipN)
            return full;
        var tip = full.Preset;
        var limits = tip.JointLimits.Count >= tipN
            ? tip.JointLimits.Take(tipN).ToList()
            : tip.JointLimits.ToList();
        var names = full.JointNames is { Count: > 0 } jn && jn.Count >= tipN
            ? jn.Take(tipN).ToList()
            : full.JointNames;
        return new RobotModel(
            new RobotPreset
            {
                Manufacturer = tip.Manufacturer,
                ModelName = tip.ModelName,
                Family = tip.Family,
                AxisCount = tipN,
                JointLimits = limits,
                ReachMeters = tip.ReachMeters,
                PayloadKg = tip.PayloadKg,
                BaseFrame = tip.BaseFrame,
                ToolFrame = tip.ToolFrame,
                Notes = tip.Notes,
                SourceNote = tip.SourceNote,
                Disclaimer = tip.Disclaimer
            },
            full.CollisionModel,
            names);
    }

    /// <summary>Fast-fail before expensive planners when start/goal already intersect obstacles.</summary>
    public static PlanningResult? TryPreflightCollision(
        RobotContext ctx,
        PlanningContext planningContext,
        JointState start,
        (JointState? joints, Plane? plane) goal,
        ICollisionChecker? checker = null)
    {
        if (!PlanningCollision.SceneHasObstacles(planningContext.Scene) && planningContext.Attached.Count == 0)
            return null;

        checker ??= TryCollisionChecker(ctx.EffectiveModel, ctx.Chain, planningContext.Scene, planningContext.Attached, ctx);
        if (checker is null)
            return null;

        JointState? goalState = goal.joints;
        if (goal.plane is { } plane)
        {
            if (Units.IsAerial(ctx.EffectiveModel.Preset) || Units.IsAerial(ctx.Model.Preset))
                return null; // HolonomicSE3 — no serial IK preflight
            if (ctx.IsStewart || Units.IsStewart(ctx.EffectiveModel.Preset))
            {
                if (ctx.Stewart is null)
                    return null;
                var stewartIk = new StewartInverseKinematics(ctx.Stewart)
                    .TrySolveDetailed(new CartesianPose(FrameConversion.FromPlanePlate(plane)));
                if (!stewartIk.Success || stewartIk.JointState is null)
                    return null;
                goalState = stewartIk.JointState;
            }
            else
            {
                var tipN = ctx.Chain?.Joints.Length ?? 0;
                var allDrivers = tipN > 0 && ctx.EffectiveModel.Preset.AxisCount > tipN;
                var reachRobot = allDrivers ? TipPathModel(ctx.EffectiveModel, tipN) : ctx.EffectiveModel;
                var reachStart = allDrivers ? KinematicsPreview.TipJointState(start, tipN) : start;
                var reach = CartesianGoalSolver.TryReachFromStart(
                    reachRobot,
                    new CartesianPose(FrameConversion.FromPlane(plane)),
                    reachStart,
                    ctx.Chain);
                if (!reach.Success || reach.Solution is null)
                    return null;
                if (!allDrivers)
                {
                    goalState = reach.Solution;
                }
                else
                {
                    var q = start.Positions.ToArray();
                    for (var i = 0; i < tipN && i < reach.Solution.AxisCount; i++)
                        q[i] = reach.Solution.Positions[i];
                    goalState = new JointState(q);
                }
            }
        }

        if (goalState is null)
            return null;

        return PlanningCollision.ValidateEndpoints(
            start,
            goalState,
            planningContext.Scene,
            checker,
            planningContext.Attached.Count > 0);
    }

    public static RrtPlanSettings ResolveRrtSettings(IGH_DataAccess da, int index, GH_Component? owner = null)
    {
        if (index < 0)
            return RrtPlanSettings.Defaults;

        var goo = default(RrtPlanSettingsGoo);
        if (!da.GetData(index, ref goo) || goo is null)
            return RrtPlanSettings.Defaults;

        if (!goo.IsValid)
        {
            owner?.AddRuntimeMessage(
                GH_RuntimeMessageLevel.Warning,
                "RRT Settings input is invalid — using Motus RRT Settings defaults.");
            return RrtPlanSettings.Defaults;
        }

        var settings = goo.Value.CoerceAvailable(out var fallbackReason);
        if (fallbackReason is not null)
        {
            owner?.AddRuntimeMessage(
                GH_RuntimeMessageLevel.Warning,
                $"{fallbackReason} Using RRT-Connect.");
        }

        return settings;
    }
}
