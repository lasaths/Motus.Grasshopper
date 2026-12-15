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

// GH1-only members of GhExtract; the Grasshopper-free part is in GhExtract.cs.
internal static partial class GhExtract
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

        return errors.Count == 0 && goals.Count > 0;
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
            var attachedBodies = new List<IGH_Goo>();
            if (da.GetDataList(attachIndex, attachedBodies))
            {
                for (var i = 0; i < attachedBodies.Count; i++)
                {
                    if (attachedBodies[i] is not AttachedBodyGoo { Value: { } body })
                        throw new System.ArgumentException($"Attach[{i}] must be a non-null attached body.");
                    planningContext = planningContext.Attach(body);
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
        var raw = new List<IGH_Goo>();
        if (!da.GetDataList(index, raw) || raw.Count == 0)
        {
            errors.Add("Segments list is empty.");
            return false;
        }

        for (var i = 0; i < raw.Count; i++)
        {
            var goo = raw[i] as MotionSegmentGoo;
            if (goo?.Value is null)
            {
                errors.Add($"Segment[{i}] must be a non-null motion segment.");
                continue;
            }

            segments.Add(goo.Value);
        }

        return errors.Count == 0 && segments.Count > 0;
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
