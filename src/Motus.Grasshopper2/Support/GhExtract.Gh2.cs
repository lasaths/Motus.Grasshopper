using System.Runtime.CompilerServices;
using Grasshopper2.Components;
using Motus.Core;
using Motus.Geometry;
using Motus.GH.Data;
using Motus.GH.Planning;
using Motus.GH.Rhino;
using Motus.GH.Urdf;
using Motus.Gh2.Support;
using Rhino.Geometry;

namespace Motus.GH;

// GH2 half of the GH1 GhExtract partial (GhExtract.Gh1.cs). Inputs arrive as raw Motus.NET values, planes and geometry.
// Same checks and messages as the GH1 readers; TryStartOrHome is a copy of the GH1 plane-to-joints logic.
internal static partial class GhExtract
{
    public static bool TryRobotGoo(IDataAccess access, int index, out RobotModelGoo goo)
    {
        goo = null!;
        if (!access.GetItem(index, out RobotModelGoo? g) || g?.Value is null) return false;
        g.EnsureChainFromPath();
        goo = g;
        return true;
    }

    public static bool TryGoals(
        IDataAccess access,
        int index,
        out List<(JointState? joints, Plane? plane)> goals,
        out List<string> errors)
    {
        goals = new List<(JointState? joints, Plane? plane)>();
        errors = new List<string>();
        if (!access.GetITwig(index, out var twig) || twig is null || twig.LeafCount == 0)
        {
            errors.Add("Goal list is empty.");
            return false;
        }

        for (var i = 0; i < twig.LeafCount; i++)
        {
            var item = twig.NullAt(i) ? null : twig.ItemAt(i);
            switch (item)
            {
                case null:
                    errors.Add($"Goal[{i}] is null. Provide a Plane or a Joint State.");
                    break;
                case JointState js:
                    goals.Add((js, null));
                    break;
                case Plane plane:
                    goals.Add((null, plane));
                    break;
                default:
                    errors.Add($"Goal[{i}] is not supported. Provide a Plane or a Joint State.");
                    break;
            }
        }

        return errors.Count == 0 && goals.Count > 0;
    }

    public static JointState StartOrHome(IDataAccess access, int index, RobotModel robot, out bool usedDefaultHome)
    {
        usedDefaultHome = true;
        if (index >= 0 && access.GetItem(index, out object? item) && item is JointState js)
        {
            usedDefaultHome = false;
            return js;
        }
        return HomePoseLookup.HomeOrZeros(robot);
    }

    /// <summary>Start as Joint State, Plane (IK → joints), or unwired home/zeros. Copy of the GH1 TryStartOrHome.</summary>
    public static bool TryStartOrHome(
        IDataAccess access,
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
        if (index < 0 || !access.GetItem(index, out object? item) || item is null)
            return true;

        usedDefaultHome = false;

        if (item is JointState js)
        {
            if (!ValidateJointStateForPlan(js, session, "Start", out error))
                return false;
            start = js;
            return true;
        }

        if (item is Plane plane)
        {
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

    public static void RemarkIfDefaultStart(IDataAccess access, bool usedDefaultHome)
    {
        if (usedDefaultHome)
            access.AddRemark("Default start", "Start not wired — using home/zeros.");
    }

    public static CollisionInputParse ParseCollisionInput(IDataAccess access, int index)
    {
        if (index < 0 || !access.GetItem(index, out object? item) || item is null)
            return new CollisionInputParse { Wired = false };

        if (item is CollisionScene scene)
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

        if (item is CollisionObject obj)
        {
            return new CollisionInputParse
            {
                Wired = true,
                Scene = new CollisionScene(new[] { obj }),
                Warning = "Single collision object wired to Plan — use ColScene when merging multiple obstacles."
            };
        }

        if (TryCollisionObjectFromGeometry(item, out var geomObj))
        {
            return new CollisionInputParse
            {
                Wired = true,
                Scene = new CollisionScene(new[] { geomObj! }),
                Warning = "Raw mesh/Brep wired to Collision — prefer ColMesh → ColScene → Plan for explicit control."
            };
        }

        return new CollisionInputParse
        {
            Wired = true,
            Error = "Collision input not recognized. Wire ColScene (ColMesh/ColSphere → ColScene → Plan.Collision)."
        };
    }

    // Cache raw Mesh/Brep → CollisionObject so idle solves don't remesh (same as GH1).
    private static readonly ConditionalWeakTable<object, CollisionObject> GeometryCollisionCache = new();

    private static bool TryCollisionObjectFromGeometry(object item, out CollisionObject? obj)
    {
        obj = null;
        object? key = item switch
        {
            Mesh { IsValid: true } mesh => mesh,
            Brep { IsValid: true } brep => brep,
            _ => null
        };
        if (key is null) return false;

        if (GeometryCollisionCache.TryGetValue(key, out var cached))
        {
            obj = cached;
            return true;
        }

        obj = key is Mesh m
            ? CollisionMeshBuilder.FromMesh(m, Plane.WorldXY, "obstacle")
            : CollisionMeshBuilder.FromBrep((Brep)key, Plane.WorldXY, "obstacle");
        if (obj is null) return false;
        GeometryCollisionCache.Add(key, obj);
        return true;
    }

    public static PlanningContext BuildPlanningContext(
        RobotModel robot,
        IDataAccess access,
        int groupIndex,
        int attachIndex,
        CollisionScene? collisionScene)
    {
        var planningContext = PlanningContext.Create(robot, collisionScene);
        if (groupIndex >= 0 && access.GetItem(groupIndex, out object? group) && group is PlanningGroup pg)
            planningContext = planningContext.ForGroup(pg);

        if (attachIndex >= 0 && access.GetITwig(attachIndex, out var twig) && twig is not null)
        {
            for (var i = 0; i < twig.LeafCount; i++)
            {
                if (twig.NullAt(i) || twig.ItemAt(i) is not AttachedBody body)
                    throw new ArgumentException($"Attach[{i}] must be a non-null attached body.");
                planningContext = planningContext.Attach(body);
            }
        }

        return planningContext;
    }

    public static bool TryMotionSegments(
        IDataAccess access,
        int index,
        out List<MotionSegment> segments,
        out List<string> errors)
    {
        segments = new List<MotionSegment>();
        errors = new List<string>();
        if (!access.GetITwig(index, out var twig) || twig is null || twig.LeafCount == 0)
        {
            errors.Add("Segments list is empty.");
            return false;
        }

        for (var i = 0; i < twig.LeafCount; i++)
        {
            if (!twig.NullAt(i) && twig.ItemAt(i) is MotionSegment segment)
                segments.Add(segment);
            else
                errors.Add($"Segment[{i}] must be a non-null motion segment.");
        }

        return errors.Count == 0 && segments.Count > 0;
    }

    public static RrtPlanSettings ResolveRrtSettings(IDataAccess access, int index)
    {
        if (index < 0 || !access.GetItem(index, out object? item) || item is not RrtPlanSettings value)
            return RrtPlanSettings.Defaults;

        if (value.MaxIterations <= 0 || value.StepRadians <= 0 || value.MaxPlanTimeSeconds < 0 || value.GoalBias is < 0 or > 1)
        {
            access.AddWarning("Invalid RRT settings", "RRT Settings input is invalid — using Motus RRT Settings defaults.");
            return RrtPlanSettings.Defaults;
        }

        var settings = value.CoerceAvailable(out var fallbackReason);
        if (fallbackReason is not null)
            access.AddWarning("Planner unavailable", $"{fallbackReason} Using RRT-Connect.");
        return settings;
    }
}
