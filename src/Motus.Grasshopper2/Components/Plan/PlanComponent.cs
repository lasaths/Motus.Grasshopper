using Grasshopper2.Components;
using Grasshopper2.Data;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.GH;
using Motus.GH.Data;
using Motus.GH.Planning;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Plan;

/// <summary>
/// GH2 Motus Plan. GH2 already solves off the UI thread, so planning runs inside Process and stops when GH2 cancels the
/// solution (access.Solution.Token). There is no Plan button or Auto Plan: it plans whenever an input changes.
/// </summary>
[IoId("6b7d3064-30c2-4897-b67c-e7da34860249")]
public sealed class PlanComponent : MotusComponent
{
    internal const double DefaultLinStepMeters = 0.005;

    public PlanComponent()
        : base("Motus Plan", "Quick planner: plane goals = TCP LIN (serial/Stewart) or body-path gait (Body Path + legged Mechanism, ≥2 planes); joint goals = joint-linear or RRT with collision. Plans in the background whenever an input changes. For PTP/CIRC/SET/WAIT use Motus Move → Motus Program.", "Plan") { }

    public PlanComponent(IReader reader) : base(reader) { }

    protected override string IconName => "flow-arrow";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Robot", "Rb", "Robot model from Motus UR10e or Motus Robot.");
        inputs.AddGeneric("Goal", "G", "Planes (TCP LIN; Body Path + legged Mechanism ≥2 = body-path gait origins) or Joint States; list = visit order.", Access.Twig);
        inputs.AddGeneric("Start", "St0", "Start as Plane (IK) or Joint State (defaults to home/zeros).", requirement: Requirement.MayBeMissing);
        inputs.AddNumber("Step", "St", "Plane goals only: TCP LIN step size (m).").Set(DefaultLinStepMeters);
        inputs.AddGeneric("Collision", "C", "Obstacle-aware planning: ColScene → Collision. Joint goals use RRT; plane goals use LIN validate.", requirement: Requirement.MayBeMissing);
        inputs.AddGeneric("Group", "Gr", "Optional planning group (locks non-group joints).", requirement: Requirement.MayBeMissing);
        inputs.AddGeneric("Attach", "A", "Optional attached bodies list.", Access.Twig, Requirement.MayBeMissing);
        inputs.AddGeneric("RRT Settings", "Rrt", "Optional RRT tuning from Motus Sampling Settings (joint goals + collision only).", requirement: Requirement.MayBeMissing);
        inputs.AddBoolean("Body Path", "BP", "Body-path gait mode for legged robots (GH1 menu item).").Set(false);
        inputs.AddBoolean("GH1 Reviewed", "Rev", "Confirm GH1 settings and wires after migration.").Set(true);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Trajectory", "Tr", "Planned trajectories → Motus Preview / Motus Waypoints (one per goal).", Access.Twig);
        outputs.AddText("Status", "Msg", "Status message (read before controller handoff).");
        outputs.AddText("Warnings", "W", "Warnings.", Access.Twig);
        outputs.AddNumber("Duration", "Dur", "Total planned trajectory length in seconds (same merge as Motus Preview).");
    }

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(9, out bool reviewed) || !reviewed)
        {
            access.AddError("Unsupported GH1 migration", "Check Collision, Group, Attach, RRT Settings and Body Path against the GH1 layout. Then set GH1 Reviewed to True.");
            return;
        }

        var token = access.Solution.Token;
        access.GetItem(8, out bool bodyPathMode);
        if (!TryCollect(access, bodyPathMode, out var robotGoo, out var request, out var usedDefaultStart, out var error))
        {
            if (error is not null)
            {
                access.AddError("Invalid input", error);
                Emit(access, [], error, [], 0.0);
            }
            return;
        }

        GhExtract.RemarkIfDefaultStart(access, usedDefaultStart);
        var goals = request.Goals;
        var ctx = request.Context;
        var leggedBodyPath = bodyPathMode && ctx.Mechanism is not null
            && goals.Count >= 2
            && goals.All(g => g.plane is not null && g.joints is null)
            && (Units.IsLegged(ctx.EffectiveModel.Preset) || Units.IsLegged(ctx.Model.Preset) || ctx.IsLegged);
        if (goals.Any(g => g.plane is not null))
        {
            access.AddRemark("Planner", leggedBodyPath
                ? "Family=legged: ≥2 plane goals = body-path gait (origins, m; orientation ignored) — not TCP LIN."
                : "Plane goals use TCP LIN. For PTP/CIRC/SET/WAIT use Motus Move → Motus Program.");
        }

        var reachErrors = GhExtract.CollectPlaneGoalReachErrors(ctx, request.Start, goals, bodyPathMode);
        if (reachErrors.Count > 0)
        {
            foreach (var e in reachErrors)
                access.AddError("Unreachable goal", e);
            Emit(access, [], string.Join(" | ", reachErrors), [], 0.0);
            return;
        }

        var timings = new PlanPhaseTimings();
        var result = PlanExecutor.Execute(request, token, timings: timings);
        if (result.Cancelled || token.IsCancellationRequested)
            return;

        var goos = BuildTrajectoryGoos(result, request, robotGoo);
        foreach (var pair in result.Results.Select((r, i) => (r, i)))
        {
            if (pair.r.Success) continue;
            var detail = pair.r.Errors.Count > 0 ? string.Join("; ", pair.r.Errors) : "Planning failed.";
            access.AddError("Planning failed", $"Goal[{pair.i}]: {detail}");
            if (pair.r.Errors.Any(e => e.Contains("Start configuration", StringComparison.OrdinalIgnoreCase)
                                       && e.Contains("collision", StringComparison.OrdinalIgnoreCase)))
            {
                access.AddRemark("Start in collision",
                    "Plan checks URDF collision meshes (often larger than visuals) plus tool collision hull. " +
                    "Wire the robot's collision meshes to compare, and confirm Plan Start matches the start pose.");
            }
        }

        foreach (var r in result.Results.Where(r => r.Success))
        {
            if (r.Warnings.Any(w => w.Contains("RRT joint path", StringComparison.OrdinalIgnoreCase)))
            {
                access.AddRemark("Not straight", "TCP-LIN blocked by collision; RRT joint path used — TCP path is not straight.");
                break;
            }
            if (r.Warnings.Any(w => w.Contains("TCP-LIN failed; used joint-space", StringComparison.OrdinalIgnoreCase)))
            {
                access.AddRemark("Not straight", "TCP-LIN failed; joint-space fallback used — TCP path is not straight.");
                break;
            }
        }

        if (result.LeggedGaitSynthesized)
        {
            access.AddRemark("Body path",
                $"Legged body-path ({goals.Count} planes): gait synthesis, not TCP LIN; " +
                "Start/Step unused; flat Z=0; Q full-driver radians — not UR MoveJ; SSM hard-fail.");
        }
        access.AddRemark("Timings", timings.FormatSummary());

        Emit(access, goos, GhExtract.BuildStatusMessage(result.Results, GhExtract.PlanStatusKind.Auto),
            GhExtract.BuildWarnings(result.Results), TrajectoryMerge.TotalDurationSeconds(goos));
    }

    private static void Emit(IDataAccess access, List<TrajectoryGoo> goos, string status, List<string> warnings, double seconds)
    {
        access.SetTwig(0, Garden.TwigFromList(goos));
        access.SetItem(1, status);
        access.SetTwig(2, Garden.TwigFromList(warnings));
        access.SetItem(3, seconds);
    }

    /// <summary>GH2 version of the GH1 PlanInputSnapshot.TryCollect (same checks and messages).</summary>
    private static bool TryCollect(IDataAccess access, bool bodyPathMode, out RobotModelGoo robotGoo, out PlanRequest request,
        out bool usedDefaultStart, out string? error)
    {
        request = null!;
        usedDefaultStart = false;
        error = null;
        if (!GhExtract.TryRobotGoo(access, 0, out robotGoo))
            return false;

        robotGoo.EnsureBundledTool();
        var context = RobotContext.FromGoo(robotGoo);

        if (!GhExtract.TryGoals(access, 1, out var goals, out var goalErrors))
        {
            error = goalErrors.Count > 0
                ? string.Join(" | ", goalErrors)
                : "Provide at least one valid Plane or Joint State goal.";
            return false;
        }

        if (bodyPathMode && (context.Mechanism is null || goals.Count < 2 || goals.Any(g => g.plane is null)))
        {
            error = "Body-path gait mode requires a legged Mechanism and at least two plane origins. Use TCP/joint mode for tip goals.";
            return false;
        }
        for (var gi = 0; gi < goals.Count; gi++)
        {
            if (goals[gi].joints is { } goalJs && !GhExtract.ValidateJointStateForPlan(goalJs, context.Model, $"Goal[{gi}]", out error))
                return false;
        }

        if (!GhExtract.TryStartOrHome(access, 2, context, out var start, out usedDefaultStart, out error))
            return false;
        Plane? aerialStartPlane = null;
        var aerial = Units.IsAerial(context.EffectiveModel.Preset)
                     || Units.IsAerial(context.Model.Preset)
                     || context.EffectiveModel.Preset.AxisCount == 0;
        if (aerial && access.GetItem(2, out object? startItem) && startItem is Plane startPl)
            aerialStartPlane = startPl;

        access.GetItem(3, out double linStep);
        if (!double.IsFinite(linStep) || linStep <= 0)
        {
            error = "Step must be positive for plane goals.";
            return false;
        }

        var collisionParse = GhExtract.ParseCollisionInput(access, 4);
        if (collisionParse.Error is not null)
        {
            error = collisionParse.Error;
            return false;
        }
        if (collisionParse.Warning is not null)
            access.AddWarning("Collision input", collisionParse.Warning);

        PlanningContext planningContext;
        try { planningContext = GhExtract.BuildPlanningContext(context.EffectiveModel, access, 5, 6, collisionParse.Scene); }
        catch (ArgumentException ex) { error = ex.Message; return false; }
        var rrtSettings = GhExtract.ResolveRrtSettings(access, 7);
        request = new PlanRequest(context, goals, start, planningContext, linStep, collisionParse.Wired, rrtSettings,
            bodyPathMode, aerialStartPlane);
        return true;
    }

    // Copy of GH1 PlanWorker.BuildTrajectoryGoos / TrajectoryFrom / BuildProvenance.
    private static List<TrajectoryGoo> BuildTrajectoryGoos(PlanExecutionResult result, PlanRequest request, RobotModelGoo robotGoo)
    {
        var goos = new List<TrajectoryGoo>();
        if (!PlanOutputCompleteness.IsComplete(result.Results))
            return goos;
        if (result.ChainedTrajectory is { } chained)
        {
            goos.Add(TrajectoryFrom(chained, result, request, robotGoo, result.Results.SelectMany(r => r.Messages).ToList()));
            return goos;
        }

        foreach (var pair in result.SegmentTrajectories.Select((trajectory, index) => (trajectory, index)))
        {
            var diagnostics = pair.index < result.Results.Count
                ? result.Results[pair.index].Messages
                : Array.Empty<PlanningMessage>();
            goos.Add(TrajectoryFrom(pair.trajectory, result, request, robotGoo, diagnostics));
        }
        return goos;
    }

    private static TrajectoryGoo TrajectoryFrom(Trajectory trajectory, PlanExecutionResult result, PlanRequest request,
        RobotModelGoo robotGoo, IReadOnlyList<PlanningMessage> diagnostics)
    {
        var gait = result.LeggedGaitSynthesized;
        return new TrajectoryGoo(trajectory)
        {
            Chain = gait ? null : robotGoo.Chain,
            Tree = robotGoo.Tree,
            Stewart = robotGoo.Stewart,
            Mechanism = robotGoo.Mechanism,
            HipStanceRadians = robotGoo.HipStanceRadians,
            FemurStanceRadians = robotGoo.FemurStanceRadians,
            TibiaStanceRadians = robotGoo.TibiaStanceRadians,
            PreviewGeometry = robotGoo.EffectivePreviewGeometry() ?? trajectory.Robot.CollisionModel,
            PreviewMeshColors = robotGoo.PreviewMeshColors,
            BaseFrameOverride = robotGoo.BaseFrameOverride,
            MobilityGoal = robotGoo.MobilityGoal,
            ToolSnapshot = robotGoo.Tool,
            ToolCapabilitiesSnapshot = robotGoo.Tool?.Capabilities,
            DiagnosticsSnapshot = diagnostics,
            TreeDriverHome = gait ? null : robotGoo.TreeDriverHome,
            BasePath = gait ? result.LeggedBasePath : null,
            ProvenanceSnapshot = Provenance(result, request)
        };
    }

    private static PlannerProvenance Provenance(PlanExecutionResult result, PlanRequest request)
    {
        if (result.LeggedGaitSynthesized)
            return new PlannerProvenance { PlannerId = "legged-gait/PlanBodyPath", RandomSeed = null };

        var needsSampling = GhExtract.GoalsNeedSamplingPlanner(request.Goals, request.PlanningContext)
            || (request.Context.MobilityGoal is not null && request.Goals.Any(g => g.joints is not null));
        return new PlannerProvenance
        {
            PlannerId = needsSampling ? request.RrtSettings.PlannerLabel : "joint-linear/cartesian-lin",
            RandomSeed = needsSampling ? 42 : null
        };
    }
}
