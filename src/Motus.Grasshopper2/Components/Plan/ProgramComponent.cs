using Grasshopper2.Components;
using Grasshopper2.Data;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.GH;
using Motus.GH.Data;
using Motus.OMPL.NET;

namespace Motus.Gh2.Components.Plan;

/// <summary>
/// GH2 Motus Program. Plans inside Process on GH2's solver thread and stops when GH2 cancels the solution
/// (access.Solution.Token). No Plan button or Auto Plan: it plans whenever an input changes.
/// </summary>
[IoId("beccd265-9efa-4d25-8fe3-413dfd7f5126")]
public sealed class ProgramComponent : MotusComponent
{
    private const double MaxJointStep = 0.05;

    public ProgramComponent()
        : base("Motus Program", "Plan a mixed Motus Move sequence (PTP/LIN/CIRC/SET/WAIT) in the background whenever an input changes. Unlike Motus Plan plane goals, LIN failures do not fall back to joint-space paths.", "Plan") { }

    public ProgramComponent(IReader reader) : base(reader) { }

    protected override string IconName => "circles-three-plus";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Robot", "Rb", "Robot model.");
        inputs.AddGeneric("Segments", "Seg", "List of Motus Move segments (wire order = program order).", Access.Twig);
        inputs.AddGeneric("Start", "St0", "Start joint state (defaults to home).", requirement: Requirement.MayBeMissing);
        inputs.AddGeneric("Collision", "C", "Collision scene.", requirement: Requirement.MayBeMissing);
        inputs.AddGeneric("Group", "Gr", "Optional planning group (locks non-group joints).", requirement: Requirement.MayBeMissing);
        inputs.AddGeneric("Attach", "A", "Optional attached bodies list.", Access.Twig, Requirement.MayBeMissing);
        inputs.AddGeneric("Prior", "Tr0", "Optional prior trajectory — last point supplies start joints and initial tool state when St0 is unwired.", requirement: Requirement.MayBeMissing);
        inputs.AddGeneric("Sampling Settings", "Rrt", "Optional Motus Sampling Settings for transfers.", requirement: Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Trajectory", "Tr", "Planned trajectory.");
        outputs.AddText("Status", "Msg", "Status message.");
        outputs.AddText("Warnings", "W", "Warnings.", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        var token = access.Solution.Token;
        if (!GhExtract.TryRobotGoo(access, 0, out var robotGoo))
        { Invalid(access, "Supply a valid Robot."); return; }
        var ctx = RobotContext.FromGoo(robotGoo);
        if (!GhExtract.TryMotionSegments(access, 1, out var segments, out var segmentErrors) || segments.Count == 0)
        { Invalid(access, string.Join("; ", segmentErrors.Prepend("Supply valid program segments."))); return; }
        var collision = GhExtract.ParseCollisionInput(access, 3);
        if (collision.Error is not null) { Invalid(access, collision.Error); return; }
        var toolCaps = robotGoo.Tool?.Capabilities;
        var toolStateErrors = MotionProgramValidation.ValidateToolStates(segments, toolCaps);
        if (toolStateErrors.Count > 0) { Invalid(access, string.Join("; ", toolStateErrors)); return; }
        var start = GhExtract.StartOrHome(access, 2, ctx.EffectiveModel, out var usedDefaultStart);
        EndEffectorState? initialToolState = toolCaps?.DefaultState();
        if (access.GetItem(6, out object? priorItem) && priorItem is TrajectoryGoo { Value: { Points.Count: > 0 } priorTraj })
        {
            if (priorTraj.Robot.Preset.AxisCount != ctx.Model.Preset.AxisCount ||
                priorTraj.Robot.Preset.ModelName != ctx.Model.Preset.ModelName ||
                !(priorTraj.Robot.JointNames ?? []).SequenceEqual(ctx.Model.JointNames ?? []))
            { Invalid(access, "Prior trajectory must use the same robot and joint order."); return; }
            var priorEnd = priorTraj.Points[^1];
            if (usedDefaultStart) { start = priorEnd.JointState; usedDefaultStart = false; }
            initialToolState = priorEnd.ToolState ?? initialToolState;
        }
        if (start.AxisCount != ctx.Model.Preset.AxisCount || !start.Validate(ctx.Model.Preset.JointLimits).IsValid)
        { Invalid(access, "Start coordinates do not match the robot limits/count."); return; }
        PlanningContext planningContext;
        try { planningContext = GhExtract.BuildPlanningContext(ctx.EffectiveModel, access, 4, 5, collision.Scene); }
        catch (Exception ex) { Invalid(access, ex.Message); return; }
        var settings = GhExtract.ResolveRrtSettings(access, 7);
        GhExtract.RemarkIfDefaultStart(access, usedDefaultStart);
        access.AddRemark("Collision", collision.Scene?.Objects.Count > 0
            ? "Collision scene active." : "No obstacles: collision scene is empty.");

        // Same planning call as the GH1 Program worker task.
        PlanningResult? result = null;
        try
        {
            token.ThrowIfCancellationRequested();
            var robotOnly = GhExtract.TryCollisionChecker(ctx.EffectiveModel, ctx.Chain, collision.Scene, null, ctx: null);
            if (robotOnly is not null && collision.Scene is not null)
            {
                result = PlanningCollision.ValidateEndpoints(
                    start, start, collision.Scene, robotOnly,
                    includeAttachedBodies: planningContext.Attached is { Count: > 0 });
            }

            if (result is null)
            {
                var opts = planningContext.ToPlanningOptions(new PlanningOptions
                {
                    MaxJointStepRadians = MaxJointStep,
                    CollisionChecker = robotOnly
                });
                var request = new MotionProgramRequest(ctx.EffectiveModel, start, segments, opts)
                {
                    ReportProgress = _ => token.ThrowIfCancellationRequested(),
                    InitialToolState = initialToolState,
                    ToolCapabilities = toolCaps,
                    SessionTool = robotGoo.Tool,
                    TransferPlannerFactory = c => SamplingPlanner.Create(c, settings.ToOptions(token, null))
                };
                result = new IndustrialMotionPlanner(ctx.EffectiveModel.Preset, ctx.Chain).Plan(request);
            }
        }
        catch (OperationCanceledException) when (token.IsCancellationRequested)
        {
            return;
        }
        catch (Exception ex)
        {
            result = PlanningResult.Failed(new[] { ex.Message });
        }

        if (token.IsCancellationRequested) return;
        if (!result.Success)
            access.AddError("Program failed", result.Errors.Count > 0 ? string.Join("; ", result.Errors) : "Failed.");
        access.SetItem(0, BuildProgramGoo(result, robotGoo, toolCaps, planningContext.Attached));
        access.SetItem(1, GhExtract.BuildProgramStatusMessage(result, false));
        access.SetTwig(2, Garden.TwigFromList(GhExtract.BuildProgramWarnings(result)));
    }

    private static void Invalid(IDataAccess access, string error)
    {
        access.AddError("Invalid input", error);
        access.SetItem(1, error);
        access.SetTwig(2, Garden.TwigFromList(new[] { error }));
    }

    // Copy of GH1 MotusProgramPlanComponent.BuildProgramGoo.
    private static TrajectoryGoo? BuildProgramGoo(
        PlanningResult? cached,
        RobotModelGoo robotGoo,
        ToolCapabilities? toolCaps,
        IReadOnlyList<AttachedBody>? attached)
    {
        if (cached is not { Success: true, Trajectory: not null })
            return null;

        IReadOnlyList<AttachPreviewSpan>? attachSpans = null;
        if (cached.AttachSpans is { Count: > 0 } planned)
        {
            attachSpans = planned
                .Select(s => new AttachPreviewSpan
                {
                    StartSeconds = s.StartSeconds,
                    EndSeconds = s.EndSeconds,
                    Bodies = s.Bodies,
                    ReleaseWorldPose = s.ReleaseWorldPose
                })
                .ToList();
        }
        else if (attached is { Count: > 0 })
        {
            attachSpans =
            [
                new AttachPreviewSpan
                {
                    StartSeconds = 0,
                    EndSeconds = cached.Trajectory.Points[^1].TimeSeconds,
                    Bodies = attached
                }
            ];
        }

        return new TrajectoryGoo(cached.Trajectory)
        {
            Chain = robotGoo.Chain,
            Tree = robotGoo.Tree,
            TreeDriverHome = robotGoo.TreeDriverHome,
            PreviewGeometry = robotGoo.EffectivePreviewGeometry(),
            PreviewMeshColors = robotGoo.PreviewMeshColors,
            BaseFrameOverride = robotGoo.BaseFrameOverride,
            ToolSnapshot = robotGoo.Tool,
            ToolCapabilitiesSnapshot = toolCaps,
            DiagnosticsSnapshot = cached.Messages,
            ProvenanceSnapshot = new PlannerProvenance { PlannerId = "industrial-motion-program" },
            AttachSpans = attachSpans
        };
    }
}
