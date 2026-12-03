using Motus.OMPL.NET;
using System;
using System.Linq;
using System.Threading;

namespace Motus.GH.Planning;

public readonly partial record struct RrtPlanSettings(
    int MaxIterations,
    double MaxPlanTimeSeconds,
    SamplingPlannerId PlannerId,
    double GoalBias,
    double StepRadians)
{
    public static RrtPlanSettings Defaults => new(4000, 30, SamplingPlannerId.RrtConnect, 0.08, 0.12);

    public SamplingPlannerOptions ToOptions(CancellationToken cancellationToken, Action<double>? goalProgress) => new()
    {
        MaxIterations = MaxIterations,
        MaxPlanTimeSeconds = MaxPlanTimeSeconds,
        PlannerId = PlannerId,
        GoalBias = GoalBias,
        StepRadians = StepRadians,
        RandomSeed = 42,
        ShouldCancel = () => cancellationToken.IsCancellationRequested,
        ReportIteration = goalProgress is null
            ? null
            : (iter, max) => goalProgress((double)iter / max)
    };

    public string PlannerLabel => SamplingPlannerRegistry.Resolve(PlannerId)?.Label ?? PlannerId.ToString();

    /// <summary>Maps unavailable planner IDs to managed RRT-Connect (stub-build compatibility).</summary>
    public RrtPlanSettings CoerceAvailable(out string? fallbackReason)
    {
        var desc = SamplingPlannerRegistry.Resolve(PlannerId);
        if (desc is not null && (desc.NativeSupported || desc.ManagedSupported))
        {
            fallbackReason = null;
            return this;
        }

        fallbackReason = desc?.UnavailableReason ?? $"Planner '{PlannerLabel}' is not available in this build.";
        return this with { PlannerId = SamplingPlannerId.RrtConnect };
    }
}
