using Grasshopper2.Components;
using Motus.OMPL.NET;

namespace Motus.GH.Planning;

// GH2 half of the GH1 RrtPlanSettings partial. Same checks and messages as RrtPlanSettings.Gh1.cs TryRead.
public readonly partial record struct RrtPlanSettings
{
    public static bool TryRead(IDataAccess access, int maxIterIndex, int timeLimitIndex, int plannerIndex,
        int goalBiasIndex, int stepIndex, out RrtPlanSettings settings, out string? error)
    {
        settings = Defaults;
        error = null;

        if (access.GetItem(maxIterIndex, out int maxIterations))
        {
            if (maxIterations <= 0)
            {
                error = "RrtMaxIter must be positive.";
                return false;
            }
            settings = settings with { MaxIterations = maxIterations };
        }

        if (access.GetItem(timeLimitIndex, out double timeLimit))
        {
            if (!double.IsFinite(timeLimit) || timeLimit < 0)
            {
                error = "RrtTimeLimit must be zero (no limit) or positive seconds.";
                return false;
            }
            settings = settings with { MaxPlanTimeSeconds = timeLimit };
        }

        if (access.GetItem(plannerIndex, out string? plannerText) && plannerText is not null)
        {
            if (!SamplingPlannerRegistry.TryParse(plannerText, out var plannerId))
            {
                error = $"Unknown planner '{plannerText.Trim()}'. Available: {string.Join(", ", SamplingPlannerRegistry.ListAvailable().Select(d => d.ShortName))}.";
                return false;
            }

            var desc = SamplingPlannerRegistry.Resolve(plannerId);
            if (desc is null || (!desc.NativeSupported && !desc.ManagedSupported))
            {
                error = desc?.UnavailableReason ?? $"Planner '{plannerText.Trim()}' is not available in this build.";
                return false;
            }
            settings = settings with { PlannerId = plannerId };
        }

        if (access.GetItem(goalBiasIndex, out double goalBias))
        {
            if (!double.IsFinite(goalBias) || goalBias is < 0 or > 1)
            {
                error = "RrtGoalBias must be between 0 and 1.";
                return false;
            }
            settings = settings with { GoalBias = goalBias };
        }

        if (access.GetItem(stepIndex, out double stepRadians))
        {
            if (!double.IsFinite(stepRadians) || stepRadians <= 0)
            {
                error = "RrtStep must be positive (radians for serial/legged; meters for Family=stewart).";
                return false;
            }
            settings = settings with { StepRadians = stepRadians };
        }

        return true;
    }
}
