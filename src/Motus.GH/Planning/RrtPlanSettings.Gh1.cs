using Grasshopper.Kernel;
using Motus.OMPL.NET;
using System;
using System.Linq;
using System.Threading;

namespace Motus.GH.Planning;

// GH1-only members of RrtPlanSettings; the Grasshopper-free part is in RrtPlanSettings.cs.
public readonly partial record struct RrtPlanSettings
{
    public static bool TryBuild(IGH_DataAccess da, out RrtPlanSettings settings, out string? error) =>
        TryRead(da, 0, 1, 2, 3, 4, out settings, out error);

    public static bool TryRead(
        IGH_DataAccess da,
        int maxIterIndex,
        int timeLimitIndex,
        int plannerIndex,
        int goalBiasIndex,
        int stepIndex,
        out RrtPlanSettings settings,
        out string? error)
    {
        settings = Defaults;
        error = null;

        var maxIterations = settings.MaxIterations;
        if (da.GetData(maxIterIndex, ref maxIterations))
        {
            if (maxIterations <= 0)
            {
                error = "RrtMaxIter must be positive.";
                return false;
            }

            settings = settings with { MaxIterations = maxIterations };
        }

        var timeLimit = settings.MaxPlanTimeSeconds;
        if (da.GetData(timeLimitIndex, ref timeLimit))
        {
            if (!double.IsFinite(timeLimit) || timeLimit < 0)
            {
                error = "RrtTimeLimit must be zero (no limit) or positive seconds.";
                return false;
            }

            settings = settings with { MaxPlanTimeSeconds = timeLimit };
        }

        var plannerText = "RrtConnect";
        if (da.GetData(plannerIndex, ref plannerText))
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

        var goalBias = settings.GoalBias;
        if (da.GetData(goalBiasIndex, ref goalBias))
        {
            if (!double.IsFinite(goalBias) || goalBias is < 0 or > 1)
            {
                error = "RrtGoalBias must be between 0 and 1.";
                return false;
            }

            settings = settings with { GoalBias = goalBias };
        }

        var stepRadians = settings.StepRadians;
        if (da.GetData(stepIndex, ref stepRadians))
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
