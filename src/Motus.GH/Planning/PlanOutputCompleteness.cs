using Motus.Core;

namespace Motus.GH.Planning;

internal static class PlanOutputCompleteness
{
    // Aerial sampling starts at the preset or explicit start pose, not a prior leg's final pose.
    // Block concatenation until every aerial leg has a checked continuous base-frame join.
    internal static bool SupportsGoalCount(bool aerial, int count) => !aerial || count <= 1;

    internal static bool IsComplete(IReadOnlyList<PlanningResult> results) =>
        results.Count > 0 && results.All(result => result.Success &&
            result.Trajectory is { Points.Count: > 0 });
}
