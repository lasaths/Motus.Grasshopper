using Motus.Core;

namespace Motus.GH.Planning;

internal static class PlanOutputCompleteness
{
    internal static bool IsComplete(IReadOnlyList<PlanningResult> results) =>
        results.Count > 0 && results.All(result => result.Success &&
            result.Trajectory is { Points.Count: > 0 });
}
