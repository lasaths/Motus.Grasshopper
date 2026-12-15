namespace Motus.GH.Planning;

internal static class PlanResultFreshness
{
    internal static bool CanPublish(string? currentFingerprint, string? resultFingerprint, bool isPlanning) =>
        !isPlanning &&
        !string.IsNullOrEmpty(currentFingerprint) &&
        string.Equals(currentFingerprint, resultFingerprint, StringComparison.Ordinal);
}
