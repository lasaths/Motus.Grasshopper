using Motus.Core;

namespace Motus.GH;

/// <summary>Checks at the boundary between playback and trajectory handoff.</summary>
internal static class TrajectoryHandoffPolicy
{
    internal static bool SameAgent(
        RobotModel a, Frame? aBaseOverride, RobotModel b, Frame? bBaseOverride)
    {
        var ap = a.Preset;
        var bp = b.Preset;
        if (!(aBaseOverride ?? ap.BaseFrame.Frame).Equals(bBaseOverride ?? bp.BaseFrame.Frame))
            return false;

        // Session models can be distinct objects. WithTool preserves the underlying
        // joint definition. Labels alone do not identify the same configured robot.
        return ap.AxisCount == bp.AxisCount
            && ap.Manufacturer == bp.Manufacturer
            && string.Equals(ap.Family, bp.Family, StringComparison.OrdinalIgnoreCase)
            && string.Equals(ap.ModelName, bp.ModelName, StringComparison.OrdinalIgnoreCase)
            && ReferenceEquals(ap.JointLimits, bp.JointLimits)
            && (ReferenceEquals(a.JointNames, b.JointNames)
                || (a.JointNames is not null && b.JointNames is not null
                    && a.JointNames.SequenceEqual(b.JointNames, StringComparer.Ordinal)));
    }

    internal static bool TryAcceptExport(
        bool validate, ValidationResult? result, out string summary)
    {
        if (!validate)
        {
            summary = "Not checked. Enable Validate to check limits and timing.";
            return true;
        }

        if (result?.IsValid == true)
        {
            summary = "Limits and timing checked. Collision was not rechecked.";
            return true;
        }

        summary = result is null || result.Errors.Count == 0
            ? "Export blocked: no successful limits and timing validation is available."
            : "Export blocked: " + string.Join("; ", result.Errors);
        return false;
    }
}
