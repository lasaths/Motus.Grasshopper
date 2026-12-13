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

    internal static bool SameJoinPose(TrajectoryPoint end, Frame endBase, TrajectoryPoint start, Frame startBase)
    {
        if (end.JointState.AxisCount != start.JointState.AxisCount)
            return false;
        // Do not snap either endpoint: that would change the path adjacent to the join.
        for (var i = 0; i < end.JointState.AxisCount; i++)
        {
            var q = end.JointState.Positions[i];
            if (!double.IsFinite(q) || q != start.JointState.Positions[i])
                return false;
        }

        var a = end.BaseFrameOverride?.Frame ?? endBase;
        var b = start.BaseFrameOverride?.Frame ?? startBase;
        return double.IsFinite(a.X) && double.IsFinite(a.Y) && double.IsFinite(a.Z) &&
            double.IsFinite(a.Qw) && double.IsFinite(a.Qx) && double.IsFinite(a.Qy) && double.IsFinite(a.Qz) &&
            a.X == b.X && a.Y == b.Y && a.Z == b.Z &&
            ((a.Qw == b.Qw && a.Qx == b.Qx && a.Qy == b.Qy && a.Qz == b.Qz) ||
             (a.Qw == -b.Qw && a.Qx == -b.Qx && a.Qy == -b.Qy && a.Qz == -b.Qz));
    }

    // Only drop a plain duplicate at time zero. Even a stationary join can start a tool
    // or attachment event, or carry metadata that belongs to the second trajectory.
    internal static bool IsPlainJoinStart(TrajectoryPoint start) =>
        start.TimeSeconds == 0 && start.MotionType is null && start.SegmentIndex is null &&
        start.BlendRadiusMeters is null && start.ToolState is null && start.BaseFrameOverride is null;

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
