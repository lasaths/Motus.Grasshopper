using Motus.Core;
using Motus.GH;

internal static class HandoffPolicySmoke
{
    internal static void Run()
    {
        static void Check(bool condition, string message)
        {
            if (!condition) throw new InvalidOperationException(message);
            Console.WriteLine($"  OK: {message}");
        }

        static RobotModel BuildRobot(IReadOnlyList<JointLimit> limits, Frame pose, string[]? names = null) =>
            new(new RobotPreset
            {
                ModelName = "Shared model",
                Family = "urdf",
                AxisCount = limits.Count,
                JointLimits = limits,
                BaseFrame = new BaseFrame(pose)
            }, jointNames: names);

        var limits = new[] { new JointLimit(-1, 1, 2), new JointLimit(-1, 1, 2) };
        var first = BuildRobot(limits, Frame.Identity, new[] { "a", "b" });
        var next = first.WithTool(null, BaseFrame.Identity);
        var otherBase = first.WithTool(null, new BaseFrame(new Frame(2, 0, 0)));
        var independentModel = BuildRobot(limits.ToArray(), Frame.Identity, new[] { "a", "b" });
        var flipped = BuildRobot(limits, Frame.Identity, new[] { "b", "a" });
        Check(TrajectoryHandoffPolicy.SameAgent(first, null, next, null),
            "Sequential results with the same model definition and base can be handed off");
        Check(!TrajectoryHandoffPolicy.SameAgent(first, null, otherBase, null),
            "Matching model names at different preset bases are separate robots");
        Check(!TrajectoryHandoffPolicy.SameAgent(first, null, next, new Frame(1, 0, 0)),
            "A Grasshopper base override counts even when the underlying models match");
        Check(!TrajectoryHandoffPolicy.SameAgent(first, null, independentModel, null),
            "Identical model labels do not establish an independent model's identity");
        Check(!TrajectoryHandoffPolicy.SameAgent(first, null, flipped, null),
            "Different joint ordering cannot be handed off as one route");

        var start = new TrajectoryPoint(0, new JointState(new[] { 0.0, 0.0 }));
        var end = new TrajectoryPoint(1, new JointState(new[] { 0.25, 0.0 }));
        var badEnd = new TrajectoryPoint(1, new JointState(new[] { 5.0, 0.0 }));
        var matchingStart = new TrajectoryPoint(0, new JointState(new[] { 0.25, 0.0 }));
        var disconnectedStart = new TrajectoryPoint(0, new JointState(new[] { 0.5, 0.0 }));
        var almostMatching = new TrajectoryPoint(0, new JointState(new[] { 0.25 + 1e-8, 0.0 }));
        var invalid = new TrajectoryPoint(0, new JointState(new[] { double.NaN, 0.0 }));
        var shortState = new TrajectoryPoint(0, new JointState(new[] { 0.25 }));
        var movedBase = new TrajectoryPoint(0, matchingStart.JointState, baseFrameOverride: new BaseFrame(new Frame(0.1, 0, 0)));
        var signedBase = new TrajectoryPoint(0, matchingStart.JointState, baseFrameOverride: new BaseFrame(new Frame(0, 0, 0, -1)));
        var toolEvent = new TrajectoryPoint(0, matchingStart.JointState, MotionPrimitiveType.Set);
        var attachEvent = new TrajectoryPoint(0, matchingStart.JointState, MotionPrimitiveType.Attach);
        var delayedStart = new TrajectoryPoint(0.1, matchingStart.JointState);
        Check(TrajectoryHandoffPolicy.SameJoinPose(end, Frame.Identity, matchingStart, Frame.Identity),
            "An exact same-robot join preserves the two input paths");
        Check(!TrajectoryHandoffPolicy.SameJoinPose(end, Frame.Identity, disconnectedStart, Frame.Identity),
            "A disconnected joint join is rejected before retiming");
        Check(!TrajectoryHandoffPolicy.SameJoinPose(end, Frame.Identity, almostMatching, Frame.Identity),
            "A near match is not snapped to a new endpoint");
        Check(!TrajectoryHandoffPolicy.SameJoinPose(invalid, Frame.Identity, invalid, Frame.Identity),
            "A non-finite joint value cannot form a join");
        Check(!TrajectoryHandoffPolicy.SameJoinPose(end, Frame.Identity, shortState, Frame.Identity),
            "Different joint dimensions cannot form a join");
        Check(!TrajectoryHandoffPolicy.SameJoinPose(end, Frame.Identity, movedBase, Frame.Identity),
            "A recorded base jump cannot be hidden behind equal joints");
        Check(TrajectoryHandoffPolicy.SameJoinPose(end, Frame.Identity, signedBase, Frame.Identity),
            "Opposite quaternion signs represent the same boundary base pose");
        Check(TrajectoryHandoffPolicy.IsPlainJoinStart(matchingStart) &&
              !TrajectoryHandoffPolicy.IsPlainJoinStart(toolEvent) &&
              !TrajectoryHandoffPolicy.IsPlainJoinStart(attachEvent) &&
              !TrajectoryHandoffPolicy.IsPlainJoinStart(delayedStart),
            "Only a plain time-zero duplicate can be dropped; join events and timing are preserved");

        var good = new Trajectory(first, new[] { start, end });
        var bad = new Trajectory(first, new[] { start, badEnd });
        var checkedOptions = new TrajectoryExportOptions { Validate = true };
        var allowed = TrajectoryExport.Export(good, checkedOptions);
        var rejected = TrajectoryExport.Export(bad, checkedOptions);
        Check(TrajectoryHandoffPolicy.TryAcceptExport(true, allowed.Validation, out var accepted)
            && accepted.Contains("Collision was not rechecked", StringComparison.Ordinal),
            "Successful limits and timing check makes no collision claim");
        Check(!TrajectoryHandoffPolicy.TryAcceptExport(true, rejected.Validation, out var error)
            && error.StartsWith("Export blocked: Joint", StringComparison.Ordinal),
            "A real Motus.NET export validation error blocks handoff and explains why");
        Check(!TrajectoryHandoffPolicy.TryAcceptExport(true, null, out var missing)
            && missing.StartsWith("Export blocked:", StringComparison.Ordinal),
            "Missing requested validation blocks handoff");
        Check(TrajectoryHandoffPolicy.TryAcceptExport(false, null, out var skipped)
            && skipped.StartsWith("Not checked.", StringComparison.Ordinal),
            "Existing Validate=false exports are explicitly marked unchecked");
    }
}
