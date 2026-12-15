using Motus.Core;
using Motus.GH.Planning;

namespace Motus.Grasshopper2.Tests;

public class PlanningPolicyTests
{
    [Fact]
    public void FailedMiddleGoalBlocksTheEntireRoute()
    {
        var robot = new RobotModel(new RobotPreset
        {
            ModelName = "One axis",
            Family = "urdf",
            AxisCount = 1,
            JointLimits = [new JointLimit(-1, 1, 2)]
        });
        var valid = PlanningResult.Succeeded(new Trajectory(robot, [
            new TrajectoryPoint(0, new JointState([0.0])),
            new TrajectoryPoint(1, new JointState([0.25]))
        ]));
        Assert.True(PlanOutputCompleteness.IsComplete([valid, valid]));
        Assert.False(PlanOutputCompleteness.IsComplete([valid, PlanningResult.Failed(["Blocked"]), valid]));
        Assert.False(PlanOutputCompleteness.IsComplete([]));
    }

    [Fact]
    public void RejectMultiGoalAerialBeforeSamplingOrJoining()
    {
        Assert.False(PlanOutputCompleteness.SupportsGoalCount(aerial: true, count: 2));
        Assert.True(PlanOutputCompleteness.SupportsGoalCount(aerial: true, count: 1));
        Assert.True(PlanOutputCompleteness.SupportsGoalCount(aerial: false, count: 2));
    }

    [Fact]
    public void RealExportAndJoinValidation() => HandoffPolicySmoke.Run();
}
