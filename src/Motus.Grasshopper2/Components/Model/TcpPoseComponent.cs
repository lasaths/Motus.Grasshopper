using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.Gh2.Support;
using Motus.GH;
using Motus.GH.Rhino;

namespace Motus.Gh2.Components.Model;

[IoId("2f275784-5a6c-4aac-a641-96d9a9a9d058")]
public sealed class TcpPoseComponent : MotusComponent
{
    public TcpPoseComponent() : base("Motus TCP Pose", "Forward kinematics: joint state to TCP plane in base frame.", "Model") { }

    public TcpPoseComponent(IReader reader) : base(reader) { }

    protected override string IconName => "crosshair";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Robot", "Rb", "Robot model.");
        inputs.AddGeneric("State", "Js", "Joint state.");
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddPlane("Plane", "P", "TCP pose in robot base frame (position + orientation).");

    protected override void Process(IDataAccess access)
    {
        var robotGoo = RobotPreview.Read(access, 0);
        if (robotGoo is null) return;
        robotGoo.EnsureChainFromPath();
        if (!access.GetItem(1, out object? stateValue) || stateValue is not JointState state)
        {
            access.AddError("Invalid State", "State must be a joint state.");
            return;
        }

        var ctx = RobotContext.FromGoo(robotGoo);
        if (state.AxisCount != ctx.Model.Preset.AxisCount)
        {
            access.AddError("Axis count", $"Expected {ctx.Model.Preset.AxisCount} joints, got {state.AxisCount}.");
            return;
        }

        if (ctx.IsStewart)
        {
            if (ctx.Stewart is null)
            {
                access.AddError("Stewart", "Stewart robot missing StewartPlatform handle.");
                return;
            }
            var fk = new StewartForwardKinematics(ctx.Stewart).TrySolve(state);
            if (!fk.Success || fk.Pose is null)
            {
                access.AddError("Stewart FK failed", $"Stewart FK failed: {fk}");
                return;
            }
            access.SetItem(0, FrameConversion.ToPlanePlate(fk.Pose.Tcp));
            return;
        }

        if (KinematicsPreview.TryFk(ctx.Model, ctx.Chain) is null)
        {
            access.AddError("No FK", "FK is not available for this robot model.");
            return;
        }

        access.SetItem(0, KinematicsPreview.TcpPlane(ctx.EffectiveModel, state, ctx.Chain, ctx.Base, ctx.Tool, ctx.Stewart));
    }
}
