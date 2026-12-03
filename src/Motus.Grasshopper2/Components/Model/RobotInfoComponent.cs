using Grasshopper2.Components;
using Grasshopper2.Data;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Gh2.Support;

namespace Motus.Gh2.Components.Model;

[IoId("0d2d8931-20ff-4e5b-8a90-74438381b0eb")]
public sealed class RobotInfoComponent : MotusComponent
{
    public RobotInfoComponent()
        : base("Motus Robot Info", "Inspect planning joint order, per-axis units and collision body names for Touch.", "Model", slot: 1) { }

    public RobotInfoComponent(IReader reader) : base(reader) { }

    protected override string IconName => "list-plus";

    protected override void AddInputs(InputAdder inputs) =>
        inputs.AddGeneric("Robot", "Rb", "Robot to inspect.");

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddText("Joints", "J", "Planning joint names in coordinate order.", Access.Twig);
        outputs.AddText("Units", "U", "Per-axis coordinate units: rad or m.", Access.Twig);
        outputs.AddText("Collision Bodies", "Bodies", "Collision body names; choose gripper bodies for Pick Place Touch.", Access.Twig);
        outputs.AddText("Family", "F", "Robot family.");
    }

    protected override void Process(IDataAccess access)
    {
        if (RobotPreview.Read(access, 0) is not { } goo)
        {
            access.AddError("Robot required", "Wire a Motus Robot.");
            return;
        }

        var robot = goo.EffectiveModel();
        access.SetTwig(0, Garden.TwigFromList((robot.JointNames ?? Enumerable.Range(1, robot.Preset.AxisCount).Select(i => $"joint_{i}").ToArray()).ToList()));
        access.SetTwig(1, Garden.TwigFromList(robot.Preset.JointLimits.Select(l => l.UnitLabel).ToList()));
        var bodies = robot.CollisionModel?.Links.Select(l => l.LocalGeometry.Name) ?? [];
        if (robot.CollisionModel?.ToolGeometry is { } tool) bodies = bodies.Append(tool.Name);
        access.SetTwig(2, Garden.TwigFromList(bodies.Distinct(StringComparer.OrdinalIgnoreCase).ToList()));
        access.SetItem(3, robot.Preset.Family);
    }
}
