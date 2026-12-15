using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Gh2.Support;
using Motus.GH.Data;
using Motus.GH.Rhino;

namespace Motus.Gh2.Components.Model;

/// <summary>Joint state from numbers. GH1 reads degrees from the J parameter's Degrees menu; GH2 has a Degrees input last.</summary>
[IoId("1ece996d-1e22-4c1b-953d-5d6b44283a2b")]
public sealed class JointStateComponent : MotusComponent
{
    public JointStateComponent() : base("Motus Joint State", "Create joint state (radians).", "Model") { }

    public JointStateComponent(IReader reader) : base(reader) { }

    protected override string IconName => "gear-six";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddNumber("Joints", "J", "Joint coordinates in robot order. Degrees converts angular axes only when Robot is supplied; linear axes stay meters.", Access.Twig, Requirement.MayBeMissing);
        inputs.AddGeneric("Robot", "Rb", "Optional robot for joint count, limits and per-axis units; without Robot all values are angles.", Access.Item, Requirement.MayBeMissing);
        inputs.AddBoolean("Degrees", "Deg", "Joints are in degrees (GH1: the J parameter's Degrees option).").Set(false);
        inputs.AddBoolean("GH1 Reviewed", "Rev", "Confirm GH1 settings and wires after migration.").Set(true);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("State", "Js", "Joint state.");

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(3, out bool reviewed) || !reviewed)
        {
            access.AddError("Unsupported GH1 migration", "Set Degrees to match the GH1 joint units. Then set GH1 Reviewed to True.");
            return;
        }

        var vals = TwigItems.Read<double>(access, 0, out _);
        if (vals.Count == 0) return;

        access.GetItem(1, out object? robotValue);
        access.GetItem(2, out bool degrees);
        try
        {
            var state = JointCoordinateInput.Create(vals, degrees, (robotValue as RobotModelGoo)?.Value);
            access.SetItem(0, state);
        }
        catch (ArgumentException ex)
        {
            access.AddError("Invalid joints", ex.Message);
        }
    }
}
