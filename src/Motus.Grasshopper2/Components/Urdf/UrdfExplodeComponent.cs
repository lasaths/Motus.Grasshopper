using Grasshopper2.Components;
using Grasshopper2.Data;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Geometry;

namespace Motus.Gh2.Components.Urdf;

[IoId("2fefb2ed-f7c3-4ca8-bfcc-d23068bae3ec")]
public sealed class UrdfExplodeComponent : MotusComponent
{
    public UrdfExplodeComponent()
        : base("Motus Urdf Explode", "Decompose a robot description into its links and joints.", "Urdf", slot: 1) { }

    public UrdfExplodeComponent(IReader reader) : base(reader) { }

    protected override string IconName => "list-plus";

    protected override void AddInputs(InputAdder inputs) =>
        inputs.AddGeneric("Description", "D", "Robot description to decompose.");

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Links", "L", "URDF links.", Access.Twig);
        outputs.AddGeneric("Joints", "J", "URDF joints.", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(0, out object? value) || value is not RobotDescription description)
        {
            access.AddError("Description required", "Description is required.");
            return;
        }

        var (links, joints) = description.Explode();
        access.SetTwig(0, Garden.TwigFromList(links.ToList()));
        access.SetTwig(1, Garden.TwigFromList(joints.ToList()));
    }
}
