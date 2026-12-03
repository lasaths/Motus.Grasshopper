using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Geometry;
using Motus.Gh2.Support;

namespace Motus.Gh2.Components.Urdf;

/// <summary>
/// Assemble links and joints into a validated <see cref="RobotDescription"/>. GH1 debounces the solve by 120 ms;
/// GH2 solves are already asynchronous and cancel on new input, so this port assembles on every solve.
/// </summary>
[IoId("0b464dbb-ccd6-4eb3-9a18-077c93af7ea7")]
public sealed class UrdfAssembleComponent : MotusComponent
{
    public UrdfAssembleComponent()
        : base("Motus Urdf Assemble", "Validate and assemble URDF links/joints into a robot description tree.", "Urdf") { }

    public UrdfAssembleComponent(IReader reader) : base(reader) { }

    protected override string IconName => "tree-structure";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddText("Name", "N", "Robot description name.").Set("robot");
        inputs.AddGeneric("Links", "L", "URDF links (exactly one must be the root, with no parent joint).", Access.Twig);
        inputs.AddGeneric("Joints", "J", "URDF joints connecting the links into a tree.", Access.Twig, Requirement.MayBeMissing);
        inputs.AddText("Tip", "Tip", "Optional tip link name.", Access.Item, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("Description", "D", "Assembled robot description.");

    protected override void Process(IDataAccess access)
    {
        access.GetItem(0, out string? name);
        var links = TwigItems.Read<UrdfLink>(access, 1, out var badLinks);
        var joints = TwigItems.Read<UrdfJoint>(access, 2, out var badJoints);
        access.GetItem(3, out string? tip);
        if (badLinks + badJoints > 0)
            access.AddWarning("Skipped inputs", $"Skipped {badLinks} non-link and {badJoints} non-joint input(s).");

        if (!RobotDescription.TryAssemble(name ?? "robot", links, joints, tip, out var description, out var diagnostics))
        {
            foreach (var error in diagnostics.Errors)
                access.AddError("Assemble failed", error);
            foreach (var warning in diagnostics.Warnings)
                access.AddWarning("Assemble", warning);
            return;
        }

        foreach (var warning in diagnostics.Warnings)
            access.AddWarning("Assemble", warning);
        access.SetItem(0, description!);
    }
}
