using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Geometry;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Urdf;

[IoId("d06a9259-1e0c-4934-9566-bfe67ad77757")]
public sealed class UrdfJointComponent : MotusComponent
{
    public UrdfJointComponent()
        : base("Motus Urdf Joint", "URDF joint (revolute/continuous/prismatic/fixed) between two links.", "Urdf") { }

    public UrdfJointComponent(IReader reader) : base(reader) { }

    protected override string IconName => "gear-six";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddText("Name", "N", "Joint name (unique within the description).");
        inputs.AddText("Type", "T", "Joint type: Revolute, Continuous, Prismatic, Fixed (or R/C/P/F).").Set("Revolute");
        inputs.AddText("Parent", "Pa", "Parent link name.");
        inputs.AddText("Child", "Ch", "Child link name.");
        inputs.AddLine("Axis", "Ax", "Origin (Start, parent frame, meters) and axis direction (End-Start); default +Z at origin.", Access.Item, Requirement.MayBeMissing);
        inputs.AddNumber("Lower", "Lo", "Lower limit (radians or meters); ignored for Fixed.").Set(0.0);
        inputs.AddNumber("Upper", "Up", "Upper limit (radians or meters); ignored for Fixed.").Set(0.0);
        inputs.AddText("MimicJoint", "Mj", "Optional joint name this joint mimics (q = Mult*q[target] + Off).", Access.Item, Requirement.MayBeMissing);
        inputs.AddNumber("MimicMult", "Mm", "Mimic multiplier.").Set(1.0);
        inputs.AddNumber("MimicOffset", "Mo", "Mimic offset.").Set(0.0);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("Joint", "J", "URDF joint.");

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(0, out string? name) || string.IsNullOrWhiteSpace(name))
        {
            access.AddError("Name required", "Name is required.");
            return;
        }
        access.GetItem(1, out string? type);
        if (!access.GetItem(2, out string? parent) || string.IsNullOrWhiteSpace(parent))
        {
            access.AddError("Parent required", "Parent link name is required.");
            return;
        }
        if (!access.GetItem(3, out string? child) || string.IsNullOrWhiteSpace(child))
        {
            access.AddError("Child required", "Child link name is required.");
            return;
        }
        if (!access.GetItem(4, out Line axis) || !axis.IsValid)
            axis = new Line(Point3d.Origin, new Point3d(0, 0, 1));
        access.GetItem(5, out double lower);
        access.GetItem(6, out double upper);
        access.GetItem(7, out string? mimicJoint);
        if (!access.GetItem(8, out double mimicMult)) mimicMult = 1.0;
        access.GetItem(9, out double mimicOffset);

        try
        {
            var direction = axis.Direction;
            var joint = new UrdfJoint(
                name, type ?? "Revolute", parent, child,
                axis.FromX, axis.FromY, axis.FromZ,
                direction.X, direction.Y, direction.Z,
                lower, upper,
                mimicJoint, mimicMult, mimicOffset);
            if (joint.Kind is UrdfJointKind.Revolute or UrdfJointKind.Prismatic && lower == upper)
                access.AddWarning("Locked joint", "Lower equals Upper: this joint is locked. Supply a non-zero travel range.");
            access.SetItem(0, joint);
        }
        catch (Exception ex)
        {
            access.AddError("Joint failed", ex.Message);
        }
    }
}
