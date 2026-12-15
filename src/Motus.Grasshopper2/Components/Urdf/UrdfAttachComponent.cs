using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Urdf;

/// <summary>Graft a child <see cref="RobotDescription"/> onto a parent link via a fixed joint (translation-only mount).</summary>
[IoId("bbb954eb-da9a-4bd6-ae84-8fcea0058f0f")]
public sealed class UrdfAttachComponent : MotusComponent
{
    public UrdfAttachComponent()
        : base("Motus Urdf Attach", "Graft a child robot description onto a parent link via a fixed joint.", "Urdf") { }

    public UrdfAttachComponent(IReader reader) : base(reader) { }

    protected override string IconName => "paperclip";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Parent", "Pd", "Parent robot description.");
        inputs.AddGeneric("Child", "Cd", "Child robot description to graft on.");
        inputs.AddText("ParentLink", "Pl", "Parent link to attach the child's root link to.");
        inputs.AddPlane("Translation Plane", "Pln", "Translation-only mount in parent link coordinates; rotated planes are rejected.").Set(Plane.WorldXY);
        inputs.AddText("JointName", "Jn", "Optional name for the new fixed joint.", Access.Item, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("Description", "D", "Merged robot description.");

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(0, out object? p) || p is not RobotDescription parent)
        {
            access.AddError("Parent required", "Parent description is required.");
            return;
        }
        if (!access.GetItem(1, out object? c) || c is not RobotDescription child)
        {
            access.AddError("Child required", "Child description is required.");
            return;
        }
        if (!access.GetItem(2, out string? parentLink) || string.IsNullOrWhiteSpace(parentLink))
        {
            access.AddError("ParentLink required", "ParentLink is required.");
            return;
        }
        if (!access.GetItem(3, out Plane pl)) pl = Plane.WorldXY;
        access.GetItem(4, out string? jointName);
        if (!pl.IsValid)
        {
            access.AddError("Invalid plane", "Mount plane must be valid.");
            return;
        }

        // RobotDescription.Attach rejects non-identity rotation: fail here instead of stripping it.
        if (!IsIdentityOrientation(pl))
        {
            access.AddError("Rotated mount",
                "Attach Plane must be identity orientation (translation only). Pre-rotate the child's geometry/axes for a rotated mount.");
            return;
        }

        try
        {
            var merged = parent.Attach(child, parentLink, new Frame(pl.OriginX, pl.OriginY, pl.OriginZ), jointName);
            access.SetItem(0, merged);
        }
        catch (Exception ex)
        {
            access.AddError("Attach failed", ex.Message);
        }
    }

    private static bool IsIdentityOrientation(Plane pl) =>
        pl.XAxis.IsParallelTo(Vector3d.XAxis) == 1 &&
        pl.YAxis.IsParallelTo(Vector3d.YAxis) == 1 &&
        pl.ZAxis.IsParallelTo(Vector3d.ZAxis) == 1;
}
