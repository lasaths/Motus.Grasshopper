using Grasshopper2.Components;
using Grasshopper2.Parameters;
using Grasshopper2.Data;
using GrasshopperIO;
using Motus.Core;
using Motus.Gh2.Support;
using Motus.GH.Rhino;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Collision;

[IoId("91ccb9c9-e22c-49c2-af0d-106e8d755737")]
public sealed class CollisionPlaneComponent : MotusComponent
{
    public CollisionPlaneComponent() : base("Motus Collision Plane", "Infinite floor/wall half-space (meters).", "Collision") { }

    public CollisionPlaneComponent(IReader reader) : base(reader) { }

    protected override string IconName => "intersect-square";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddPlane("Plane", "P", "Plane; +Z is the free side (floor = WorldXY).").Set(Plane.WorldXY);
        // 2 mm sink so a co-located robot base does not rest exactly on the plane.
        inputs.AddNumber("Offset", "O", "Shift the plane along -Z (m); the default sinks the floor slightly.").Set(0.002);
        inputs.AddNumber("Preview", "Sz", "Preview half-extent (m, visual only).").Set(1.0);
        inputs.AddText("Name", "N", "Obstacle name. Missing gives floor_xxxx, unique per component.", Access.Item, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Object", "O", "Collision object.");
        outputs.AddMesh("Mesh", "M", "Preview mesh of the plane (a thin square, visual only).");
    }

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(0, out Plane plane)) return;
        access.GetItem(1, out double offset);
        access.GetItem(2, out double previewSize);
        access.GetItem(3, out string? name);
        name = CollisionNames.Resolve(name, "floor", InstanceId);

        // Plane is a struct, so unitizing the copy does not touch the input.
        if (!plane.ZAxis.Unitize())
        {
            access.AddError("Invalid plane", "Plane normal is invalid.");
            return;
        }

        var posePlane = Math.Abs(offset) > 1e-12
            ? new Plane(plane.Origin - plane.ZAxis * offset, plane.XAxis, plane.YAxis)
            : plane;

        if (plane.Origin.DistanceTo(Point3d.Origin) < 1e-6 && Math.Abs(offset) < 1e-9)
            access.AddRemark("Floor at origin",
                "Plane at world origin with Offset=0: base link is auto-ignored, but distal geometry may still clip. Prefer Offset>0 for floors.");

        var half = Math.Max(0.05, Math.Abs(previewSize));
        var box = new Box(posePlane, new Interval(-half, half), new Interval(-half, half), new Interval(-0.002, 0));
        access.SetItem(0, CollisionObject.Plane(name, FrameConversion.FromPlane(posePlane)));
        access.SetItem(1, Mesh.CreateFromBox(box, 1, 1, 1));
    }
}
