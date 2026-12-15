using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Gh2.Support;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Collision;

[IoId("94fcf1d7-cf4a-4e02-9fba-a90aa978adbd")]
public sealed class CollisionSphereComponent : MotusComponent
{
    public CollisionSphereComponent() : base("Motus Collision Sphere", "Sphere obstacle (meters).", "Collision") { }

    public CollisionSphereComponent(IReader reader) : base(reader) { }

    protected override string IconName => "sphere";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddPoint("Center", "C", "Sphere center.").Set(Point3d.Origin);
        inputs.AddNumber("Radius", "R", "Radius (m).").Set(0.1);
        inputs.AddText("Name", "N", "Obstacle name. Missing gives sphere_xxxx, unique per component.", Access.Item, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Object", "O", "Collision object.");
        outputs.AddMesh("Mesh", "M", "Preview mesh of the obstacle.", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(0, out Point3d center) || !access.GetItem(1, out double radius)) return;
        access.GetItem(2, out string? name);
        name = CollisionNames.Resolve(name, "sphere", InstanceId);

        var obj = CollisionObject.Sphere(name, new Frame(center.X, center.Y, center.Z), radius);
        access.SetItem(0, obj);
        CollisionPreview.SetMeshes(access, 1, obj);
    }
}
