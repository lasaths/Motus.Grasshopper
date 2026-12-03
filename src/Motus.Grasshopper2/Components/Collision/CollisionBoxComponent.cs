using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Gh2.Support;
using Motus.GH.Rhino;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Collision;

[IoId("5878ac7e-ebc4-401c-8b47-7017aff3c9f2")]
public sealed class CollisionBoxComponent : MotusComponent
{
    public CollisionBoxComponent() : base("Motus Collision Box", "Oriented box obstacle (half extents, m).", "Collision") { }

    public CollisionBoxComponent(IReader reader) : base(reader) { }

    protected override string IconName => "bounding-box";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddPlane("Plane", "P", "Box center; plane XYZ = box XYZ (WorldXY + HalfZ = thickness).").Set(Plane.WorldXY);
        inputs.AddNumber("HalfX", "X", "Half extent X.").Set(0.1);
        inputs.AddNumber("HalfY", "Y", "Half extent Y.").Set(0.1);
        inputs.AddNumber("HalfZ", "Z", "Half extent Z.").Set(0.1);
        inputs.AddText("Name", "N", "Obstacle name. Missing gives box_xxxx, unique per component.", Access.Item, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Object", "O", "Collision object.");
        outputs.AddMesh("Mesh", "M", "Preview mesh of the obstacle.", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(0, out Plane plane) || !access.GetItem(1, out double hx) ||
            !access.GetItem(2, out double hy) || !access.GetItem(3, out double hz)) return;
        access.GetItem(4, out string? name);
        name = CollisionNames.Resolve(name, "box", InstanceId);

        var obj = CollisionObject.Box(name, FrameConversion.FromPlanePlate(plane), hx, hy, hz);
        access.SetItem(0, obj);
        CollisionPreview.SetMeshes(access, 1, obj);
    }
}
