using Grasshopper2.Components;
using Grasshopper2.Data;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Gh2.Support;
using Motus.GH.Rhino;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Collision;

[IoId("e2a73cd8-f130-4915-ba31-b4028877cb1e")]
public sealed class CollisionBoxesComponent : MotusComponent
{
    public CollisionBoxesComponent() : base("Motus Collision Boxes", "Box obstacles from a plane list (half extents, m).", "Collision") { }

    public CollisionBoxesComponent(IReader reader) : base(reader) { }

    protected override string IconName => "bounding-box";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddPlane("Planes", "P", "Box centers; plane XYZ = box XYZ.", Access.Twig, Requirement.MayBeMissing);
        inputs.AddNumber("HalfX", "X", "Half extent X (m).").Set(0.04);
        inputs.AddNumber("HalfY", "Y", "Half extent Y (m).").Set(0.02);
        inputs.AddNumber("HalfZ", "Z", "Half extent Z (m).").Set(0.01);
        inputs.AddText("Prefix", "N", "Name prefix → N00, N01, …").Set("b");
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Objects", "O", "Collision objects.", Access.Twig);
        outputs.AddMesh("Mesh", "M", "Collision preview meshes.", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        var planes = TwigItems.Read<Plane>(access, 0, out _);
        if (planes.Count == 0) return;
        access.GetItem(1, out double hx);
        access.GetItem(2, out double hy);
        access.GetItem(3, out double hz);
        access.GetItem(4, out string? prefix);
        if (string.IsNullOrWhiteSpace(prefix)) prefix = "b";

        var objects = new List<CollisionObject>(planes.Count);
        var meshes = new List<Mesh>(planes.Count);
        for (var i = 0; i < planes.Count; i++)
        {
            var pl = planes[i];
            if (!pl.IsValid)
            {
                access.AddError("Invalid plane", $"Invalid box plane at index {i}; list order must be preserved.");
                return;
            }
            var obj = CollisionObject.Box($"{prefix}{i:D2}", FrameConversion.FromPlanePlate(pl), hx, hy, hz);
            objects.Add(obj);
            if (KinematicsPreview.CollisionObjectMesh(obj) is { } mesh) meshes.Add(mesh);
        }

        access.SetTwig(0, Garden.TwigFromList(objects));
        access.SetTwig(1, Garden.TwigFromList(meshes));
    }
}
