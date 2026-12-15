using Grasshopper2.Components;
using Grasshopper2.Parameters;
using Grasshopper2.Parameters.Standard;
using GrasshopperIO;
using Motus.Core;
using Motus.Gh2.Support;
using Motus.GH;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Collision;

[IoId("ca964fd3-0534-4577-8832-45f1d3ad0604")]
public sealed class CollisionMeshComponent : MotusComponent
{
    public CollisionMeshComponent() : base("Motus Collision Mesh", "Mesh or Brep obstacle (meters).", "Collision") { }

    public CollisionMeshComponent(IReader reader) : base(reader) { }

    protected override string IconName => "tree-structure";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Geometry", "G", "Triangle mesh, Brep or surface obstacle.");
        inputs.AddPlane("Plane", "P", "Geometry pose (origin = local origin).").Set(Plane.WorldXY);
        inputs.AddText("Name", "N", "Obstacle name. Missing gives mesh_xxxx, unique per component.", Access.Item, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Object", "O", "Collision object.");
        outputs.AddMesh("Mesh", "M", "Preview mesh of the obstacle, in its pose.");
    }

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(0, out object? geometry) || geometry is null) return;
        access.GetItem(1, out Plane plane);
        access.GetItem(2, out string? name);
        name = CollisionNames.Resolve(name, "mesh", InstanceId);

        CollisionObject? obj = null;
        int triangleCount = 0;
        Mesh? preview = null;
        if (geometry is Mesh { IsValid: true } mesh)
        {
            obj = CollisionMeshBuilder.FromMesh(mesh, plane, name, out triangleCount);
            // Inputs are immutable in GH2: transform a copy.
            preview = mesh.DuplicateMesh();
            preview.Transform(Transform.PlaneToPlane(Plane.WorldXY, plane));
        }
        else if (SurfaceBroker.ToBrep(geometry) is { IsValid: true } brep)
        {
            obj = CollisionMeshBuilder.FromBrep(brep, plane, name, out triangleCount);
        }

        if (obj is null)
        {
            access.AddError("Unsupported geometry", "Geometry must be a valid Mesh or Brep.");
            return;
        }

        if (triangleCount > CollisionMeshBuilder.DenseTriangleWarnThreshold)
            access.AddRemark("Dense mesh",
                $"Dense collision mesh ({triangleCount:N0} tris). Decimate or use Collision Box/Sphere for faster planning.");

        access.SetItem(0, obj);
        access.SetItem(1, preview ?? KinematicsPreviewMesh(obj));
    }

    private static Mesh? KinematicsPreviewMesh(CollisionObject obj) => Motus.GH.Rhino.KinematicsPreview.CollisionObjectMesh(obj);
}
