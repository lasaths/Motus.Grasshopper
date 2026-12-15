using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.GH.Loaders;
using Motus.GH.Urdf;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Model;

[IoId("acb8ccfa-6484-4626-83bc-9a5646eb985b")]
public sealed class LoadMeshComponent : MotusComponent
{
    public LoadMeshComponent() : base("Motus Load Mesh", "Load an STL mesh file (meters).", "Model", 1) { }

    public LoadMeshComponent(IReader reader) : base(reader) { }

    protected override string IconName => "download-simple";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddText("Path", "P", "Path to .stl file.", Access.Item, Requirement.MayBeMissing);
        inputs.AddPlane("Plane", "L", "Mesh pose (origin = local origin).").Set(Plane.WorldXY);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddMesh("Mesh", "M", "Triangle mesh.");

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(0, out string? path) || string.IsNullOrWhiteSpace(path)) return;
        access.GetItem(1, out Plane plane);

        try
        {
            path = UrdfPathResolver.ResolveUrdfPath(path);
            if (!path.EndsWith(".stl", StringComparison.OrdinalIgnoreCase))
            {
                access.AddError("Not an STL", "Only .stl files are supported.");
                return;
            }

            var source = MeshFileLoader.LoadStl(path);
            if (source is null || !source.IsValid)
            {
                access.AddError("Read failed", $"Could not read mesh: {path}");
                return;
            }

            var mesh = source.DuplicateMesh();
            mesh.Transform(Transform.PlaneToPlane(Plane.WorldXY, plane));
            access.SetItem(0, mesh);
        }
        catch (Exception ex)
        {
            access.AddError("Load failed", ex.Message);
        }
    }
}
