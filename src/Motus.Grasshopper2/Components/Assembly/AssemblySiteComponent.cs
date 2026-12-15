#if MOTUS_CONSTRUCTION
using Grasshopper2.Components;
using Grasshopper2.Data;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Construction;
using Motus.Core;
using Motus.GH;
using Motus.GH.Rhino;
using Motus.GH.Urdf;
using Motus.Gh2.Support;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Assembly;

// GH2 versions of the GH1 assembly components (thin wrappers around AssemblyRhino / Motus.Construction).
// Structure, Site and Plan values travel as raw Motus.Construction / AssemblyRun values (GH1 wrapped them in goo).

[IoId("0456d50b-0d5e-46bb-b202-6d15c478afc7")]
public sealed class AssemblySiteComponent : MotusComponent
{
    public AssemblySiteComponent()
        : base("Motus Assembly Site", "Assembly site (m): support points on structure nodes (first = robot start), obstacle Breps/Meshes, optional ground pads and stock point.", "Assembly") { }

    public AssemblySiteComponent(IReader reader) : base(reader) { }

    protected override string IconName => "bounding-box";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddPoint("Supports", "Sp", "Support points on structure nodes (clamp columns); first = start support.", Access.Twig);
        inputs.AddGeneric("Obstacles", "O", "Optional obstacle Breps / Meshes / Boxes (m).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddGeneric("Ground", "G", "Optional ground pads (top at Z = 0); default derived from the supports.", Access.Twig, Requirement.MayBeMissing);
        inputs.AddPoint("Stock", "St", "Optional stock point (canes picked here); default beside the start support.", requirement: Requirement.MayBeMissing);
        inputs.AddNumber("Clamp", "Ch", "Optional clamp height on the support columns (m).", requirement: Requirement.MayBeMissing);
        inputs.AddNumber("Heading", "Hd", "Optional clamp heading per support (deg); default mirrored toward the structure.", Access.Twig, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("Site", "Si", "Assembly site → Motus Assembly Plan.");

    protected override void Process(IDataAccess access)
    {
        var supports = TwigItems.Read<Point3d>(access, 0, out _);
        if (supports.Count == 0) return;
        var obstacles = TwigItems.Read<object>(access, 1, out _);
        var ground = TwigItems.Read<object>(access, 2, out _);
        var hasStock = access.GetItem(3, out Point3d stock);
        var hasClamp = access.GetItem(4, out double clamp);
        var headings = TwigItems.Read<double>(access, 5, out _);

        var objs = new List<CollisionObject>();
        for (var i = 0; i < obstacles.Count; i++)
        {
            var name = $"obstacle-{i}";
            var o = obstacles[i] switch
            {
                Mesh m => CollisionMeshBuilder.FromMesh(m, Plane.WorldXY, name),
                Brep b => CollisionMeshBuilder.FromBrep(b, Plane.WorldXY, name),
                Box x when x.IsValid => CollisionMeshBuilder.FromBrep(x.ToBrep(), Plane.WorldXY, name),
                Extrusion e => CollisionMeshBuilder.FromBrep(e.ToBrep(), Plane.WorldXY, name),
                Surface s => CollisionMeshBuilder.FromBrep(s.ToBrep(), Plane.WorldXY, name),
                _ => null
            };
            if (o is null) { access.AddWarning("Obstacle skipped", $"Obstacle {i}: not a Brep / Mesh / Box — skipped."); continue; }
            objs.Add(o);
        }
        var pads = ground.Select(g => g switch
            {
                GeometryBase gb => gb.GetBoundingBox(true),
                Box bx => bx.BoundingBox,
                _ => BoundingBox.Unset
            })
            .Where(b => b.IsValid).ToList();
        if (hasClamp && (!double.IsFinite(clamp) || clamp <= 0)) { access.AddError("Invalid clamp", "Clamp height must be positive."); return; }
        access.SetItem(0, new AssemblySite(supports, objs, pads, hasStock ? stock : null, hasClamp ? clamp : null, headings.Count > 0 ? headings : null));
    }
}
#endif
