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

[IoId("a53efc99-ffe9-40f8-86fb-cac5ae68aab6")]
public sealed class AssemblyStructureComponent : MotusComponent
{
    public AssemblyStructureComponent()
        : base("Motus Assembly Structure", "Structure to assemble from member lines (m). List order = default build order; member id = start node + end node name.", "Assembly") { }

    public AssemblyStructureComponent(IReader reader) : base(reader) { }

    protected override string IconName => "line-segments";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddLine("Members", "M", "Member lines node to node (m).", Access.Twig);
        inputs.AddPoint("Nodes", "N", "Optional node points (default: line end points).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddText("Names", "Nm", "Optional node names, one per node (default N0, N1, …).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddNumber("Lengths", "L", "Optional cane length per member (m); default node distance − 2 node gaps.", Access.Twig, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Structure", "S", "Assembly structure → Motus Assembly Plan.");
        outputs.AddText("Ids", "Id", "Member ids in build order.", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        var lines = TwigItems.Read<Line>(access, 0, out _);
        if (lines.Count == 0) return;
        try
        {
            var s = AssemblyRhino.Structure(lines, TwigItems.Read<Point3d>(access, 1, out _),
                TwigItems.Read<string>(access, 2, out _), TwigItems.Read<double>(access, 3, out _));
            access.SetItem(0, s);
            access.SetTwig(1, Garden.TwigFromList(s.Definition.Members.Select(m => m.Id).ToList()));
        }
        catch (ArgumentException ex) { access.AddError("Invalid structure", ex.Message); }
    }
}
#endif
