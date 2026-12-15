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

[IoId("60f83ab2-b4b7-4952-b4cb-3d6fba0506db")]
public sealed class AssemblyPreviewComponent : MotusComponent
{
    public AssemblyPreviewComponent()
        : base("Motus Assembly Preview", "Assembly plan at time t (0..1): robot part meshes, placed canes, the active cane (held or on the stock) and the task label.", "Assembly") { }

    public AssemblyPreviewComponent(IReader reader) : base(reader) { }

    protected override string IconName => "eye";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Plan", "P", "From Motus Assembly Plan.");
        inputs.AddNumber("Time", "t", "Normalised time 0..1.").Set(0.0);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddMesh("Robot", "R", "Robot part meshes at t.", Access.Twig);
        outputs.AddMesh("Placed", "C", "Placed canes at t.", Access.Twig);
        outputs.AddMesh("Active", "A", "Active cane at t (held, or on the stock).", Access.Twig);
        outputs.AddText("Task", "L", "Task label at t.");
        outputs.AddBoolean("Holding", "H", "True while the robot holds a cane.");
    }

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(0, out object? item)) return;
        access.GetItem(1, out double t);
        if (item is not AssemblyRun run) { access.AddError("Missing plan", "P: wire Motus Assembly Plan."); return; }
        if (!double.IsFinite(t)) { access.AddError("Invalid time", "t must be finite."); return; }
        var f = AssemblyRhino.FrameAt(run, t);
        if (f is null) { access.AddWarning("No motion", "Plan has no motion."); return; }
        access.SetTwig(0, Garden.TwigFromList(f.Robot.Select(p => AssemblyRhino.PartMesh(p.Part, p.World)).OfType<Mesh>().ToList()));
        access.SetTwig(1, Garden.TwigFromList(f.Canes.Where(c => c.Name != BambooIcdCell.Strut).Select(c => AssemblyRhino.CaneMesh(c.World, c.Length)).ToList()));
        access.SetTwig(2, Garden.TwigFromList(f.Canes.Where(c => c.Name == BambooIcdCell.Strut).Select(c => AssemblyRhino.CaneMesh(c.World, c.Length)).ToList()));
        access.SetItem(3, f.Label);
        access.SetItem(4, f.Holding);
    }
}
#endif
