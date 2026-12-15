using Grasshopper2.Components;
using Grasshopper2.Data;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Gh2.Support;
using Motus.GH.Rhino;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Preview;

[IoId("bbd18bcd-84dc-4aba-a51e-d6cf59f30c69")]
public sealed class ReachSamplesComponent : MotusComponent
{
    private const int DefaultCount = 512;
    private const int MaxCount = 512;

    public ReachSamplesComponent()
        : base("Motus Reach Samples", "Sample TCP points inside joint limits (capped, stratified). Overlay on structure geometry in Rhino.", "Preview", 1) { }

    public ReachSamplesComponent(IReader reader) : base(reader) { }

    protected override string IconName => "circles-three-plus";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Robot", "Rb", "Motus Robot (Serial Chain or URDF).", Access.Item, Requirement.MayBeMissing);
        inputs.AddInteger("Count", "N", $"Max TCP samples (default {DefaultCount}, max {MaxCount}).").Set(DefaultCount);
        inputs.AddInteger("Seed", "Seed", "Deterministic sample seed (same seed gives the same reach cloud).").Set(0);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddPoint("Points", "Pts", "Sampled selected TCP points in world coordinates (includes Base and Tool); not a reachability guarantee.", Access.Twig);

    protected override void Process(IDataAccess access)
    {
        var goo = RobotPreview.Read(access, 0);
        if (goo is null)
        {
            access.AddRemark("No robot", "Wire a Motus Robot (Rb).");
            return;
        }

        access.GetItem(1, out int count);
        count = Math.Clamp(count, 0, MaxCount);
        if (count == 0)
        {
            access.SetTwig(0, Garden.TwigFromList(new List<Point3d>()));
            return;
        }

        try
        {
            goo.EnsureChainFromPath();
            if (goo.Chain is not { } chain)
                throw new ArgumentException("Reach requires a serial tip chain. Use a serial Robot or Robot From Description.");
            access.GetItem(2, out int seed);
            var frames = SerialReachSamples.Sample(goo.EffectiveModel(), chain, count, seed);
            access.SetTwig(0, Garden.TwigFromList(frames.Select(f => new Point3d(f.X, f.Y, f.Z)).ToList()));
        }
        catch (Exception ex)
        {
            access.AddError("Reach failed", ex.Message);
        }
    }
}
