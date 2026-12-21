#if MOTUS_CONSTRUCTION
using Grasshopper2.Components;
using Grasshopper2.Data;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.GH.Rhino;
using Motus.Gh2.Support;

namespace Motus.Gh2.Components.Assembly;

/// <summary>GH2 Motus Assembly Bracing: opt-in temporary joint support evaluation and subset optimisation.</summary>
[IoId("16fd3718-40db-4748-a7b7-3ac1c611883c")]
public sealed class AssemblyBracingComponent : MotusComponent
{
    public AssemblyBracingComponent()
        : base("Motus Assembly Bracing", "Evaluate or optimise opt-in temporary joint supports on a planned assembly motion (Motus.Construction). Surfaces both displacement screening and engineering limits.", "Assembly") { }

    public AssemblyBracingComponent(IReader reader) : base(reader) { }

    protected override string IconName => "temp-support";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Plan", "P", "From Motus Assembly Plan.");
        inputs.AddText("Nodes", "N", "Optional joint node names to brace (empty = unbraced baseline, or all permanent non-anchor joints when Optimise is true).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddNumber("Stiffness", "K", "Temporary prop stiffness (N/m).").Set(AssemblyBracingCore.DefaultStiffnessNPerM);
        inputs.AddText("ReleaseAfter", "Rl", "Optional placement member id after which each braced node is released (1:1 with Nodes; blank = retain until final release).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddNumber("RobotMass", "Kg", "Robot mass (kg) clamped on the frame.").Set(AssemblyBracingCore.DefaultRobotMassKg);
        inputs.AddNumber("MaxDeflection", "Md", "Displacement screen limit (m).").Set(AssemblyBracingCore.DefaultMaxDeflectionM);
        inputs.AddBoolean("Optimise", "Op", "Enumerate temporary-support subsets across permanent non-anchor joints at Stiffness.").Set(false);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddText("Nodes", "N", "Active or recommended braced joint node names.", Access.Twig);
        outputs.AddBoolean("PassesDisplacement", "Pd", "True when the displacement screen passes.");
        outputs.AddBoolean("PassesLimits", "Pl", "True when all other engineering limits (stress, shear, buckling, drift) pass.");
        outputs.AddNumber("WorstDeflection", "W", "Peak nodal translation across the motion (m).");
        outputs.AddText("LimitsNote", "Ln", "Engineering-limit failure note (empty when PassesLimits is true).");
        outputs.AddText("Summary", "Sm", "Human-readable bracing evaluation summary.");
        outputs.AddText("Reactions", "R", "Signed temporary-prop reaction summaries per braced joint.", Access.Twig);
        outputs.AddGeneric("Supports", "Ts", "TemporaryJointSupport entries (Motus.Construction).", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        var token = access.Solution.Token;
        if (!access.GetItem(0, out object? pItem)) return;
        if (pItem is not AssemblyRun run) { access.AddError("Missing plan", "P: wire Motus Assembly Plan."); return; }

        var nodes = access.GetTwig(1, out Twig<string>? nodeTwig) && nodeTwig is not null
            ? nodeTwig.NonNullItems.ToList() : new List<string>();
        access.GetItem(2, out double stiffness);
        var releases = access.GetTwig(3, out Twig<string>? releaseTwig) && releaseTwig is not null
            ? releaseTwig.NonNullItems.ToList() : new List<string>();
        access.GetItem(4, out double robotMass);
        access.GetItem(5, out double maxDeflection);
        access.GetItem(6, out bool optimise);

        AssemblyBracingResult result;
        try
        {
            token.ThrowIfCancellationRequested();
            result = AssemblyRhino.EvaluateBracing(run, nodes, stiffness, releases, robotMass, maxDeflection, optimise);
        }
        catch (OperationCanceledException) { return; }
        catch (Exception ex) when (ex is ArgumentException or InvalidOperationException or InvalidDataException)
        {
            access.AddError("Bracing evaluation failed", ex.Message);
            return;
        }
        if (token.IsCancellationRequested) return;

        foreach (var w in result.Warnings) access.AddWarning("Bracing", w);
        var eval = result.Evaluation;
        access.SetTwig(0, Garden.TwigFromList(eval.SupportedNodes.ToList()));
        access.SetItem(1, eval.PassesDisplacementScreen);
        access.SetItem(2, eval.PassesEngineeringLimits);
        access.SetItem(3, eval.WorstTranslationM);
        access.SetItem(4, eval.OtherLimitFailureNote ?? "");
        access.SetItem(5, result.Summary);
        access.SetTwig(6, Garden.TwigFromList(result.ReactionLines.ToList()));
        access.SetTwig(7, Garden.TwigFromList(result.Supports.Cast<object>().ToList()));
    }
}
#endif
