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

/// <summary>
/// GH2 Motus Assembly Plan: plans inside Process on GH2's solver thread when Run is true. AssemblyPlanner has no
/// cancellation, so the token is only checked before and after the planner call (a running plan finishes, then is dropped).
/// </summary>
[IoId("a1320c12-ed63-4f55-a51a-b553a5e567a4")]
public sealed class AssemblyPlanComponent : MotusComponent
{
    public AssemblyPlanComponent()
        : base("Motus Assembly Plan", "Plan the robotic assembly of a structure on a site (Motus.Construction): pick, carry, place, walk; replay-checked for collisions. Runs in the background when Run is true. Planning / preview only.", "Assembly") { }

    public AssemblyPlanComponent(IReader reader) : base(reader) { }

    protected override string IconName => "flow-arrow";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Structure", "S", "From Motus Assembly Structure.");
        inputs.AddGeneric("Site", "Si", "From Motus Assembly Site.");
        inputs.AddText("Robot", "U", "Robot URDF: file path (relative to the .gh / repo) or URDF XML.");
        inputs.AddNumber("Margin", "Cm", "Clearance margin (m), 0–0.02.").Set(0.002);
        inputs.AddBoolean("Shipped", "Sh", "Use the embedded pre-computed plan when the input matches it (fast).").Set(false);
        inputs.AddBoolean("Run", "R", "Plan (in the background) when true.").Set(false);
        inputs.AddBoolean("Stability", "St", "Search the build order live, dropping partial frames that sag too far under self-weight and robot load.").Set(false);
        inputs.AddNumber("RobotMass", "Kg", "Robot mass (kg) clamped on the frame, for the stability check.").Set(AssemblyBracingCore.DefaultRobotMassKg);
        inputs.AddBoolean("Certified", "Cs", "Prove every robot move contact-free between samples, not only at them (slower).").Set(false);
        inputs.AddBoolean("Layer", "Ly", "Search the build order live with the planning layer (lazy reach checks, failure and dead-end memory).").Set(false);
        inputs.AddText("Log", "Lg", "Optional planning-layer outcome log file (JSONL, appended; relative to the .gh).", requirement: Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Plan", "P", "Assembly plan → Motus Assembly Preview.");
        outputs.AddText("Tasks", "T", "Task sequence.", Access.Twig);
        outputs.AddText("Verdict", "V", "Built members and collision verdict.");
        outputs.AddBoolean("CollisionFree", "Ok", "True when every member is built and the replay scan is collision-free.");
    }

    protected override void Process(IDataAccess access)
    {
        var token = access.Solution.Token;
        if (!access.GetItem(0, out object? sItem) || !access.GetItem(1, out object? siItem) || !access.GetItem(2, out string? urdf) || urdf is null) return;
        access.GetItem(3, out double margin); access.GetItem(4, out bool shipped); access.GetItem(5, out bool run);
        access.GetItem(6, out bool stability); access.GetItem(7, out double robotMass); access.GetItem(8, out bool certified);
        access.GetItem(9, out bool layer);
        var log = access.GetItem(10, out string? logText) ? logText ?? "" : "";
        if (sItem is not AssemblyStructure structure) { access.AddError("Missing structure", "S: wire Motus Assembly Structure."); return; }
        if (siItem is not AssemblySite site) { access.AddError("Missing site", "Si: wire Motus Assembly Site."); return; }

        AssemblyPlanRequest req;
        var warnings = new List<string>();
        try
        {
            var xml = LoadUrdf(urdf);
            req = AssemblyRhino.Request(structure, site, xml, margin, shipped, warnings);
            req = AssemblyRhino.WithOptions(req, stability, robotMass, certified, layer, LogPath(log));
        }
        catch (Exception ex) when (ex is ArgumentException or IOException or UnauthorizedAccessException)
        {
            access.AddError("Invalid input", ex.Message);
            return;
        }
        foreach (var w in warnings) access.AddRemark("Assembly", w);
        if (!run) { access.AddWarning("Not run", "Set Run to true to plan."); return; }

        AssemblyRun result;
        try
        {
            token.ThrowIfCancellationRequested();
            result = AssemblyRhino.Run(req);
        }
        catch (OperationCanceledException) { return; }
        catch (Exception ex) { access.AddError("Planner failed", "Planner failed: " + ex.Message); return; }
        if (token.IsCancellationRequested) return;

        foreach (var w in result.Warnings) access.AddRemark("Assembly", w);
        var ok = result.Plan.CollisionFree && result.BuiltCount == result.MemberCount;
        if (!ok) access.AddWarning("Verdict", result.Plan.Verdict);
        access.SetItem(0, result);
        access.SetTwig(1, Garden.TwigFromList(result.Plan.Build.Tasks.Select(t => t.Via is { } via ? $"{t.Identity} {t.Object} via {via}" : $"{t.Identity} {t.Object}").ToList()));
        access.SetItem(2, $"{result.BuiltCount}/{result.MemberCount} built, {result.Plan.Verdict}");
        access.SetItem(3, ok);
    }

    // Copies of the GH1 LogPath / LoadUrdf; the document folder comes from the GH2 document file.
    private string? LogPath(string log)
    {
        var t = log.Trim();
        if (t.Length == 0 || System.IO.Path.IsPathRooted(t)) return t.Length == 0 ? null : t;
        var file = Document?.File;
        var dir = file is { HasPath: true } ? System.IO.Path.GetDirectoryName(file.Path) : null;
        if (string.IsNullOrEmpty(dir)) throw new ArgumentException("Log: relative path needs a saved .gh (or give an absolute path).");
        return System.IO.Path.GetFullPath(System.IO.Path.Combine(dir, t));
    }

    private static string LoadUrdf(string urdf)
    {
        var t = urdf.Trim();
        if (t.StartsWith('<')) return t;
        var path = UrdfPathResolver.ResolveUrdfPath(t);
        if (!File.Exists(path)) throw new IOException($"Robot URDF not found: {t}");
        return File.ReadAllText(path);
    }
}
#endif
