using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.GH;

namespace Motus.Gh2.Components.Export;

[IoId("6d125dd0-7861-49b8-b46e-fc05709dd2d3")]
public sealed class ExportComponent : MotusComponent
{
    public ExportComponent() : base("Motus Export", "Serialize a trajectory to JSON and CSV.", "Export") { }

    public ExportComponent(IReader reader) : base(reader) { }

    protected override string IconName => "export";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Trajectory", "Tr", "Motus trajectory (list concatenates sequential goals).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddBoolean("Retime", "R", "Apply trajectory retiming before export.").Set(true);
        inputs.AddBoolean("Validate", "V", "Validate limits/velocity after retiming.").Set(false);
        inputs.AddText("Retimer", "Rt", "Retimer algorithm when Retime=true: TotgLite (default), Totg, SegmentTrapezoid, or Bottleneck.").Set("TotgLite");
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddText("Json", "J", "Trajectory as JSON.");
        outputs.AddText("Csv", "C", "Trajectory as CSV.");
        outputs.AddText("Validation", "Val", "Validation summary when Validate=true.");
        outputs.AddGeneric("Prepared Trajectory", "Tr", "Trajectory on the exported clock, including retimed attachment events; wire to Preview or Waypoints.");
    }

    protected override void Process(IDataAccess access)
    {
        if (!TrajectoryMerge.TryResolve(access, 0, warn: true, out var trajGoo, TrajectoryMerge.Use.Handoff)) return;
        var t = trajGoo.Value;
        if (t.AttachSpans.Count == 0 && trajGoo.AttachSpans is { Count: > 0 } legacySpans)
            t = new Trajectory(t.Robot, t.Points, legacySpans.Select(s =>
                new AttachTimeSpan(s.StartSeconds, s.EndSeconds, s.Bodies, s.ReleaseWorldPose)).ToArray());
        var ctx = trajGoo.Context();
        access.GetItem(1, out bool retime);
        access.GetItem(2, out bool validate);
        access.GetItem(3, out string? retimerText);
        if (!TryParseRetimer(retimerText ?? "TotgLite", out var retimerAlgorithm))
        {
            access.AddError("Unknown retimer", $"Unknown Retimer '{retimerText}'. Use TotgLite, Totg, SegmentTrapezoid, or Bottleneck.");
            return;
        }

        var axisCount = t.Robot.Preset.AxisCount;
        var treeDrivers = ctx.Tree?.DriverCount ?? 0;
        var tipPathOnly = treeDrivers > axisCount || ctx.TreeDriverHome is not null;
        foreach (var warning in FamilyHandoffWarnings.ForExport(t.Robot.Preset, treeDrivers, tipPathOnly, hasStewartContext: ctx.Stewart is not null))
            access.AddWarning("Handoff", warning);

        var result = TrajectoryExport.Export(t, new TrajectoryExportOptions
        {
            Retime = retime,
            Validate = validate,
            Retimer = retime ? new TrajectoryRetimerOptions { Algorithm = retimerAlgorithm } : null,
            SessionToolFrame = ctx.Tool,
            ToolCapabilities = trajGoo.ToolCapabilitiesSnapshot,
            Diagnostics = trajGoo.DiagnosticsSnapshot,
            Provenance = trajGoo.ProvenanceSnapshot
        });
        var accepted = TrajectoryHandoffPolicy.TryAcceptExport(validate, result.Validation, out var summary);
        access.SetItem(2, summary);
        if (!accepted)
        {
            access.AddError("Export blocked", summary);
            return;
        }
        access.SetItem(0, result.Json);
        access.SetItem(1, result.Csv);
        access.SetItem(3, trajGoo.WithTrajectory(result.Trajectory));
    }

    // Copy of the private GH1 MotusExportComponent.TryParseRetimer.
    private static bool TryParseRetimer(string text, out RetimerAlgorithm algorithm)
    {
        text = string.IsNullOrWhiteSpace(text) ? "TotgLite" : text.Trim();
        if (Enum.TryParse(text, ignoreCase: true, out algorithm))
            return true;
        if (string.Equals(text.Replace("-", "", StringComparison.Ordinal), "TotgLite", StringComparison.OrdinalIgnoreCase))
        {
            algorithm = RetimerAlgorithm.TotgLite;
            return true;
        }
        return false;
    }
}
