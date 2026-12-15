using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.GH;
using Motus.GH.Data;

namespace Motus.Gh2.Components.Model;

/// <summary>Motus Tool State: EndEffectorState from the Cap schema. GH1 picks Preset on a face dropdown; GH2 has a Preset input last.</summary>
[IoId("cd0c7c9c-01ea-4abb-b88e-62e6d8fc3293")]
public sealed class ToolStateComponent : MotusComponent
{
    public ToolStateComponent()
        : base("Motus Tool State",
            "Build end-effector parameter values from Motus Tool Cap schema (e.g. Robotiq jaw width).", "Model") { }

    public ToolStateComponent(IReader reader) : base(reader) { }

    protected override string IconName => "faders";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Tool", "Tl", "Motus Tool or Robot (uses Robot.Tool / bundled Cap schema).", Access.Item, Requirement.MayBeMissing);
        inputs.AddNumber("Width", "W", "Jaw width (m) when Preset=Custom; ignored otherwise.").Set(0.085);
        inputs.AddNumber("Speed", "Sp", "Grip speed ratio 0–1 (export hint).").Set(0.5);
        inputs.AddNumber("Force", "F", "Grip force ratio 0–1 (export hint).").Set(0.5);
        inputs.AddText("Preset", "Pre", "Open, Closed or Custom (GH1 face dropdown).").Set("Open");
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("State", "Ts", "End-effector state.");

    protected override void Process(IDataAccess access)
    {
        access.GetItem(0, out object? value);
        ToolDefinition? tool = null;
        switch (value)
        {
            case null:
                break;
            case ToolGoo toolGoo:
                tool = toolGoo.Value;
                break;
            case ToolDefinition definition:
                tool = definition;
                break;
            case RobotModelGoo robotGoo:
                robotGoo.EnsureBundledTool();
                tool = robotGoo.Tool;
                break;
            default:
                access.AddError("Invalid Tool", "Tool input must be a Motus Tool or Motus Robot.");
                return;
        }

        if (!ToolCapContract.TryResolveForToolState(tool, toolOrRobotWired: value is not null, out var caps, out var error, out var warning))
        {
            access.AddError("No Cap schema", error!);
            return;
        }
        if (warning is not null)
            access.AddWarning("Cap schema", warning);

        access.GetItem(1, out double width);
        access.GetItem(2, out double speed);
        access.GetItem(3, out double force);
        access.GetItem(4, out string? presetText);

        var openWidth = caps.Parameters.FirstOrDefault(p => string.Equals(p.Name, "width", StringComparison.Ordinal))?.Max ?? 0.085;
        var preset = NormalizePreset(presetText);
        width = preset switch
        {
            "Closed" => 0,
            "Open" => openWidth,
            _ => width
        };

        var values = new Dictionary<string, double>(StringComparer.Ordinal)
        {
            ["width"] = width,
            ["speed"] = speed,
            ["force"] = force
        };

        var state = caps.Clamp(new EndEffectorState(values));
        foreach (var err in caps.Validate(state))
            access.AddWarning("State out of range", err);

        access.SetItem(0, state);
    }

    private static string NormalizePreset(string? raw)
    {
        var t = (raw ?? "Open").Trim();
        if (t.Equals("Closed", StringComparison.OrdinalIgnoreCase)) return "Closed";
        if (t.Equals("Custom", StringComparison.OrdinalIgnoreCase)) return "Custom";
        return "Open";
    }
}
