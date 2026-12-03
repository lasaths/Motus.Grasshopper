using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Geometry;
using Motus.Presets;

namespace Motus.Gh2.Components.Export;

/// <summary>
/// Write a <see cref="RobotDescription"/> with Motus.NET UrdfWriter. GH1 has a Write button on the component;
/// GH2 has a Write input instead (wire a Button), so the file is written on each solve while Write is true.
/// </summary>
[IoId("646c6e06-409f-45ab-ad02-bcd5d69cdb36")]
public sealed class ExportUrdfComponent : MotusComponent
{
    public ExportUrdfComponent()
        : base("Motus Export URDF", "Write a Motus RobotDescription to a .urdf file (Motus.NET UrdfWriter).", "Export", slot: 1) { }

    public ExportUrdfComponent(IReader reader) : base(reader) { }

    protected override string IconName => "export";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Description", "D", "RobotDescription from Motus Urdf Assemble / Attach.", Access.Item, Requirement.MayBeMissing);
        inputs.AddText("Folder", "F", "Output folder for the .urdf (+ meshes/).", Access.Item, Requirement.MayBeMissing);
        inputs.AddText("Name", "N", "Optional file name override (defaults to description name).", Access.Item, Requirement.MayBeMissing);
        inputs.AddBoolean("Write", "W", "Write the file while true (wire a Button).").Set(false);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddText("Path", "P", "Path of the written .urdf file (set after Write).");
        outputs.AddText("Status", "Msg", "Status message.");
    }

    protected override void Process(IDataAccess access)
    {
        access.GetItem(0, out object? value);
        access.GetItem(1, out string? folder);
        access.GetItem(2, out string? name);
        access.GetItem(3, out bool write);

        if (!write)
        {
            access.SetItem(1, "Set Write to true to export URDF.");
            return;
        }
        if (value is not RobotDescription description)
        {
            const string status = "Wire a RobotDescription (Motus Urdf Assemble / Attach).";
            access.AddWarning("Description required", status);
            access.SetItem(1, status);
            return;
        }
        if (string.IsNullOrWhiteSpace(folder))
        {
            const string status = "Set an output Folder.";
            access.AddWarning("Folder required", status);
            access.SetItem(1, status);
            return;
        }

        try
        {
            var fileName = string.IsNullOrWhiteSpace(name) ? null : name.Trim();
            var path = UrdfWriter.Write(description, folder.Trim(), fileName, writeMeshes: true);
            access.SetItem(0, path);
            access.SetItem(1, $"Wrote {description.Links.Count} links / {description.Joints.Count} joints -> {path}");
        }
        catch (Exception ex)
        {
            access.AddError("Export failed", ex.Message);
            access.SetItem(1, ex.Message);
        }
    }
}
