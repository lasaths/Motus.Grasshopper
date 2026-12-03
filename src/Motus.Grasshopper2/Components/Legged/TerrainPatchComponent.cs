using Grasshopper2.Components;
using Grasshopper2.UI;
using GrasshopperIO;
using Motus.GH.Planning;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Legged;

/// <summary>Soft outdoor heightfield mesh for Motus Walk terrain (meters, Z-up).</summary>
[IoId("8ce8d29e-1221-4ab2-bbea-0251c97c95e9")]
public sealed class TerrainPatchComponent : MotusComponent
{
    public TerrainPatchComponent()
        : base("Motus Terrain Patch", "Outdoor-style heightfield mesh (m) for Motus Walk terrain: gentle hills.", "Legged", Rank.Obscure) { }

    public TerrainPatchComponent(IReader reader) : base(reader) { }

    protected override string IconName => "polygon";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddPoint("Origin", "O", "Patch center (m).").Set(new Point3d(0.22, 0, 0));
        inputs.AddNumber("SizeX", "Sx", "Full width X (m).").Set(1.2);
        inputs.AddNumber("SizeY", "Sy", "Full depth Y (m).").Set(1.0);
        inputs.AddNumber("Amp", "A", "Hill amplitude (m); keep below Walk Lift.").Set(0.01);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddMesh("Mesh", "M", "Outdoor ground mesh (m).");

    protected override void Process(IDataAccess access)
    {
        access.GetItem(0, out Point3d origin);
        access.GetItem(1, out double sx);
        access.GetItem(2, out double sy);
        access.GetItem(3, out double amp);
        if (!origin.IsValid || !double.IsFinite(sx) || !double.IsFinite(sy) || !double.IsFinite(amp))
        {
            access.AddError("Invalid input", "Origin / Size / Amp must be finite.");
            return;
        }

        access.SetItem(0, OutdoorTerrainMesh.Build(origin, sx, sy, amp));
    }
}
