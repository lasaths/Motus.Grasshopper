using Motus.Core;
using Motus.Geometry;

namespace Motus.GH.Data;

/// <summary>GH2 copy of GH1 LeggedBodyGoo without GH_Goo: hip frames plus body height and radial metadata.</summary>
public sealed class LeggedBodyGoo
{
    public List<Frame> Value { get; }
    public IReadOnlyList<Frame> HipFrames => Value;
    public double BodyZ { get; }
    public int? N { get; }
    public double? BodyR { get; }

    public LeggedBodyGoo(IReadOnlyList<Frame> hips, double bodyZ, int? n = null, double? bodyR = null)
    {
        Value = hips as List<Frame> ?? hips.ToList();
        BodyZ = bodyZ;
        N = n;
        BodyR = bodyR;
    }

    public override string ToString() =>
        $"Body N={HipFrames.Count} Bz={BodyZ:F3}" +
        (BodyR is { } r ? $" Br={r:F3}" : "");
}

/// <summary>GH2 copy of GH1 LeggedMechanismGoo without GH_Goo: the mechanism plus its calibrated stance angles.</summary>
public sealed class LeggedMechanismGoo
{
    public LeggedMechanism Value { get; set; } = null!;
    public double HipStance { get; set; } = 7.5 * Math.PI / 180.0;
    public double FemurStance { get; set; } = 30.0 * Math.PI / 180.0;
    public double TibiaStance { get; set; } = -30.0 * Math.PI / 180.0;

    public LeggedMechanismGoo() { }
    public LeggedMechanismGoo(LeggedMechanism mechanism) => Value = mechanism;

    public override string ToString() => Value is null
        ? "Mech"
        : $"Mech N={Value.LegCount} drivers={Value.DriverCount} tip={Value.TipLegName}";
}
