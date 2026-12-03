using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Gh2.Support;
using Motus.GH.Data;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Legged;

[IoId("2bd85ec0-cc7e-4538-a2ce-569f02297d59")]
public sealed class BodyComponent : MotusComponent
{
    public BodyComponent()
        : base("Motus Body", "Radial hips (N, BodyR, BodyZ) or custom hip origins → Body for Motus Mechanism.", "Legged") { }

    public BodyComponent(IReader reader) : base(reader) { }

    protected override string IconName => "polygon";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddInteger("N", "N", "Radial hip count (ignored when Hip Origins wired).").Set(6);
        inputs.AddNumber("BodyR", "Br", "Radial body radius to hip (m).").Set(0.06);
        inputs.AddNumber("BodyZ", "Bz", "Body / hip height clearance (m).").Set(0.07);
        inputs.AddPlane("Hip Origins", "Pl", "Plane origins only, in body coordinates (m); orientation is not used.", Access.Twig, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("Body", "Bdy", "Hip frames → Motus Mechanism.");

    protected override void Process(IDataAccess access)
    {
        access.GetItem(0, out int n);
        access.GetItem(1, out double br);
        access.GetItem(2, out double bz);
        var planes = TwigItems.Read<Plane>(access, 3, out _);

        if (!double.IsFinite(bz) || bz < 0)
        {
            access.AddError("Invalid BodyZ", "BodyZ must be finite and ≥ 0 (m).");
            return;
        }

        try
        {
            List<Frame> hips;
            int? metaN = null;
            double? metaR = null;

            if (planes.Any(pl => !pl.IsValid)) throw new ArgumentException("Hip origins contain an invalid plane.");
            if (planes.Count == 1) throw new ArgumentException("Supply at least two hip origins, or leave empty for radial hips.");
            if (planes.Any(pl => pl.XAxis != Vector3d.XAxis || pl.YAxis != Vector3d.YAxis))
                access.AddRemark("Positions only", "Hip Origins uses positions only; plane rotations are ignored.");
            if (planes.Count >= 2)
            {
                hips = planes.Select(pl => new Frame(pl.OriginX, pl.OriginY, pl.OriginZ)).ToList();
                if (bz < 1e-12)
                {
                    bz = hips.Average(h => h.Z);
                    access.AddRemark("BodyZ derived", $"BodyZ is ~0 — auto-derived from average hip height ({bz:F3} m) for body clearance.");
                }
            }
            else
            {
                if (n < 2)
                {
                    access.AddError("Invalid N", "N must be ≥ 2 (or wire ≥ 2 hip Planes).");
                    return;
                }
                if (!double.IsFinite(br) || br <= 0)
                {
                    access.AddError("Invalid BodyR", "BodyR must be finite and > 0 (m).");
                    return;
                }

                hips = new List<Frame>(n);
                for (var i = 0; i < n; i++)
                {
                    var yaw = i * (2.0 * Math.PI / n);
                    hips.Add(new Frame(br * Math.Cos(yaw), br * Math.Sin(yaw), bz));
                }
                metaN = n;
                metaR = br;
            }

            access.SetItem(0, new LeggedBodyGoo(hips, bz, metaN, metaR));
        }
        catch (Exception ex)
        {
            access.AddError("Body failed", ex.Message);
        }
    }
}
