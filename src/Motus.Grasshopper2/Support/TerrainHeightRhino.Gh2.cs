using Rhino.Geometry;

namespace Motus.GH.Planning;

// GH2 half of the GH1 TerrainHeightRhino partial: GH2 inputs carry raw Rhino geometry, not goo.
internal static partial class TerrainHeightRhino
{
    /// <summary>Copy the terrain geometry TryCreate understands (Mesh, Brep, Box, Surface, Extrusion, SubD).</summary>
    public static void CollectFromObjects(IEnumerable<object?> values, ICollection<object> dest)
    {
        foreach (var value in values)
        {
            switch (value)
            {
                case Mesh { IsValid: true } mesh:
                    dest.Add(mesh.DuplicateMesh());
                    break;
                case Brep { IsValid: true } brep:
                    dest.Add(brep.DuplicateBrep());
                    break;
                case Box box:
                    dest.Add(box);
                    break;
                case Extrusion { IsValid: true } ex:
                    dest.Add(ex.Duplicate());
                    break;
                case Surface { IsValid: true } srf:
                    dest.Add(srf.Duplicate());
                    break;
                case SubD { IsValid: true } subd:
                    dest.Add(subd.Duplicate());
                    break;
                case not null:
                    dest.Add(value);
                    break;
            }
        }
    }
}
