using Motus.Geometry;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;
using Grasshopper.Kernel.Types;

namespace Motus.GH.Planning;

// GH1-only members of TerrainHeightRhino; the Grasshopper-free part is in TerrainHeightRhino.cs.
internal static partial class TerrainHeightRhino
{
    /// <summary>Pull Rhino geometry out of GH goos or ScriptVariables.</summary>
    public static void CollectFromGoos(IEnumerable<IGH_GeometricGoo?> goos, ICollection<object> dest)
    {
        foreach (var goo in goos)
        {
            if (goo is null) continue;
            switch (goo)
            {
                case GH_Mesh { Value: { IsValid: true } mesh }:
                    dest.Add(mesh.DuplicateMesh());
                    break;
                case GH_Brep { Value: { IsValid: true } brep }:
                    dest.Add(brep.DuplicateBrep());
                    break;
                case GH_Box boxGoo:
                    dest.Add(boxGoo.Value);
                    break;
                case GH_Surface { Value: { IsValid: true } srf }:
                    dest.Add(srf.Duplicate());
                    break;
                case GH_Extrusion { Value: { IsValid: true } ex }:
                    dest.Add(ex.Duplicate());
                    break;
                case GH_SubD { Value: { IsValid: true } subd }:
                    dest.Add(subd.Duplicate());
                    break;
                default:
                {
                    var sv = goo.ScriptVariable();
                    if (sv is not null)
                        dest.Add(sv);
                    break;
                }
            }
        }
    }
}
