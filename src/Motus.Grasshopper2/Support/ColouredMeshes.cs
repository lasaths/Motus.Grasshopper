using System.Drawing;
using Grasshopper2.Components;
using Grasshopper2.Data;
using Grasshopper2.Data.Meta;
using Rhino.Geometry;

namespace Motus.Gh2.Support;

internal static class ColouredMeshes
{
    /// <summary>
    /// Meshes on a twig output, each carrying its GH1 preview colour as Display.Colour meta data (GH1 drew them
    /// itself with these colours). Meshes without a colour get none.
    /// </summary>
    public static void Set(IDataAccess access, int index, IReadOnlyList<Mesh> meshes, IReadOnlyList<Color> colours)
    {
        var meta = new MetaData[meshes.Count];
        for (var i = 0; i < meshes.Count; i++)
        {
            meta[i] = i < colours.Count
                ? MetaData.Empty.Add(StandardNames.Display.Colour,
                    Eto.Drawing.Color.FromArgb(colours[i].R, colours[i].G, colours[i].B, colours[i].A))
                : MetaData.Empty;
        }
        access.SetTwig(index, Garden.TwigFromList(meshes, meta));
    }
}
