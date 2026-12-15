using Grasshopper2.Components;

namespace Motus.Gh2.Support;

internal static class TwigItems
{
    /// <summary>Items of type <typeparamref name="T"/> from a twig input; nulls are ignored, other types are counted.</summary>
    public static List<T> Read<T>(IDataAccess access, int index, out int skipped)
    {
        var items = new List<T>();
        skipped = 0;
        if (!access.GetITwig(index, out var twig) || twig is null) return items;
        for (var i = 0; i < twig.LeafCount; i++)
        {
            if (twig.NullAt(i)) continue;
            if (twig.ItemAt(i) is T item) items.Add(item);
            else skipped++;
        }
        return items;
    }
}
