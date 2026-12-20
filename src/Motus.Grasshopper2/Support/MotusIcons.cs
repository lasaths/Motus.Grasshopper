using System.Collections.Concurrent;
using Grasshopper2.UI.Icon;
using Motus.GH.Resources;

namespace Motus.Gh2.Support;

/// <summary>
/// GH2 plug-in branding and section-tinted component art, using the same artwork as GH1
/// through <see cref="AbstractIcon.FromBitmap"/>.
/// </summary>
// shortcut: bitmap icons do not follow GH2 skins; replace with .ghicon/SVG icons drawn per component.
internal static class MotusIcons
{
    private static readonly ConcurrentDictionary<string, IIcon?> Cache = new(StringComparer.OrdinalIgnoreCase);

    public static IIcon? Get(string iconName, string section) =>
        Cache.GetOrAdd($"component:{iconName}|{section}", _ => Load(() => MotusIcon.Get(iconName, MotusIcon.SubcategoryColor(section))));

    public static IIcon? GetBrand() => Cache.GetOrAdd("brand:motus", _ => Load(MotusIcon.GetAssembly));

    private static IIcon? Load(Func<System.Drawing.Bitmap> getBitmap)
    {
        try
        {
            // Never throw from icon getters: GH2 calls them while registering the plug-in. MotusIcon caches the bitmap, so do not dispose it.
            var bitmap = getBitmap();
            // The bitmap may read its stream lazily, so the stream is never disposed.
            var png = new MemoryStream();
            bitmap.Save(png, System.Drawing.Imaging.ImageFormat.Png);
            png.Position = 0;
            return AbstractIcon.FromBitmap(new Eto.Drawing.Bitmap(png));
        }
        catch
        {
            return null;
        }
    }
}
