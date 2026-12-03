using System.Collections.Concurrent;
using Grasshopper2.UI.Icon;
using Motus.GH.Resources;

namespace Motus.Gh2.Support;

/// <summary>
/// Interim GH2 icons: the GH1 duotone PNGs, tinted per section exactly as GH1 does (shared MotusIcon),
/// handed to GH2 through <see cref="AbstractIcon.FromBitmap"/>.
/// </summary>
// shortcut: bitmap icons do not follow GH2 skins; replace with .ghicon/SVG icons drawn per component.
internal static class MotusIcons
{
    private static readonly ConcurrentDictionary<string, IIcon?> Cache = new(StringComparer.OrdinalIgnoreCase);

    public static IIcon? Get(string iconName, string section) =>
        Cache.GetOrAdd($"{iconName}|{section}", _ => Load(iconName, section));

    private static IIcon? Load(string iconName, string section)
    {
        try
        {
            // Never throw from icon getters: GH2 calls them while registering the plug-in. MotusIcon caches the bitmap, so do not dispose it.
            var bitmap = MotusIcon.Get(iconName, MotusIcon.SubcategoryColor(section));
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
