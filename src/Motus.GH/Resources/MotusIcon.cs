using System.Collections.Concurrent;
using System.Diagnostics;
using System.Drawing;
using System.Reflection;

namespace Motus.GH.Resources;

/// <summary>
/// Motus brand palette (lime / emerald / dark teal / periwinkle / lavender / peach).
/// </summary>
internal static class MotusPalette
{
    /// <summary>Brand emerald — Model / primary accent. #00DB87</summary>
    public static readonly Color Model = Color.FromArgb(0x00, 0xDB, 0x87);

    /// <summary>Periwinkle — Plan. #787DFA</summary>
    public static readonly Color Plan = Color.FromArgb(0x78, 0x7D, 0xFA);

    /// <summary>Peach — Collision (board). #F7D3C2</summary>
    public static readonly Color Peach = Color.FromArgb(0xF7, 0xD3, 0xC2);

    /// <summary>Lavender — Preview (board). #CCB6F4</summary>
    public static readonly Color Lavender = Color.FromArgb(0xCC, 0xB6, 0xF4);

    /// <summary>Lime — Export / punch accent. #AFFC41</summary>
    public static readonly Color Export = Color.FromArgb(0xAF, 0xFC, 0x41);

    /// <summary>Dark teal — UI chrome / inactive rails. #0A2E33</summary>
    public static readonly Color Chrome = Color.FromArgb(0x0A, 0x2E, 0x33);

    /// <summary>Peach darkened toward chrome for 24×24 icon legibility on light GH canvas.</summary>
    public static readonly Color Collision = Mix(Peach, Chrome, 0.28f);

    /// <summary>Lavender darkened toward chrome for 24×24 icon legibility.</summary>
    public static readonly Color Preview = Mix(Lavender, Chrome, 0.22f);

    /// <summary>Emerald → periwinkle — Legged (walker) family.</summary>
    public static readonly Color Legged = Mix(Model, Plan, 0.45f);

    /// <summary>Emerald → chrome — Urdf authoring (quieter than Model).</summary>
    public static readonly Color Urdf = Mix(Model, Chrome, 0.35f);

    /// <summary>Soft emerald wash for dropdown menus.</summary>
    public static readonly Color MenuFill = Color.FromArgb(0xE6, 0xFB, 0xF2);

    public static Color Mix(Color a, Color b, float t)
    {
        t = Math.Clamp(t, 0f, 1f);
        return Color.FromArgb(
            (int)(a.R + (b.R - a.R) * t),
            (int)(a.G + (b.G - a.G) * t),
            (int)(a.B + (b.B - a.B) * t));
    }
}

internal static class MotusIcon
{
    private static readonly ConcurrentDictionary<string, Bitmap> Cache = new(StringComparer.OrdinalIgnoreCase);

    /// <summary>Phosphor icon tint per Grasshopper subcategory.</summary>
    public static Color SubcategoryColor(string subcategory) => subcategory switch
    {
        "Model" => MotusPalette.Model,           // #00DB87
        "Legged" => MotusPalette.Legged,         // emerald → periwinkle
        "Urdf" => MotusPalette.Urdf,             // quieter emerald
        "Plan" => MotusPalette.Plan,             // #787DFA
        "Collision" => MotusPalette.Collision,   // peach → chrome
        "Preview" => MotusPalette.Preview,       // lavender → chrome
        "Export" => MotusPalette.Export,         // #AFFC41
        "Assembly" => MotusPalette.Plan,         // Motus.Construction assembly planning
        _ => MotusPalette.Model,
    };

    /// <summary>24×24 Motus mark for the assembly and plug-in identity.</summary>
    public static Bitmap GetAssembly() => GetBrand("motus-assembly", 24);

    /// <summary>Native 16×16 Motus mark for the GH1 category ribbon.</summary>
    public static Bitmap GetCategoryTab() => GetBrand("motus-tab", 16);

    private static Bitmap GetBrand(string asset, int size) =>
        Cache.GetOrAdd($"brand:{asset}", _ =>
        {
            var resourceName = $"Motus.GH.Resources.brand.{asset}.png";
            try
            {
                using var stream = typeof(MotusIcon).Assembly.GetManifestResourceStream(resourceName);
                if (stream is not null)
                {
                    using var raw = new Bitmap(stream);
                    return new Bitmap(raw);
                }

                Debug.WriteLine($"[MotusIcon] Missing embedded brand resource '{resourceName}'.");
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"[MotusIcon] Failed to load '{resourceName}': {ex.Message}");
            }

            return new Bitmap(size, size, System.Drawing.Imaging.PixelFormat.Format32bppArgb);
        });

    public static Bitmap Get(string iconName, Color? tint = null)
    {
        var cacheKey = tint is { } c ? $"{iconName}:{c.ToArgb()}" : iconName;
        if (Cache.TryGetValue(cacheKey, out var cached)) return cached;

        var resourceName = $"Motus.GH.Resources.icons.{iconName}-duotone.png";
        try
        {
            using var stream = Assembly.GetExecutingAssembly().GetManifestResourceStream(resourceName);
            if (stream is null)
            {
                Debug.WriteLine($"[MotusIcon] Missing embedded icon resource '{resourceName}' — rendering blank.");
                return Placeholder(cacheKey);
            }

            using var raw = new Bitmap(stream);
            var bmp = tint is { } color ? Recolor(raw, color) : new Bitmap(raw);
            Cache[cacheKey] = bmp;
            return bmp;
        }
        catch (Exception ex)
        {
            // ponytail: Icon getters run during GHA registration — never throw into GH loader
            Debug.WriteLine($"[MotusIcon] Failed to load icon '{resourceName}': {ex.Message}");
            return Placeholder(cacheKey);
        }
    }

    private static Bitmap Placeholder(string cacheKey)
    {
        if (Cache.TryGetValue(cacheKey, out var cached)) return cached;
        var bmp = new Bitmap(24, 24, System.Drawing.Imaging.PixelFormat.Format32bppArgb);
        Cache[cacheKey] = bmp;
        return bmp;
    }

    private static Bitmap Recolor(Bitmap source, Color color)
    {
        var bmp = new Bitmap(source.Width, source.Height, System.Drawing.Imaging.PixelFormat.Format32bppArgb);
        for (var y = 0; y < source.Height; y++)
        for (var x = 0; x < source.Width; x++)
        {
            var px = source.GetPixel(x, y);
            bmp.SetPixel(x, y, px.A == 0 ? Color.Transparent : Color.FromArgb(px.A, color));
        }
        return bmp;
    }
}
