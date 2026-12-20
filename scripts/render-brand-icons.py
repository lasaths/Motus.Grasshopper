#!/usr/bin/env python3
"""Regenerate Motus branding from resources/brand/motus-05b.svg (Inkscape + Pillow)."""
from pathlib import Path
from subprocess import run
from tempfile import TemporaryDirectory

from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "resources/brand/motus-05b.svg"
HOST = ROOT / "src/Motus.GH/Resources/brand"


def main():
    with TemporaryDirectory() as temp:
        rendered = Path(temp) / "motus.png"
        run(
            ["inkscape", str(SOURCE), "--export-width=1536", f"--export-filename={rendered}"],
            check=True,
        )
        with Image.open(rendered) as image:
            mask = image.convert("RGBA").getchannel("A")
            mask = mask.crop(mask.getbbox())

    def icon(size, width):
        # Supersample the tile and fit the unmodified silhouette inside the slot.
        scale = 8
        edge = size * scale
        width *= scale
        img = Image.new("RGBA", (edge, edge))
        ImageDraw.Draw(img).rounded_rectangle(
            (0, 0, edge - 1, edge - 1), radius=edge // 5, fill="#2F36DD"
        )
        mark = Image.new("RGBA", (width, round(width * mask.height / mask.width)), "#F3F5ED")
        mark.putalpha(mask.resize(mark.size, Image.Resampling.LANCZOS))
        placement = ((edge - mark.width) // 2, (edge - mark.height) // 2)
        img.alpha_composite(mark, placement)
        return img.resize((size, size), Image.Resampling.LANCZOS)

    # Keep the README artwork legible in both GitHub color modes.
    SOURCE.with_name("motus-05b-reverse.svg").write_bytes(
        SOURCE.read_bytes().replace(b'fill="#2F36DD"', b'fill="#F3F5ED"')
    )

    # The GH1 ribbon needs the filled mark only, not a package tile.
    ribbon_width = 14
    ribbon_height = round(ribbon_width * mask.height / mask.width)
    ribbon_alpha = Image.new("L", (16, 16))
    ribbon_alpha.paste(
        mask.resize((ribbon_width, ribbon_height), Image.Resampling.LANCZOS),
        ((16 - ribbon_width) // 2, (16 - ribbon_height + 1) // 2),
    )
    ribbon = Image.new("RGBA", ribbon_alpha.size, "#6972EE")
    ribbon.putalpha(ribbon_alpha)
    ribbon.save(HOST / "motus-tab.png", optimize=True)

    # Fill the remaining application icon slots with their existing cobalt tiles.
    icon(24, 22).save(HOST / "motus-assembly.png", optimize=True)
    icon(64, 46).save(ROOT / "packaging/yak/icon.png", optimize=True)
    sizes = [16, 24, 32, 48, 64, 128, 256]
    # Give Pillow the separately rendered resolutions so each is laid out at its intended size.
    frames = [icon(n, round(n * 0.72)) for n in sizes]
    frames[-1].save(
        HOST / "motus-rhino.ico",
        sizes=[(n, n) for n in sizes],
        append_images=frames[:-1],
    )


if __name__ == "__main__":
    main()
