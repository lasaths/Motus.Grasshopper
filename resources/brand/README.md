# Motus 05B mark

`motus-05b.svg` is the canonical vector. The white SVG is the same silhouette for dark README rendering. GH1 uses dedicated 16 px (category tab) and 24 px (assembly) cobalt tiles for visibility on light and dark host chrome; GH2 shares the 24 px plug-in icon and embeds a multi-size ICO for Rhino. The Yak manifest points to the cobalt-tile 64 px PNG. Component and parameter pictograms keep their existing meanings and colors.

To regenerate the derived art, use `python3 scripts/render-brand-icons.py` from the repository root with Inkscape and Pillow installed. Neither is required to build the plug-ins or stage the package.
