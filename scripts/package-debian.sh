#!/bin/bash
set -eu
binary=${1:-build/changcad}
out=${2:-changcad_2.5.0_amd64.deb}
root=$(mktemp -d)
mkdir -p "$root"/{DEBIAN,usr/bin,usr/share/applications,usr/share/icons/hicolor/256x256/apps,usr/share/doc/changcad/examples}
cat > "$root/DEBIAN/control" <<'CONTROL'
Package: changcad
Version: 2.5.0
Architecture: amd64
Maintainer: ChangCAD project
Depends: libc6 (>= 2.38), libstdc++6 (>= 14), libgcc-s1, libx11-6, libgl1, libqt6widgets6 (>= 6.8), libqt6svg6 (>= 6.8), qt6-qpa-plugins, libocct-data-exchange-7.8, libocct-visualization-7.8, libocct-modeling-algorithms-7.8, libocct-modeling-data-7.8, libocct-foundation-7.8, libocct-ocaf-7.8, occt-misc
Description: ChangCAD desktop CAD for steel and curtain wall modelling
 Includes an example project, Thai notes, spreadsheet and IFC4 export.
CONTROL
install -m755 "$binary" "$root/usr/bin/changcad"
strip --strip-unneeded "$root/usr/bin/changcad"
install -m644 resources/logo256.png "$root/usr/share/icons/hicolor/256x256/apps/changcad.png"
install -m644 START-TH.md V2.5-TH.md THIRD-PARTY-NOTICES.txt resources/fonts/IBMPlex-OFL.txt "$root/usr/share/doc/changcad/"
mkdir -p "$root/usr/share/doc/changcad/docs"
install -m644 docs/*2.5.png "$root/usr/share/doc/changcad/docs/"
install -m644 examples/Facade* "$root/usr/share/doc/changcad/examples/"
cat > "$root/usr/share/applications/changcad.desktop" <<'DESKTOP'
[Desktop Entry]
Type=Application
Name=ChangCAD
Comment=Steel and curtain wall design
Exec=changcad %f
Icon=changcad
Categories=Graphics;Engineering;
Terminal=false
DESKTOP
chmod 755 "$root"
chmod -R a+rX "$root"
dpkg-deb --root-owner-group --build "$root" "$out"
