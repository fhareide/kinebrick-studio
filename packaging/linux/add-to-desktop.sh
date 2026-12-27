#!/bin/sh
# Adds Kinebrick Studio to your applications menu and offers it for .ldr and .mpd files. For your
# user only, no root. Run it again after moving this folder; `--remove` takes it all away.
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
share="${XDG_DATA_HOME:-$HOME/.local/share}"
entry="$share/applications/kinebrick-studio.desktop"
types="$share/mime/packages/kinebrick-studio.xml"
icon="$share/icons/hicolor/256x256/apps/kinebrick-studio.png"

refresh() {
  if command -v update-mime-database >/dev/null; then update-mime-database "$share/mime"; fi
  if command -v update-desktop-database >/dev/null; then update-desktop-database "$share/applications"; fi
}

mkdir -p "$share/applications" "$share/mime/packages" "$(dirname "$icon")"
if [ "${1:-}" = --remove ]; then
  rm -f "$entry" "$types" "$icon"
  refresh
  echo "Removed."
  exit 0
fi

cp "$here/kinebrick-studio.png" "$icon"
# In a quoted Exec argument " ` $ and \ are escaped, and every \ once more as the file is read.
exe=$(printf %s "$here/kinebrick-studio" | sed 's/[\\"`$]/\\\\&/g; s/%/%%/g')
cat > "$entry" <<END
[Desktop Entry]
Type=Application
Name=Kinebrick Studio
Comment=Build and simulate LEGO Technic models
Exec="$exe" %f
Icon=kinebrick-studio
Categories=Graphics;3DGraphics;
MimeType=application/x-ldraw;application/x-multi-part-ldraw;
END
cat > "$types" <<'END'
<?xml version="1.0" encoding="UTF-8"?>
<mime-info xmlns="http://www.freedesktop.org/standards/shared-mime-info">
  <mime-type type="application/x-ldraw">
    <comment>LDraw model</comment>
    <sub-class-of type="text/plain"/>
    <glob pattern="*.ldr"/>
  </mime-type>
  <mime-type type="application/x-multi-part-ldraw">
    <comment>LDraw multi-part model</comment>
    <sub-class-of type="text/plain"/>
    <!-- Above the DASH video playlists that share the extension. -->
    <glob pattern="*.mpd" weight="60"/>
  </mime-type>
</mime-info>
END
refresh
echo "Added. To make it the default: xdg-mime default kinebrick-studio.desktop application/x-ldraw application/x-multi-part-ldraw"
