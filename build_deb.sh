#!/usr/bin/env bash
# Build ublox-x20d_<version>_all.deb: the node plus the x20d_gps launcher.
set -euo pipefail
cd "$(dirname "$0")"

VERSION=$(awk '/^Version:/ {print $2}' packaging/DEBIAN/control)
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
STAGE=$TMP/ublox-x20d_${VERSION}_all
mkdir -p "$STAGE/DEBIAN" build

install -m 644 packaging/DEBIAN/control "$STAGE/DEBIAN/control"
install -D -m 644 x20d_node.py "$STAGE/opt/ublox_x20d/x20d_node.py"
install -D -m 755 packaging/x20d_gps "$STAGE/usr/bin/x20d_gps"

dpkg-deb --root-owner-group --build "$STAGE" "build/ublox-x20d_${VERSION}_all.deb"
echo "Built: build/ublox-x20d_${VERSION}_all.deb"
