#!/bin/sh
# Build lme2510-dtmb-dkms .deb and .rpm packages.
# usage: packaging/build-packages.sh [VERSION] [OUTDIR]
set -eu

ROOT="$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)"
VERSION="${1:-$(cat "$ROOT/VERSION")}"
VERSION="${VERSION#v}"
OUT="${2:-$ROOT/dist}"
NAME=lme2510-dtmb
PKG=lme2510-dtmb-dkms
HOMEPAGE="https://github.com/${GITHUB_REPOSITORY:-lme2510-dtmb/lme2510-dtmb}"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
mkdir -p "$OUT"

stage() {
    dest="$1"
    src_dir="$dest/usr/src/$NAME-$VERSION"
    install -d "$src_dir" "$dest/etc/modprobe.d" "$dest/usr/share/doc/$PKG"
    install -m 0644 "$ROOT/src/lme2510_dtmb.c" "$ROOT/src/lgs8gxx.h" "$ROOT/src/Makefile" "$src_dir/"
    sed "s/@VERSION@/$VERSION/" "$ROOT/src/dkms.conf" > "$src_dir/dkms.conf"
    printf '%s\n' "$VERSION" > "$src_dir/VERSION"
    install -m 0644 "$ROOT/packaging/common/lme2510-dtmb.conf" "$dest/etc/modprobe.d/lme2510-dtmb.conf"
    install -m 0644 "$ROOT/README.md" "$ROOT/LICENSE" "$dest/usr/share/doc/$PKG/"
}

# ---------- .deb ----------
DEB="$WORK/deb"
stage "$DEB"
install -d "$DEB/DEBIAN"
sed -e "s/@VERSION@/$VERSION/" -e "s|@HOMEPAGE@|$HOMEPAGE|" "$ROOT/packaging/deb/control" > "$DEB/DEBIAN/control"
for s in postinst prerm; do
    sed -e "s/@VERSION@/$VERSION/" "$ROOT/packaging/deb/$s" > "$DEB/DEBIAN/$s"
    chmod 0755 "$DEB/DEBIAN/$s"
done
echo /etc/modprobe.d/lme2510-dtmb.conf > "$DEB/DEBIAN/conffiles"
dpkg-deb --root-owner-group --build "$DEB" "$OUT/${PKG}_${VERSION}_all.deb"

# ---------- .rpm ----------
RPMTOP="$WORK/rpm"
install -d "$RPMTOP/BUILD" "$RPMTOP/RPMS" "$RPMTOP/SPECS" "$RPMTOP/SOURCES" "$RPMTOP/SRPMS"
stage "$RPMTOP/stage"
# RPM Version may not contain '-'; '~' keeps pre-release sorting.
RPM_VERSION="$(printf '%s' "$VERSION" | tr '-' '~')"
rpmbuild -bb "$ROOT/packaging/rpm/lme2510-dtmb-dkms.spec" \
    --define "_topdir $RPMTOP" \
    --define "pkgversion $RPM_VERSION" \
    --define "srcversion $VERSION" \
    --define "homepage $HOMEPAGE" \
    --define "stagedir $RPMTOP/stage" \
    --define "_build_id_links none"
find "$RPMTOP/RPMS" -name '*.rpm' -exec cp {} "$OUT/" \;

ls -l "$OUT"
