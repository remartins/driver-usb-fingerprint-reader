#!/usr/bin/env bash
set -euo pipefail
umask 022

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PKG_NAME="libfprint-2-tod-cs9711"
PKG_VER="0.1.0"
ARCH="amd64"
STAGE="${ROOT_DIR}/target/deb/${PKG_NAME}_${PKG_VER}_${ARCH}"
OUT_DEB="${ROOT_DIR}/target/deb/${PKG_NAME}_${PKG_VER}_${ARCH}.deb"

echo "[1/4] Compilando workspace Rust em release..."
cargo build --release --manifest-path "${ROOT_DIR}/Cargo.toml"

echo "[2/4] Compilando plugin libfprint-2-tod-1..."
make -C "${ROOT_DIR}/tod-plugin" clean all

echo "[3/4] Montando estrutura do pacote Debian..."
rm -rf "${STAGE}"
mkdir -p -m 0755 \
    "${STAGE}/DEBIAN" \
    "${STAGE}/usr" \
    "${STAGE}/usr/bin" \
    "${STAGE}/usr/lib" \
    "${STAGE}/usr/lib/x86_64-linux-gnu" \
    "${STAGE}/usr/lib/x86_64-linux-gnu/libfprint-2" \
    "${STAGE}/usr/lib/x86_64-linux-gnu/libfprint-2/tod-1" \
    "${STAGE}/lib" \
    "${STAGE}/lib/udev" \
    "${STAGE}/lib/udev/rules.d" \
    "${STAGE}/usr/share" \
    "${STAGE}/usr/share/doc" \
    "${STAGE}/usr/share/doc/${PKG_NAME}"

install -m 0755 "${ROOT_DIR}/target/release/cs9711ctl" "${STAGE}/usr/bin/cs9711ctl"
install -m 0755 "${ROOT_DIR}/tod-plugin/libfprint-2-tod-cs9711.so" \
    "${STAGE}/usr/lib/x86_64-linux-gnu/libfprint-2/tod-1/libfprint-2-tod-cs9711.so"
if command -v strip >/dev/null 2>&1; then
    strip --strip-unneeded "${STAGE}/usr/bin/cs9711ctl"
    strip --strip-unneeded "${STAGE}/usr/lib/x86_64-linux-gnu/libfprint-2/tod-1/libfprint-2-tod-cs9711.so"
fi
install -m 0644 "${ROOT_DIR}/packaging/60-libfprint-2-tod-cs9711.rules" \
    "${STAGE}/lib/udev/rules.d/60-libfprint-2-tod-cs9711.rules"
install -m 0644 "${ROOT_DIR}/README.md" "${STAGE}/usr/share/doc/${PKG_NAME}/README.md"

install -m 0644 "${ROOT_DIR}/packaging/control" "${STAGE}/DEBIAN/control"
install -m 0755 "${ROOT_DIR}/packaging/postinst" "${STAGE}/DEBIAN/postinst"
install -m 0755 "${ROOT_DIR}/packaging/postrm" "${STAGE}/DEBIAN/postrm"
chmod 0755 "${STAGE}" "${STAGE}/DEBIAN"

echo "[4/4] Gerando pacote .deb..."
dpkg-deb --build --root-owner-group "${STAGE}" "${OUT_DEB}"
echo "Pacote gerado com sucesso: ${OUT_DEB}"
dpkg-deb -I "${OUT_DEB}"
dpkg-deb -c "${OUT_DEB}"
