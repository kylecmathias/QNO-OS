#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

echo "[1/5] Building qno-raild and libqnorail.so..."
make -j"$(nproc)"

echo "[2/5] Installing qno-raild binary..."
install -m 0755 build/qno-raild /usr/local/bin/qno-raild

echo "[3/5] Installing libqnorail.so and headers..."
install -m 0755 build/libqnorail.so /usr/local/lib/libqnorail.so
install -d -m 0755 /usr/local/include/qno_rail
install -m 0644 protocol/rail_protocol.hpp /usr/local/include/qno_rail/rail_protocol.hpp
install -m 0644 qno-rail/include/qno_rail_c.h /usr/local/include/qno_rail/qno_rail_c.h
install -m 0644 qno-rail/include/qno_rail.hpp /usr/local/include/qno_rail/qno_rail.hpp
ldconfig

echo "[4/5] Installing Python qno_rail package..."
PY_SITE="$(python3 -c 'import site; pkgs = [p for p in site.getsitepackages() if "dist-packages" in p and p.startswith("/usr/local")]; print(pkgs[0] if pkgs else site.getsitepackages()[0])')"
install -d -m 0755 "${PY_SITE}/qno_rail"
rm -rf "${PY_SITE}/qno_rail"/*
install -m 0644 qno-rail/python/qno_rail/__init__.py "${PY_SITE}/qno_rail/__init__.py"
install -m 0644 qno-rail/python/qno_rail/_native.py "${PY_SITE}/qno_rail/_native.py"
install -m 0644 qno-rail/python/qno_rail/client.py "${PY_SITE}/qno_rail/client.py"

echo "[5/5] Installing and enabling qno-raild.service..."
install -m 0644 qno-raild/qno-raild.service /etc/systemd/system/qno-raild.service
systemctl daemon-reload
systemctl enable qno-raild.service
systemctl restart qno-raild.service

echo ""
echo "QNO Rail Linux stack installed and running!"
systemctl --no-pager --lines=10 status qno-raild.service
