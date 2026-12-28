#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BIN_DIR="${HOME}/.local/bin"
LIB_DIR="${HOME}/.local/lib/kicad-router"
KICAD_PLUGIN_DIR="${HOME}/Documents/KiCad/10.0/scripting/plugins"
PLUGIN_DST="${KICAD_PLUGIN_DIR}/kicad_alt_router_plugin.py"
PLUGIN_IO_DST="${KICAD_PLUGIN_DIR}/kicad_board_io.py"
ROUTER_DST="${BIN_DIR}/kicad-router"
WRAPPER_DST="${BIN_DIR}/kicad-route-pcb"

if [[ "${1:-}" == "--uninstall" ]]; then
  rm -f "${ROUTER_DST}" "${WRAPPER_DST}" "${PLUGIN_DST}" "${PLUGIN_IO_DST}"
  rm -rf "${LIB_DIR}"
  echo "[install_macos] Removed ${ROUTER_DST}, ${WRAPPER_DST}, ${LIB_DIR}, and ${PLUGIN_DST}"
  exit 0
fi

export PATH="${HOME}/.cargo/bin:${PATH}"
if [[ ! -x "${REPO_ROOT}/target/release/kicad-router" || "${1:-}" == "--rebuild" ]]; then
  echo "[install_macos] Building release binary kicad-router..."
  (cd "${REPO_ROOT}" && cargo build --release --workspace)
fi

mkdir -p "${BIN_DIR}" "${LIB_DIR}" "${KICAD_PLUGIN_DIR}"
install -m 0755 "${REPO_ROOT}/target/release/kicad-router" "${ROUTER_DST}"
install -m 0644 "${REPO_ROOT}/scripts/kicad_board_io.py" "${LIB_DIR}/kicad_board_io.py"
for module in thermal_escape_geometry bridge_escape via_shift bridge_guard pad_connectivity copper_inventory signal_repair; do
    install -m 0644 "${REPO_ROOT}/scripts/${module}.py" "${LIB_DIR}/${module}.py"
done
install -m 0755 "${REPO_ROOT}/scripts/kicad_route_e2e.py" "${LIB_DIR}/kicad_route_e2e.py"
ln -sf "${REPO_ROOT}/integrations/kicad/kicad_alt_router_plugin.py" "${PLUGIN_DST}"
ln -sf "${REPO_ROOT}/scripts/kicad_board_io.py" "${PLUGIN_IO_DST}"

cat > "${WRAPPER_DST}" <<EOF
#!/usr/bin/env bash
exec python3 "\${HOME}/.local/lib/kicad-router/kicad_route_e2e.py" "\$@"
EOF
chmod +x "${WRAPPER_DST}"

echo "[install_macos] Installed:"
echo "  CLI (Freerouting drop-in): ${ROUTER_DST}"
echo "  One-command E2E PCB tool:  ${WRAPPER_DST} (self-contained in ${LIB_DIR})"
echo "  KiCad 10 Action Plugin:    ${PLUGIN_DST}"
echo "Restart KiCad PCB Editor (or click Tools -> External Plugins -> Refresh Plugins)."
