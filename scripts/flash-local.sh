#!/usr/bin/env bash
# Build one example and flash it over a local ST-Link (V2/V3) with pyOCD.
#
#   scripts/flash-local.sh <btc|exp3> [Debug|Release]
#
# Env: PROBE=<ST-Link serial> picks one of several probes (pyocd list).
#      PYOCD=<path> overrides the pyOCD search.
#
# pyOCD takes the target and its flash algorithm from the DFP, so it covers
# the STM32U031 too, which the OpenOCD 0.12 in the dev container does not
# know. It is found in PATH or in the Arm CMSIS Debugger extension.
#
# In WSL the ST-Link has to be attached first, on Windows:
#   usbipd list
#   usbipd attach --wsl --busid <BUSID>
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LIB_ROOT="$(cd "${HERE}/.." && pwd)"
BOARD="${1:-}"
CFG="${2:-Debug}"

usage() {
    echo "usage: flash-local.sh <btc|exp3> [Debug|Release]"
    exit 2
}

case "${BOARD}" in
btc)
    TGT="mission-bolt-btc"
    PROJ="example_mission_bolt_btc"
    DEVICE="stm32l476rgtx"
    DFP="Keil.STM32L4xx_DFP.3.1.0.pack"
    ;;
exp3)
    TGT="mission-bolt-exp3"
    PROJ="example_mission_bolt_exp3"
    DEVICE="stm32u031c6tx"
    DFP="Keil.STM32U0xx_DFP.2.2.0.pack"
    ;;
*) usage ;;
esac

case "${CFG}" in
Debug | Release) ;;
*) usage ;;
esac

find_pyocd() {
    if [ -n "${PYOCD:-}" ]; then
        echo "${PYOCD}"
        return
    fi

    if command -v pyocd >/dev/null; then
        command -v pyocd
        return
    fi

    local ext
    for ext in "${HOME}"/.vscode-server/extensions/arm.vscode-cmsis-debugger-*/tools/pyocd/pyocd \
        "${HOME}"/.vscode/extensions/arm.vscode-cmsis-debugger-*/tools/pyocd/pyocd; do
        if [ -x "${ext}" ]; then
            echo "${ext}"
            return
        fi
    done
}

PYOCD_BIN="$(find_pyocd)"
[ -n "${PYOCD_BIN}" ] || {
    echo "error: pyocd not found (PATH, PYOCD or the Arm CMSIS Debugger extension)"
    exit 1
}

PACK="${CMSIS_PACK_ROOT:-${HOME}/.cache/arm/packs}/.Download/${DFP}"
[ -f "${PACK}" ] || {
    echo "error: ${PACK} missing - build once so cpackget downloads the DFP"
    exit 1
}

CONTEXT="${PROJ}.${CFG}+${TGT}"
ELF="${LIB_ROOT}/examples/out/${PROJ}/${TGT}/${CFG}/${PROJ}.elf"

echo "== ${BOARD}: cbuild ${CONTEXT}"
(cd "${LIB_ROOT}/examples" && cbuild examples.csolution.yml --context "${CONTEXT}" --packs >/dev/null) || {
    echo "== ${BOARD}: build FAILED (run the cbuild above for the details)"
    exit 1
}
[ -f "${ELF}" ] || {
    echo "error: ${ELF} missing"
    exit 1
}

PROBE_ARGS=()
if [ -n "${PROBE:-}" ]; then
    PROBE_ARGS=(--probe "${PROBE}")
fi

echo "== ${BOARD}: ${ELF#"${LIB_ROOT}"/} -> ${DEVICE}"
"${PYOCD_BIN}" load --target "${DEVICE}" --pack "${PACK}" "${PROBE_ARGS[@]}" --format elf "${ELF}" || {
    echo "== ${BOARD}: flash FAILED - probe attached and board powered? (pyocd list)"
    exit 1
}
echo "== ${BOARD}: flashed and running"
