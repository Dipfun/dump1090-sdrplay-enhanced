#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (C) 2026 Dipfun
# Checks the settings read by the launcher and the small functions of the installer.
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "${tmp}"' EXIT
failures=0

check() { # name, expected text, actual text
    if [[ "$3" == *"$2"* ]]; then
        printf 'ok: %s\n' "$1"
    else
        printf 'FAILED: %s\n  expected: %s\n  actual:   %s\n' "$1" "$2" "$3" >&2
        failures=$((failures + 1))
    fi
}

# Extract the launcher written by install.sh and connect it to a fake program.
awk '/cat > "\$\{LAUNCHER_PATH\}"/ {on=1; next} on && /^EOF$/ {exit} on' "${root}/install.sh" \
    | sed "s|^BIN=.*|BIN=\"${tmp}/prog\"|" > "${tmp}/launch.sh"
bash -n "${tmp}/launch.sh"
cat > "${tmp}/prog" <<'EOF2'
#!/usr/bin/env bash
all="$*"
while [[ $# -gt 0 ]]; do
    case "$1" in
        --help) exit 0 ;;
        --fixx|--end-of-options) echo "Unknown or not enough arguments for option '$1'." >&2; exit 1 ;;
        --max-range|--net-*-port|--lat|--lon|--html-dir|--json-location-accuracy) shift ;;
    esac
    shift || true
done
echo "${all}"
EOF2
chmod +x "${tmp}/prog"
mkdir -p "${tmp}/empty" "${tmp}/rtl/1-1"
echo 0bda > "${tmp}/rtl/1-1/idVendor"
echo 2838 > "${tmp}/rtl/1-1/idProduct"

launch() { env DUMP1090_USB_DIR="${tmp}/rtl" "$@" bash "${tmp}/launch.sh" 2>&1 && echo "code=0" || echo "code=$?"; }

check "decimal comma accepted" "--lat 48.8566 --lon 2.3522" "$(launch LAT=48,8566 LON=2,3522)"
check "impossible position ignored" "Position ignored" "$(launch LAT=148 LON=2)"
check "impossible position, still starts" "code=0" "$(launch LAT=148 LON=2)"
check "unknown option" "code=78" "$(launch EXTRA_OPTIONS=--fixx)"
check "unknown option named" "--fixx" "$(launch EXTRA_OPTIONS=--fixx)"
check "option without a value" "code=78" "$(launch EXTRA_OPTIONS=--max-range)"
check "option with a value" "--max-range 250" "$(launch EXTRA_OPTIONS='--max-range 250')"
check "invalid port" "code=78" "$(launch HTTP_PORT=abc)"
check "send everything" "--net-send-all" "$(launch SEND_ALL=yes)"
check "no receiver" "code=1" "$(launch DUMP1090_USB_DIR="${tmp}/empty")"
check "SDRplay, antenna A and power" "--dev-sdrplay --rsp2-antenna-portA --rspdx-antenna-portA --rspduo-tuner1 --enable-biasT" \
    "$(launch RECEIVER_TYPE=sdrplay ANTENNA_PORT=A ANTENNA_POWER=yes)"
if [[ "$(launch LAT=)" == *--dev-sdrplay* ]]; then
    check "RTL-SDR dongle recognized" "without --dev-sdrplay" "--dev-sdrplay present"
else
    check "RTL-SDR dongle recognized" "code=0" "$(launch LAT=)"
fi

# Installer functions, loaded without starting the installation.
sed '$d' "${root}/install.sh" > "${tmp}/functions.sh"
position() {
    bash -c 'source "$1"; parse_position "$2" && echo "${ANTENNA_LAT}/${ANTENNA_LON}" || echo refused' _ "${tmp}/functions.sh" "$1"
}
check "position copied from a map" "48.8566/2.3522" "$(position '48.8566, 2.3522')"
check "position without a space" "48.8566/-2.3522" "$(position '48.8566,-2.3522')"
check "position with decimal commas" "48.8566/2.3522" "$(position '48,8566 2,3522')"
check "position out of range" "refused" "$(position '95.0, 2.0')"
check "incomplete position" "refused" "$(position '48,8566')"

# The public repository must be the same in the installer and the README.
repo="$(sed -n 's/^readonly DEFAULT_GITHUB_REPO="\(.*\)"$/\1/p' "${root}/install.sh")"
check "README repository (install and uninstall)" "2" \
    "$(grep -c "raw.githubusercontent.com/${repo}/" "${root}/README.md")"

[[ "${failures}" -eq 0 ]]
