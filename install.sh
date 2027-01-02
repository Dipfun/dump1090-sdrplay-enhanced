#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (C) 2026 Dipfun
#
# One-command installer and updater for dump1090-sdrplay
# Supported systems: Raspberry Pi OS / Debian (arm64, armhf, x86_64)
#
# Usage (the command to copy is in README.md):
#   sudo ./install.sh [--version vX.Y.Z | --local [FOLDER]] [--dry-run] [--help]
#

set -euo pipefail

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------
readonly APP_NAME="dump1090-sdrplay"
# Public repository: the only place to change it here (README.md holds the two commands to copy).
readonly DEFAULT_GITHUB_REPO="Dipfun/dump1090-sdrplay-enhanced"
readonly SERVICE_NAME="${APP_NAME}.service"
readonly SERVICE_USER="dump1090-sdrplay"
readonly BIN_PATH="/usr/local/bin/${APP_NAME}"
readonly LIB_DIR="/usr/local/lib/${APP_NAME}"
readonly LAUNCHER_PATH="${LIB_DIR}/launch.sh"
readonly SHARE_DIR="/usr/local/share/${APP_NAME}"
readonly CONFIG_FILE="/etc/default/${APP_NAME}"
readonly UNIT_FILE="/etc/systemd/system/${SERVICE_NAME}"

readonly SDRPLAY_API_PAGE="https://www.sdrplay.com/api/"
readonly SDRPLAY_DOWNLOADS_URL="https://www.sdrplay.com/downloads"
readonly SDRPLAY_LINUX_FALLBACK_URL="https://www.sdrplay.com/download/hardware-api-linux/?wpdmdl=1906"
readonly SDRPLAY_LINUX_DIRECT_URL="https://www.sdrplay.com/software/SDRplay_RSP_API-Linux-3.15.2.run"
readonly DEFAULT_HTTP_PORT=8080

# Optional overrides for isolated tests (default: the official GitHub addresses)
readonly GITHUB_WEB_BASE="${DUMP1090_GITHUB_BASE_URL:-https://github.com}"
readonly GITHUB_API_BASE="${DUMP1090_GITHUB_API_URL:-https://api.github.com}"
readonly USB_DIR="${DUMP1090_USB_DIR:-/sys/bus/usb/devices}"

readonly APT_PACKAGES=(
    build-essential
    ca-certificates
    curl
    iproute2
    librtlsdr-dev
    libudev-dev
    libusb-1.0-0-dev
    pkg-config
    tar
)

readonly CONFLICTING_PACKAGES=(
    dump1090-fa
    readsb
    dump1090-mutability
)

readonly CONFLICTING_SERVICES=(
    dump1090-fa.service
    readsb.service
    dump1090-mutability.service
    dump1090.service
    dump1090-sdrplay-enhanced.service
)

readonly CONFLICTING_PROCESSES=(
    dump1090-fa
    readsb
    dump1090-mutability
)

# ---------------------------------------------------------------------------
# Runtime state
# ---------------------------------------------------------------------------
GITHUB_REPO="${DEFAULT_GITHUB_REPO}"
REQUESTED_VERSION=""
LOCAL_MODE=0
LOCAL_DIR=""
DRY_RUN=0
TMP_DIR=""
BACKUP_DIR=""
RESOLVED_VERSION=""
CONFIG_STATUS="kept, unchanged"
SDRPLAY_JUST_INSTALLED=0
OS_PRETTY="unknown"
ARCH_LABEL="unknown"
HAD_PREVIOUS_INSTALL=0
PREV_SERVICE_ACTIVE=0
ROLLBACK_ARMED=0
RECEIVER="sdrplay"
HTTP_PORT_CHOICE="${DEFAULT_HTTP_PORT}"
ANTENNA_LAT=""
ANTENNA_LON=""
START_RESULT="unknown"
START_TIME=0

# ---------------------------------------------------------------------------
# Logging, restore on failure, and cleanup
# ---------------------------------------------------------------------------
log_info() {
    printf '[INFO] %s\n' "$*"
}

log_warn() {
    printf '[WARNING] %s\n' "$*" >&2
}

log_error() {
    printf '[ERROR] %s\n' "$*" >&2
}

log_dry() {
    printf '[DRY RUN] %s\n' "$*"
}

rollback_previous_installation() {
    if [[ "${HAD_PREVIOUS_INSTALL}" -ne 1 || -z "${BACKUP_DIR}" || ! -d "${BACKUP_DIR}" ]]; then
        return 0
    fi

    log_warn "The update failed: restoring the previous installation..."

    if [[ -f "${BACKUP_DIR}/binary" ]]; then
        install -D -m 0755 -o root -g root "${BACKUP_DIR}/binary" "${BIN_PATH}" || true
    fi

    if [[ -d "${BACKUP_DIR}/share" ]]; then
        rm -rf "${SHARE_DIR}"
        mkdir -p "${SHARE_DIR}"
        cp -a "${BACKUP_DIR}/share/." "${SHARE_DIR}/" || true
        chown -R root:root "${SHARE_DIR}" || true
    fi

    if [[ -f "${BACKUP_DIR}/launch.sh" ]]; then
        install -D -m 0755 -o root -g root "${BACKUP_DIR}/launch.sh" "${LAUNCHER_PATH}" || true
    fi

    if [[ -f "${BACKUP_DIR}/unit.service" ]]; then
        install -D -m 0644 -o root -g root "${BACKUP_DIR}/unit.service" "${UNIT_FILE}" || true
    fi

    if [[ -d /run/systemd/system ]] && command -v systemctl >/dev/null 2>&1; then
        systemctl daemon-reload 2>/dev/null || true
        if [[ "${PREV_SERVICE_ACTIVE}" -eq 1 ]]; then
            systemctl restart "${SERVICE_NAME}" 2>/dev/null || true
        fi
    fi

    log_info "Previous installation restored."
}

cleanup() {
    local rc=$?
    if [[ "${ROLLBACK_ARMED}" -eq 1 && "${HAD_PREVIOUS_INSTALL}" -eq 1 ]]; then
        rollback_previous_installation || true
    fi
    if [[ -n "${TMP_DIR}" && -d "${TMP_DIR}" ]]; then
        rm -rf "${TMP_DIR}"
    fi
    return "${rc}"
}
trap cleanup EXIT INT TERM

usage() {
    cat <<EOF
Usage: sudo bash install.sh [OPTIONS]

Installs or updates ${APP_NAME} on Raspberry Pi OS / Debian (arm64, armhf, x86_64).

Options:
  --version <tag>   Install a specific published version (e.g. --version vX.Y.Z).
                    By default, the latest stable release is installed.
  --local [folder]  Build and install from a local folder instead of
                    downloading from GitHub (default: current folder).
  --repo <o/r>      Use another GitHub repository (default: ${DEFAULT_GITHUB_REPO}).
  --dry-run         Show the planned actions without changing the system.
  -h, --help        Show this help and exit.

Examples:
  curl -fsSL https://raw.githubusercontent.com/${DEFAULT_GITHUB_REPO}/master/install.sh | sudo bash
  sudo ./install.sh --dry-run
  sudo ./install.sh --version vX.Y.Z
  sudo ./install.sh --local
EOF
}

# ---------------------------------------------------------------------------
# Argument parsing
# ---------------------------------------------------------------------------
parse_args() {
    while [[ $# -gt 0 ]]; do
        case "$1" in
            --version)
                if [[ $# -lt 2 || -z "$2" || "$2" == -* ]]; then
                    log_error "Option --version needs a tag (for example --version vX.Y.Z)."
                    exit 1
                fi
                REQUESTED_VERSION="$2"
                shift 2
                ;;
            --version=*)
                REQUESTED_VERSION="${1#*=}"
                if [[ -z "${REQUESTED_VERSION}" ]]; then
                    log_error "Option --version needs a non-empty tag."
                    exit 1
                fi
                shift
                ;;
            --local)
                LOCAL_MODE=1
                if [[ $# -ge 2 && -n "$2" && "$2" != -* ]]; then
                    LOCAL_DIR="$2"
                    shift 2
                else
                    shift
                fi
                ;;
            --local=*)
                LOCAL_MODE=1
                LOCAL_DIR="${1#*=}"
                shift
                ;;
            --repo)
                if [[ $# -lt 2 || -z "$2" || "$2" == -* ]]; then
                    log_error "Option --repo needs a repository in owner/repository format."
                    exit 1
                fi
                GITHUB_REPO="$2"
                shift 2
                ;;
            --repo=*)
                GITHUB_REPO="${1#*=}"
                shift
                ;;
            --dry-run)
                DRY_RUN=1
                shift
                ;;
            -h|--help)
                usage
                exit 0
                ;;
            *)
                log_error "Unknown option: $1"
                usage >&2
                exit 1
                ;;
        esac
    done

    if [[ "${LOCAL_MODE}" -eq 1 && -n "${REQUESTED_VERSION}" ]]; then
        log_error "Options --local and --version cannot be used together."
        exit 1
    fi

    if [[ -n "${REQUESTED_VERSION}" ]] && [[ ! "${REQUESTED_VERSION}" =~ ^[A-Za-z0-9._-]+$ ]]; then
        log_error "Invalid tag format: ${REQUESTED_VERSION}"
        exit 1
    fi

    if [[ ! "${GITHUB_REPO}" =~ ^[A-Za-z0-9._-]+/[A-Za-z0-9._-]+$ ]]; then
        log_error "Invalid GitHub repository format: ${GITHUB_REPO} (expected: owner/repository)"
        exit 1
    fi
}

# ---------------------------------------------------------------------------
# Check privileges, system and architecture
# ---------------------------------------------------------------------------
check_privileges() {
    if [[ "${EUID}" -ne 0 ]]; then
        if [[ "${DRY_RUN}" -eq 1 ]]; then
            log_dry "Running without root privileges; a real installation needs sudo."
        else
            log_error "This installer must be run with sudo (for example: sudo bash install.sh)."
            exit 1
        fi
    fi
}

read_os_release_field() {
    local field="$1"
    local val=""
    val="$(grep -E "^${field}=" /etc/os-release 2>/dev/null | head -n 1 | cut -d= -f2- || true)"
    val="${val#\"}"
    val="${val%\"}"
    val="${val#\'}"
    val="${val%\'}"
    printf '%s' "${val}"
}

check_os_and_arch() {
    if [[ "$(uname -s)" != "Linux" ]]; then
        log_error "Unsupported system: $(uname -s). Raspberry Pi OS or Debian Linux is required."
        exit 1
    fi

    if [[ ! -r /etc/os-release ]]; then
        log_error "Cannot identify the Linux distribution (/etc/os-release not found). Raspberry Pi OS or Debian is required."
        exit 1
    fi

    local os_id os_like
    os_id="$(read_os_release_field "ID" | tr '[:upper:]' '[:lower:]')"
    os_like="$(read_os_release_field "ID_LIKE" | tr '[:upper:]' '[:lower:]')"
    OS_PRETTY="$(read_os_release_field "PRETTY_NAME")"
    [[ -z "${OS_PRETTY}" ]] && OS_PRETTY="${os_id:-unknown}"

    case "${os_id}" in
        debian|raspbian)
            log_info "Supported system detected: ${OS_PRETTY}"
            ;;
        *)
            if [[ " ${os_like} " == *" debian "* ]]; then
                log_info "Debian-based system detected: ${OS_PRETTY} (apt/systemd compatible)"
            else
                log_error "Distribution non prise en charge : ${OS_PRETTY} (ID=${os_id})."
                log_error "Cet installateur prend en charge Raspberry Pi OS et Debian (apt + systemd)."
                exit 1
            fi
            ;;
    esac

    if ! command -v apt-get >/dev/null 2>&1; then
        log_error "The apt-get command was not found. A Debian or Raspberry Pi OS system is required."
        exit 1
    fi

    if ! command -v systemctl >/dev/null 2>&1; then
        log_error "The systemctl command was not found. A Linux system with systemd is required."
        exit 1
    fi

    if [[ ! -d /run/systemd/system ]]; then
        if [[ "${DRY_RUN}" -eq 1 ]]; then
            log_warn "systemd does not seem to be process PID 1 (allowed to continue with --dry-run)."
        else
            log_error "systemd is not running as PID 1 on this machine. Raspberry Pi OS / Debian with systemd is required."
            exit 1
        fi
    fi

    local arch=""
    if command -v dpkg >/dev/null 2>&1; then
        arch="$(dpkg --print-architecture)"
    else
        arch="$(uname -m)"
    fi

    case "${arch}" in
        arm64|aarch64)
            ARCH_LABEL="arm64"
            ;;
        armhf|armv7l|armv6l)
            ARCH_LABEL="armhf"
            ;;
        amd64|x86_64)
            ARCH_LABEL="x86_64 (amd64)"
            ;;
        *)
            log_error "Unsupported processor architecture: ${arch}."
            log_error "Supported architectures: arm64, armhf, x86_64 (amd64)."
            exit 1
            ;;
    esac

    log_info "Supported architecture detected: ${ARCH_LABEL}"
}

# ---------------------------------------------------------------------------
# Safely read one setting from /etc/default/dump1090-sdrplay
# ---------------------------------------------------------------------------
read_config_value() {
    local key="$1"
    local default_val="$2"
    local val=""

    if [[ -r "${CONFIG_FILE}" ]]; then
        val="$(grep -E "^[[:space:]]*${key}=" "${CONFIG_FILE}" 2>/dev/null | tail -n 1 | sed -E "s/^[[:space:]]*${key}=//" || true)"
        val="${val#\"}"
        val="${val%\"}"
        val="${val#\'}"
        val="${val%\'}"
    fi

    if [[ -n "${val}" ]]; then
        printf '%s' "${val}"
    else
        printf '%s' "${default_val}"
    fi
}

# ---------------------------------------------------------------------------
# Detect conflicts (other ADS-B decoders and ports in use)
# ---------------------------------------------------------------------------
is_own_pid() {
    local pid="$1"
    [[ -z "${pid}" || "${pid}" == "0" ]] && return 1

    if [[ -d /run/systemd/system ]]; then
        local svc_pid
        svc_pid="$(systemctl show -p MainPID --value "${SERVICE_NAME}" 2>/dev/null || echo "0")"
        if [[ -n "${svc_pid}" && "${svc_pid}" != "0" && "${pid}" == "${svc_pid}" ]]; then
            return 0
        fi
    fi

    if [[ -r "/proc/${pid}/exe" ]]; then
        local exe_path
        exe_path="$(readlink -f "/proc/${pid}/exe" 2>/dev/null || true)"
        if [[ "${exe_path}" == "${BIN_PATH}" || "${exe_path}" == "${BIN_PATH} (deleted)" ]]; then
            return 0
        fi
    fi

    return 1
}

check_port_in_use() {
    local port="$1"
    local lines=""

    if command -v ss >/dev/null 2>&1; then
        lines="$(ss -H -ltnp "sport = :${port}" 2>/dev/null || true)"
        if [[ -n "${lines}" ]]; then
            local pids pid non_own=0 info=""
            pids="$(printf '%s\n' "${lines}" | grep -oE 'pid=[0-9]+' | cut -d= -f2 | sort -u || true)"
            if [[ -z "${pids}" ]]; then
                # With --dry-run and no root, ss -p may hide the PID: still report the port as in use
                non_own=1
                info="$(printf '%s' "${lines}" | head -n 1 | awk '{print $4}')"
            else
                for pid in ${pids}; do
                    if ! is_own_pid "${pid}"; then
                        non_own=1
                        local pname
                        pname="$(ps -p "${pid}" -o comm= 2>/dev/null || echo "unknown")"
                        info="${info:+${info}, }${pname} (PID ${pid})"
                    fi
                done
            fi
            if [[ "${non_own}" -eq 1 ]]; then
                printf '%s' "${info:-unknown process}"
                return 0
            fi
        fi
    elif command -v lsof >/dev/null 2>&1; then
        lines="$(lsof -nP -iTCP:"${port}" -sTCP:LISTEN -Fp -Fc 2>/dev/null || true)"
        if [[ -n "${lines}" ]]; then
            local pid
            pid="$(printf '%s\n' "${lines}" | sed -n 's/^p//p' | head -n 1)"
            if ! is_own_pid "${pid}"; then
                local pname
                pname="$(printf '%s\n' "${lines}" | sed -n 's/^c//p' | head -n 1)"
                printf '%s (PID %s)' "${pname:-unknown}" "${pid:-?}"
                return 0
            fi
        fi
    fi

    return 1
}

choose_http_port() {
    local port
    for (( port = DEFAULT_HTTP_PORT; port < DEFAULT_HTTP_PORT + 20; port++ )); do
        if ! check_port_in_use "${port}" >/dev/null; then
            HTTP_PORT_CHOICE="${port}"
            if [[ "${port}" -ne "${DEFAULT_HTTP_PORT}" ]]; then
                log_info "Port ${DEFAULT_HTTP_PORT} is already in use: the map will use port ${port}."
            fi
            return 0
        fi
    done
    log_error "No free port found for the map (${DEFAULT_HTTP_PORT} to $((DEFAULT_HTTP_PORT + 19)))."
    exit 1
}

# ---------------------------------------------------------------------------
# Connected receiver: SDRplay, RTL-SDR dongle, or none yet
# ---------------------------------------------------------------------------
detect_usb_receiver() {
    local dev vendor product rtl=""
    for dev in "${USB_DIR}"/*; do
        [[ -r "${dev}/idVendor" && -r "${dev}/idProduct" ]] || continue
        read -r vendor < "${dev}/idVendor" || true
        read -r product < "${dev}/idProduct" || true
        case "${vendor}:${product}" in
            1df7:*) printf 'sdrplay'; return 0 ;;
            0bda:2832|0bda:2838) rtl="rtlsdr" ;;
        esac
    done
    printf '%s' "${rtl}"
}

detect_receiver() {
    RECEIVER="$(read_config_value "RECEIVER_TYPE" "auto")"
    if [[ "${RECEIVER}" == "auto" ]]; then
        RECEIVER="$(detect_usb_receiver)"
    fi
    case "${RECEIVER}" in
        rtlsdr)
            log_info "Receiver: RTL-SDR dongle. The SDRplay driver is not needed."
            ;;
        sdrplay)
            log_info "Receiver: SDRplay."
            ;;
        *)
            RECEIVER="sdrplay"
            log_info "No receiver recognized yet: preparing for an SDRplay."
            ;;
    esac
}

# ---------------------------------------------------------------------------
# The only installation question: the antenna position (optional)
# ---------------------------------------------------------------------------
is_coordinate() {
    [[ "$1" =~ ^[+-]?[0-9]+(\.[0-9]+)?$ ]] || return 1
    LC_ALL=C awk -v v="$1" -v max="$2" 'BEGIN { exit !(v >= -max && v <= max) }'
}

# Accepts "48.8566, 2.3522", "48.8566 2.3522" and "48,8566 2,3522"
parse_position() {
    local text="$1" lat lon
    local number='[+-]?[0-9]+([.,][0-9]+)?'
    if [[ "${text}" =~ ^[[:space:]]*(${number})[[:space:]]*[,\;]?[[:space:]]+(${number})[[:space:]]*$ ]]; then
        lat="${BASH_REMATCH[1]}"
        lon="${BASH_REMATCH[3]}"
    elif [[ "${text}" =~ ^[[:space:]]*([+-]?[0-9]+\.[0-9]+)[,\;]([+-]?[0-9]+\.[0-9]+)[[:space:]]*$ ]]; then
        lat="${BASH_REMATCH[1]}"
        lon="${BASH_REMATCH[2]}"
    else
        return 1
    fi
    lat="${lat/,/.}"
    lon="${lon/,/.}"
    is_coordinate "${lat}" 90 && is_coordinate "${lon}" 180 || return 1
    ANTENNA_LAT="${lat}"
    ANTENNA_LON="${lon}"
}

ask_antenna_position() {
    # Ask only on the first installation.
    if [[ -f "${CONFIG_FILE}" ]]; then
        return 0
    fi
    if [[ "${DRY_RUN}" -eq 1 ]]; then
        log_dry "Would ask whether you want to place your antenna on the map (optional)."
        return 0
    fi
    if ! { exec 3<>/dev/tty; } 2>/dev/null; then
        log_info "Antenna position not asked (no keyboard). You can add it later in ${CONFIG_FILE}."
        return 0
    fi

    local reply="" tries
    printf '\nDo you want to place your antenna on the map? This is optional.\n' >&3
    printf 'It centers the map and shows the distance to each aircraft. [y/N] ' >&3
    read -r reply <&3 || true
    case "${reply}" in
        [Yy]|[Yy][Ee][Ss]) ;;
        *)
            exec 3>&-
            return 0
            ;;
    esac

    for tries in 1 2 3; do
        printf 'Latitude and longitude (example: 48.8566, 2.3522). Press Enter to skip: ' >&3
        reply=""
        read -r reply <&3 || true
        [[ -z "${reply}" ]] && break
        if parse_position "${reply}"; then
            printf 'Position saved: %s, %s\n\n' "${ANTENNA_LAT}" "${ANTENNA_LON}" >&3
            break
        fi
        printf 'That position was not understood.\n' >&3
        if [[ "${tries}" -eq 3 ]]; then
            printf 'You can add it later in %s.\n' "${CONFIG_FILE}" >&3
        fi
    done
    exec 3>&-
}

check_conflicts() {
    local conflicts=() fixes=()
    local pkg svc proc

    for pkg in "${CONFLICTING_PACKAGES[@]}"; do
        if dpkg-query -W -f='${Status}\n' "${pkg}" 2>/dev/null | grep -q 'install ok installed'; then
            conflicts+=("Conflicting package already installed: ${pkg}")
            fixes+=("sudo apt remove ${pkg}")
        fi
    done

    if [[ -d /run/systemd/system ]]; then
        for svc in "${CONFLICTING_SERVICES[@]}"; do
            if systemctl is-active --quiet "${svc}" 2>/dev/null; then
                conflicts+=("Conflicting systemd service running: ${svc}")
                [[ " ${fixes[*]} " == *" remove ${svc%.service} "* ]] || fixes+=("sudo systemctl disable --now ${svc%.service}")
            elif systemctl is-enabled --quiet "${svc}" 2>/dev/null; then
                conflicts+=("Conflicting systemd service enabled: ${svc}")
                [[ " ${fixes[*]} " == *" remove ${svc%.service} "* ]] || fixes+=("sudo systemctl disable --now ${svc%.service}")
            fi
        done
    fi

    for proc in "${CONFLICTING_PROCESSES[@]}"; do
        if pgrep -x "${proc}" >/dev/null 2>&1; then
            conflicts+=("Conflicting process running: ${proc}")
        fi
    done

    local http_port raw_in raw_out sbs_out beast_in beast_out
    http_port="$(read_config_value "HTTP_PORT" "8080")"
    raw_in="$(read_config_value "RAW_INPUT_PORT" "0")"
    raw_out="$(read_config_value "RAW_OUTPUT_PORT" "30002")"
    sbs_out="$(read_config_value "SBS_OUTPUT_PORT" "30003")"
    beast_in="$(read_config_value "BEAST_INPUT_PORT" "0")"
    beast_out="$(read_config_value "BEAST_OUTPUT_PORT" "30005")"

    # First installation: if the usual map port is in use, take the next one.
    if [[ ! -f "${CONFIG_FILE}" ]]; then
        choose_http_port
        http_port=0
    fi

    local port_spec port_list port owner
    for port_spec in "${http_port}" "${raw_in}" "${raw_out}" "${sbs_out}" "${beast_in}" "${beast_out}"; do
        [[ -z "${port_spec}" ]] && continue
        IFS=',' read -r -a port_list <<< "${port_spec}"
        for port in "${port_list[@]}"; do
            port="${port//[[:space:]]/}"
            [[ -z "${port}" || "${port}" == "0" ]] && continue
            if [[ "${port}" =~ ^[0-9]+$ ]]; then
                if owner="$(check_port_in_use "${port}")"; then
                    conflicts+=("TCP port ${port} is already in use by: ${owner}")
                fi
            fi
        done
    done

    if [[ "${#conflicts[@]}" -gt 0 ]]; then
        log_error "Another ADS-B decoder or a port already in use was found:"
        local item
        for item in "${conflicts[@]}"; do
            printf '  - %s\n' "${item}" >&2
        done
        log_error "Stopped without changing anything, to leave your setup as it is."
        if [[ "${#fixes[@]}" -gt 0 ]]; then
            log_error "To disable the other decoder, run:"
            for item in "${fixes[@]}"; do
                printf '    %s\n' "${item}" >&2
            done
        fi
        if [[ -f "${CONFIG_FILE}" ]]; then
            log_error "Disable the other program or change the port in ${CONFIG_FILE}, then run this command again."
        else
            log_error "Disable the other program, then run this command again."
        fi
        exit 1
    fi

    log_info "No conflicting ADS-B decoder or port in use found."
}

# ---------------------------------------------------------------------------
# Check, resolve and fetch the sources (BEFORE apt / SDRplay)
# ---------------------------------------------------------------------------
resolve_latest_tag() {
    local tag=""
    local web_base="${GITHUB_WEB_BASE%/}"
    local api_base="${GITHUB_API_BASE%/}"

    # 1. Follow the /releases/latest redirect (not subject to the REST API quota).
    if command -v curl >/dev/null 2>&1; then
        local effective_url=""
        effective_url="$(
            curl -fsSLI --connect-timeout 15 --max-time 30 \
                -o /dev/null -w '%{url_effective}' \
                "${web_base}/${GITHUB_REPO}/releases/latest" 2>/dev/null || true
        )"
        if [[ "${effective_url}" == *"/releases/tag/"* ]]; then
            tag="${effective_url##*/releases/tag/}"
            tag="${tag%%\?*}"
            tag="${tag%%#*}"
        fi
    fi

    # 2. Fallback: REST API /releases/latest.
    if [[ -z "${tag}" ]] && command -v curl >/dev/null 2>&1; then
        tag="$(
            curl -fsSL --connect-timeout 15 --max-time 30 \
                -H "User-Agent: ${APP_NAME}-installer" \
                -H "Accept: application/vnd.github+json" \
                "${api_base}/repos/${GITHUB_REPO}/releases/latest" 2>/dev/null \
                | grep -oE '"tag_name"[[:space:]]*:[[:space:]]*"[^"]*"' \
                | head -n 1 \
                | sed -E 's/^"tag_name"[[:space:]]*:[[:space:]]*"([^"]*)"$/\1/' || true
        )"
    fi

    # 3. Fallback: list of Git tags (stable versions before pre-releases).
    if [[ -z "${tag}" ]]; then
        local tags_list=""
        if command -v git >/dev/null 2>&1; then
            tags_list="$(
                git ls-remote --tags --refs "${web_base}/${GITHUB_REPO}.git" 2>/dev/null \
                    | awk -F'refs/tags/' 'NF > 1 {print $2}' || true
            )"
        fi
        if [[ -z "${tags_list}" ]] && command -v curl >/dev/null 2>&1; then
            tags_list="$(
                curl -fsSL --connect-timeout 15 --max-time 30 \
                    -H "User-Agent: ${APP_NAME}-installer" \
                    -H "Accept: application/vnd.github+json" \
                    "${api_base}/repos/${GITHUB_REPO}/tags?per_page=100" 2>/dev/null \
                    | grep -oE '"name"[[:space:]]*:[[:space:]]*"[^"]*"' \
                    | sed -E 's/^"name"[[:space:]]*:[[:space:]]*"([^"]*)"$/\1/' || true
            )"
        fi

        if [[ -n "${tags_list}" ]]; then
            tag="$(printf '%s\n' "${tags_list}" | grep -E '^v?[0-9]+\.[0-9]+(\.[0-9]+)?$' | sort -V | tail -n 1 || true)"
            if [[ -z "${tag}" ]]; then
                tag="$(printf '%s\n' "${tags_list}" | grep -E '^v?[0-9]+\.[0-9]+' | sort -V | tail -n 1 || true)"
            fi
            if [[ -z "${tag}" ]]; then
                tag="$(printf '%s\n' "${tags_list}" | head -n 1)"
            fi
        fi
    fi

    printf '%s' "${tag}"
}

validate_source_tree() {
    local dir="$1"
    local label="$2"

    if [[ ! -f "${dir}/Makefile" || ! -f "${dir}/dump1090.c" || ! -f "${dir}/public_html/gmap.html" ]]; then
        log_error "The sources (${label}) are incomplete or invalid (Makefile, dump1090.c or public_html/gmap.html missing)."
        return 1
    fi
    return 0
}

resolve_local_dir() {
    if [[ -n "${LOCAL_DIR}" ]]; then
        if [[ ! -d "${LOCAL_DIR}" ]]; then
            log_error "The local folder does not exist: ${LOCAL_DIR}"
            exit 1
        fi
        LOCAL_DIR="$(cd "${LOCAL_DIR}" && pwd)"
    else
        local script_dir=""
        if [[ -n "${BASH_SOURCE[0]:-}" && -f "${BASH_SOURCE[0]}" ]]; then
            script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
        fi
        if [[ -n "${script_dir}" && -f "${script_dir}/Makefile" && -f "${script_dir}/dump1090.c" ]]; then
            LOCAL_DIR="${script_dir}"
        elif [[ -f "${PWD}/Makefile" && -f "${PWD}/dump1090.c" ]]; then
            LOCAL_DIR="${PWD}"
        else
            log_error "Cannot find the source files (Makefile, dump1090.c) in the current folder."
            log_error "Give the path explicitly with: --local /path/to/dump1090-sdrplay"
            exit 1
        fi
    fi

    if ! validate_source_tree "${LOCAL_DIR}" "${LOCAL_DIR}"; then
        exit 1
    fi
}

prepare_sources() {
    local src_dir="${TMP_DIR}/src"

    if [[ "${LOCAL_MODE}" -eq 1 ]]; then
        resolve_local_dir
        RESOLVED_VERSION="local (${LOCAL_DIR})"
        log_info "Local sources checked: ${LOCAL_DIR}"
        if [[ "${DRY_RUN}" -eq 1 ]]; then
            log_dry "Would copy the local sources from ${LOCAL_DIR} to a temporary build folder."
            return 0
        fi
        mkdir -p "${src_dir}"
        cp -a "${LOCAL_DIR}/." "${src_dir}/"
        return 0
    fi

    if ! command -v curl >/dev/null 2>&1; then
        log_error "The curl command is needed to download the sources. Install curl (sudo apt install curl) or use --local."
        exit 1
    fi

    local web_base="${GITHUB_WEB_BASE%/}"

    if [[ -n "${REQUESTED_VERSION}" ]]; then
        RESOLVED_VERSION="${REQUESTED_VERSION}"
        log_info "Requested version: ${RESOLVED_VERSION} (${GITHUB_REPO})"
    else
        log_info "Looking for the latest stable release on ${web_base}/${GITHUB_REPO}..."
        RESOLVED_VERSION="$(resolve_latest_tag)"
        if [[ -z "${RESOLVED_VERSION}" ]]; then
            log_error "No published release or tag found on ${web_base}/${GITHUB_REPO}."
            log_error "Nothing was changed on this system."
            log_error "Give a specific version (--version vX.Y.Z) or use a local clone (--local)."
            exit 1
        fi
        log_info "Latest stable version found: ${RESOLVED_VERSION}"
    fi

    local tarball_url="${web_base}/${GITHUB_REPO}/archive/refs/tags/${RESOLVED_VERSION}.tar.gz"

    if [[ "${DRY_RUN}" -eq 1 ]]; then
        log_info "Checking that the archive is available: ${tarball_url}"
        if ! curl -fsSLI --connect-timeout 15 --max-time 30 -o /dev/null "${tarball_url}"; then
            log_error "The archive for version '${RESOLVED_VERSION}' is not accessible (${tarball_url})."
            log_error "Check that this tag exists and that the Internet connection works."
            exit 1
        fi
        log_dry "Would download and extract the source archive: ${tarball_url}"
        return 0
    fi

    local tarball_file="${TMP_DIR}/source.tar.gz"
    log_info "Downloading the sources: ${tarball_url}..."
    if ! curl -fsSL --connect-timeout 15 --max-time 180 -o "${tarball_file}" "${tarball_url}"; then
        log_error "Could not download version '${RESOLVED_VERSION}' from ${web_base}/${GITHUB_REPO}."
        log_error "Nothing was changed on this system."
        log_error "Check that this tag exists and that your Internet connection works."
        exit 1
    fi

    mkdir -p "${src_dir}"
    if ! tar -xzf "${tarball_file}" --strip-components=1 -C "${src_dir}" 2>/dev/null; then
        log_error "The archive downloaded for '${RESOLVED_VERSION}' is corrupt or invalid."
        log_error "Nothing was changed on this system."
        exit 1
    fi

    if ! validate_source_tree "${src_dir}" "archive ${RESOLVED_VERSION}"; then
        log_error "Nothing was changed on this system."
        exit 1
    fi

    log_info "Sources checked and ready to build (${RESOLVED_VERSION})."
}

# ---------------------------------------------------------------------------
# System dependencies (apt, kept small with --no-install-recommends)
# ---------------------------------------------------------------------------
install_apt_dependencies() {
    local missing_packages=()
    local pkg

    for pkg in "${APT_PACKAGES[@]}"; do
        if ! dpkg-query -W -f='${Status}\n' "${pkg}" 2>/dev/null | grep -q 'install ok installed'; then
            missing_packages+=("${pkg}")
        fi
    done

    if [[ "${#missing_packages[@]}" -eq 0 ]]; then
        log_info "All required system dependencies are already installed."
        return 0
    fi

    log_info "Installing missing system dependencies: ${missing_packages[*]}"
    if [[ "${DRY_RUN}" -eq 1 ]]; then
        log_dry "Would run: apt-get update && apt-get install -y --no-install-recommends ${missing_packages[*]}"
        return 0
    fi

    DEBIAN_FRONTEND=noninteractive apt-get update -qq
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends "${missing_packages[@]}"
}

# ---------------------------------------------------------------------------
# Detect the official SDRplay API 3.x and install it interactively
# ---------------------------------------------------------------------------
sdrplay_api_installed() {
    local has_header=0
    local has_lib=0

    if [[ -f /usr/local/include/sdrplay_api.h || -f /usr/include/sdrplay_api.h ]]; then
        has_header=1
    fi

    if [[ -e /usr/local/lib/libsdrplay_api.so.3 || -e /usr/lib/libsdrplay_api.so.3 ]]; then
        has_lib=1
    elif ldconfig -p 2>/dev/null | grep -q 'libsdrplay_api\.so\.3'; then
        has_lib=1
    fi

    [[ "${has_header}" -eq 1 && "${has_lib}" -eq 1 ]]
}

sdrplay_service_running() {
    if [[ -d /run/systemd/system ]] && systemctl is-active --quiet sdrplay.service 2>/dev/null; then
        return 0
    fi
    if pgrep -f '/opt/sdrplay_api/sdrplay_apiService' >/dev/null 2>&1; then
        return 0
    fi
    return 1
}

discover_sdrplay_linux_url() {
    local discovered=""
    discovered="$(
        curl -fsSL --connect-timeout 15 --max-time 30 "${SDRPLAY_API_PAGE}" 2>/dev/null \
            | grep -oE 'https?://(www\.)?sdrplay\.com/download/hardware-api-linux/[^"'\'' <>]+' \
            | head -n 1 \
            | sed 's/&#038;/\&/g; s/&amp;/\&/g' || true
    )"

    if [[ -n "${discovered}" ]]; then
        printf '%s' "${discovered}"
    else
        printf '%s' "${SDRPLAY_LINUX_FALLBACK_URL}"
    fi
}

# Try each official address until one returns a real installer (and not a web page).
download_sdrplay_installer() {
    local file="$1" url file_size first_line
    for url in "$(discover_sdrplay_linux_url)" "${SDRPLAY_LINUX_DIRECT_URL}"; do
        if curl -fsSL --connect-timeout 15 --max-time 180 -o "${file}" "${url}" 2>/dev/null; then
            file_size="$(wc -c < "${file}" | tr -d '[:space:]')"
            first_line="$(head -c 2 "${file}" | tr -d '\0')"
            if [[ "${file_size}" -ge 50000 && "${first_line}" == "#!" ]]; then
                return 0
            fi
        fi
        log_warn "This driver address is not responding correctly; trying the next one if there is one."
    done
    return 1
}

ensure_sdrplay_api() {
    if [[ "${RECEIVER}" == "rtlsdr" ]]; then
        return 0
    fi

    if sdrplay_api_installed; then
        log_info "The SDRplay API 3.x library and headers are already installed."
        if sdrplay_service_running; then
            log_info "The SDRplay API service (sdrplay.service) is running."
            return 0
        fi

        log_warn "SDRplay API 3.x is installed, but sdrplay.service is not running."
        if [[ "${DRY_RUN}" -eq 1 ]]; then
            log_dry "Would enable and start sdrplay.service."
            return 0
        fi

        if systemctl list-unit-files sdrplay.service 2>/dev/null | grep -q 'sdrplay.service'; then
            log_info "Enabling and starting sdrplay.service..."
            systemctl enable --now sdrplay.service || true
            sleep 1
            if sdrplay_service_running; then
                log_info "The SDRplay API service is now running."
                return 0
            fi
        fi

        log_error "SDRplay API 3.x is installed, but sdrplay.service could not start."
        log_error "Check it with 'sudo systemctl status sdrplay' or reinstall the driver from: ${SDRPLAY_DOWNLOADS_URL}"
        exit 1
    fi

    log_info "SDRplay API 3.x was not found on this machine."
    if [[ "${DRY_RUN}" -eq 1 ]]; then
        log_dry "Would look for the official SDRplay API 3.x Linux installer on ${SDRPLAY_API_PAGE}"
        log_dry "Would download it (fallback: ${SDRPLAY_LINUX_FALLBACK_URL}) and run it interactively so that you can accept its license."
        return 0
    fi

    if [[ ! -t 0 && ! -r /dev/tty ]]; then
        log_error "Cannot run the SDRplay API installer without an interactive terminal."
        log_error "SDRplay requires you to accept its license yourself (this script never bypasses it)."
        log_error "Download and install SDRplay API 3.x from: ${SDRPLAY_DOWNLOADS_URL}"
        log_error "Then run this installer again."
        exit 1
    fi

    local installer_file="${TMP_DIR}/SDRplay_RSP_API-Linux.run"
    log_info "Downloading the official SDRplay API 3.x installer for Linux..."
    if ! download_sdrplay_installer "${installer_file}"; then
        log_error "Cannot download the SDRplay API installer."
        log_error "Download and install SDRplay API 3.x yourself from: ${SDRPLAY_DOWNLOADS_URL}"
        log_error "Then run this script again."
        exit 1
    fi

    chmod +x "${installer_file}"

    printf '\n'
    log_info "Starting the official SDRplay API installer."
    log_info "Please read and accept the SDRplay license when it is displayed."
    printf '\n'

    local installer_rc=0
    if [[ -t 0 ]]; then
        "${installer_file}" || installer_rc=$?
    else
        "${installer_file}" < /dev/tty || installer_rc=$?
    fi

    if [[ "${installer_rc}" -ne 0 ]]; then
        log_error "The SDRplay API installer stopped with code ${installer_rc}."
        log_error "You can install it yourself from: ${SDRPLAY_DOWNLOADS_URL}"
        exit 1
    fi

    ldconfig

    if ! sdrplay_api_installed; then
        log_error "The SDRplay API 3.x files are missing after the installation (license declined or installation cancelled)."
        log_error "Install SDRplay API 3.x from ${SDRPLAY_DOWNLOADS_URL}, then run this script again."
        exit 1
    fi

    if ! sdrplay_service_running && systemctl list-unit-files sdrplay.service 2>/dev/null | grep -q 'sdrplay.service'; then
        systemctl enable --now sdrplay.service || true
        sleep 1
    fi

    if ! sdrplay_service_running; then
        log_warn "SDRplay API 3.x is installed, but sdrplay.service is not running yet. A reboot may be needed."
    else
        log_info "SDRplay API 3.x is installed and sdrplay.service is running."
    fi

    SDRPLAY_JUST_INSTALLED=1
}

# ---------------------------------------------------------------------------
# Back up the existing installation (to go back if the update fails)
# ---------------------------------------------------------------------------
backup_existing_installation() {
    if [[ ! -x "${BIN_PATH}" && ! -d "${SHARE_DIR}" && ! -f "${LAUNCHER_PATH}" && ! -f "${UNIT_FILE}" ]]; then
        return 0
    fi

    HAD_PREVIOUS_INSTALL=1
    if [[ "${DRY_RUN}" -eq 1 ]]; then
        log_dry "Would back up the existing installation so that it can be restored automatically on failure."
        return 0
    fi

    if [[ -d /run/systemd/system ]] && systemctl is-active --quiet "${SERVICE_NAME}" 2>/dev/null; then
        PREV_SERVICE_ACTIVE=1
    fi

    BACKUP_DIR="${TMP_DIR}/backup"
    mkdir -p "${BACKUP_DIR}"

    if [[ -x "${BIN_PATH}" ]]; then
        cp -a "${BIN_PATH}" "${BACKUP_DIR}/binary"
    fi
    if [[ -d "${SHARE_DIR}" ]]; then
        mkdir -p "${BACKUP_DIR}/share"
        cp -a "${SHARE_DIR}/." "${BACKUP_DIR}/share/"
    fi
    if [[ -f "${LAUNCHER_PATH}" ]]; then
        cp -a "${LAUNCHER_PATH}" "${BACKUP_DIR}/launch.sh"
    fi
    if [[ -f "${UNIT_FILE}" ]]; then
        cp -a "${UNIT_FILE}" "${BACKUP_DIR}/unit.service"
    fi

    log_info "Previous installation backed up (it will be restored if something fails)."
}

# ---------------------------------------------------------------------------
# Build and install the binary and the web interface
# ---------------------------------------------------------------------------
build_and_install() {
    local src_dir="${TMP_DIR}/src"
    local jobs="1"
    if command -v nproc >/dev/null 2>&1; then
        jobs="$(nproc)"
    fi

    # Keep SDRplay support for an RTL-SDR dongle if the driver is already there.
    local with_sdrplay=1
    if [[ "${RECEIVER}" == "rtlsdr" ]] && ! sdrplay_api_installed; then
        with_sdrplay=0
    fi

    if [[ "${DRY_RUN}" -eq 1 ]]; then
        log_dry "Would build: make -j${jobs} SDRPLAY=${with_sdrplay} PREFIX=/usr/local PROGNAME=${APP_NAME} dump1090"
        log_dry "Would install the binary to ${BIN_PATH}"
        log_dry "Would install the web interface to ${SHARE_DIR}"
        return 0
    fi

    log_info "Building ${APP_NAME} (a few minutes on a Raspberry Pi)..."
    local build_log="${TMP_DIR}/build.log"
    CPATH="/usr/local/include${CPATH:+:${CPATH}}" \
    LIBRARY_PATH="/usr/local/lib${LIBRARY_PATH:+:${LIBRARY_PATH}}" \
        make -C "${src_dir}" clean >/dev/null

    local build_rc=0
    CPATH="/usr/local/include${CPATH:+:${CPATH}}" \
    LIBRARY_PATH="/usr/local/lib${LIBRARY_PATH:+:${LIBRARY_PATH}}" \
        make -C "${src_dir}" -j"${jobs}" \
            SDRPLAY="${with_sdrplay}" \
            PREFIX=/usr/local \
            PROGNAME="${APP_NAME}" \
            dump1090 >"${build_log}" 2>&1 || build_rc=$?

    if [[ "${build_rc}" -ne 0 || ! -x "${src_dir}/dump1090" ]]; then
        tail -n 20 "${build_log}" >&2
        log_error "Building ${APP_NAME} failed."
        if [[ "${HAD_PREVIOUS_INSTALL}" -eq 1 ]]; then
            log_info "The previous installation was not changed and still works."
        fi
        exit 1
    fi

    # Check that the new binary runs before touching the existing one
    if ! "${src_dir}/dump1090" --help >/dev/null 2>&1; then
        log_error "The new binary does not run correctly (missing shared library or invalid binary)."
        if [[ "${HAD_PREVIOUS_INSTALL}" -eq 1 ]]; then
            log_info "The previous installation was not changed and still works."
        fi
        exit 1
    fi

    # From here on, any error restores the backup automatically
    ROLLBACK_ARMED=1

    # Stop the existing service before replacing the files
    if [[ -d /run/systemd/system ]]; then
        if systemctl is-active --quiet "${SERVICE_NAME}" 2>/dev/null || [[ "$(systemctl is-active "${SERVICE_NAME}" 2>/dev/null || true)" == "activating" ]]; then
            log_info "Stopping ${SERVICE_NAME} before the update..."
            systemctl stop "${SERVICE_NAME}" || true
        fi
    fi

    log_info "Installing the binary to ${BIN_PATH}..."
    install -D -m 0755 -o root -g root "${src_dir}/dump1090" "${BIN_PATH}"

    log_info "Installing the web interface to ${SHARE_DIR}..."
    local stage_dir="${TMP_DIR}/share_stage"
    mkdir -p "${stage_dir}"
    cp -a "${src_dir}/public_html/." "${stage_dir}/"
    rm -rf "${SHARE_DIR}"
    mkdir -p "${SHARE_DIR}"
    cp -a "${stage_dir}/." "${SHARE_DIR}/"
    chown -R root:root "${SHARE_DIR}"
    find "${SHARE_DIR}" -type d -exec chmod 0755 {} +
    find "${SHARE_DIR}" -type f -exec chmod 0644 {} +
}

# ---------------------------------------------------------------------------
# Dedicated system user
# ---------------------------------------------------------------------------
ensure_system_user() {
    if id -u "${SERVICE_USER}" >/dev/null 2>&1; then
        log_info "System user '${SERVICE_USER}' already exists."
    else
        if [[ "${DRY_RUN}" -eq 1 ]]; then
            log_dry "Would create the system user '${SERVICE_USER}' (no login shell, no home folder)."
        else
            local nologin_shell="/usr/sbin/nologin"
            if [[ ! -x "${nologin_shell}" && -x /sbin/nologin ]]; then
                nologin_shell="/sbin/nologin"
            elif [[ ! -x "${nologin_shell}" ]]; then
                nologin_shell="/bin/false"
            fi
            log_info "Creating the dedicated system user '${SERVICE_USER}'..."
            useradd --system \
                --no-create-home \
                --home-dir /nonexistent \
                --shell "${nologin_shell}" \
                --comment "${APP_NAME} ADS-B decoder" \
                "${SERVICE_USER}"
        fi
    fi

    if getent group plugdev >/dev/null 2>&1; then
        if [[ "${DRY_RUN}" -eq 1 ]]; then
            log_dry "Would check that '${SERVICE_USER}' is in the 'plugdev' group."
        else
            usermod -aG plugdev "${SERVICE_USER}"
        fi
    fi
}

# ---------------------------------------------------------------------------
# Configuration file (/etc/default/dump1090-sdrplay)
# Never overwritten by an update!
# ---------------------------------------------------------------------------
install_default_config() {
    if [[ -f "${CONFIG_FILE}" ]]; then
        CONFIG_STATUS="kept, unchanged"
        log_info "Existing configuration file kept: ${CONFIG_FILE}"
        return 0
    fi

    if [[ "${DRY_RUN}" -eq 1 ]]; then
        CONFIG_STATUS="to be created"
        log_dry "Would create the default configuration file: ${CONFIG_FILE}"
        return 0
    fi

    CONFIG_STATUS="created"
    log_info "Creating the default configuration file: ${CONFIG_FILE}"
    cat > "${CONFIG_FILE}" <<'EOF'
# dump1090-sdrplay settings
# Everything is optional: the program works without changing anything here.
# After a change: sudo systemctl restart dump1090-sdrplay

# 1. Position of your antenna, to center the map and show distances.
#    Example: LAT="48.8566" and LON="2.3522"
LAT=""
LON=""

# 2. Map port: the number at the end of its address. "0" turns the map off.
HTTP_PORT="8080"

# 3. Antenna input, for receivers that have several: "A" or "B".
#    On an RSPduo, A is tuner 1 and B is tuner 2. No effect on an RSP1, RSP1A or RSP1B.
ANTENNA_PORT="B"

# 4. Power the antenna through the cable: "yes" or "no".
#    Turn it on only if your antenna or its amplifier needs it.
ANTENNA_POWER="no"

# 5. Also send unconfirmed repaired messages to other applications:
#    "yes" or "no". With "no", they stay on your map.
SEND_ALL="no"

# The advanced settings are described in docs/INSTALL.md.
EOF
    # Values already checked: only digits, a sign and a decimal point.
    sed -i \
        -e "s/^LAT=.*/LAT=\"${ANTENNA_LAT}\"/" \
        -e "s/^LON=.*/LON=\"${ANTENNA_LON}\"/" \
        -e "s/^HTTP_PORT=.*/HTTP_PORT=\"${HTTP_PORT_CHOICE}\"/" \
        "${CONFIG_FILE}"
    chown root:root "${CONFIG_FILE}"
    chmod 0644 "${CONFIG_FILE}"
}

# ---------------------------------------------------------------------------
# Script lanceur et service systemd
# ---------------------------------------------------------------------------
install_launcher_and_service() {
    if [[ "${DRY_RUN}" -eq 1 ]]; then
        log_dry "Would install the service launcher: ${LAUNCHER_PATH}"
        log_dry "Would install the systemd unit: ${UNIT_FILE}"
        log_dry "Would run: systemctl daemon-reload && systemctl enable ${SERVICE_NAME} && systemctl restart ${SERVICE_NAME}"
        return 0
    fi

    log_info "Installing the launcher to ${LAUNCHER_PATH}..."
    install -d -m 0755 -o root -g root "${LIB_DIR}"
    cat > "${LAUNCHER_PATH}" <<'EOF'
#!/usr/bin/env bash
# Starts dump1090-sdrplay with the settings from /etc/default/dump1090-sdrplay.
set -euo pipefail

BIN="/usr/local/bin/dump1090-sdrplay"
HTML_DIR="/usr/local/share/dump1090-sdrplay"
USB_DIR="${DUMP1090_USB_DIR:-/sys/bus/usb/devices}"

# Exit code read by systemd: a setting is wrong, so retrying is useless.
readonly BAD_SETTING=78

warn() {
    printf '[SETTING] %s\n' "$*" >&2
}

find_receiver() {
    local dev vendor product rtl=""
    for dev in "${USB_DIR}"/*; do
        [[ -r "${dev}/idVendor" && -r "${dev}/idProduct" ]] || continue
        read -r vendor < "${dev}/idVendor" || true
        read -r product < "${dev}/idProduct" || true
        case "${vendor}:${product}" in
            1df7:*) printf 'sdrplay'; return 0 ;;
            0bda:2832|0bda:2838) rtl="rtlsdr" ;;
        esac
    done
    printf '%s' "${rtl}"
}

# Decimal number between -max and max
is_coordinate() {
    [[ "$1" =~ ^[+-]?[0-9]+(\.[0-9]+)?$ ]] || return 1
    LC_ALL=C awk -v v="$1" -v max="$2" 'BEGIN { exit !(v >= -max && v <= max) }'
}

is_port() {
    [[ "$1" =~ ^[0-9]{1,5}$ ]] && (( 10#$1 <= 65535 ))
}

is_yes() {
    case "${1,,}" in
        yes|y|1|true) return 0 ;;
        *) return 1 ;;
    esac
}

args=(
    --net
    --quiet
    --html-dir "${HTML_DIR}"
)

receiver_type="${RECEIVER_TYPE:-auto}"
if [[ "${receiver_type}" == "auto" ]]; then
    receiver_type="$(find_receiver)"
    if [[ -z "${receiver_type}" ]]; then
        warn "No receiver found. Plug it into a USB port: retrying in 15 seconds."
        exit 1
    fi
fi

if [[ "${receiver_type}" == "sdrplay" ]]; then
    # At boot, give the SDRplay API daemon time to start
    wait_sec=0
    while ! pgrep -f '/opt/sdrplay_api/sdrplay_apiService' >/dev/null 2>&1 && [[ "${wait_sec}" -lt 10 ]]; do
        sleep 1
        wait_sec=$((wait_sec + 1))
    done

    args+=(--dev-sdrplay)
    if [[ -n "${RSP_GAIN_MODE:-}" ]]; then
        args+=(--rsp-gain-mode "${RSP_GAIN_MODE}")
    fi
    if [[ -n "${RSP_LNA_STATE:-}" ]]; then
        args+=(--rsp-lna-state "${RSP_LNA_STATE}")
    fi
    if [[ -n "${RSP_IFGR:-}" ]]; then
        args+=(--rsp-ifgr "${RSP_IFGR}")
    fi

    case "${ANTENNA_PORT:-}" in
        ""|B|b|2) ;;
        A|a|1)
            # Each option only applies to its own model; other models ignore it.
            args+=(--rsp2-antenna-portA --rspdx-antenna-portA --rspduo-tuner1)
            ;;
        *) warn "ANTENNA_PORT=\"${ANTENNA_PORT}\" ignored (expected: A or B)." ;;
    esac
    if is_yes "${ANTENNA_POWER:-no}"; then
        args+=(--enable-biasT)
    fi
elif [[ "${receiver_type}" == "rtlsdr" ]]; then
    case "${RTL_GAIN:-max}" in
        ""|max)
            ;;
        auto)
            args+=(--gain -10)
            ;;
        *)
            args+=(--gain "${RTL_GAIN}")
            ;;
    esac
else
    warn "RECEIVER_TYPE=\"${receiver_type}\" is invalid (expected: auto, sdrplay or rtlsdr)."
    exit "${BAD_SETTING}"
fi

if [[ "${OVERSAMPLE:-yes}" == "yes" ]]; then
    args+=(--oversample)
fi

# A decimal comma is accepted as a point.
lat="${LAT:-}"
lon="${LON:-}"
lat="${lat//,/.}"
lon="${lon//,/.}"
if [[ -n "${lat}" || -n "${lon}" ]]; then
    if is_coordinate "${lat}" 90 && is_coordinate "${lon}" 180; then
        args+=(--lat "${lat}" --lon "${lon}")
    else
        warn "Position ignored: LAT=\"${LAT:-}\" LON=\"${LON:-}\" is not valid (example: LAT=\"48.8566\" LON=\"2.3522\")."
    fi
fi

args+=(--json-location-accuracy "${JSON_LOCATION_ACCURACY:-1}")

if [[ -n "${NET_BIND_ADDRESS:-}" ]]; then
    args+=(--net-bind-address "${NET_BIND_ADDRESS}")
fi

http_port="${HTTP_PORT:-8080}"
if ! is_port "${http_port}"; then
    warn "HTTP_PORT=\"${http_port}\" is invalid (expected: a number, for example 8080)."
    exit "${BAD_SETTING}"
fi

args+=(
    --net-http-port "${http_port}"
    --net-ri-port "${RAW_INPUT_PORT:-0}"
    --net-ro-port "${RAW_OUTPUT_PORT:-30002}"
    --net-sbs-port "${SBS_OUTPUT_PORT:-30003}"
    --net-bi-port "${BEAST_INPUT_PORT:-0}"
    --net-bo-port "${BEAST_OUTPUT_PORT:-30005}"
)

if is_yes "${SEND_ALL:-no}"; then
    args+=(--net-send-all)
fi

if [[ -n "${EXTRA_OPTIONS:-}" ]]; then
    read -r -a extra_arr <<< "${EXTRA_OPTIONS}"
    args+=("${extra_arr[@]}")
fi

# Check the options without starting: the program refuses the final marker on
# purpose. If the marker is refused first, every option before it is valid.
marker="--end-of-options"
check="$("${BIN}" "${args[@]}" "${marker}" --help 2>&1 >/dev/null </dev/null || true)"
if [[ "${check}" != *"'${marker}'"* ]]; then
    if [[ "${check}" == *"'--dev-sdrplay'"* ]]; then
        warn "This program was installed without the SDRplay driver. Run the installer again with the receiver plugged in."
    else
        warn "An option is unknown or incomplete. Check EXTRA_OPTIONS=\"${EXTRA_OPTIONS:-}\" and the advanced settings."
        if [[ -n "${check}" ]]; then
            warn "Details: $(head -n 1 <<< "${check}")"
        fi
    fi
    exit "${BAD_SETTING}"
fi

exec "${BIN}" "${args[@]}"
EOF
    chown root:root "${LAUNCHER_PATH}"
    chmod 0755 "${LAUNCHER_PATH}"

    log_info "Installing the systemd unit to ${UNIT_FILE}..."
    cat > "${UNIT_FILE}" <<EOF
[Unit]
Description=${APP_NAME} ADS-B decoder
Documentation=https://github.com/${GITHUB_REPO}
After=network-online.target sdrplay.service
Wants=network-online.target sdrplay.service
StartLimitIntervalSec=0

[Service]
Type=simple
User=${SERVICE_USER}
Group=${SERVICE_USER}
EnvironmentFile=-${CONFIG_FILE}
ExecStart=${LAUNCHER_PATH}
Restart=on-failure
RestartSec=15
RestartPreventExitStatus=78
NoNewPrivileges=yes
SyslogIdentifier=${APP_NAME}

[Install]
WantedBy=multi-user.target
EOF
    chown root:root "${UNIT_FILE}"
    chmod 0644 "${UNIT_FILE}"

    log_info "Enabling and starting ${SERVICE_NAME}..."
    systemctl daemon-reload
    systemctl enable "${SERVICE_NAME}" 2>/dev/null
    systemctl reset-failed "${SERVICE_NAME}" 2>/dev/null || true
    START_TIME="$(date +%s)"
    systemctl restart "${SERVICE_NAME}"
}

# ---------------------------------------------------------------------------
# Check that the program is really running, and whether it hears aircraft
# ---------------------------------------------------------------------------
map_host() {
    local address
    address="$(read_config_value "NET_BIND_ADDRESS" "")"
    printf '%s' "${address:-$1}"
}

# Number of messages received since startup; empty if the map does not respond
received_messages() {
    local port
    port="$(read_config_value "HTTP_PORT" "${DEFAULT_HTTP_PORT}")"
    [[ "${port}" == "0" ]] && return 0
    curl -fsS --noproxy '*' --max-time 2 "http://$(map_host 127.0.0.1):${port}/data/aircraft.json" 2>/dev/null \
        | grep -oE '"messages"[[:space:]]*:[[:space:]]*[0-9]+' \
        | head -n 1 | grep -oE '[0-9]+$' || true
}

# START_RESULT: receiving | quiet | running (map turned off) | stopped
check_start() {
    if [[ "${DRY_RUN}" -eq 1 ]]; then
        return 0
    fi
    log_info "Checking reception (20 seconds at most)..."
    local i state restarts messages=""
    for (( i = 0; i < 20; i++ )); do
        sleep 1
        state="$(systemctl is-active "${SERVICE_NAME}" 2>/dev/null || true)"
        restarts="$(systemctl show -p NRestarts --value "${SERVICE_NAME}" 2>/dev/null || true)"
        if [[ "${state}" != "active" || "${restarts:-0}" != "0" ]]; then
            START_RESULT="stopped"
            return 0
        fi
        messages="$(received_messages)"
        if [[ -n "${messages}" && "${messages}" -gt 0 ]]; then
            START_RESULT="receiving"
            return 0
        fi
    done
    if [[ -n "${messages}" ]]; then
        START_RESULT="quiet"
    elif [[ "$(read_config_value "HTTP_PORT" "${DEFAULT_HTTP_PORT}")" == "0" ]]; then
        START_RESULT="running"
    else
        START_RESULT="stopped"
    fi
}

# A version that was running must not be replaced by one that does not start.
stop_if_update_failed() {
    if [[ "${START_RESULT}" != "stopped" || "${HAD_PREVIOUS_INSTALL}" -ne 1 || "${PREV_SERVICE_ACTIVE}" -ne 1 ]]; then
        return 0
    fi
    log_error "The new version does not start. Last lines of the log:"
    journalctl -u "${SERVICE_NAME}" -n 5 --no-pager -o cat >&2 || true
    exit 1
}

# ---------------------------------------------------------------------------
# Final summary
# ---------------------------------------------------------------------------
detect_host_ip() {
    local ip=""
    if command -v hostname >/dev/null 2>&1; then
        ip="$(hostname -I 2>/dev/null | awk '{print $1}' || true)"
    fi
    if [[ -z "${ip}" ]]; then
        ip="127.0.0.1"
    fi
    printf '%s' "${ip}"
}

print_summary() {
    local http_port map_url
    http_port="$(read_config_value "HTTP_PORT" "${HTTP_PORT_CHOICE}")"
    map_url="http://$(map_host "$(detect_host_ip)"):${http_port}/"

    printf '\n=================================================================\n'
    if [[ "${DRY_RUN}" -eq 1 ]]; then
        printf '  Dry run finished: nothing was changed.\n'
        printf '  Version to install: %s\n' "${RESOLVED_VERSION}"
        printf '=================================================================\n'
        return 0
    fi

    case "${START_RESULT}" in
        receiving)
            printf '  It is receiving! Here is your map: %s\n' "${map_url}"
            ;;
        quiet)
            printf '  The program is running, but no aircraft heard yet.\n'
            printf '  Your map: %s\n' "${map_url}"
            printf '  If it stays empty, check the antenna and its connector.\n'
            ;;
        running)
            printf '  The program is running (map turned off in your settings).\n'
            ;;
        *)
            printf '  The program is installed, but it is not receiving yet.\n'
            explain_stop
            ;;
    esac
    printf '=================================================================\n'
    printf '  Version:  %s\n' "${RESOLVED_VERSION}"
    printf '  Settings: sudo nano %s (%s)\n' "${CONFIG_FILE}" "${CONFIG_STATUS}"
    printf '  Log:      sudo journalctl -u %s -n 50\n' "${APP_NAME}"
    if [[ "${RECEIVER}" == "sdrplay" && "${CONFIG_STATUS}" == "created" ]]; then
        printf '\n  Does your antenna have an amplifier powered through the cable?\n'
        printf '  Set ANTENNA_POWER="yes" in the settings, then run:\n'
        printf '  sudo systemctl restart %s\n' "${APP_NAME}"
    fi
    printf '=================================================================\n'

    if [[ "${SDRPLAY_JUST_INSTALLED}" -eq 1 && "${START_RESULT}" != "receiving" ]]; then
        printf '\n'
        log_info "The SDRplay driver has just been installed: reboot the machine (sudo reboot)."
    fi
}

explain_stop() {
    local recent
    recent="$(journalctl -u "${SERVICE_NAME}" --since "@${START_TIME}" -n 30 --no-pager -o cat 2>/dev/null || true)"
    if [[ "${recent}" == *"[SETTING]"* ]]; then
        printf '%s\n' "${recent}" | grep -F '[SETTING]' | tail -n 2 | sed 's/^\[SETTING\]/ /'
    elif [[ "${recent}" == *"Couldn't find a RSP"* || "${recent}" == *"No supported RTLSDR devices found"* ]]; then
        printf '  No receiver found. Plug it into a USB port: the program\n'
        printf '  tries again by itself every 15 seconds.\n'
    else
        printf '  Last lines of the log:\n'
        printf '%s\n' "${recent}" | tail -n 4 | sed 's/^/    /'
    fi
}

# ---------------------------------------------------------------------------
# Main entry point
# ---------------------------------------------------------------------------
main() {
    parse_args "$@"
    check_privileges
    check_os_and_arch
    check_conflicts
    detect_receiver

    if [[ "${DRY_RUN}" -eq 0 ]]; then
        TMP_DIR="$(mktemp -d)"
    fi

    # 1. Check and fetch the sources BEFORE installing apt packages or the SDRplay API
    prepare_sources

    ask_antenna_position

    # 2. System dependencies and official SDRplay driver
    install_apt_dependencies
    ensure_sdrplay_api

    # 3. Backup if needed, build, install and start the service
    backup_existing_installation
    build_and_install
    ensure_system_user
    install_default_config
    install_launcher_and_service
    check_start
    stop_if_update_failed

    # Installation succeeded: turn off the automatic restore
    ROLLBACK_ARMED=0
    print_summary
}

main "$@"
