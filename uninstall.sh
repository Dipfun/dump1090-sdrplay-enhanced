#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (C) 2026 Dipfun
#
# Uninstaller for dump1090-sdrplay
# Stops and removes the systemd service, the binary, the web interface,
# the launcher and the dedicated system user. Asks before removing the
# configuration. Never changes the SDRplay API or sdrplay.service.
#
# Usage:
#   sudo ./uninstall.sh [--dry-run] [--keep-config | --purge] [--help]
#

set -euo pipefail

readonly APP_NAME="dump1090-sdrplay"
readonly SERVICE_NAME="${APP_NAME}.service"
readonly SERVICE_USER="dump1090-sdrplay"
readonly BIN_PATH="/usr/local/bin/${APP_NAME}"
readonly LIB_DIR="/usr/local/lib/${APP_NAME}"
readonly SHARE_DIR="/usr/local/share/${APP_NAME}"
readonly CONFIG_FILE="/etc/default/${APP_NAME}"
readonly UNIT_FILE="/etc/systemd/system/${SERVICE_NAME}"

DRY_RUN=0
CONFIG_ACTION="ask" # ask | keep | purge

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

usage() {
    cat <<EOF
Usage: sudo bash uninstall.sh [OPTIONS]

Uninstalls ${APP_NAME}: service, binary, web interface and system user.
By default, asks before removing ${CONFIG_FILE}.
The SDRplay API driver and sdrplay.service are NEVER changed or removed.

Options:
  --dry-run      Show what would be removed without changing anything.
  --keep-config  Keep ${CONFIG_FILE} without asking.
  --purge        Remove ${CONFIG_FILE} without asking.
  -h, --help     Show this help and exit.
EOF
}

parse_args() {
    while [[ $# -gt 0 ]]; do
        case "$1" in
            --dry-run)
                DRY_RUN=1
                shift
                ;;
            --keep-config)
                CONFIG_ACTION="keep"
                shift
                ;;
            --purge)
                CONFIG_ACTION="purge"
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
}

check_privileges() {
    if [[ "${EUID}" -ne 0 ]]; then
        if [[ "${DRY_RUN}" -eq 1 ]]; then
            log_dry "Running without root privileges; a real uninstallation needs sudo."
        else
            log_error "This uninstaller must be run with sudo (for example: sudo bash uninstall.sh)."
            exit 1
        fi
    fi
}

remove_service() {
    local has_systemd=0
    if [[ -d /run/systemd/system ]] && command -v systemctl >/dev/null 2>&1; then
        has_systemd=1
    fi

    if [[ "${has_systemd}" -eq 1 ]]; then
        local svc_state=""
        svc_state="$(systemctl is-active "${SERVICE_NAME}" 2>/dev/null || true)"
        if [[ "${DRY_RUN}" -eq 1 ]]; then
            if [[ "${svc_state}" == "active" || "${svc_state}" == "activating" || "${svc_state}" == "reloading" ]]; then
                log_dry "Would stop ${SERVICE_NAME} (current state: ${svc_state})"
            fi
            if systemctl is-enabled --quiet "${SERVICE_NAME}" 2>/dev/null; then
                log_dry "Would disable ${SERVICE_NAME}"
            fi
        else
            # Always stop: avoids a race if the service is in 'activating (auto-restart)'
            if [[ -f "${UNIT_FILE}" || "${svc_state}" == "active" || "${svc_state}" == "activating" || "${svc_state}" == "reloading" ]]; then
                log_info "Stopping ${SERVICE_NAME}..."
                systemctl stop "${SERVICE_NAME}" 2>/dev/null || true
            fi
            if systemctl is-enabled --quiet "${SERVICE_NAME}" 2>/dev/null; then
                log_info "Disabling ${SERVICE_NAME}..."
                systemctl disable "${SERVICE_NAME}" 2>/dev/null || true
            fi
        fi
    fi

    if [[ -f "${UNIT_FILE}" ]]; then
        if [[ "${DRY_RUN}" -eq 1 ]]; then
            log_dry "Would remove ${UNIT_FILE} and run systemctl daemon-reload"
        else
            log_info "Removing the systemd unit ${UNIT_FILE}..."
            rm -f "${UNIT_FILE}"
            if [[ "${has_systemd}" -eq 1 ]]; then
                systemctl daemon-reload
                systemctl reset-failed "${SERVICE_NAME}" 2>/dev/null || true
            fi
        fi
    else
        log_info "Systemd unit ${UNIT_FILE} not present (skipped)."
    fi
}

remove_files() {
    local target
    for target in "${BIN_PATH}" "${LIB_DIR}" "${SHARE_DIR}"; do
        if [[ -e "${target}" || -L "${target}" ]]; then
            if [[ "${DRY_RUN}" -eq 1 ]]; then
                log_dry "Would remove ${target}"
            else
                log_info "Removing ${target}..."
                rm -rf "${target}"
            fi
        else
            log_info "Path ${target} not present (skipped)."
        fi
    done
}

remove_system_user() {
    if id -u "${SERVICE_USER}" >/dev/null 2>&1; then
        if [[ "${DRY_RUN}" -eq 1 ]]; then
            log_dry "Would remove the system user '${SERVICE_USER}'"
        else
            log_info "Removing the dedicated system user '${SERVICE_USER}'..."
            userdel "${SERVICE_USER}" 2>/dev/null || log_warn "Could not remove user '${SERVICE_USER}' (it may still own a running process)."
        fi
    else
        log_info "System user '${SERVICE_USER}' not present (skipped)."
    fi

    if getent group "${SERVICE_USER}" >/dev/null 2>&1; then
        if [[ "${DRY_RUN}" -eq 1 ]]; then
            log_dry "Would remove the system group '${SERVICE_USER}'"
        else
            groupdel "${SERVICE_USER}" 2>/dev/null || true
        fi
    fi
}

handle_config_file() {
    if [[ ! -f "${CONFIG_FILE}" ]]; then
        log_info "Configuration file ${CONFIG_FILE} not present (skipped)."
        return 0
    fi

    case "${CONFIG_ACTION}" in
        keep)
            log_info "Configuration file kept: ${CONFIG_FILE}"
            return 0
            ;;
        purge)
            if [[ "${DRY_RUN}" -eq 1 ]]; then
                log_dry "Would remove the configuration file: ${CONFIG_FILE}"
            else
                log_info "Removing the configuration file: ${CONFIG_FILE}"
                rm -f "${CONFIG_FILE}"
            fi
            return 0
            ;;
        ask)
            if [[ "${DRY_RUN}" -eq 1 ]]; then
                log_dry "Would ask before removing: ${CONFIG_FILE}"
                return 0
            fi

            local reply=""
            if [[ -t 0 ]]; then
                read -r -p "Remove the configuration file ${CONFIG_FILE}? [y/N] " reply || true
            elif [[ -r /dev/tty ]]; then
                read -r -p "Remove the configuration file ${CONFIG_FILE}? [y/N] " reply < /dev/tty || true
            else
                log_warn "Non-interactive session: keeping ${CONFIG_FILE} (use --purge to remove it)."
                return 0
            fi

            case "${reply}" in
                [Yy]|[Yy][Ee][Ss])
                    log_info "Removing the configuration file: ${CONFIG_FILE}"
                    rm -f "${CONFIG_FILE}"
                    ;;
                *)
                    log_info "Configuration file kept: ${CONFIG_FILE}"
                    ;;
            esac
            ;;
    esac
}

print_summary() {
    printf '\n'
    printf '=================================================================\n'
    if [[ "${DRY_RUN}" -eq 1 ]]; then
        printf '  %s: UNINSTALL DRY RUN FINISHED\n' "${APP_NAME}"
    else
        printf '  %s: UNINSTALLED\n' "${APP_NAME}"
    fi
    printf '=================================================================\n'
    printf '  Note: the SDRplay API 3.x driver and sdrplay.service were\n'
    printf '  deliberately NOT changed or removed.\n'
    printf '=================================================================\n'
}

main() {
    parse_args "$@"
    check_privileges
    remove_service
    remove_files
    remove_system_user
    handle_config_file
    print_summary
}

main "$@"
