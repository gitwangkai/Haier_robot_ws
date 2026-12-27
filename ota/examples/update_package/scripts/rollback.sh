#!/bin/bash
set -e

echo "[OTA] rollback start"

OTA_SYSTEMD_DIR="${OTA_SYSTEMD_DIR:-/etc/systemd/system}"
OTA_SYSTEMD_DIR="${OTA_SYSTEMD_DIR%/}"
if [ -z "$OTA_SYSTEMD_DIR" ]; then
    OTA_SYSTEMD_DIR="/"
fi

SERVICE_TEMPLATE="${OTA_EXTRACT_DIR:-}/app/scripts/${OTA_SERVICE_NAME:-}"
SERVICE_FALLBACK_TEMPLATE="${OTA_ROS_INSTALL_DIR:-}/share/robot_bringup/script/${OTA_SERVICE_NAME:-}"
SERVICE_INSTALL_PATH="${OTA_SYSTEMD_DIR}/${OTA_SERVICE_NAME:-}"
SERVICE_DROPIN_DIR="${OTA_SYSTEMD_DIR}/${OTA_SERVICE_NAME:-}.d"
SERVICE_EXEC_START="${OTA_ROS_INSTALL_DIR:-}/share/robot_bringup/script/ros2_robot_start.bash"

tmp_unit=""
cleanup() {
    if [ -n "${tmp_unit:-}" ] && [ -e "$tmp_unit" ]; then
        rm -f "$tmp_unit"
    fi
}
trap cleanup EXIT

is_safe_install_dir() {
    local dir="$1"
    if [ -z "$dir" ] || [ "$dir" = "/" ]; then
        return 1
    fi
    case "$dir" in
        *[!/]*) return 0 ;;
        *) return 1 ;;
    esac
}

validate_install_dir() {
    local dir="$1"
    if ! is_safe_install_dir "$dir"; then
        echo "[OTA] ERROR: invalid OTA_ROS_INSTALL_DIR='${dir}' (must be non-empty and not '/')"
        exit 1
    fi
}

escape_sed_replacement() {
    printf '%s' "$1" | sed -e 's/[\\&|]/\\&/g'
}

is_valid_template() {
    local candidate="$1"
    if [ ! -f "$candidate" ]; then
        return 1
    fi
    if grep -Fq '@HAIER_WS@' "$candidate"; then
        echo "[OTA] WARN: rejecting rollback service template containing unexpanded @HAIER_WS@: $candidate"
        return 1
    fi
    return 0
}

is_valid_installed_unit() {
    local unit_file="$1"
    if [ ! -s "$unit_file" ]; then
        return 1
    fi
    if grep -Eq '@HAIER_WS@|__OTA_' "$unit_file"; then
        return 1
    fi
    return 0
}

latest_backup=""
if [ -n "${OTA_BACKUP_ROOT:-}" ] && [ -d "$OTA_BACKUP_ROOT" ]; then
    backup_root="${OTA_BACKUP_ROOT%/}"
    if [ -z "$backup_root" ]; then
        backup_root="/"
    fi
    latest_backup="$(find "$backup_root" -mindepth 1 -maxdepth 1 -type d -name 'install_*' | LC_ALL=C sort | tail -n 1 || true)"
else
    echo "[OTA] WARN: backup root not found: ${OTA_BACKUP_ROOT:-<unset>}"
fi

if [ -z "$latest_backup" ]; then
    echo "[OTA] WARN: no backup directory found under ${OTA_BACKUP_ROOT:-<unset>}; skipping install restore"
elif [ "${OTA_DRY_RUN:-0}" = "1" ]; then
    echo "[OTA] dry-run: would restore $OTA_ROS_INSTALL_DIR from $latest_backup"
else
    validate_install_dir "${OTA_ROS_INSTALL_DIR:-}"
    rm -rf "$OTA_ROS_INSTALL_DIR"
    mkdir -p "$OTA_ROS_INSTALL_DIR"
    cp -a "$latest_backup"/. "$OTA_ROS_INSTALL_DIR"
    echo "[OTA] rollback restored from $latest_backup"
fi

if [ "${OTA_DRY_RUN:-0}" != "1" ]; then
    if is_safe_install_dir "${OTA_ROS_INSTALL_DIR:-}"; then
        if [ -d "$OTA_ROS_INSTALL_DIR/bin" ]; then
            chmod +x "$OTA_ROS_INSTALL_DIR"/bin/* 2>/dev/null || true
        fi

        if [ -f "$SERVICE_EXEC_START" ]; then
            chmod +x "$SERVICE_EXEC_START" || true
        fi
    fi
fi

service_source=""
if [ -n "${OTA_SERVICE_NAME:-}" ]; then
    if [ -n "${OTA_EXTRACT_DIR:-}" ] && is_valid_template "$SERVICE_TEMPLATE"; then
        service_source="$SERVICE_TEMPLATE"
    elif [ -n "${OTA_ROS_INSTALL_DIR:-}" ] && is_valid_template "$SERVICE_FALLBACK_TEMPLATE"; then
        service_source="$SERVICE_FALLBACK_TEMPLATE"
    fi
fi

if [ -n "${OTA_SERVICE_NAME:-}" ] && [ "${OTA_DRY_RUN:-0}" != "1" ]; then
    if [ -n "$service_source" ]; then
        validate_install_dir "${OTA_ROS_INSTALL_DIR:-}"
        mkdir -p "$OTA_SYSTEMD_DIR"
        tmp_unit="$(mktemp "${OTA_SYSTEMD_DIR}/.${OTA_SERVICE_NAME}.tmp.XXXXXX")"

        escaped_install_dir="$(escape_sed_replacement "$OTA_ROS_INSTALL_DIR")"
        escaped_service_name="$(escape_sed_replacement "$OTA_SERVICE_NAME")"

        sed \
            -e "s|__OTA_ROS_INSTALL_DIR__|${escaped_install_dir}|g" \
            -e "s|__OTA_SERVICE_NAME__|${escaped_service_name}|g" \
            "$service_source" > "$tmp_unit"

        if grep -Eq '@HAIER_WS@|__OTA_ROS_INSTALL_DIR__|__OTA_SERVICE_NAME__' "$tmp_unit"; then
            echo "[OTA] ERROR: rendered rollback service unit still contains unexpanded placeholder; aborting without overwriting $SERVICE_INSTALL_PATH"
            exit 1
        fi

        chmod 644 "$tmp_unit"
        mv -f "$tmp_unit" "$SERVICE_INSTALL_PATH"
        tmp_unit=""
    elif is_valid_installed_unit "$SERVICE_INSTALL_PATH"; then
        echo "[OTA] WARN: no valid rollback service template found; preserving existing valid unit at $SERVICE_INSTALL_PATH"
    else
        echo "[OTA] ERROR: no valid rollback service template found (checked: $SERVICE_TEMPLATE, $SERVICE_FALLBACK_TEMPLATE) and no valid existing unit at $SERVICE_INSTALL_PATH"
        exit 1
    fi
fi

if [ -n "${OTA_SERVICE_NAME:-}" ]; then
    if [ "${OTA_RESTORE_CODEUP_DROPIN:-0}" = "1" ] && [ "${OTA_DRY_RUN:-0}" != "1" ]; then
        latest_dropin=""
        if [ -n "${OTA_BACKUP_ROOT:-}" ] && [ -d "$OTA_BACKUP_ROOT" ]; then
            dropin_backup_root="${OTA_BACKUP_ROOT%/}"
            if [ -z "$dropin_backup_root" ]; then
                dropin_backup_root="/"
            fi
            latest_dropin="$(find "$dropin_backup_root" -mindepth 1 -maxdepth 1 \( -type f -o -type l \) -name 'dropin_90-codeup.conf.*' | LC_ALL=C sort | tail -n 1 || true)"
        fi
        if [ -n "$latest_dropin" ]; then
            mkdir -p "$SERVICE_DROPIN_DIR"
            cp -a "$latest_dropin" "${SERVICE_DROPIN_DIR}/90-codeup.conf"
            echo "[OTA] restored quarantined drop-in $latest_dropin -> ${SERVICE_DROPIN_DIR}/90-codeup.conf"
        else
            echo "[OTA] WARN: OTA_RESTORE_CODEUP_DROPIN=1 set, but no quarantined dropin_90-codeup.conf.* found in ${OTA_BACKUP_ROOT:-<unset>}"
        fi
    fi

    if [ -d "$SERVICE_DROPIN_DIR" ]; then
        for dropin_file in "$SERVICE_DROPIN_DIR"/*.conf; do
            [ -e "$dropin_file" ] || [ -L "$dropin_file" ] || continue
            echo "[OTA] WARN: systemd drop-in present (may override unit settings): $dropin_file"
        done
    fi
fi

if [ -n "${OTA_SERVICE_NAME:-}" ] && [ "${OTA_DRY_RUN:-0}" != "1" ]; then
    systemctl daemon-reload
    systemctl enable "$OTA_SERVICE_NAME"
    systemctl start "$OTA_SERVICE_NAME"
fi

echo "[OTA] rollback done"
