#!/bin/bash
set -e

echo "[OTA] post_install start"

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
        echo "[OTA] WARN: rejecting service template containing unexpanded @HAIER_WS@: $candidate"
        return 1
    fi
    return 0
}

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

if [ -n "${OTA_SERVICE_NAME:-}" ] && [ "${OTA_DRY_RUN:-0}" != "1" ] && [ -z "$service_source" ]; then
    echo "[OTA] ERROR: no valid service template found (checked: $SERVICE_TEMPLATE, $SERVICE_FALLBACK_TEMPLATE)"
    exit 1
fi

if [ -n "${OTA_SERVICE_NAME:-}" ] && [ "${OTA_DRY_RUN:-0}" != "1" ] && [ -n "$service_source" ]; then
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
        echo "[OTA] ERROR: rendered service unit still contains unexpanded placeholder; aborting without overwriting $SERVICE_INSTALL_PATH"
        exit 1
    fi

    chmod 644 "$tmp_unit"
    mv -f "$tmp_unit" "$SERVICE_INSTALL_PATH"
    tmp_unit=""
fi

if [ -n "${OTA_SERVICE_NAME:-}" ] && [ -d "$SERVICE_DROPIN_DIR" ]; then
    codeup_dropin="${SERVICE_DROPIN_DIR}/90-codeup.conf"
    if [ -e "$codeup_dropin" ] || [ -L "$codeup_dropin" ]; then
        if [ "${OTA_DRY_RUN:-0}" = "1" ]; then
            echo "[OTA] WARN: legacy drop-in detected (dry-run, not modified): $codeup_dropin"
        elif [ "${OTA_KEEP_CODEUP_DROPIN:-0}" = "1" ]; then
            echo "[OTA] WARN: keeping legacy drop-in per OTA_KEEP_CODEUP_DROPIN=1: $codeup_dropin"
        else
            dropin_backup_root="${OTA_BACKUP_ROOT:-/tmp}"
            dropin_backup_root="${dropin_backup_root%/}"
            if [ -z "$dropin_backup_root" ]; then
                dropin_backup_root="/"
            fi
            mkdir -p "$dropin_backup_root"
            dropin_backup_base="${dropin_backup_root}/dropin_90-codeup.conf.$(date +%s)"
            dropin_backup="$dropin_backup_base"
            if [ -e "$dropin_backup" ]; then
                suffix=1
                while [ -e "$(printf '%s_%02d' "$dropin_backup_base" "$suffix")" ]; do
                    suffix=$((suffix + 1))
                done
                dropin_backup="$(printf '%s_%02d' "$dropin_backup_base" "$suffix")"
            fi
            mv "$codeup_dropin" "$dropin_backup"
            echo "[OTA] quarantined legacy drop-in $codeup_dropin -> $dropin_backup"
        fi
    fi

    for dropin_file in "$SERVICE_DROPIN_DIR"/*.conf; do
        [ -e "$dropin_file" ] || [ -L "$dropin_file" ] || continue
        if [ "$(basename "$dropin_file")" = "90-codeup.conf" ]; then
            continue
        fi
        echo "[OTA] WARN: systemd drop-in present (may override unit settings): $dropin_file"
    done
fi

if [ -n "${OTA_SERVICE_NAME:-}" ] && [ "${OTA_DRY_RUN:-0}" != "1" ]; then
    systemctl daemon-reload
    systemctl enable "$OTA_SERVICE_NAME"
    systemctl start "$OTA_SERVICE_NAME"
fi

echo "[OTA] post_install done"
