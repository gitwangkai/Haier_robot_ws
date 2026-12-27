#!/bin/bash
set -e

echo "[OTA] pre_install start"

if [ -n "${OTA_SERVICE_NAME:-}" ] && [ "${OTA_DRY_RUN:-0}" != "1" ]; then
    systemctl stop "$OTA_SERVICE_NAME" || true
fi

if [ "${OTA_DRY_RUN:-0}" != "1" ]; then
    if [ -n "${OTA_BACKUP_ROOT:-}" ]; then
        backup_root="${OTA_BACKUP_ROOT%/}"
        if [ -z "$backup_root" ]; then
            backup_root="/"
        fi
        mkdir -p "$backup_root"

        install_src="${OTA_ROS_INSTALL_DIR:-}"
        install_src="${install_src%/}"
        if [ -n "$install_src" ] && [ -d "$install_src" ]; then
            backup_ts="$(date +%s)"
            backup_base="${backup_root}/install_${backup_ts}"
            backup_dir="$backup_base"
            if [ -e "$backup_dir" ]; then
                suffix=1
                while [ -e "$(printf '%s_%02d' "$backup_base" "$suffix")" ]; do
                    suffix=$((suffix + 1))
                done
                backup_dir="$(printf '%s_%02d' "$backup_base" "$suffix")"
            fi

            cp -a "$install_src" "$backup_dir"
            echo "[OTA] backup created at $backup_dir"

            backup_keep="${OTA_BACKUP_KEEP:-3}"
            if ! [[ "$backup_keep" =~ ^[1-9][0-9]*$ ]]; then
                echo "[OTA] WARN: invalid OTA_BACKUP_KEEP='${backup_keep}' (must be positive integer >= 1); falling back to 3"
                backup_keep=3
            fi

            backups=()
            while IFS= read -r entry; do
                if [ -n "$entry" ]; then
                    backups+=("$entry")
                fi
            done < <(find "$backup_root" -mindepth 1 -maxdepth 1 -type d -name 'install_*' | LC_ALL=C sort)

            total_backups="${#backups[@]}"
            if [ "$total_backups" -gt "$backup_keep" ]; then
                prune_count=$((total_backups - backup_keep))
                idx=0
                while [ "$idx" -lt "$prune_count" ]; do
                    old_backup="${backups[$idx]}"
                    if [ "$old_backup" != "$backup_dir" ]; then
                        rm -rf "$old_backup"
                        echo "[OTA] pruned old backup: $old_backup"
                    fi
                    idx=$((idx + 1))
                done
            fi
        fi
    else
        echo "[OTA] WARN: OTA_BACKUP_ROOT is unset; skipping backup"
    fi
else
    echo "[OTA] dry-run: skipping service stop, backup, and retention rotation"
fi

if command -v dpkg >/dev/null 2>&1; then
    if ! dpkg -s ros-humble-libg2o >/dev/null 2>&1; then
        if [ "${OTA_ALLOW_APT_INSTALL:-0}" = "1" ] && [ "${OTA_DRY_RUN:-0}" != "1" ]; then
            echo "[OTA] ros-humble-libg2o not installed; attempting opt-in apt install"
            sudo apt -o Acquire::http::Timeout=10 -o Acquire::Retries=1 update || true
            sudo apt -o Acquire::http::Timeout=10 -o Acquire::Retries=1 install -y --no-install-recommends ros-humble-libg2o || true
        else
            echo "[OTA] WARN: ros-humble-libg2o is not installed; skipping apt install (set OTA_ALLOW_APT_INSTALL=1 to allow online install)"
        fi
    fi
else
    echo "[OTA] WARN: dpkg not available; skipping ros-humble-libg2o dependency check"
fi

if [ -n "${OTA_WORKSPACE_ROOT:-}" ] && [ -e "$OTA_WORKSPACE_ROOT" ]; then
    df -h "$OTA_WORKSPACE_ROOT" || true
fi

echo "[OTA] pre_install done"
