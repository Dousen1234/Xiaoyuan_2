#!/usr/bin/env bash
# =============================================================================
#  手爪驱动板固件烧录脚本 (STM32F103C8T6 / ST-Link SWD)
# -----------------------------------------------------------------------------
#  ⚠ 本脚本会通过 ST-Link 直接改写 Flash。执行前请确认：
#     1) 已断电或已确认电机侧不会意外动作
#     2) 已用 `./burn.sh backup` 备份过当前固件
#     3) 已知回滚方式（./burn.sh rollback）
#
#  ⚠ st-flash 不能解析 Intel HEX：脚本内部会自动 objcopy 转 .bin 再烧。
#     直接 `st-flash write xxx.hex` 会报
#     "ERROR: The size exceeds the size of the flash"。
#
#  用法： ./burn.sh <子命令> [参数] [--dry-run] [--yes]
#     check                     只列工具版本与固件清单/md5（不接触设备）
#     backup [out.bin]          回读整片 64KB Flash 存档
#     flash <file.hex|.bin>     擦除 + 写入 + 复位
#     write <file.hex|.bin>     只写入（不擦除）
#     erase                     整片擦除
#     rollback [file.hex|.bin]  烧回旧固件（默认 legacy/firmware_hex_bin/）
#     unbrick <file.hex|.bin>   connect-under-reset 抢救变砖
#
#  --dry-run   只打印将要执行的命令，不做任何实际操作
#  --yes       跳过交互确认（危险，仅在明确知道后果时使用）
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
FLASH_BASE="0x08000000"
FLASH_SIZE="0x10000"          # STM32F103C8T6 = 64 KB
BACKUP_DIR="${SCRIPT_DIR}/firmware_backup/$(date +%Y-%m-%d)"

DRY_RUN=0
ASSUME_YES=0
ARGS=()
for arg in "$@"; do
    case "$arg" in
        --dry-run) DRY_RUN=1 ;;
        --yes|-y)  ASSUME_YES=1 ;;
        *)         ARGS+=("$arg") ;;
    esac
done

CMD="${ARGS[0]:-help}"
PARAM="${ARGS[1]:-}"

# ------------------------------------------------------------------ 输出工具
if [[ -t 1 ]]; then
    C_RED=$'\033[31m'; C_GRN=$'\033[32m'; C_YEL=$'\033[33m'
    C_CYN=$'\033[36m'; C_DIM=$'\033[2m';  C_RST=$'\033[0m'
else
    C_RED=; C_GRN=; C_YEL=; C_CYN=; C_DIM=; C_RST=
fi
rule()  { printf '%s\n' "${C_DIM}------------------------------------------------------------${C_RST}"; }
head1() { printf '\n%s== %s ==%s\n' "${C_CYN}" "$*" "${C_RST}"; }
info()  { printf '%s[信息]%s %s\n' "${C_CYN}" "${C_RST}" "$*"; }
warn()  { printf '%s[警告]%s %s\n' "${C_YEL}" "${C_RST}" "$*"; }
err()   { printf '%s[错误]%s %s\n' "${C_RED}" "${C_RST}" "$*" >&2; }
ok()    { printf '%s[ OK ]%s %s\n' "${C_GRN}" "${C_RST}" "$*"; }

# 执行命令（--dry-run 时只打印）
run() {
    if [[ $DRY_RUN -eq 1 ]]; then
        printf '%s[dry-run]%s %s\n' "${C_YEL}" "${C_RST}" "$*"
    else
        printf '%s[执行]%s %s\n' "${C_CYN}" "${C_RST}" "$*"
        "$@"
    fi
}

# 交互确认
confirm() {
    local prompt="$1"
    if [[ $ASSUME_YES -eq 1 ]]; then
        warn "已指定 --yes，跳过确认：${prompt}"
        return 0
    fi
    if [[ $DRY_RUN -eq 1 ]]; then
        info "[dry-run] 跳过交互确认：${prompt}"
        return 0
    fi
    if [[ ! -t 0 ]]; then
        err "非交互环境且未指定 --yes，拒绝执行：${prompt}"
        exit 2
    fi
    local ans
    printf '%s确认? [%s] %s (yes/no) > %s' "${C_YEL}" "${C_RST}" "$prompt" "${C_RST}"
    read -r ans
    case "$ans" in
        yes|YES|y|Y) return 0 ;;
        *) err "已取消。"; exit 2 ;;
    esac
}

have() { command -v "$1" >/dev/null 2>&1; }

require_tools() {
    local missing=0
    for t in "$@"; do
        if have "$t"; then
            ok "$t  ->  $(command -v "$t")"
        else
            err "$t 未安装"
            missing=1
        fi
    done
    if [[ $missing -ne 0 ]]; then
        echo
        warn "安装 stlink 工具链需要 sudo（请自行执行）："
        echo "    sudo apt update && sudo apt install -y stlink-tools"
        echo "    # 如需 udev 规则以便免 root 访问 ST-Link："
        echo "    sudo cp /usr/lib/udev/rules.d/49-stlinkv*.rules /etc/udev/rules.d/ 2>/dev/null || true"
        echo "    sudo udevadm control --reload-rules && sudo udevadm trigger"
        exit 1
    fi
}

# 把 hex/bin 统一转成可烧的 bin；输出到 stdout 给出最终 bin 路径
to_bin() {
    local src="$1"
    if [[ ! -f "$src" ]]; then
        err "文件不存在：$src"
        exit 1
    fi
    case "${src,,}" in
        *.bin)
            printf '%s\n' "$src"
            ;;
        *.hex|*.ihex)
            local out sz
            out="$(mktemp -u /tmp/claw_fw_XXXXXX.bin)"
            if ! have arm-none-eabi-objcopy; then
                err "arm-none-eabi-objcopy 未安装，无法把 hex 转成 bin" >&2
                err "  sudo apt install -y gcc-arm-none-eabi binutils-arm-none-eabi" >&2
                exit 1
            fi
            # objcopy 是纯本地文件转换，不接触设备，dry-run 下也照常执行，
            # 这样 --dry-run 打印出的 bin 路径与大小都是真实的。
            info "Intel HEX 不能直接烧（st-flash 不解析），先转 bin：" >&2
            info "  $src  ->  $out" >&2
            arm-none-eabi-objcopy -I ihex -O binary "$src" "$out"
            sz=$(stat -c %s "$out" 2>/dev/null || echo 0)
            if [[ "$sz" -le 0 ]]; then
                err "objcopy 生成的 bin 为空，检查 hex 是否有效" >&2
                exit 1
            fi
            if [[ "$sz" -gt 65536 ]]; then
                err "bin 大小 ${sz} B 超过 64 KB Flash，拒绝继续" >&2
                exit 1
            fi
            info "转出 bin 大小 = ${sz} B" >&2
            printf '%s\n' "$out"
            ;;
        *)
            err "不认识的文件类型（需要 .hex 或 .bin）：$src"
            exit 1
            ;;
    esac
}

# ------------------------------------------------------------------ 子命令
cmd_help() {
    awk 'NR>1 { if ($0 !~ /^#/) exit; sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

cmd_check() {
    head1 "工具链检查（不接触设备）"
    for t in arm-none-eabi-objcopy arm-none-eabi-size st-flash st-info; do
        if have "$t"; then
            ok "$t  ->  $(command -v "$t")"
        else
            warn "$t 未安装"
        fi
    done
    echo
    head1 "可用固件镜像"
    local f
    for f in \
        "${SCRIPT_DIR}/firmware/build/claws_control_1.bin" \
        "${SCRIPT_DIR}/firmware/build/claws_control_1.hex" \
        "${SCRIPT_DIR}/firmware_backup/2026-11-12/can1_new_claws_control_1.bin" \
        "${SCRIPT_DIR}/firmware_backup/2026-11-12/can1_new_claws_control_1.hex" \
        "${SCRIPT_DIR}/firmware_backup/2026-11-12/can1_old_rollback.hex" \
        "${SCRIPT_DIR}/firmware_backup/2026-11-12/can1_stm32f103c8_old_full.bin" \
        "${SCRIPT_DIR}/legacy/firmware_hex_bin/can1_old_rollback.hex" \
        "${SCRIPT_DIR}/legacy/firmware_hex_bin/can1_stm32f103c8_old_full.bin"
    do
        if [[ -f "$f" ]]; then
            printf '  %-70s %8s B  md5=%s\n' \
                "${f#${SCRIPT_DIR}/}" "$(stat -c %s "$f")" "$(md5sum "$f" | cut -d' ' -f1)"
        else
            printf '  %-70s %s\n' "${f#${SCRIPT_DIR}/}" "${C_DIM}(缺失)${C_RST}"
        fi
    done
    echo
    head1 "已知固件基线"
    cat <<'NOTE'
  新固件 can1_new_claws_control_1.bin   26936 B  基地址 11  -> CAN ID 00B/00C/00D/00E/00F/010
                                                md5 b0349964b8fb37022873f06868e99fb1
  旧固件 can1_old_rollback.hex          69891 B  基地址 0x180 -> CAN ID 181/182/183/184/185
                                                md5 80c5833cad18806e01daab63f222002b
  旧固件全片 can1_stm32f103c8_old_full.bin 65536 B 含配置页 0x0800FC00，精确回滚用
                                                md5 27b97167d6a2716b18c0542460a2be5f
NOTE
    echo
    info "本子命令不调用 st-info --probe，也不访问 ST-Link。"
    info "要确认设备是否在线，请自行执行： st-info --probe"
}

cmd_backup() {
    local out="${PARAM:-${BACKUP_DIR}/full_flash_$(date +%Y%m%d_%H%M%S).bin}"
    head1 "回读整片 Flash 存档"
    info "目标：$out  范围：${FLASH_BASE} + ${FLASH_SIZE}（64 KB）"
    require_tools st-flash
    mkdir -p "$(dirname "$out")"
    confirm "将回读 ${FLASH_SIZE} 字节 Flash 到 $out"
    run st-flash read "$out" "$FLASH_BASE" "$FLASH_SIZE"
    if [[ $DRY_RUN -eq 0 && -f "$out" ]]; then
        ok "已保存 $(stat -c %s "$out") B  ->  md5 $(md5sum "$out" | cut -d' ' -f1)"
    fi
}

cmd_erase() {
    head1 "整片擦除"
    warn "整片擦除后设备将无法启动，直到重新写入固件！"
    require_tools st-flash
    confirm "将执行 st-flash erase（整片擦除 64 KB）"
    run st-flash erase
    ok "擦除命令已发出"
}

cmd_write() {
    local src="$1"
    if [[ -z "$src" ]]; then
        err "缺少固件文件参数"
        exit 1
    fi
    head1 "写入固件（不擦除）"
    require_tools st-flash arm-none-eabi-objcopy
    local bin
    bin="$(to_bin "$src")"
    info "写入：$bin  ->  $FLASH_BASE"
    confirm "将把 $src 写入 Flash @ $FLASH_BASE"
    run st-flash --reset write "$bin" "$FLASH_BASE"
    case "$bin" in /tmp/claw_fw_*) rm -f "$bin" ;; esac
    ok "写入流程结束"
}

cmd_flash() {
    local src="$1"
    if [[ -z "$src" ]]; then
        err "缺少固件文件参数"
        exit 1
    fi
    head1 "擦除 + 写入 + 复位"
    require_tools st-flash arm-none-eabi-objcopy
    local bin
    bin="$(to_bin "$src")"
    info "镜像：$src"
    info "写入：$bin  ->  $FLASH_BASE  （64 KB Flash，剩余空间留空 0xFF）"
    confirm "将擦除整片 Flash 并写入 $src"
    run st-flash erase
    run st-flash --reset write "$bin" "$FLASH_BASE"
    case "$bin" in /tmp/claw_fw_*) rm -f "$bin" ;; esac
    echo
    ok "烧录流程结束。验证方式（请自行执行）："
    echo "    candump -n 20 can0     # 新固件应看到 00B/00C/00D/00E/00F/010"
    echo "    candump -n 20 can1     # 旧固件应看到 181/182/183"
}

cmd_rollback() {
    local src="${PARAM:-${SCRIPT_DIR}/legacy/firmware_hex_bin/can1_old_rollback.hex}"
    head1 "回滚到旧固件"
    info "默认回滚镜像：can1_old_rollback.hex（基地址 0x180）"
    if [[ ! -f "$src" ]]; then
        err "回滚镜像不存在：$src"
        exit 1
    fi
    cmd_flash "$src"
    echo
    warn "回滚后 CAN ID 变回 181/182/183（基地址 0x180）。"
    warn "本工程 testcmd 默认基地址 11 将无法识别该板，需 --base 384 或改用 legacy/host_demo。"
}

cmd_unbrick() {
    local src="${PARAM:-${SCRIPT_DIR}/firmware_backup/2026-11-12/can1_new_claws_control_1.bin}"
    head1 "变砖抢救（connect-under-reset）"
    warn "适用于：芯片被读保护/看门狗锁死/SWD 在复位后立即被禁用。"
    info "接线要求：ST-Link 的 NRST 必须接到板子的 NRST 引脚。"
    require_tools st-flash arm-none-eabi-objcopy
    local bin
    bin="$(to_bin "$src")"
    confirm "将用 --connect-under-reset 写入 $src"
    run st-flash --connect-under-reset erase
    run st-flash --connect-under-reset --reset write "$bin" "$FLASH_BASE"
    case "$bin" in /tmp/claw_fw_*) rm -f "$bin" ;; esac
    ok "抢救流程结束"
}

case "$CMD" in
    help|-h|--help)  cmd_help ;;
    check)           cmd_check ;;
    backup)          cmd_backup ;;
    erase)           cmd_erase ;;
    write)           cmd_write "$PARAM" ;;
    flash)           cmd_flash "$PARAM" ;;
    rollback)        cmd_rollback ;;
    unbrick)         cmd_unbrick ;;
    *)
        err "未知子命令：$CMD"
        echo "可用：check | backup | erase | flash <file> | write <file> | rollback | unbrick | help"
        exit 1
        ;;
esac
