#!/usr/bin/env bash
# 调整 Linux BlueZ 作为 Central 时的 BLE 连接间隔 (需 root)。
#
# 连接间隔决定每次 GATT 往返的下限: 内核默认 30~50ms, 一次 Modbus 读 (写+通知) 实测约 130ms;
# 调到 7.5~15ms 可显著降低事务 RTT。只对之后新建立的连接生效。
#
# 用法:
#   sudo scripts/ble_conn_interval.sh show
#   sudo scripts/ble_conn_interval.sh apply   [MIN MAX]   # 运行时生效 (debugfs), 重启后失效
#   sudo scripts/ble_conn_interval.sh persist [MIN MAX]   # 写入 /etc/bluetooth/main.conf [LE] 并重启 bluetooth
# MIN/MAX 单位 1.25ms, 默认 6 (7.5ms) / 12 (15ms), 合法范围 6~3200。
#
# 注意:
#   - 外设 (CH9141) 连接后可能主动发起参数更新请求, 内核会接受并覆盖本设置
#   - /var/lib/bluetooth/<adapter>/<dev>/info 中若存有 [ConnectionParameters], 其优先级高于默认值
set -euo pipefail

ADAPTER="${ADAPTER:-hci0}"
DBG="/sys/kernel/debug/bluetooth/${ADAPTER}"
MAIN_CONF="/etc/bluetooth/main.conf"

cmd="${1:-show}"
MIN="${2:-6}"
MAX="${3:-12}"

die() { echo "ERROR: $*" >&2; exit 1; }
need_root() { [[ $EUID -eq 0 ]] || die "需要 root, 请用 sudo 运行"; }
ms() { awk -v v="$1" 'BEGIN { printf "%.2fms", v * 1.25 }'; }

ensure_debugfs() {
    if [[ ! -d "$DBG" ]]; then
        mountpoint -q /sys/kernel/debug || mount -t debugfs none /sys/kernel/debug
    fi
    [[ -d "$DBG" ]] || die "未找到 $DBG (适配器不存在或内核未开启 bluetooth debugfs)"
}

validate() {
    [[ "$MIN" =~ ^[0-9]+$ && "$MAX" =~ ^[0-9]+$ ]] || die "MIN/MAX 必须为整数 (单位 1.25ms)"
    (( MIN >= 6 && MAX <= 3200 && MIN <= MAX )) || die "要求 6 <= MIN <= MAX <= 3200"
}

show() {
    need_root
    ensure_debugfs
    local cmin cmax
    cmin=$(<"$DBG/conn_min_interval")
    cmax=$(<"$DBG/conn_max_interval")
    echo "[$ADAPTER] conn_min_interval=$cmin ($(ms "$cmin"))  conn_max_interval=$cmax ($(ms "$cmax"))"
    echo "[$ADAPTER] conn_latency=$(<"$DBG/conn_latency")  supervision_timeout=$(<"$DBG/supervision_timeout")"
    echo "--- $MAIN_CONF [LE] ---"
    grep -nE '^\s*#?\s*(Min|Max)ConnectionInterval' "$MAIN_CONF" || echo "(未配置)"
    local stored
    stored=$(grep -l -s '^\[ConnectionParameters\]' /var/lib/bluetooth/*/*/info || true)
    if [[ -n "$stored" ]]; then
        echo "--- 设备级已存储连接参数 (优先于默认值) ---"
        for f in $stored; do
            echo "$f:"
            sed -n '/^\[ConnectionParameters\]/,/^\[/p' "$f" | grep -v '^\[' | sed 's/^/  /'
        done
    fi
}

apply() {
    need_root
    validate
    ensure_debugfs
    local cmax
    cmax=$(<"$DBG/conn_max_interval")
    # 内核要求任意时刻 min <= max: 调大时先写 max, 调小时先写 min
    if (( MIN > cmax )); then
        echo "$MAX" >"$DBG/conn_max_interval"
        echo "$MIN" >"$DBG/conn_min_interval"
    else
        echo "$MIN" >"$DBG/conn_min_interval"
        echo "$MAX" >"$DBG/conn_max_interval"
    fi
    echo "[$ADAPTER] 已设置连接间隔 $(ms "$MIN") ~ $(ms "$MAX") (对新连接生效, 重启后失效)"
}

persist() {
    need_root
    validate
    [[ -f "$MAIN_CONF" ]] || die "未找到 $MAIN_CONF"
    cp -n "$MAIN_CONF" "${MAIN_CONF}.bak" || true
    python3 - "$MAIN_CONF" "$MIN" "$MAX" <<'PY'
import re, sys
path, vmin, vmax = sys.argv[1], sys.argv[2], sys.argv[3]
text = open(path, encoding="utf-8").read()
want = {"MinConnectionInterval": vmin, "MaxConnectionInterval": vmax}
m = re.search(r"^\[LE\]\s*$", text, flags=re.M)
if m is None:
    text = text.rstrip("\n") + "\n\n[LE]\n"
    m = re.search(r"^\[LE\]\s*$", text, flags=re.M)
nxt = re.search(r"^\[", text[m.end():], flags=re.M)
end = m.end() + (nxt.start() if nxt else len(text) - m.end())
section = text[m.end():end]
for key, val in want.items():
    pat = re.compile(rf"^\s*#?\s*{key}\s*=.*$", flags=re.M)
    if pat.search(section):
        section = pat.sub(f"{key}={val}", section, count=1)
    else:
        section = section.rstrip("\n") + f"\n{key}={val}\n"
text = text[:m.end()] + section + text[end:]
open(path, "w", encoding="utf-8").write(text)
PY
    systemctl restart bluetooth
    echo "已写入 $MAIN_CONF [LE] Min/MaxConnectionInterval=$MIN/$MAX 并重启 bluetooth (备份: ${MAIN_CONF}.bak)"
}

case "$cmd" in
    show) show ;;
    apply) apply ;;
    persist) persist ;;
    *) die "未知命令: $cmd (show | apply [MIN MAX] | persist [MIN MAX])" ;;
esac
