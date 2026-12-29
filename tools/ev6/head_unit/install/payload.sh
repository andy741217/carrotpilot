#!/bin/sh
# C4 導航 -> 儀表，安裝版。隨身碟有檔案 remove 就移除，沒有就安裝。結果寫在 C4TBT.log，車機不會重開。
# 只動這三個地方，不碰 addioCable：
#   /rw_data/c4tbt/   /etc/systemd/system/c4tbt.service   multi-user.target.wants/c4tbt.service
root=$1
if [ -z "$root" ] || [ ! -f "$root/c4tbt.id" ]; then
	root=
	case "$0" in */*) [ -f "${0%/*}/c4tbt.id" ] && root=${0%/*} ;; esac
	[ -n "$root" ] || for d in /media/usb/*/* /media/usb/* /mnt/*; do [ -f "$d/c4tbt.id" ] && { root=$d; break; }; done
fi
[ -n "$root" ] || exit 1
X=${C4TBT_ROOT:-}   # 只給測試用
dir=$X/rw_data/c4tbt; units=$X/etc/systemd/system; unit=$units/c4tbt.service; want=$units/multi-user.target.wants/c4tbt.service
was_ro=0

open_root() {
	awk '$2 == "/" { o = $4 } END { exit !(o ~ /(^|,)ro(,|$)/) }' "${C4TBT_MOUNTS:-/proc/mounts}" && was_ro=1
	[ "$was_ro" = 0 ] || mount -o remount,rw / || return 1
}
close_root() { sync; [ "$was_ro" = 0 ] || mount -o remount,ro / || echo "remount ro FAILED (gone after a restart)"; was_ro=0; }
stop_old() {
	systemctl stop c4tbt.service 2>/dev/null
	[ -f /tmp/c4tbt.pid ] && kill "$(cat /tmp/c4tbt.pid)" 2>/dev/null   # 之前從隨身碟跑的
	rm -f /tmp/c4tbt.pid
}
remove() {
	stop_old
	rm -f "$dir/c4tbt" "$dir/c4tbt.new"   # 沒有它，開機時就不會啟動
	rmdir "$dir" 2>/dev/null
	open_root || { echo "cannot write to /"; return 1; }
	rm -f "$want" "$unit" "$unit.new"
	close_root
	systemctl daemon-reload
	[ ! -e "$unit" ] && [ ! -e "$dir/c4tbt" ]
}
install() {
	if cmp -s "$root/c4tbt" "$dir/c4tbt" && cmp -s "$root/c4tbt.service" "$unit" && [ -L "$want" ]; then
		echo "already installed"
		systemctl is-active c4tbt.service >/dev/null 2>&1 || systemctl start c4tbt.service
		return 0
	fi
	[ -d "$X/rw_data" ] && [ -d "$units" ] || { echo "not the expected head unit"; return 1; }
	stop_old
	mkdir -p "$dir" && cp "$root/c4tbt" "$dir/c4tbt.new" && cmp -s "$root/c4tbt" "$dir/c4tbt.new" && chmod 755 "$dir" "$dir/c4tbt.new" \
		&& mv -f "$dir/c4tbt.new" "$dir/c4tbt" || { echo "copy FAILED"; return 1; }
	open_root || { echo "cannot write to /"; return 1; }
	mkdir -p "$units/multi-user.target.wants" && cp "$root/c4tbt.service" "$unit.new" && cmp -s "$root/c4tbt.service" "$unit.new" \
		&& chmod 644 "$unit.new" && mv -f "$unit.new" "$unit" && ln -sf ../c4tbt.service "$want"
	ok=$?
	chsmack -a _ "$dir" "$dir/c4tbt" "$unit" 2>/dev/null
	close_root
	[ "$ok" = 0 ] || { echo "unit FAILED"; return 1; }
	systemctl daemon-reload
	"$dir/c4tbt" test   # 儀表上 10 秒的左轉箭頭 = 裝好了
	systemctl start c4tbt.service
	sleep 2
	systemctl is-active c4tbt.service
}
{
	echo "== $(date) =="
	[ -S /run/iap2bt/aa_nav.sock ] && echo "addioCable socket ok" || echo "addioCable socket MISSING"
	if [ -f "$root/remove" ]; then
		remove && echo "REMOVED" || echo "remove FAILED"
	elif install; then
		echo "INSTALLED"
	else
		echo "install FAILED, cleaning up"
		remove
	fi
} >>"$root/C4TBT.log" 2>&1
sync
exit 0
