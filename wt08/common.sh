# WT08 - ham dung chung cho rrbot_cli.sh va diffbot_cli.sh (duoc source, khong chay truc tiep)
#   AUTO=1  : chay lien mach, khong dung lai cho Enter (dung khi chi can log)
#   LOG=dir : thu muc ghi log (mac dinh ~/wt08_logs)
LOG=${LOG:-$HOME/wt08_logs}
mkdir -p "$LOG"

# Tieu de mot buoc. Doi Enter truoc khi chay (tru khi AUTO=1).
step() {
  echo
  echo "=================================================================="
  echo " [$1] $2"
  echo "=================================================================="
  if [ -z "$AUTO" ]; then read -rp " >> Nhan Enter de chay buoc nay... " _; fi
}

# Chay mot lenh: in ra terminal (giu mau de chup man hinh) va ghi them vao $LOG/<ten>.txt (bo ma mau).
run() {
  local name="$1"; shift
  echo "\$ $*" | tee -a "$LOG/$name.txt"
  "$@" 2>&1 | tee >(sed 's/\x1b\[[0-9;]*m//g' >> "$LOG/$name.txt")
  echo | tee -a "$LOG/$name.txt" > /dev/null
  sleep 0.3
}

# Nhac chup man hinh: ten file anh se chen vao bao cao (thu muc figures/).
shot() {
  echo
  echo " [ANH] Chup man hinh -> luu ten: figures/$1"
  echo "       Noi dung: $2"
  if [ -z "$AUTO" ]; then read -rp " >> Chup xong thi nhan Enter... " _; fi
}
