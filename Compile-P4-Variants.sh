#!/usr/bin/env bash
# v07 起：本项目固件一律按微雪 ESP32-P4-WIFI6-DB（P4 rev v3.x + ESP32-C5）编译。
# 只产出中文版；每次同时产出两份交付物（v13 起默认一起出）：
#   1) FULLFLASH.merged.bin —— 整片一次刷入（USB/串口）
#   2) .OTA.bin —— 应用分区镜像，供已装车板经面板 POST /update 无线升级（无需拆板）
# C5 依赖 SparkFun 的 esp_hosted/esp_wifi_remote C5 drop-in 库（已覆盖到 esp32p4-libs/3.3.12）。
# 固件内部版本串由 -DFW_BUILD_LANG / -DFW_BUILD_CHIP 注入：v3.48.7-Ultra+hy-v18-huangye-zhCN-C5。
# 交付文件名同步带完整版本号（含补丁号 hy-vNN），升级前后一眼可辨。
# 用法：cd Tesla-P4CAN-Ultra && bash build_check/compile_all.sh
set -u
TOOLDIR="E:/workbuddy/2026-12-15-00-59-31/p4-3can-research/tools/arduino-cli"
CLI="$TOOLDIR/arduino-cli.exe"
CFG="$TOOLDIR/cfg/arduino-cli.yaml"
PROJ="E:/workbuddy/2026-12-15-00-59-31/p4-3can-research/Tesla-P4CAN-Ultra"
BITSBASE="$TOOLDIR/data/packages/esp32/tools/esp-rv32/2601/riscv32-esp-elf/include/c++/14.2.0/riscv32-esp-elf/rv32imafc_zicsr_zifencei/ilp32f"
OPTS="FlashSize=32M,PartitionScheme=app3M_fat9M_16MB,PSRAM=enabled,USBMode=hwcdc,CDCOnBoot=cdc,FlashMode=qio"
FINAL="$PROJ/build_check/FINAL"
mkdir -p "$FINAL"
EXTRA="compiler.cpp.extra_flags=-isystem $BITSBASE"
# 是否把 OTA.bin 也复制进 FINAL：默认 1（完整固件 + OTA 一起出）；显式 EMIT_OTA=0 才只出完整固件。
EMIT_OTA="${EMIT_OTA:-1}"

build() {  # $1=id  $2=sketch  $3=releaseName  $4=chip-name(C5)
  local id="$1" sketch="$2" rel="$3" chipname="${4:-C5}"
  local extra="$EXTRA -DFW_BUILD_LANG=zhCN -DFW_BUILD_CHIP=$chipname"
  local d="$PROJ/build_check/$id"
  mkdir -p "$d/build" "$d/out"
  echo "=== BUILD $id (chip=$chipname, lang=zhCN, target=Waveshare P4+C5) ==="
  "$CLI" compile --fqbn "esp32:esp32:esp32p4:ChipVariant=postv3,$OPTS" \
    --config-file "$CFG" --build-property "$extra" \
    --build-path "$d/build" --output-dir "$d/out" "$sketch" > "$d/compile.log" 2>&1
  local rc=$?
  echo "exit=$rc"
  tail -6 "$d/compile.log"
  if [ $rc -ne 0 ]; then echo "FAILED $id"; return 1; fi
  # 核验 sdkconfig 的从机目标必须是 C5，防止误用 stock C6 库
  if grep -q 'CONFIG_SLAVE_IDF_TARGET_ESP32C5=y' "$d/build/sdkconfig" 2>/dev/null; then
    echo "hosted slave target: C5 OK"
  else
    echo "ERROR: hosted slave target is NOT C5 (check esp32p4-libs C5 drop-in)"; return 1
  fi
  cp "$d/out/Tesla-P4CAN-Ultra.ino.merged.bin" "$FINAL/$rel.FULLFLASH.merged.bin"
  if [ "$EMIT_OTA" = "1" ]; then
    cp "$d/out/Tesla-P4CAN-Ultra.ino.bin" "$FINAL/$rel.OTA.bin"
  fi
  echo "OK $id -> $rel.FULLFLASH.merged.bin"
}

rc_all=0
echo "=== prepare zh-CN sketch ==="
ZHSKETCH=$(python tools/prepare_chinese_build.py --project "$PROJ" \
  --destination "$PROJ/build_check/work_zh" --output-root "$PROJ/build_check" 2>>"$FINAL/prepare_zh.log" | tail -1)
echo "zh sketch=$ZHSKETCH"
if [ -z "$ZHSKETCH" ] || [ ! -d "$ZHSKETCH" ]; then
  echo "FAILED prepare zh"; rc_all=1
else
  # 中文 sketch 内嵌的 UI 是 gzip 字节数组，需解压后核对标记（直接 grep 二进制会误报）
  python -c "
import re,gzip,sys
s=open(r'$ZHSKETCH/index_html.h',encoding='utf-8').read()
m=re.search(r'\{(.*)\}',s,re.S)
nums=[int(x.strip(),0) for x in m.group(1).split(',') if x.strip()]
data=gzip.decompress(bytes(nums)).decode('utf-8')
need=['后排安全带提醒屏蔽','0x3C2 占用位改写','模拟儿童座椅图标','huangye','fushanhuang/Tesla-P4CAN-Ultra','aboutFirmwareDetail','otaCurrentVer','MAX_PINS=32','align-content:start']
missing=[k for k in need if k not in data]
print('zh UI markers:', 'OK' if not missing else 'MISSING '+','.join(missing))
sys.exit(1 if missing else 0)
" || rc_all=1
  build postv3-zh-c5 "$ZHSKETCH" "Tesla-P4CAN-Ultra-v3.48.7-Ultra+hy-v18-huangye-zhCN-C5" C5 || rc_all=1
fi

echo "=== FINAL listing ==="
ls -la "$FINAL"
exit $rc_all
