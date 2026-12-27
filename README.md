# Tesla-P4CAN-Ultra · huangye 定制版

面向 **微雪 ESP32-P4-WIFI6-DB（ESP32-P4 + ESP32-C5）** 的三路 CAN 特斯拉辅助驾驶固件，中文面板，开发者 **huangye**。

- 仓库：`https://github.com/fushanhuang/Tesla-P4CAN-Ultra`
- 上游基线：`v3.48.7-Ultra`（2026-12-24），基于 `P4can-universal-unlock`（GPL-3.0）深度强化
- 当前版本：`v3.48.7-Ultra+hy-v20-huangye-zhCN-C5`

## 硬件与接线

主控微雪 ESP32-P4-WIFI6-DB（P4 rev v3.x + ESP32-C5，ESP-Hosted/SDIO，WiFi6 2.4G/5G，三路 TWAI CAN）：

| 线束 X179 | 模块通道 | 角色 | GPIO（TX/RX） |
|---|---|---|---|
| 9 / 10 | can0 / TWAI0 | BODY | 20 / 21 |
| 13 / 14 | can1 / TWAI1 | CHASSIS | 22 / 23 |
| 2 / 3 | can2 / TWAI2 | PARTY | 26 / 27 |

偶数针脚 = H，奇数针脚 = L。0x331、方向盘扭矩、AP/DAS 状态均在 CHASSIS 通道。

## 已实现功能

- EAP 免重启（上游 v3.48.0 / v3.48.5 + v18 上电加固 + v19 移植 P4CAN-PureEdition 开机抢发）：根治非递归互斥锁重入导致的 `epoch=0` 静默拒发；P 挡部分唤醒不再阻塞 `0x331` 回显；休眠 ≥6 s 后须 2.5 s 内连续 ≥2 帧原厂 `0x331` 确认真唤醒，阻断休眠体检单帧唤醒；v18 修复冷上电首帧 RX 无法触发补发的延迟、盲发窗口对齐社区 60 s、冷启动期 `0x331` 最高发送优先级与 50 ms 高频重放；v19 移植 `ldchenzee/P4CAN-PureEdition v3.29.3` 的 `eapNrBootPrime()`——CAN B 上线瞬间不等 RX/Wi-Fi/其余配置，直接用 fast-boot 快照或 NVS 缓存连发 10 帧 `0x331`，专治手套箱 USB 断电→再上电瞬间的 T 标重启；v20 移植 `IlikePeace/p4can-universal-noreboot`（`tlssc_norestart.h`）的三条重开窗路径——recovery epoch 变化、总线静默 >30 s 后恢复、`0x331` 静默 >15 s 后恢复（车机单独重启），重开窗后 3 s 盲窗保持 + 50 ms 高频覆盖车机重启后的读配置；单窗口 600 帧硬上限；并加入 `baicyber/P4can-Pure` 式连续启动熔断器（连续 4 次启动未稳定运行 20 s 本轮停手）。**只在车辆总线已有真实流量（车已醒）时补发，从不主动发唤醒帧，不触碰空调/车身其它报文**；`/api/service-mode/stats` 提供 `gate/gateName/bootPrimeFrames/wakeRearms/rearms/fuseTripped/maxFrames` 诊断
- 首页「常用功能」紧凑网格排版：取消纵向均匀拉伸，默认 16 项，编辑上限 32 项，超出区域可滚动
- NAG 扭矩免打扰：AP 激活即生效，去掉上游 15 秒启动硬延迟（v12），并保留上游 v3.48.7 自动变道期暂停防退出 AP
- 后排安全带提醒屏蔽：`0x3C2 mux0` 占用位 CAN 本地注入（v09），离车泊入激活时自动让位
- 固定 WiFi AP 名：按 P4 efuse MAC 尾两字节生成（如 `P4-CAN-DE46` / `P4-CAN-DE63`，默认密码 `12345678`），消除 C5 默认热点窗口（v10）
- 服务模式、TLSSC、NOA、SmartShift、离车自动泊入（Walk-Away Autopark）、无限距离召唤、灯光、氛围灯、中文 CAN 抓包等完整 Ultra 功能
- 面板「关于」与「固件更新」页直接显示完整版本号、开发者与仓库地址
- Mode H 停车保护、CAN 冷启动恢复与黑匣子诊断
- 面板「关于」与「固件更新」页直接显示完整版本号、开发者与仓库地址

## 版本交付约定

每次构建同时产出两份文件，文件名均带完整版本号：

- `Tesla-P4CAN-Ultra-v3.48.7-Ultra+hy-vNN-huangye-zhCN-C5.FULLFLASH.merged.bin`
  32 MB 整片镜像，USB 串口整片刷入（`esptool --chip esp32p4 --port COMx --baud 921600 write-flash 0x0 <file>`）
- `Tesla-P4CAN-Ultra-v3.48.7-Ultra+hy-vNN-huangye-zhCN-C5.OTA.bin`
  应用分区镜像，连板子 WiFi 进面板「设置 → 固件更新」上传，**不要传 merged.bin**

刷入后可在三处读到完全一致的完整版本串：启动串口 115200 横幅、面板「关于」页与「固件更新」页、`/api/system/stats?section=system`。

## 编译

默认只编中文 C5 完整固件 + OTA：

```bash
cd Tesla-P4CAN-Ultra
bash tools/compile_all.sh
```

依赖 Arduino CLI + esp32 core（P4 postv3）+ SparkFun esp_hosted / esp_wifi_remote 的 C5 drop-in 库（覆盖到 `esp32p4-libs/3.3.12`），编译脚本会核验 `CONFIG_SLAVE_IDF_TARGET_ESP32C5=y` 防止误用 C6 库。

## 开源许可

基于上游 `P4can-universal-unlock` / `Tesla-P4CAN-Ultra`（GPL-3.0）二次开发，遵循 GPL-3.0。上游说明见 `README.upstream.md` 与 `CHANGELOG.md`。
