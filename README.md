# Pixel 7a (lynx) iOS 27.3 RAM-only boot assets

これは **本体へ一切書き込まない** 実験用ブートです。`fastboot boot` でRAM上だけ起動し、システムイメージもPCからUSB経由で毎回RAMへ送ります。再起動すればAndroidに戻ります。`fastboot flash` は使いません。

## 現在の主なimage

- `lynx-ios27-aoc-wifi215-metalstack.img` — Wi-Fi + GPU/Metal同時検証で通った構成。kernel183相当のbring-up patchを含む
- `lynx-ios27-live-metalwifi.img` — 実用向け無制限版。Wi-Fi + GPU/Metal同時構成。`loader_return_after=0` で戻らず、終了は電源長押し
- `lynx-ios27-aoc-wifi216-metalclean.img` — 上記の整理版。不要になった電源/PN replay実験patchを外し、`wifi_quiet=1` でログ量を減らした検証済み構成
- `lynx-ios27-aoc-wifi214-idlescanfix.img` — Wi-Fi単体の50秒idle後scan検証用
- `lynx-ios27-aoc-usf1-probe.img` — AoC + USF sensor probe用
- `lynx-ios27-cam-pmic-test.img` — camera PMICだけのprobe用
- `lynx-ios27-cam-sensors-test.img` — 3 sensorのpower/MCLK/I2C ID probe用
- `lynx-ios27-cam-capture-test.img` — front IMX712のraw frame capture診断用
- `lynx-ios27-cam-capture-tpg-test.img` — IMX712 colour-bar test pattern切り分け用
- `system27-metal.apfs` / `system27-metal15.apfs` — iOS 27.3 system image。PanVK/Metal検証物と `aoc.bin` 入り

`root26-wifijoin-*.apfs` にはWi-Fi credentialが入っているので配布しません。

## 実行

```sh
adb reboot bootloader
./run-hw-test.sh ./lynx-ios27-aoc-wifi216-metalclean.img out-wifi216
```

`run-hw-test.sh` はboot imageを `fastboot boot` し、USB gadget経由でsystem imageをRAMへ送ります。転送は約4.5 GBで実測37–38 MB/s、約2分です。loader return付きimageでは終了後に `kernel.log` と `fb.raw` を回収し、そのままAndroidへ戻ります。

cameraは必ずこの順です:

```sh
./run-hw-test.sh ./lynx-ios27-cam-pmic-test.img out-cam-pmic
./run-hw-test.sh ./lynx-ios27-cam-sensors-test.img out-cam-sensors
# sensor IDが読めた場合だけ
./run-hw-test.sh ./lynx-ios27-cam-capture-test.img out-cam-capture
```

## 実機確認済み

- iOS 27.3 `24C69`: XNU、init、SpringBoard、backboardd、Settings/lock screen
- 実パネル表示とtouch入力
- Mali-G710 MC7 + PanVK/Metal: clear、IOSurface、host-memory描画、QuartzCore compute、`mtl27test` PASS
- GPU表示合成: 16,800 frames以上でGPU wait平均約25 us/frame、期限超過0
- Bluetooth: WCN6740 firmware/HCI/UART transport、3秒passive scanで42 advertising reports / 11 devices
- Wi-Fi: QCA6490/WCN6855 firmware boot、QMI/BDF/regdb/M3、HTC/WMI、Apple80211 scan、WPA2 association/4-way handshake/key install
- Wi-Fi data plane: native 802.11 TX/RXでDHCP、DNS、TCP、HTTPS 200、Network.framework satisfied
- Wi-Fi継続性: 50秒idle後もDNS/TCP/HTTPS成功、scan成功。長時間runでは66,027 TX / 235,897 RX、TX ring stallなし、data-path error ring 0
- Wi-Fi + GPU同時: 上記のnetworkingとdisplay compositionが同じbootで動作

## Wi-Fiメモリの重要な注意

旧DMA pool `0xfa800000` はpanel framebuffer `0xfac00000` と重なり、firmware/QMI領域を画面描画が壊して約400 frame後にstopしていました。現在の検証済み構成は低メモリ `0xefd00000` direct mapです。`wifi_lowmem=5` のhigh-memory SysMMU poolはmission modeまで行きますがath11k開始時に落ちるため、まだ既定ではありません。

## まず見るログ行

```sh
# Wi-Fi
grep -a -E 'net_test:|lx: the network is joined|frames the data path|lynx_wifi' out-wifi216/kernel.log | head -160

# GPU / Metal
grep -a -i -E 'HakiosGPU|Mali-G710|mtl27test|metal' out-wifi216/kernel.log | head -160

# AoC / USF sensors
grep -a -i -E 'lynx trusty|lynx aoc|lynx usf|sensor' out-usf1/kernel.log | head -200

# camera
grep -a -i -E 'lynx_cam' out-cam-*/kernel.log | head -240
```

capture診断で見る順は `pd-csis` / `pd-pdp` power-on、TZPC restore、`s2mpu_csis*`、`clocks`、`sysmmu_csis*`、CAM/INT DVFS、front sensor model ID、`programming IMX712`、`route/WDMA`、`ODPH D-PHY`、`link4 on`、`starting IMX712 streaming`、`poll0`–`poll5`、`frame bytes` です。`frame bytes` / `samples nz` が0以外ならDMAまで到達しています。

## 現在の制限

- target identityはiPhone12,1。画面は1080x2400パネルへscale表示
- sensorsとcameraは未検証またはdriver開発中。`/dev/hakios-camera`は未実装
- Bluetoothはscan確認済みだがaudio/HIDなど上位profileは未検証
- ストレージなし、熱管理なし。長時間や高負荷ではhardware trip resetの可能性がある
- Tensor G2はARMv8.2系で、iOS 27.3中には未対応命令が残る。使われたprocessは落ちる
- mobileactivationdなど一部daemonはcrash/restartを繰り返すことがある
- system imageがRAMを大きく占有するためmemory pressureがあり得る
- `cpus=7`、core 0はloader側に残る
