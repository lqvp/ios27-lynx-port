# ios27-lynx-port snapshot

Squashed snapshot of the Pixel 7a xnu/iOS 27.3 RAM-only port work.
Per-repo branches live here as directories:

- hakios-xnu-kernel: Darwin 27 kernel (wip/lynx-ios27) — Mali GPU, Wi-Fi (QCN6740 ath11k native), BT, AoC/USF sensors, camera diagnostic chain
- hakios-devices-lynx: lynxld loader, mkimg, lynxrun test harness
- hakios-gs201: GSPE packaging/loader

Full history is in the session VM. Working state:
- GPU/Metal compositor: working
- Wi-Fi: scan + WPA2 + DHCP/DNS/TCP/HTTPS working (dma pool fix)
- BT: scan working
- Sensors: USF + CoreMotion validated end-to-end
- Camera: receive chain verified bit-identical to stock; sensor streams internally at 30fps after the QCH/CMU clock fix but produces no MIPI lane output — software-visible causes exhausted, see CAMERA-INVESTIGATION.md for the full forensic record, every dead end, and the omamobile cross-reference

Read REPRODUCE.md first if you are picking this up fresh — it is the step-by-step reproduction guide.
