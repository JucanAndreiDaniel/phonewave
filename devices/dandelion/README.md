# Xiaomi Redmi 9A (`dandelion`)

MediaTek MT6765 (MT6762G), 2 GB of memory. The phone has no `init_boot`, so
`boot` (64 MiB) holds the kernel, the early userspace and the tail; nothing
else of the boot chain is ever written.

What works, by the kernel's tree: display, touch and double tap, Wi-Fi,
Bluetooth, sound, both cameras, the sensors, the SD card, vibration, USB,
charging, sleep, the GPU and the modem (calls ring, LTE data; no call audio yet).

## What the tail adds

- `vulkan-powervr-denial` and `mesa-powervr`: Denial draws on the PowerVR GE8320,
  through Vulkan and Zink, or on the CPU when the GPU does not start.
  Droidloom knows no PowerVR yet, so its setup, which would hold up each boot
  for half a minute, is masked.
- `mtk-ccci-fsd`: gives the modem its calibration, from partitions that are
  mounted read-only.
- `dmail`, `braun` and `alsa-ucm-phonewave`: newer than the published ones,
  which do not know this phone. `libexec/newer-packages` installs them,
  also over a later published version. Once
  the published ones do, these three, the script and its unit can go.
- `stock-firmware.conf`: the firmware of the touchscreen and the radios stays
  on the phone, in the vendor partition of MIUI's last release.
