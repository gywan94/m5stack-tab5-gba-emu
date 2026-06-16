# tab5-gba — Game Boy Advance emulator for M5Stack Tab5 (ESP32-P4)

Standalone GBA port using the **mGBA** core, split out of the `tab-all` multiboot
firmware. Mirrors the `tab5-gb` layout: a single app booting from the factory
partition, with all components vendored locally.

## Layout

```
tab5-gba/
├─ apps/gba_tab5/            # the application (boots to a .gba file browser)
│  ├─ main/main.c            # app_init → file_browser → gba_run
│  ├─ sdkconfig.defaults     # P4 @360 MHz, PSRAM, PERF optimization
│  └─ managed_components/    # espressif__esp_lcd_touch
├─ components/
│  ├─ mgba/                  # mGBA GBA core (upstream subset + glue)
│  ├─ gba_run/               # emulator run-loop glue (video/audio/input)
│  ├─ odroid/                # display + on-screen vpad (GBA L/R layout)
│  ├─ app_common, audio, bsp, gamepad, ppa_engine, file_browser
│  └─ espressif__esp_codec_dev, espressif__esp_lcd_touch_st7123
└─ partitions_ota.csv        # nvs + otadata + 4 MB factory
```

## Build / flash

ESP-IDF v5.5.2 (Windows):

```powershell
. C:\Espressif\frameworks\esp-idf-v5.5.2\export.ps1
cd apps\gba_tab5
idf.py -p COM4 -b 460800 build flash
# or: .\tools\build_flash.ps1 -Port COM4
```

Put `.gba` ROMs on the SD card (the browser scans `/sd`). A `.sav` is written
next to each ROM.

## Performance

The GBA CPU (ARM7TDMI) runs on mGBA's **interpreter** — there is no dynamic
recompiler in this build, so the emulated CPU is the bottleneck. See
`PERF_NOTES.md` for the dual-core analysis.
