# eg2.linetrack

This folder is a cleaned cross-platform project package:
- macOS: GCC + Makefile build, `st-flash` download
- Windows: Keil MDK project (`MDK-ARM/eg2.linetrack.uvprojx`)

## macOS build
```bash
cd eg2.linetrack
make -j8
```

## macOS flash
```bash
cd eg2.linetrack
./flash_mac.sh
```

## Windows Keil
Open:
- `MDK-ARM/eg2.linetrack.uvprojx`

Then Rebuild and Download in Keil.
