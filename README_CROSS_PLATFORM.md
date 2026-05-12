# example_Linetrack

This folder is a cleaned cross-platform project package:
- macOS: GCC + Makefile build, `st-flash` download
- Windows: Keil MDK project (`MDK-ARM/example_Linetrack.uvprojx`)

## macOS build
```bash
cd example_Linetrack
make -j8
```

## macOS flash
```bash
cd example_Linetrack
./flash_mac.sh
```

## Windows Keil
Open:
- `MDK-ARM/example_Linetrack.uvprojx`

Then Rebuild and Download in Keil.
