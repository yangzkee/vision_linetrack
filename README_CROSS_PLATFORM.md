# tdps_test_clean_cross

This folder is a cleaned cross-platform project package:
- macOS: GCC + Makefile build, `st-flash` download
- Windows: Keil MDK project (`MDK-ARM/tdps_test.uvprojx`)

## macOS build
```bash
cd /Users/steven/2026TDPS/tdps_test_clean_cross
make -j8
```

## macOS flash
```bash
cd /Users/steven/2026TDPS/tdps_test_clean_cross
./flash_mac.sh
```

## Windows Keil
Open:
- `MDK-ARM/tdps_test.uvprojx`

Then Rebuild and Download in Keil.
