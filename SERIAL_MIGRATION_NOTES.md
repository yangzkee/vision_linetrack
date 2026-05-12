# Serial Migration Notes (VET6 logic -> G071 project)

## Runtime UART mapping in this project
- `USART1` (`PA9/PA10`, `460800`): Dcar chassis protocol (used by `dcar_ctrl.c`)
- `USART2` (`PA2/PA3`, `115200`): MaixCAM command/feedback
- `USART3` (`PA5/PB0`, `115200`): radar input parser
- `USART4` (`PA0/PA1`, `115200`): LoRa/time forwarding output
- `LPUART1` (`PB10/PB11`, `460800`): initialized but not used by migrated logic

## Code modules migrated
- `Core/Src/main.c` (main loop + UART RX callback logic)
- `Core/Src/dcar_ctrl.c`, `Core/Inc/dcar_ctrl.h`
- `Core/Src/radar_obstacle.c`, `Core/Inc/radar_obstacle.h`

## Build system updates done
- `Makefile`: added `dcar_ctrl.c` and `radar_obstacle.c`
- `MDK-ARM/example_Linetrack.uvprojx`: added `dcar_ctrl.c` and `radar_obstacle.c`
- `example_Linetrack.ioc`: synchronized USART baud settings with current code

## Manual checks you still need to do
1. Confirm physical wiring matches the UART mapping above.
2. Confirm all external modules are 3.3V TTL UART (not RS232 level).
3. If your board uses different UART pins/peripherals, remap in CubeMX and regenerate, then adjust callback instance checks in `main.c` accordingly.
4. If you regenerate code in CubeMX, re-check `USART1` baud is still `460800`.
5. In Windows Keil, open `MDK-ARM/example_Linetrack.uvprojx`, rebuild, and verify no local include path changes are needed.
