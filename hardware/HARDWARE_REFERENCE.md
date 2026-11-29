# Industrial RS485 / STM32G070 Reference Hardware Specification

This directory provides the turnkey PCBA reference bill of materials (`BOM_JLCPCB.csv`) and SMT component placement table (`CPL_PickAndPlace.csv`) designed to run the zero-heap C++17 `iiot-modbus-edge-gateway` engine in noisy 24V industrial switchgear cabinets.

## 1. Electrical & EMC Protection Architecture

- **Power Input (`+12V..+28V DC` Cabinet Rail):**
  - High-side reverse-polarity protection via `AO3401A` (`Q1`, LCSC `C15127`) P-channel MOSFET for near-zero forward drop compared to series Schottky diodes.
  - Primary step-down stage (`24V -> 5.0V`) via `MP1584EN` (`U3`, LCSC `C454188`) with `22 uH` shielded inductor (`L1`) followed by a dedicated `AMS1117-3.3` (`U4`, LCSC `C6186`) post-regulator for clean analog/MCU `VDD`.
- **RS485 Half-Duplex Physical Layer:**
  - `MAX3485ESA+` (`U2`, LCSC `C5279039`) 3.3V transceiver connected to `USART2` (`PA2 = TX`, `PA3 = RX`, `PA1 = DE/RE` hardware driver-enable turnaround).
  - Dedicated asymmetrical RS485 TVS array `SM712` (`D1`, LCSC `C84093`, clamping `-7V` to `+12V` common-mode industrial bus surges per IEC 61000-4-2 / 61000-4-5) placed within `3 mm` of terminal block `J1`.
  - Switchable `120 Ohm` differential termination (`R1`) and `4.7 kOhm` fail-safe idle bias network (`R2`, `R3`) keeping `V(A) - V(B) > +200 mV` during bus turnaround so `uart_rx` never triggers false start bits.

## 2. MCU Pin Allocation (`STM32G070CBT6`, LQFP-48)

| STM32 Pin | Signal | Peripheral Mode | Firmware Binding |
|---|---|---|---|
| `PA2` | `RS485_TX` | `USART2_TX` (DMA1 Ch1) | Outbound `ModbusRtuCodec::encode_read_holding` |
| `PA3` | `RS485_RX` | `USART2_RX` (DMA1 Ch2) | `SpscRingBuffer<uint8_t, 256>::push` ISR |
| `PA1` | `RS485_DE` | `USART2_DE` (Hardware Auto-DE) | Half-duplex transceiver turnaround |
| `PA9 / PA10` | `UPLINK_TX/RX` | `USART1` (115200 8N1) | Cellular / Wi-Fi MQTT bridge |
| `PC13` | `FAULT_LED` | `GPIO_Output` | Latched phase-loss / thermal alarm indicator |
| `PA13 / PA14` | `SWDIO / SWCLK` | `SYS_SWD` (`J2`) | Firmware flash & GDB hardware debug |

## 3. Recommended 4-Layer PCB Stackup (JLCPCB `JLC04161H-7628`)

1. **L1 (`Top`):** High-speed MCU signals, `RS485_A / RS485_B` `120 Ohm` differential pair, buck switching loop kept tight under `L1`/`U3`.
2. **L2 (`GND`):** Unbroken solid ground reference plane (split-free return path underneath `USART2` and `RS485` traces).
3. **L3 (`PWR`):** `+3.3V` and `+5.0V` copper pours with stitched ground guard vias around board perimeter.
4. **L4 (`Bottom`):** Auxiliary silkscreen labels and test points (`TP_3V3`, `TP_GND`, `TP_RS485_A`, `TP_RS485_B`).
