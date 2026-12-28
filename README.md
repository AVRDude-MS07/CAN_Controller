# Custom CAN Controller Onboard Vicharak Vaaman

A CAN 2.0 controller for the FPGA on the Vicharak Vaaman (Efinix Trion T120F324), built on the [OpenCores CAN Protocol Controller](http://www.opencores.org/projects/can/) by Igor Mohor.

The OpenCores core is driven through a Wishbone bus and SJA1000-style registers. This project adds a wrapper, `CAN_C`, that handles both, so user logic only deals with whole frames.

## Features

- Frame-level interface: load a frame and pulse `send_i`; read a frame when `can_out_valid` pulses
- Automatic initialisation (bit timing, extended register map, accept-all filter, interrupts)
- Standard frames (11-bit ID), 0 to 8 data bytes
- 500 kbps from a 20 MHz clock, 70% sample point
- Two-node loopback and echo testbenches for Icarus Verilog

## Architecture

```
user logic (e.g. can_echo) <--> CAN_C <--Wishbone--> can_top (OpenCores) <--> SN65HVD230 <--> CAN bus
```

## Repository layout

| Path | Contents |
|---|---|
| `top.v` | FPGA top level (CAN plus the RAH/MIPI framework) |
| `CAN_Controller_RTL/CAN_C.v` | Frame-level wrapper |
| `CAN_Controller_RTL/can_echo.v` | Example application: echoes each received frame |
| `CAN_Controller_RTL/can_*.v` | OpenCores CAN core |
| `CAN_Controller Test Bench/` | Testbenches |
| `rah_rtl/` | Vicharak RAH sources (not included, see [Build](#build)) |
| `ip/` | Efinity FIFO IP settings |
| `CAN_Controller.xml`, `CAN_Controller.peri.xml` | Efinity project and interface design |
| `constraints.sdc` | Timing constraints |
| `outflow/` | Prebuilt `.bit` and `.hex` |

## `CAN_C` interface

| Port | Dir | Width | Description |
|---|---|---|---|
| `CAN_clk` | in | 1 | 20 MHz clock |
| `CAN_locked` | in | 1 | PLL lock; low holds the controller in reset |
| `can_rx_i` | in | 1 | From transceiver RXD |
| `can_tx_o` | out | 1 | To transceiver TXD |
| `CAN_IN` | in | 104 | Frame to transmit |
| `send_i` | in | 1 | One-cycle pulse to send `CAN_IN` |
| `tx_busy_o` | out | 1 | Transmission in progress |
| `tx_done_o` | out | 1 | One-cycle pulse on successful transmission |
| `CAN_OUT` | out | 120 | Last received frame |
| `can_out_valid` | out | 1 | One-cycle pulse when `CAN_OUT` updates |

All user signals are synchronous to `CAN_clk`. Logic in another clock domain needs a clock-domain crossing.

### Frame formats

| Field | `CAN_IN` (transmit) | `CAN_OUT` (receive) |
|---|---|---|
| ID | `[103:93]` | `[119:109]` |
| DLC | `[92:89]` | `[108:105]` |
| DATA0 to DATA7 | `[88:25]` (DATA0 in the top byte) | `[104:41]` (DATA0 in the top byte) |
| RTR | not supported | `[40]` |
| Valid | none | `[32]` |

Unused bits are zero. Only the first DLC data bytes of a received frame are meaningful.

### Example

```verilog
// ID 0x123, two data bytes: 0xAB 0xCD
CAN_IN <= {11'h123, 4'd2, 8'hAB, 8'hCD, 48'd0, 25'd0};
send_i <= 1'b1;   // return to 0 on the next cycle
```

Send only after initialisation has finished and while `tx_busy_o` is low. A request made while another is pending is ignored.

## Hardware setup

| Signal | FPGA resource |
|---|---|
| `CAN_rx` | `GPIOL_62` (transceiver R) |
| `CAN_tx` | `GPIOL_66` (transceiver D) |
| PLL reference (50 MHz) | `GPIOR_186` |

Use a 3.3 V CAN transceiver such as the SN65HVD230, with 120 Ω termination at both ends of the bus.

## Build

The RAH sources are not part of this repository. `top.v` was written for RAH 1.3.0. Get that version from [vicharak-in/rah-bit](https://github.com/vicharak-in/rah-bit) and place these files in `rah_rtl/` before building:

`data_aligner.v`, `rah_decoder.v`, `rah_echo.v`, `rah_encoder.v`, `rah_var_defs.vh`, `rah_version_check.v`, `rrq.v`, `video_gen.v`

Newer RAH versions need changes to `top.v`; see the [migration guide](https://github.com/vicharak-in/rah-bit/blob/master/docs/migration-1.2-to-1.4.md). Simulation does not need RAH.

1. Open `CAN_Controller.xml` in Efinity (developed with 2025.2).
2. Regenerate the `synchronous_fifo` and `async_fifo` IP from their settings files in IP Manager.
3. Run the full flow (synthesis, place and route, bitstream generation).
4. Program the Vaaman with the files in `outflow/`.

## Simulation

Requires [Icarus Verilog](https://steveicarus.github.io/iverilog/). Run from the repository root:

```bash
iverilog -g2005 -I CAN_Controller_RTL -o sim.vvp \
  "CAN_Controller Test Bench/tb_can_c_loopback.sv" CAN_Controller_RTL/can*.v CAN_Controller_RTL/CAN_C.v
vvp sim.vvp
```

For the echo test, replace `tb_can_c_loopback.sv` with `tb_can_echo_loopback.sv`. A passing run prints `ALL CHECKS PASSED.`

Use `-g2005`: the OpenCores source has a signal named `do`, which is a reserved word in SystemVerilog.

| Testbench | Checks |
|---|---|
| `tb_can_c_loopback` | Node A sends, node B receives the correct ID, DLC and data, and A sees the ACK |
| `tb_can_echo_loopback` | Node A sends, node B echoes the frame back, and both directions complete |

## Limitations

- No extended (29-bit) IDs, and no transmission of remote frames
- No bus-off or error reporting; `tx_done_o` does not pulse if no node acknowledges
- Acceptance filter and baud rate are fixed in `CAN_C.v`
- `CAN_C` is not yet connected to RAH

## Credits and licence

- CAN core: Copyright (C) 2002, 2003, 2004 Igor Mohor and the OpenCores authors, licensed under LGPL 2.1 or later. The original notices are retained in the source files.
- RAH (not included): Vicharak Computers Pvt Ltd.
- FIFO IP: Efinix, Inc.

The CAN protocol was developed by Robert Bosch GmbH. The OpenCores notice states that implementing this core in silicon requires a licence from Bosch.
