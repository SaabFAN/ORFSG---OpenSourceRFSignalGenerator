# FPGA Interface API

## Purpose

The FPGA shown in the schematic is an Altera MAX 10, part number
`10M04SCE144C8G`. It is intended to connect the STM32, AD9957 DDS,
ADF5355/ADF4356 synthesizer, and SDRAM.

This document describes the intended external connections and the current
source-level interfaces. It is based on the mainboard schematics (especially CPU, FPGA, HFS,
and master-clock sheets), the FPGA pinout, the firmware FPGA-driver declarations,
and the supplied block-design sources. **There is no verified, integrated FPGA
API in the current sources.** Pin directions below describe the block design or
pinout, not necessarily the VHDL wrapper or a working bitstream.

| Component | Current status |
| --- | --- |
| Main design | [FPGA_CTRL_01.bdf](FPGA_CTRL_01.bdf) contains pin-level logic and other component symbols. [FPGA_CTRL_TLDF.vhd](FPGA_CTRL_TLDF.vhd) has an empty architecture and declares its physical ports as inputs, contrary to several pinout directions. No complete build or board behavior has been verified. |
| AD9957 interface | [ad9957_interface.vhd](ad9957_interface.vhd) is an unconnected prototype that fails GHDL analysis; its modes and register map are not usable. |
| SDRAM controller | [streaming_sdram_controller.vhd](streaming_sdram_controller.vhd) passes GHDL analysis/elaboration and a self-checking simulation ([streaming_sdram_controller_tb.vhd](streaming_sdram_controller_tb.vhd)); streaming read/write and periodic refresh are validated. It is still not instantiated at the top level, and its Avalon port exposes status/scratch registers only (no host memory-access commands). |
| ADF5355 serial | [adf5355_serial.vhd](adf5355_serial.vhd) is a standalone block with a passing simulation, but is not instantiated in the main design and is not a host-accessible API. |

Firmware register tables and operation names below describe **intent**, not
implemented FPGA behavior. Details marked **TBD** are undefined as well.

## Host Transport

The schematic and pinout show these intended SPI-style connections:

| MCU net | FPGA pin | Direction from FPGA | Purpose |
| --- | --- | --- | --- |
| `CPU_SCK` | `MAX_SCK` | Input | Host clock for MAX 10 bus transactions |
| `CPU_MOSI` | `MAX_MOSI` | Input | Host-to-MAX 10 data |
| `CPU_MISO` | `MAX_MISO` | Output | MAX 10-to-host data |
| `MAX10_CS` | `MAX_CS` | Input | Selects the MAX 10 interface |

The schematic routes `CPU_MISO` from the MAX 10 through a 100 ohm series
resistor. The firmware header proposes that the FPGA ignore or pass through
control signals when `MAX_CS` is high; that host protocol, including SPI
clock polarity and phase, has not been verified.

## FPGA Selection and Reset

| Signal | Direction from FPGA | Description |
| --- | --- | --- |
| `MAX10_CS` / `MAX_CS` | Input | Main MAX 10-selection/control-bus signal. |
| `AD9957_RESET_CPU` / `AD9957_RESET` | Input / Output | DDS reset signals; the firmware proposes multiplexing the input as an active-high FPGA reset while `MAX_CS` is asserted. |
| `FPGA_IRQ` | Output | Firmware-proposed active-low FPGA interrupt; listed in firmware and pinout, but not found in the extracted FPGA schematic. |
| `LED_FPGA1` / `FPGA_LED1` | Output | First MAX 10 status LED. |
| `LED_FPGA2` | Unconfirmed | Second LED shown in the schematic; no corresponding `FPGA_LED2` pin appears in the supplied pinout or block design. |

The firmware header proposes two meanings for `FPGA_IRQ`; these semantics are
not implemented as a verified host interface:

- With `MAX10_CS`/`MAX_CS` high, it is an interrupt request: active low.
- With `MAX10_CS`/`MAX_CS` low, it is a busy/ready indication:
  - low: ready;
  - high: busy, for example while SDRAM is unavailable.

It proposes clearing the interrupt by asserting `MAX_CS` low, then reading one
byte in FPGA status mode to determine the cause.

## Address Register Table

The firmware proposes selecting FPGA and subsystem registers with
`AD9957_IOUP`, `AD9957_IORESET`, and `ADF5355_LE`. These pins correspond to
`AD9957_IOUP_CPU`, `AD9957_IO_RST_CPU`, and `ADF5355_LE_CPU` in the FPGA
pinout.

### FPGA-wide register address selection

| `AD9957_IOUP` | `AD9957_IORESET` | `ADF5355_LE` | Function |
| --- | --- | --- | --- |
| Low | Low | Low | Read FPGA status; read only |
| Low | Low | High | CPU SDRAM-access mode |
| Low | High | Low | **TBD** |
| Low | High | High | **TBD** |
| High | Low | Low | **TBD** |
| High | Low | High | **TBD** |
| High | High | Low | FPGA setup |
| High | High | High | Subsystem address, two bytes: subsystem, subsystem register |

The last row is intended to address subsystems beyond the direct-control pins;
it does not describe a working decoder.

### Subsystem selection

The firmware describes subsystem selection using `MAX_CS`, `AD9957_CS`, and
`ADF5355_CS`, but this protocol is not implemented by the standalone ADF5355
serial block. The ADF5355 subsystem register map is **TBD**.

## SDRAM Interface

The firmware header declares 16-bit CPU memory operations; their methods are
not implemented in [FPGADriver.cpp](../ARSG_MkIII/Core/Src/FPGADriver.cpp):

| Firmware operation | Behavior |
| --- | --- |
| `SDRAM_WriteWord(data, address)` | Write one 16-bit word. |
| `SDRAM_Write(words, startAddress, dataLength)` | Write a sequence of 16-bit words. |
| `SDRAM_ReadWord(buffer, address)` | Read one 16-bit word. |
| `SDRAM_Read(buffer, startAddress, dataLength)` | Read an arbitrary number of 16-bit words. |

SDRAM access arbitration and streaming are not verified; no ADF5355 SDRAM
streaming is implemented.

The physical SDRAM side uses:

- `sdram_a[12:0]`: row/column address;
- `sdram_ba[1:0]`: bank address;
- `sdram_dq[15:0]`: bidirectional data;
- `sdram_cke`: clock enable;
- `sdram_cs_n`: chip select;
- `sdram_ras_n`: row-address strobe;
- `sdram_cas_n`: column-address strobe;
- `sdram_we_n`: write enable;
- `sdram_dqml` and `sdram_dqmh`: byte masks;
- `SDRAM_CLK`: memory clock.

The schematic populates this interface with an ISSI `IS42S16400J-7TLI`
64-Mbit SDRAM, organized as 16-bit data over four banks. The hardware memory
net names are `DRAM_A0-A11`, `DRAM_BA0-BA1`, `DRAM_DQ0-DQ15`,
`DRAM_!CS`, `DRAM_!RAS`, `DRAM_!CAS`, `DRAM_!WE`, `DRAM_CLK`,
`DRAM_CKE`, `DRAM_UDQM`, and `DRAM_LDQM`.
The pinout declares 13 FPGA address bits, but only `DRAM_A0-A11` are named
on the memory schematic; the extra FPGA address bit's use requires checking.

The SDRAM controller declares dedicated streaming ports and an Avalon-style
status interface. The streaming paths are implemented and validated by a
self-checking GHDL simulation, but the block is still not instantiated at the
top level:

| Interface | Purpose |
| --- | --- |
| `stream_wr_addr`, `stream_wr_data`, `stream_wr_en`, `stream_wr_ready` | Sample-write handshake; a burst is dispatched once one burst length (8 words by default) is buffered |
| `stream_rd_addr`, `stream_rd_req`, `stream_rd_ready`, `stream_rd_pop`, `stream_rd_data`, `stream_rd_valid` | Read-request handshake and read FIFO |
| `av_address`, `av_read`, `av_readdata` | Status reads: `0x00` status (bit 1 ready, bit 2 sticky overflow), `0x01` read-FIFO occupancy, `0x02` write-FIFO occupancy |

The controller also declares `av_write` and `av_writedata`; writing `0x03`
clears the read-FIFO overflow flag and `0x10` is a scratch register, but these
are not yet wired to a host memory-access command interface. GHDL analysis and
elaboration now pass (the former `rd_count(7)` integer-index error is fixed),
each signal has a single owning process, and initialization, burst timing and
periodic refresh are exercised by
[streaming_sdram_controller_tb.vhd](streaming_sdram_controller_tb.vhd).
Write bursts are dispatched in multiples of the programmed burst length (8
words by default), so hosts should supply data in multiples of that size (a
leftover of fewer than one burst stays in the FIFO); tRAS/tDAL are not fully
honored. The controller's default read address is 24 bits, whereas the AD9957
prototype exposes a 32-bit read address; they are not instantiated or
connected.

### Configuring the controller for a different SDRAM chip

The controller is parameterized by VHDL generics, so a different SDRAM part
(different size, geometry, speed or latency) is selected at elaboration time
without editing the source. The defaults match the populated
`IS42S16400J-7TLI`:

| Generic | Default | Meaning |
| --- | --- | --- |
| `CLK_FREQ_HZ` | 50,000,000 | System clock in Hz; all timing waits are derived from it |
| `REFRESH_ROWS` | 8192 | Rows per bank that must be refreshed within the refresh window |
| `REFRESH_PERIOD_NS` | 64,000,000 | Refresh window in ns (some industrial parts need 32 ms) |
| `ROW_BITS` | 12 | Row-address bits (ACTIVE drives A0..A[ROW_BITS-1]) |
| `COL_BITS` | 10 | Column-address bits; must be <= 10 because A10 is the auto-precharge bit |
| `BANK_BITS` | 2 | Bank-address bits; sizes the per-bank open-row cache |
| `DATA_BITS` | 16 | Data-bus width (4, 8 or 16); streaming ports and FIFOs scale with it |
| `ADDR_PINS` | 13 | Physical address pins; must be >= max(ROW_BITS, COL_BITS) |
| `CAS_LATENCY` | 2 | CAS latency in clocks (2 or 3); programs mode register M6-M4 and the read-capture latency |
| `BURST_LENGTH` | 8 | Burst length in words (1, 2, 4 or 8); programs mode register M2-M0 |
| `T_RCD_NS` | 20 | tRCD (ACTIVE-to-CAS) in ns, rounded up to whole clock cycles |
| `T_RFC_NS` | 60 | tRFC (refresh cycle time) in ns, rounded up to whole clock cycles |

The host-facing address is `[row | bank | column]` with
`ROW_BITS+BANK_BITS+COL_BITS` bits (24 by default). The mode register is
computed from `BURST_LENGTH` and `CAS_LATENCY` (sequential burst, standard
operation); with the defaults it reproduces the previous hard-coded value
0x23 exactly. The self-checking testbench is likewise parameterized and was
verified by GHDL for both the default configuration and an alternate one
(x8 data, 4-word bursts, CAS latency 3, 12 address pins).

## AD9957 DDS Interface

The firmware declares these intended AD9957 operations; the FPGA subsystem
does not currently expose a verified interface:

| API area | Intended operation |
| --- | --- |
| Setup | Configure reference clock and FPGA/DDS operating modes |
| Status | Dump AD9957-subsystem registers |
| Buffer fill | Write waveform or modulation words into FPGA SDRAM |
| Single tone | Set frequency, phase, amplitude, and optional FPGA RAM playback |
| Frequency ramp | Configure start, stop, step, sample rate, and ramp mode |
| Interpolating DAC | Write one or a stream of DAC buffer words |
| QDUC/IQ | Write I/Q data and start or stop FPGA-to-DDS streaming |

AD9957 pin interfaces include:

| Signal | Direction from FPGA | Purpose |
| --- | --- | --- |
| `AD9957_CS` | Output | AD9957 chip select |
| `AD9957_SCK` | Output | Serial clock |
| `AD9957_MOSI` | Output | Serial configuration data |
| `AD9957_MISO` | Input | Serial configuration readback |
| `AD9957_IOUP` | Output | I/O update |
| `AD9957_IO_RST` | Output | DDS I/O reset |
| `AD9957_RESET` | Output | Device reset |
| `AD9957_P0-P2` | Output | Profile/control selects |
| `AD9957_TXENABLE` | Output | Transmit-enable/frame-sync |
| `AD9957_DATA[17:0]` | Bidirectional | Parallel data/interface |
| `AD9957_PDCLK` | Input | Parallel data clock |
| `AD9957_SYNC_CLK` | Input | Synchronization clock |
| `AD9957_CCI_OSK` | Output | OSK/control output |
| `AD9957_CCI_RT` | Output | CCI RT/status-related output |
| `AD9957_CCI_OVFL` | Input | Overflow indication |

The pinout includes CPU-side control inputs `AD9957_CS_CPU`,
`AD9957_RESET_CPU`, `AD9957_IOUP_CPU`, and `AD9957_IO_RST_CPU`. Their intended
runtime behavior must be established in the integrated design.

The CPU schematic also connects `AD9957_PLL_LOCK` directly to the MCU. It is
shown as a DDS status input, separate from the MAX 10 runtime control bus.

## ADF5355 Synthesizer Interface

The standalone [adf5355_serial.vhd](adf5355_serial.vhd) implements a
direct-through path and an FPGA-owned 32-bit register-write transport. It is
not yet connected to the FPGA top level. **Fixed-frequency control,
initialization from a reference frequency, and autonomous ramps are not
implemented.** The transport is not an Avalon peripheral and does not provide
a host register map.

The HFS schematic labels the device's serial clock and data nets `MAX_SCK`
and `MAX_MOSI`; the FPGA block design also has separate `AD5355_SCK` and
`AD5355_MOSI` outputs. Verify the actual net connectivity and pin assignments
before connecting or driving these signals. The HFS symbol identifies the
`ADF5355_CS` connection as CE, an **active-high chip enable**, not an
active-low serial chip select. The ADF5355 latches its 32-bit register word
on the rising edge of LE.

### Serial transport contract

| Port | Description |
| --- | --- |
| `fpga_request` | Request FPGA ownership when high; request host ownership when low |
| `host_quiescent` | Host promises that it will not change the serial pins until ownership returns |
| `fpga_owned` | Indicates that the FPGA owns the device-facing pins |
| `word_valid`, `word_ready`, `word_data` | Synchronous ready/valid transfer of one 32-bit register word, including its address bits |
| `busy` | A word is being shifted or its LE pulse is in progress |
| `host_sck`, `host_data`, `host_le`, `host_ce` | Direct-through host inputs |
| `device_sck`, `device_data`, `device_le`, `device_ce` | Device-facing serial and CE outputs |
| `device_muxout`, `host_muxout` | Direct status connection; not interpreted as a lock indication |

On a rising `clk` edge, active-high `reset` returns ownership to the host and
aborts any transfer. The host must quiesce its bus and reinitialize the
synthesizer as necessary after an interrupted write. Otherwise ownership
changes only while the host promises quiescence, its clock and LE are low,
and the FPGA transport is idle. The host must keep its pins quiescent until it
sees ownership return, and observe the device's setup times before starting a
transaction. Synchronize ownership controls and status at clock-domain
boundaries.

In FPGA mode CE is high; data shifts MSB first on rising clock edges and LE
pulses once after the last bit. A word is accepted on a rising `clk` edge
when both `word_valid` and `word_ready` are high. `word_ready` is high only
when the FPGA owns the idle transport, `fpga_request` is high, and reset is
low. `busy` does not indicate ownership or synthesizer lock.
`HALF_PERIOD_CYCLES` and `LE_CYCLES` are specified in system-clock cycles.
The FPGA serial-clock period is `2 * HALF_PERIOD_CYCLES` clock cycles; each LE
setup, high, and hold interval is `LE_CYCLES` cycles. Their defaults are
suitable only when the system clock and the actual PFD frequency make all ADF5355 serial and LE
timing requirements valid. The integrating design must select and verify
these values; no analog lock or settling time is implied by `busy` going low.
The portable GHDL testbench [adf5355_serial_tb.vhd](adf5355_serial_tb.vhd)
checks direct-through, ownership, two register words, return to host control,
and reset during a transfer.
Quartus synthesis, timing, board integration and hardware operation have not
been verified.

Relevant pins are:

| Signal | Direction from FPGA | Purpose |
| --- | --- | --- |
| `ADF5355_CS_CPU` | Input | Host control associated with ADF5355 CE; board-level polarity and routing require verification |
| `ADF5355_LE_CPU` | Input | Host latch-enable/address-control input |
| `ADF5355_MUX` | Input | ADF mux/status/control input |

The HFS schematic connects `ADF5355_CS`, `ADF5355_LE`, and `ADF5355_MUX`
directly to the synthesizer. `ADF5355_MUX` also presents a lock/status LED
through the HFS circuitry. The schematic supports pin-compatible ADF4356
devices with ADF5355/ADF5356 population options.

## Clock and Timing

The schematic has `MAX10_CLK_P`/`MAX10_CLK_N` nets. The pinout assigns the
positive pin to `inclk0` and lists the negative pin as `inclk0(n)` with
unknown direction; the VHDL wrapper calls it `inclk0n`. The master-clock
sheet contains both 10 MHz and 20 MHz references, while the block-design PLL
symbol specifies a 20 MHz input. The actual clock path, I/O standard and
frequency must be confirmed before relying on PLL or serial timing.

AD9957 parallel operation additionally uses `AD9957_PDCLK` and
`AD9957_SYNC_CLK` as timing inputs. The ADF5355/ADF4356 synthesizers receive
separate reference nets `ADF5355_REF_P`/`ADF5355_REF_N`.

## Programming and Debug

The MAX 10 schematic exposes the Altera programming/configuration interface:

- JTAG: `TCK`, `TMS`, `TDI`, and `TDO`;
- configuration: `nCONFIG`, `nSTATUS`, `CONF_DONE`, and `CONF_SEL`;
- programming connector: `P_USB-Blaster1_FPGA`.

These pins are for FPGA programming and configuration, not normal runtime
signal-generator API traffic.

All external timing, clock constraints, and reset synchronization must match the
final block design; the prototype SDRAM `synthesis_constraints.sdc` is a generic
example and does not replace the pinout-specific constraints.

## Known Implementation Status

The repository currently combines:

1. a block design and pinout with an empty VHDL wrapper;
2. a standalone AD9957 prototype that does not pass GHDL analysis, and a
   standalone SDRAM controller that passes GHDL analysis and simulation;
3. a standalone, simulated ADF5355 register serializer;
4. firmware header declarations for an intended host API.

None of the three standalone blocks is instantiated in the main block design.
The prototype [setup.tcl](ChatGPT%20SDRAM-Controller/setup.tcl) names a
different FPGA part and a `sdram_controller` top-level entity not present in
the current FPGA sources. It is not a verified build for the board.
Firmware integration, Quartus compilation and timing, and hardware behavior
remain unverified.

## Code-Analysis: AD9957 and ADF5355 Streaming

### AD9957 arbitrary-sample data

The AD9957 driver declares the three relevant operating modes:

- `AD_QDUC` for I/Q baseband data;
- `AD_SINGLE_TONE` for DDS frequency/phase/amplitude control;
- `AD_IDAC` for streaming interpolating-DAC samples.

The firmware declarations use a 16-bit `DACword` and 16-bit I and Q words.
The example firmware supplies a 20 MHz reference, and its setup routine
calculates `SYSCLK` using a multiplier of 50. This is a software configuration,
not verification of the actual board clock or DDS output.

The repository therefore has the *API intent* to drive the AD9957 like an
arbitrary waveform source, especially through `IDAC_WriteBuffer()`,
`IDAC_Start()`, and `QDUC_Start()`. However, all FPGA-buffer functions and
streaming state-machine entry points are currently placeholders or TODOs.
The repository does not yet contain a working FPGA data stream to the
AD9957 parallel port. The firmware contains an SPI transmit routine, but its
register assembly has TODOs and direct hardware control is not verified.

### AD9957 maximum transfer rate

The software API declares a maximum frequency-ramp sample rate of 125 MS/s,
but this is a declared limit, not a verified FPGA-SDRAM result.

With an assumed 200 MHz, 16-bit SDRAM clock and uninterrupted burst reads:

```text
200 million 16-bit words/s
= 400 Mbyte/s SDRAM payload bandwidth
```

The 125 MS/s AD9957 software limit is therefore physically below the
16-bit-per-sample raw SDRAM word rate:

```text
200,000,000 / 125,000,000 = 1.60 SDRAM words per AD9957 sample
```

It does not mean 125 MS/s is achievable in practice. SDRAM controller
overhead, refresh cycles, burst efficiency, FIFO depth, MAX 10 routing, and
AD9957 parallel/PDCLK/SYNC configuration must be included. QDUC I/Q data is
twice as demanding: each pair is 32 bits, so an ideal 200 MHz/16-bit bus
would carry no more than 100 million I/Q pairs per second before SDRAM
refresh and burst overhead.

The repository's SDRAM is part number `IS42S16400J-7TLI`; the suffix does
not establish a 200 MHz rating. Also, while the supplied SDRAM controller
implements a complete command timing sequence (power-up initialization,
tRCD/tRFC waits, periodic refresh, and burst read/write) validated in
simulation, it does not yet implement a host address-generator / memory-access
command interface, and 125 MS/s remains an unvalidated target rather than a
supported measured limit.

### ADF5355/ADF4356 autonomous control

The firmware has an intended FPGA-buffered mode:

- `FPGA_Setup(directMode, updateFreq, last_address, stream_mode)`;
- `FPGA_START(start)`;
- `FPGA_WriteData(...)`.

It is not a working solution. The
`ADF4356_Driver::FPGA_Setup()`, `FPGA_START()`, and `FPGA_WriteData()` methods
only contain TODO comments. The same TODO status exists in the alternate
ADF4355 C implementation. The firmware `SetFrequency()` path instead
calculates settings and sends register words over SPI2; correct operation on
the board is not verified.

The standalone serial transport now provides a register serializer, but an
autonomous ramp still requires frequency and ramp arithmetic, correct
ADF5355 initialization and update sequencing, a control interface, and
top-level integration. No SDRAM-backed ADF playback is implemented.

## AD9957 Interface Prototype

[ad9957_interface.vhd](ad9957_interface.vhd) declares an 8-bit address,
16-bit data register interface and attempts through, fixed-frequency, ramp,
modulation, I/Q, SDRAM waveform, and internal-RAM modes. These are **not
implemented, verified API capabilities**: GHDL analysis fails because function
declarations appear in the architecture's concurrent statement region.
There are also multiple drivers and incomplete control, sample-handshake,
frequency-conversion, and playback logic.

The prototype's write cases and read cases are not symmetric: for example,
most settings after address `0x04` cannot be read back. Its status word places
the error, ramp-done, and frequency-done signals in bits 15, 14, and 13.
These source-level details do not define a supported register map. In
particular, SDRAM sample alignment, binary16 conversion, ramp precision,
and internal-RAM playback must not be relied on.

The existing [ad9957_interface_tb.vhd](ad9957_interface_tb.vhd) cannot verify
the interface while the design fails analysis and does not contain
self-checking assertions for the intended behavior. The interface and memory
controller require correction, integration, and validation before use.
