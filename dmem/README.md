# D-Mem – Data Memory of the RWU-RV64I

**Block:** Data Memory (D-Mem) · **Project:** RWU-RV64I + IRQ (64-bit RISC-V microcontroller)
**Course:** System-On-Chip Modeling and Design, WS 2026/27, Prof. Dr.-Ing. A. Siggelkow
**Author:** Pankaj Dattatray Ukirde

📘 **Step-by-step documentation:** [docs/STEP_BY_STEP.md](docs/STEP_BY_STEP.md) ·
📄 **Simulation sign-off report:** [docs/Simulation_SignOff_Report.pdf](docs/Simulation_SignOff_Report.pdf)

---

## Contents
1. [What the D-Mem does](#1-what-the-d-mem-does)
2. [Where it sits in the chip](#2-where-it-sits-in-the-chip)
3. [Interface (ports)](#3-interface-ports)
4. [Internal structure](#4-internal-structure)
5. [Supported instructions](#5-supported-instructions)
6. [Timing: synchronous read and write](#6-timing-synchronous-read-and-write)
7. [Alignment](#7-alignment)
8. [Memory map](#8-memory-map)
9. [Files](#9-files)
10. [Verification (testbench)](#10-verification-testbench)
11. [How to run the simulation](#11-how-to-run-the-simulation)
12. [Simulation results and waveforms](#12-simulation-results-and-waveforms)
13. [Synthesis](#13-synthesis)
14. [Naming rules](#14-naming-rules)
15. [Open points with other groups](#15-open-points-with-other-groups)
16. [References](#16-references)

---

## 1. What the D-Mem does

The D-Mem stores the **data of the program**: variables, arrays and the stack.
The CPU reaches it only with **load** and **store** instructions.

| Feature | Value |
|---|---|
| Size | 8 KiB = 1024 rows × 64 bit (8 bytes per row) |
| Read / write | **Synchronous** (both at the rising clock edge), as required by the professor |
| Read latency | 1 clock cycle |
| Byte order | Little endian |
| Access sizes | byte, half word, word, double word (1, 2, 4, 8 bytes) |
| Loads | `lb lh lw ld lbu lhu lwu` (sign / zero extension to 64 bit) |
| Stores | `sb sh sw sd` (byte enables, other bytes of the row unchanged) |
| Misaligned stores | not executed, flag `misal_o` = 1 |
| FPGA mapping | block RAM (Xilinx 7-series / Zynq-7000) |

## 2. Where it sits in the chip

The RWU-RV64I uses a **Harvard architecture**: instructions come from the I-Mem,
data goes over a separate data bus. The D-Mem is a slave on the data bus,
next to GPIO, QSPI and CGU.

![Chip overview](docs/images/chip_overview.png)

How a store and a load travel through the chip
(`sd x9, 64(x22)` then `ld x10, 64(x22)`, x22 = 0x0008):

![Store and load through the chip](docs/images/anim_overview.gif)

## 3. Interface (ports)

| Port | Dir. | Width | Description |
|---|---|---|---|
| `clk_i` | in | 1 | system clock, rising edge |
| `rst_i` | in | 1 | asynchronous reset, active high (new compared with the starter top level) |
| `addr_i` | in | 13 | byte address (8 KiB) |
| `wrEn_i` | in | 1 | write enable (from the bus / BPI) |
| `rdEn_i` | in | 1 | read enable |
| `opcode_i` | in | 7 | instruction bits [6:0] – load (`0000011`) or store (`0100011`) |
| `func3_i` | in | 3 | instruction bits [14:12] – size and sign |
| `data_i` | in | 64 | store data (register rs2) |
| `data_o` | out | 64 | load data, already sign/zero extended (to register rd) |

Connections to the other blocks:

![Connections](docs/images/connections.png)

| Block | What is exchanged |
|---|---|
| Register file | `rs2` → `data_i`; `data_o` → `rd` |
| ALU | address = `rs1 + imm` |
| Instruction decode | `opcode`, `func3` |
| Bus + slave BPI | `wrEn`, `rdEn`; `ack` must come one clock later for reads |
| Top level | `clk_i`, `rst_i` |
| IRQ / ICU | `misal_o` (misaligned store) – exception still to be decided |
| Toolchain | linker script must place data and stack inside 8 KiB |

## 4. Internal structure

The top module `dmem_e` contains **no logic**; it only connects three sub-blocks
(structural top level, as required by the design guide).

![Sub-blocks](docs/images/subblocks.png)

| Module | Job |
|---|---|
| `dmemStore_e` – store path | uses `func3` and `addr[2:0]` to shift the store data to the right byte position, creates the 8 **byte enables**, blocks misaligned stores |
| `dmemRam_e` – memory | 1024 × 64 bit; writes only the enabled bytes and reads one full row, both at the rising clock edge; mapped to block RAM |
| `dmemLoad_e` – load path | selects the wanted bytes from the 64-bit row, shifts them to bit 0 and does **sign** or **zero extension**; registers offset and `func3` for the one clock of latency |

Address split inside the D-Mem: row = `addr[12:3]`, byte in the row = `addr[2:0]`.

**Store path** (`sb x5, 3(x6)` then `sw x7, 4(x6)`, x6 = 0x0040):

![Store path](docs/images/anim_store.gif)

**Load path** (`lb x10, 1(x6)` then `lbu x10, 1(x6)`, x6 = 0x0040):

![Load path](docs/images/anim_load.gif)

## 5. Supported instructions

Loads use the RISC-V **I-type** format, stores the **S-type** format
(= D-type / data-transfer format in ARM LEGv8; e.g. `STUR X9,[X22,#64]` = `sd x9, 64(x22)`).

| Instr. | opcode | func3 | Size / extension |
|---|---|---|---|
| `lb`  | 0000011 | 000 | byte, sign |
| `lh`  | 0000011 | 001 | half word, sign |
| `lw`  | 0000011 | 010 | word, sign |
| `ld`  | 0000011 | 011 | double word |
| `lbu` | 0000011 | 100 | byte, zero |
| `lhu` | 0000011 | 101 | half word, zero |
| `lwu` | 0000011 | 110 | word, zero |
| `sb`  | 0100011 | 000 | 1 byte |
| `sh`  | 0100011 | 001 | 2 bytes |
| `sw`  | 0100011 | 010 | 4 bytes |
| `sd`  | 0100011 | 011 | 8 bytes |

## 6. Timing: synchronous read and write

- **Write:** at the rising clock edge, only the enabled bytes.
- **Read:** the address is taken at the rising clock edge, `data_o` is valid **one clock later**.
- **Read and write of the same row in one clock:** the old value is returned (read-first).
- Consequence for the CPU: wait one clock (stall) or delay the write-back of loads.

![Synchronous read timing](docs/images/anim_timing.gif)

## 7. Alignment

An access is aligned when the address is a multiple of the size
(`sh` → 2, `sw` → 4, `sd` → 8). An aligned access always stays inside one row.
A misaligned store would need two rows; it is **not executed** and `misal_o` = 1.

![Alignment](docs/images/anim_align.gif)

## 8. Memory map

Data bus (preliminary):

| From | To | Block | Size |
|---|---|---|---|
| `0x0000_0000` | `0x0000_FFFF` | **D-Mem** | 64 KiB region (8 KiB built) |
| `0x0001_0000` | `0x0001_000F` | GPIO | 16 B |
| `0x0001_0010` | `0x0001_001F` | QSPI | 16 B |
| `0x0001_0020` | `0x0001_002F` | CGU | 16 B |

## 9. Files

```
dmem/
├── src/                     design (synthesizable)
│   ├── dmem_e.sv            top level, structural only
│   ├── dmemStore_e.sv       store path
│   ├── dmemRam_e.sv         memory array (block RAM)
│   ├── dmemLoad_e.sv        load path
│   ├── dmem_pack.sv         D-Mem constants (no numbers in the code)
│   └── rv64i_pack.sv        common project constants
├── tb/
│   └── tb_dmem.sv           self-checking testbench
├── sim/
│   ├── run_iverilog.sh      Icarus Verilog (free, home)
│   ├── run_modelsim.do      ModelSim / Questa (lab H214)
│   └── run_xsim.sh          Vivado simulator from the command line
├── syn/
│   └── synth_dmem.tcl       Vivado synthesis script
├── open_in_vivado.tcl       creates the Vivado project and starts the simulation
├── docs/
│   ├── images/              diagrams, animations, waveforms
│   ├── STEP_BY_STEP.md      step-by-step documentation
│   ├── Simulation_SignOff_Report.pdf
│   ├── vivado_simulate.log  Vivado simulation output
│   └── sim_log.txt          Icarus Verilog simulation output
└── README.md                this file
```

| File | Role | In simple words |
|---|---|---|
| `dmem_e.sv` | **Top = main file** | The "box" the other groups see, with the ports. No logic: it only connects the 3 blocks below. |
| `dmemStore_e.sv` | Store path | For sb/sh/sw/sd: shifts the data to the right byte, makes the byte enables, blocks misaligned stores (`misal_o`). |
| `dmemRam_e.sv` | The memory | 1024 rows × 64 bit = 8 KiB. Writes only the enabled bytes and reads a full row, both at the clock edge. Becomes a block RAM. |
| `dmemLoad_e.sv` | Load path | For lb/lh/lw/ld/lbu/lhu/lwu: picks the bytes from the row and does sign or zero extension. Its registers remember offset and func3 for the one clock of latency. |
| `dmem_pack.sv` | D-Mem constants | All numbers (sizes, func3 codes, masks) – the design guide allows no numbers in the code. |
| `rv64i_pack.sv` | Project constants | Shared package: register width 64, opcode width, etc. |

## 10. Verification (testbench)

`tb/tb_dmem.sv` acts like the CPU: it sends loads and stores to the D-Mem.
It is **self-checking**: every access is also applied to a simple
**reference model** (a byte array). Every load result is compared with the model;
a difference prints `FAIL`.

| Test | What it checks |
|---|---|
| T1/T2 | Write all 1024 rows with `sd`, then read them all back with `ld` |
| T3 | `sb`, `lb`, `lbu` at all 8 byte positions, including sign extension |
| T4 | `sh`, `lh`, `lhu` at all 4 half-word positions |
| T5 | `sw`, `lw`, `lwu` at both word positions |
| T6 | `sb` changes only 1 byte; the other 7 stay the same |
| T7 | Misaligned stores are not executed |
| T8 | No write without `wrEn_i`, and no write if the opcode is not a store |
| T9 | 5000 random loads and stores (address, size and data all random) |
| T10 | Read and write of the same row in the same clock gives the old value (read-first) |
| T11 | Timing: data comes exactly 1 clock later and stays stable when there is no read |

**Number of load checks:** 1061 fixed checks + the loads among the 5000 random
accesses of T9. Load or store is chosen randomly, so the total depends on the
simulator's random generator (Icarus Verilog: 4677, Vivado XSim: 4660).
What counts: **0 errors**.

## 11. How to run the simulation

### Vivado (GUI, no terminal)
1. Start Vivado 2025.2.
2. **First time only:** *Tools → Run Tcl Script…* → select `open_in_vivado.tcl`.
   It creates the project in `vivado/`, adds all files, starts the simulation,
   adds the D-Mem signals to the wave window and runs to the end.
3. **Next times:** *Open Project* → `vivado/dmem_vivado.xpr` →
   *Run Simulation → Run Behavioral Simulation* → **Run All**.
4. Result in the Tcl Console: `ALL TESTS PASSED`.

### ModelSim / Questa (lab H214)
```bash
cd dmem/sim
vsim -do run_modelsim.do
```

### Icarus Verilog (free, home)
```bash
sudo apt install iverilog gtkwave
cd dmem/sim
./run_iverilog.sh          # -> ALL TESTS PASSED
gtkwave tb_dmem.vcd        # waveforms
```

## 12. Simulation results and waveforms

Vivado 2025.2 (XSim):
```
=== D-Mem testbench ===
  ok   T1/T2 sd + ld of all 1024 rows
  ok   T3 sb / lb / lbu at all 8 offsets
  ok   T4 sh / lh / lhu at all 4 offsets
  ok   T5 sw / lw / lwu at both offsets
  ok   T6 sb keeps the other 7 bytes
  ok   T7 misaligned stores are ignored
  ok   T8 no write without wrEn / store opcode
  ok   T9 5000 random loads/stores
  ok   T10 read during write returns old data
  ok   T11 read latency = 1 clock, hold with rdEn = 0
--------------------------------------------
  ALL TESTS PASSED  (4660 load checks)
--------------------------------------------
```
Logs: [Vivado](docs/vivado_simulate.log) · [Icarus Verilog](docs/sim_log.txt)

### Waveform 1 – full stores (`sd`), 20–140 ns
New row every clock, `func3 = 3`, `byteEn_s = ff` → all 8 bytes written.
![sd stores](docs/images/wave1_store_sd.png)

### Waveform 2 – loads (`ld`), 10 260–10 300 ns
`data_o` is valid one clock after `addr_i` (synchronous read).
![load latency](docs/images/wave2_load_latency.png)

### Waveform 3 – `sb`, then `lb` / `lbu`, 20 590–20 620 ns
`byteEn_s = 08` → only byte 3; `lb` sign-extends, `lbu` zero-extends.
![sb lb lbu](docs/images/wave3_sb_lb_lbu.png)

### Waveform 4 – misaligned store, 20 950–20 990 ns
`misal_s = 1`, `byteEn_s = 00` → nothing written.
![misaligned](docs/images/wave4_misaligned.png)

## 13. Synthesis

- Target: Zynq-7000 **xc7z020clg400-1**, Vivado 2025.2 (`syn/synth_dmem.tcl`).
- A first synthesis run on Vivado's default part finished **without errors**.
  The warnings were of the type *"Port addr_i[12] … is unconnected"*: the load
  path only needs the lowest three address bits, so this is expected.
- The final synthesis on the Zynq part (utilization: block RAM / LUTs,
  timing report) is planned for the **synthesis sign-off on 12.01.2027**;
  results will be added here.

## 14. Naming rules

Following the course design guide:
inputs `_i`, outputs `_o`, internal signals `_s`, variables `_v`, types `_t`,
states `_st`, design units `_e`; asynchronous reset, synchronous clock;
no numbers in the code except 0 (constants in packages); structural top level.
The `as` prefix of the starter code is **not** used.

## 15. Open points with other groups

| # | Question | Group |
|---|---|---|
| 1 | Load data comes 1 clock later: stall or delayed write-back? | Register file / CPU |
| 2 | Slave BPI must give `ack` one clock later for reads | Bus + BPI |
| 3 | BPI ID register at address 0 hides D-Mem address 0 | Bus + BPI |
| 4 | Connect the new `rst_i`; module name is now `dmem_e` | Top level |
| 5 | D-Mem size: 8 KiB built vs. 64 KiB region | Top level / professor |
| 6 | Misaligned store → exception via `misal_o`? | IRQ |
| 7 | Linker script must place data + stack inside 8 KiB | Toolchain |
| 8 | Common package name `rv64i_pack` must be the same in all groups | all groups |

## 16. References

1. A. Waterman, K. Asanović (Eds.), *The RISC-V Instruction Set Manual, Volume I: Unprivileged ISA*, RISC-V Foundation, 2019.
2. D. A. Patterson, J. L. Hennessy, *Computer Organization and Design – RISC-V Edition*, Morgan Kaufmann, 2018.
3. AMD/Xilinx, *7 Series FPGAs Memory Resources*, UG473.
4. A. Siggelkow, *Design Guide*, course material, RWU.
