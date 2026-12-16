# D-Mem – Step-by-step documentation

How the D-Mem block of the RWU-RV64I was set up, simulated and signed off.
Each step says **what** was done, **why**, and **how to repeat it**.

← back to the [D-Mem README](../README.md)

---

## Step 1 – Understand the task

- Block: **06. Data Memory (D-Mem)** of the RWU-RV64I + IRQ (64-bit RISC-V).
- Requirements from the professor:
  - synchronous read **and** synchronous write,
  - all RV64I loads and stores (`lb lh lw ld lbu lhu lwu`, `sb sh sw sd`),
  - alignment handling,
  - consistent memory map,
  - data transfer with the register file,
  - design-guide naming (no `as` prefix, `_i/_o/_s/_e`, no numbers in the code).

![Where the D-Mem sits](images/chip_overview.png)

---

## Step 2 – Design the block

The D-Mem is split into three sub-blocks; the top level only connects them.

![Sub-blocks](images/subblocks.png)

| Module | Job |
|---|---|
| `dmem_e` | top level, structural only |
| `dmemStore_e` | store path: shift data, make byte enables, block misaligned stores |
| `dmemRam_e` | 1024 × 64-bit memory, synchronous write and read (block RAM) |
| `dmemLoad_e` | load path: select bytes, sign / zero extension |
| `dmem_pack`, `rv64i_pack` | all constants |

How a store and a load work inside:

| Store path | Load path |
|---|---|
| ![store](images/anim_store.gif) | ![load](images/anim_load.gif) |

---

## Step 3 – Write the testbench

`tb/tb_dmem.sv` is **self-checking**:
every access is also done on a byte-array **reference model**, and every load
is compared with it automatically.

| Test | What it checks |
|---|---|
| T1/T2 | `sd` into all 1024 rows, `ld` all back |
| T3 | `sb`, `lb`, `lbu` at all 8 byte positions |
| T4 | `sh`, `lh`, `lhu` at all 4 half-word positions |
| T5 | `sw`, `lw`, `lwu` at both word positions |
| T6 | `sb` keeps the other 7 bytes |
| T7 | misaligned stores are not executed |
| T8 | no write without `wrEn_i` / store opcode |
| T9 | 5000 random loads and stores |
| T10 | read-first when read and write hit the same row |
| T11 | read latency exactly 1 clock, output holds without read |

All 11 load/store instructions are covered.

---

## Step 4 – Install the tools (Ubuntu)

| Tool | Use |
|---|---|
| Vivado ML Standard 2025.2 (free) | editor, simulation (XSim), synthesis |
| Icarus Verilog + GTKWave (optional) | quick simulation at home |

Vivado installation notes:
1. Download the *Linux Self Extracting Web Installer* (AMD account needed).
2. Install as normal user into your own folder, edition **Vivado ML Standard**,
   devices **7 Series** and **Zynq-7000** (Zynq is under *SoCs*).
3. On Ubuntu ≥ 24.04 the old libraries are missing – create links:
   ```bash
   sudo ln -sf /lib/x86_64-linux-gnu/libtinfo.so.6 /lib/x86_64-linux-gnu/libtinfo.so.5
   sudo ln -sf /lib/x86_64-linux-gnu/libncursesw.so.6 /lib/x86_64-linux-gnu/libncurses.so.5
   ```
4. Zynq-7000 can be added later: *Help → Add Design Tools or Devices…*

---

## Step 5 – Create the Vivado project

No manual clicking needed – a script builds the project:

1. Start Vivado.
2. *Tools → Run Tcl Script…* → select `open_in_vivado.tcl`.

The script creates `vivado/dmem_vivado.xpr` (Zynq xc7z020 if installed),
adds `src/*.sv` and `tb/tb_dmem.sv`, sets the tops (`dmem_e`, `tb_dmem`),
starts the simulation, adds all D-Mem signals to the wave window and runs to the end.

Later: *Open Project* → `vivado/dmem_vivado.xpr` →
*Run Simulation → Run Behavioral Simulation* → **Run All**.

> The project works with any Vivado version: on an older Vivado (e.g. 2024.2
> in the lab) simply run the script again instead of opening the old project.

---

## Step 6 – Run the simulation and read the result

Tcl Console (Vivado 2025.2):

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
Full log: [vivado_simulate.log](vivado_simulate.log)

The number of checks depends on the simulator's random generator
(Vivado 4660, Icarus Verilog 4677) – what matters is **0 errors**.

---

## Step 7 – Explain the waveforms

Set all buses to hexadecimal (*right-click → Radix → Hexadecimal*),
then zoom to these four moments.

### 7.1 Store `sd` – 20 to 140 ns
New row every clock, `func3 = 3`, `byteEn_s = ff` → all 8 bytes written at the rising edge.
![sd stores](images/wave1_store_sd.png)

### 7.2 Load `ld` – 10 260 to 10 300 ns
`data_o` is valid **one clock after** `addr_i` → synchronous read.
![load latency](images/wave2_load_latency.png)

### 7.3 `sb`, then `lb` / `lbu` – 20 590 to 20 620 ns
`byteEn_s = 08` → only byte 3 written; `lb` sign-extends (`FFFF…FF83`),
`lbu` zero-extends (`0000…0083`).
![byte enables and extension](images/wave3_sb_lb_lbu.png)

### 7.4 Misaligned store – 20 950 to 20 990 ns
`sh` at 0x141: `misal_s = 1`, `byteEn_s = 00` → nothing written.
![misaligned](images/wave4_misaligned.png)

---

## Step 8 – Simulation sign-off (PF03, 17.12.2026)

1. Simulation shown live in the lab (Vivado on the Linux PCs).
2. Submitted in Moodle:
   - source files, testbench and scripts (ZIP),
   - report: [Simulation_SignOff_Report.pdf](Simulation_SignOff_Report.pdf).

---

## Step 9 – Synthesis (next: PF04, 12.01.2027)

- Target: Zynq-7000 `xc7z020clg400-1`, script `syn/synth_dmem.tcl`
  (or *Run Synthesis* in Vivado).
- Expected: the memory is mapped to block RAM.
- Utilization and timing results will be added here.

---

## Step 10 – Open points with the other groups

See [README – open points](../README.md#15-open-points-with-other-groups):
load latency (stall / delayed write-back), BPI `ack` one clock later,
ID register at address 0, reset connection, D-Mem size, misaligned exception,
linker script, common package name.
