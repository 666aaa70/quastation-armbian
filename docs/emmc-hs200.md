# KDDI Qua Station (RTD1295) Native eMMC HS200 Technical Reference & Validation Guide

## 1. Factory BSP & RTL Hardware Analysis (Traceable Evidence)

All register addresses, bitfields, and sequences in
`kernel/drivers/mmc/host/rtkemmc-quastation.c` are traced directly to:

- Factory Android DTB extracted from Qua Station eMMC (`QuaStation-AndroidExtract.dts`)
- KDDI Technology GPL Linux 4.1.17 kernel (`Haruroid/linux-kernel-kts31` / `tsukumijima/QuaStation-Kernel`):
  - `drivers/mmc/host/rtkemmc.c`, `rtkemmc.h`, `reg_mmc.h`, `reg_sys.h`
  - `drivers/video/fbdev/rtk/dc2vo/fpga/include/crt_sys_reg.h` (RTL-generated CRT spec)
  - `drivers/video/fbdev/rtk/dc2vo/fpga/include/emmc_reg.h` (RTL-generated eMMC wrapper spec)
  - `include/soc/realtek/rtd129x_cpu.h`
- RTD1295/RTD1296 Linux 4.9.119 BSP (`tsukumijima/QuaStation-Kernel-BPi`) and KDDI GPL U-Boot (`Haruroid/u-boot-kts31`).

### 1.1 Factory DT Properties

From `QuaStation-AndroidExtract.dts` (`emmc@98012000`):

```dts
speed-step = <0x2>;
pddrive_nf_s0 = <0x1 0x77 0x77 0x77 0x33>;
pddrive_nf_s2 = <0x1 0xbb 0xbb 0xbb 0x33>;
phase_tuning = <0x0 0x0>;
```

- **`speed-step = <2>`** (`4.1.17/rtkemmc.c:4946-4961`):
  - `0`: SDR50 only (clears DDR50 & HS200)
  - `1`: DDR50 (clears HS200)
  - `2`: **HS200** (`MMC_CAP2_HS200_1_8V_SDR`) — factory Qua Station shipping mode
  - `3`: HS400 in BSP; capped to **HS200** in this driver (HS400 is never advertised)
- **`pddrive_nf_s0` / `pddrive_nf_s2`** (`4.1.17/rtkemmc.c:497-506, 2702-2705, 2758-2761`):
  - 5-cell format `<enable clk_drv cmd_drv data_drv ds_drv>`
  - `s0`: High Speed / SDR50 pad drive (`0x77` CLK/CMD/DAT, `0x33` DS); fallback `0x33` x4 when disabled/absent.
  - `s2`: HS200 pad drive (`0xbb` CLK/CMD/DAT, `0x33` DS); fallback `0xbb` x4 when disabled/absent.
  - Written to `EMMC_PDRIVE_NF1` (`+0x624`, DAT0..3), `EMMC_PDRIVE_NF2` (`+0x628`, DAT4..7),
    `EMMC_PDRIVE_NF3` (`+0x62c`, `[15:8]` CLK, `[31:24]` CMD), `EMMC_PDRIVE_NF4` (`+0x630`, DS).
- **`phase_tuning = <tx_en rx_en>`** (`4.1.17/rtkemmc.c:2583-2671, 4911-4926`):
  - `0` inherits the bootloader's `SYS_PLL_EMMC1` TX/RX phase (`PHASE_INHERITED` captured at probe); `1` sweeps `0..31`; absent defaults to `<1 1>` (4.9.119 BSP behavior).
  - With `<0 0>`, `execute_tuning()` verifies the inherited phases with 3 consecutive JEDEC `CMD21` reads; if `min_tuning_window > 1`, both cross-sections around the inherited point are measured and must meet `min_tuning_window`, otherwise a full TX/RX sweep runs automatically.
  - Whenever RX moves after TX refinement, TX is re-swept at the **exact final RX** so both `tx_len` (`at_rx`) and `rx_len` (`at_tx`) reflect the true contiguous passing window at the final `(TX, RX)` point.

### 1.2 Register Map & Hardware Constraints

| Block / Offset | Register | Key Bitfields & Evidence |
| --- | --- | --- |
| `0x98000004` | `SYS_SOFT_RESET2` | `[11]` `rstn_emmc` (active-low eMMC CRT reset, accessed strictly via `&reset2`) |
| `0x9800000c` | `SYS_CLOCK_ENABLE1` | `[24]` `clk_en_emmc` (`biu`), `[28]` `clk_en_emmc_ip` (`ciu`) |
| `0x98000018` | `SYS_GROUP1_CK_SEL` | `[0]` `sclk_sel` (used only on rev `< A01`, atomic RMW preserving bit 1 `voclk_sel`) |
| `0x980001f0` | `SYS_PLL_EMMC1` | `[0]` `bias_en`, `[1]` `phrt0` (phase reset, active-low), `[7:3]` `phsel0` (VP0 TX, 0..31), `[12:8]` `phsel1` (VP1 RX, 0..31), `[21:16]` LDO bits (preserved) |
| `0x980001f4` | `SYS_PLL_EMMC2` | SSC & charge-pump settings (factory `0x04517893`) |
| `0x980001f8` | `SYS_PLL_EMMC3` | `[25:16]` `ssc_div_n`: `0x46` (~82.125 MHz, BSP 80M), `0x57` (~101.25 MHz, BSP 100M), `0xa6` (~190.125 MHz, BSP 200M HS200); $f_{\text{PLL}} \approx 27\text{ MHz}\times(\text{ssc\_div\_n}+3)/24$ |
| `0x980001fc` | `SYS_PLL_EMMC4` | `[0]` `ssc_rstb`, `[1]` `ssc_pll_rstb`, `[2]` `ssc_pll_pow` (verified both set before switching; refuses to write unverified bits if abnormal) |
| `0x98000450` | `SYS_DUMMY` | `[1]` `test_mux_main2` soft reset (rev `>= A01`) |
| `0x9801a020` | `SB2_SYNC` | Write 0 to flush posted CPU writes to DDR before DMA/MMIO |
| `0x9801a204` | `SB2_CHIP_REV` | Chip revision (`>= 0x00010000` is A01+; Qua Station is B00 `0x00020000`) |
| `0x98012008` | `EMMC_CLKDIV` | `0` = pass-through (`/1`, HS200); `N >= 1` = `/(2*N)`. Calculated from `pll_calc_hz` so actual clock never exceeds `ios->clock`. |
| `0x98012070` | `EMMC_HCON` | `[9:7]` `HDATA_WIDTH` (upstream `SDMMC_GET_HDATA_WIDTH`): `2` = 64-bit (`fifo_width=8`), `1` = 32-bit (`fifo_width=4`), others refused for HS200 PIO |
| `0x98012074` | `EMMC_UHSREG` | `[0]` `UHS_18V = 1` (1.8 V SDR / HS200), `[16]` `UHS_DDR = 0` |
| `0x98012200` | `EMMC_DATA` | DW-MSHC FIFO: paired 32-bit RBUS reads (`+0x200`/`+0x204`) when `HDATA_WIDTH=2`, single 32-bit (`+0x200`) when `HDATA_WIDTH=1` |
| `0x9801242c` | `EMMC_DUMMY_SYS` | `[30]` A01+ ECO: toggle after changing `SYS_PLL_EMMC3` or CRT reset, then wait 400 us |
| `0x98012474` | `EMMC_PAD_CTL` | `[0]` `tune3318`: `0` = 1.8 V pads (factory fixed VCCQ), `1` = 3.3 V |
| `0x98012478` | `EMMC_CKGEN_CTL` | `[18:16]` `0x70000` 4 MHz switch during phase reset; normal `0x00002100` |

### 1.3 Unified State Machine & Fail-Closed Safety Invariants

1. **Unified operating point (`struct qua_op_point`)**: `qua_set_ios()` and `qua_execute_tuning()` share `qua_compute_op_point()` and `qua_apply_op_point()`. Identical `set_ios()` calls are strictly idempotent. Any change to PLL, divider, clock enable, bus width, signal voltage, or pad drive invalidates `hs200_tuned` / `tuned_op` and blocks ordinary data I/O (`CMD17/18/24/25/23/...`) until re-verified by `CMD21` tuning, while still allowing init/status/control commands (`CMD0`, `CMD6`, `CMD12`, `CMD13`, and `CMD21` during tuning).
2. **Fail-closed runtime retuning (`QUA_FAULT_REINIT_REQUIRED`)**: Because Qua Station lacks a controllable eMMC `vmmc` power-cut or `RST_n` GPIO, reliable in-place card-side HS200 -> SDR downgrade cannot be guaranteed after runtime dual retune failure (sweep + previous-phase 3x `CMD21` both fail). The driver latches `QUA_FAULT_REINIT_REQUIRED`, clears `MMC_CAP2_HS200`, caps `f_max = 25 MHz`, does **not** re-arm `mmc_retune_needed()`, refuses all subsequent `execute_tuning()` calls and all block I/O, and requires a controlled reboot.
3. **Verified initial-bringup fallback (`QUA_FAULT_TUNING_LOST`)**: If initial HS200 tuning fails during boot before card registration, `MMC_CAP2_HS200` is cleared and `QUA_FAULT_TUNING_LOST` remains asserted across `POWER_OFF` / `set_ios` until actual low-speed card re-enumeration (`POWER_OFF` + `CMD0` + `CMD1` ready + `CMD2` + `CMD3` + `CMD7` at `<= 25 MHz` SDR) succeeds.
4. **Clock, busy, reset, and MMIO safety**:
   - `qua_set_pll()` and `qua_update_clock()` fail cleanly on `STATUS_BUSY` timeout and abnormal `PLL_EMMC4` (without gating clocks or writing unverified PLL bits).
   - `POWER_OFF` stops all further MMIO immediately if `qua_set_pll()` fails.
   - `qua_recover_host_clocks()` provides a dedicated power-up recovery entry if a transient CIU/BIU or reset failure clears.
   - `host->mmio_ready` (`biu_enabled && ciu_enabled && !in_reset`) gates all eMMC MMIO including `debugfs/status` and `card_busy`. `dw_verid` and `dw_hcon` are cached before `mmc_add_host()`.
5. **DMA teardown safety (`qua_rtkemmc_remove`)**: After `mmc_remove_host()` and `destroy_workqueue()`, `qua_quiesce_dma_for_remove()` halts/resets IDMAC + clears `DBADDR` (or asserts hardware `&reset2` reset if IDMAC is stuck) and disables clocks **before** `dma_free_coherent()`. If hardware DMA stop cannot be confirmed, coherent buffers are intentionally retained rather than freed while DMA may still be active.

---

## 2. RAM-Only Experimental Kernel & Boot Safety

> **CRITICAL**: Do **not** boot the production kernel (`Image-legacy-uboot.gz`) with the HS200 DTB for RAM-only trials. `qua-rescue-uboot`'s `qua_chain_linux_trial()` imports the production baseline environment and calls `fdt_chosen(dtb, 1)`, overwriting `/chosen/bootargs` with `root=/dev/mmcblk0p2 ... rw`. If external initrd is missing or `/init` fails, Linux `init/main.c` falls back to `prepare_namespace()` and mounts writable `/dev/mmcblk0p2`.
>
> Likewise, do **not** run `build-deb.sh` / `.deb` installation or `qua-rescue-uboot/scripts/install-usb-chain.py stage|arm` during zero-write RAM-only testing (those write eMMC boot slots or factory environment).

The standalone RAM-only HS200 trial bundle (`build/output/usb-rescue-hs200/`, built by `scripts/build-hs200-ramonly-trial.sh` and verified by `image/verify-hs200-trial-bundle.py`) eliminates this failure mode at the kernel binary level:

- **`Image-hs200-ramonly-legacy-uboot.gz`**: standalone RAM-only kernel compiled with:
  - `CONFIG_CMDLINE_FORCE=y`
  - `CONFIG_CMDLINE="console=ttyS0,115200 earlycon=uart8250,mmio32,0x98007800 loglevel=8 net.ifnames=0 rdinit=/init root=/dev/null ro clk_ignore_unused"` (Linux `drivers/of/fdt.c:1138-1139` unconditionally ignores `/chosen/bootargs` even after `fdt_chosen(dtb, 1)`!)
  - `CONFIG_INITRAMFS_SOURCE="<verified QuaStation-maintenance-initramfs.cpio.xz>"` + `CONFIG_INITRAMFS_FORCE=y` (kernel ignores missing or corrupted external initrd and unpacks only the matched built-in maintenance initramfs containing `/init`, `adbd`, `busybox`, and `/lib/modules/<release>/`).
- **`rtd1295-quastation-hs200.dtb`**: HS200 DTB (`<= 15,872` B) with defense-in-depth safe `/chosen/bootargs`.
- **`QuaStation-maintenance-initramfs.uImage`**: strictly verified legacy ARM64 ramdisk uImage (`<= 7,953,408` B) matching the embedded payload and `kernelrelease`.
- **Default stable boot untouched**: `Image-legacy-uboot.gz` (`<= 6,291,456` B) and `rtd1295-quastation.dtb` (`<= 15,872` B, 25 MHz SDR `legacy-ciu` mode) remain strictly within their fixed eMMC boot slots.

---

## 3. On-Device RAM-Only Read-Only Validation Playbook (macOS Host)

> **Unverified hardware assumptions requiring on-board measurement**:
> - Actual card-side `CLK` frequency with `SYS_PLL_EMMC3 = 0xa6` (software computes `190.125 MHz`, BSP nominal `200 MHz`; unmeasured by oscilloscope/logic analyzer).
> - Actual `VCCQ` voltage on PCB at idle and under sustained HS200 load (fixed 1.8 V inferred from factory DTB/BSP; unmeasured on PCB).
> - Real RTD1295 silicon `VERID`/`HCON` (`HDATA_WIDTH`), `CMD21` 128-byte PIO FIFO count units & read semantics, and real TX/RX eye width across temperature and cold/warm reboots.
> - Real-board CRT reset concurrency with SD/PCIe/USB/SATA and long-term data integrity.
> - **Mock tests and cross-compilation do NOT prove on-board stability.**

### Prerequisites (macOS)

1. Verify the trial bundle locally on macOS before touching any hardware:
   ```sh
   cd usb-rescue-hs200
   shasum -a 256 -c SHA256SUMS
   cat TRIAL-BOOT-INFO.txt
   ```
   Confirm `CONFIG_CMDLINE_FORCE: True`, `Built-in initramfs: True`, `Writable eMMC root: PROHIBITED`, and note the exact hex byte length and `crc32` for `Image-hs200-ramonly-legacy-uboot.gz` and `rtd1295-quastation-hs200.dtb`.
2. Use a Qua Station that already has the USB rescue console available (and confirm you can return to normal stock boot via power cycle without writing factory environment). Connect both UART (`115200 8N1`) and USB-A male-to-male cable.

### Step 0: Capture Frozen SDR Read Baseline (Before Any HS200 Trial)

Boot the proven SDR kernel (`0bfa037` or default DTB) into RAM-only `QuaMaintenance` ADB (`adb devices -l` shows `QuaMaintenance`), then run on macOS using `scripts/verify-emmc-ro.py` (which uses **only** `/proc/self/mountinfo`, `/proc/swaps`, `/sys/block/mmcblk0/*`, `busybox dd`, and `/run` tmpfs — no `findmnt`, `/tmp`, `blockdev`, `mmc`, or `fio`):

```sh
# 256 MiB prefix baseline (LBA 0, 3 consecutive single-stream passes)
python3 scripts/verify-emmc-ro.py \
  --serial QuaMaintenance --mode sdr --allow-non-ramonly \
  --start-lba 0 --bytes $((256 * 1024 * 1024)) --passes 3 \
  --output sdr-baseline-256m.json

# Optional: full-disk SDR baseline (required before any full-disk HS200 comparison)
python3 scripts/verify-emmc-ro.py \
  --serial QuaMaintenance --mode sdr --allow-non-ramonly \
  --start-lba 0 --full-disk --passes 2 \
  --output sdr-baseline-full.json
```

### Step 1: Boot Standalone RAM-Only HS200 Trial Bundle (macOS, Zero eMMC Writes)

In the Qua rescue U-Boot CDC ACM console on macOS (e.g. `/dev/cu.usbmodemQuaRescue1`), send the standalone RAM-only kernel and HS200 DTB using the exact hex sizes from `TRIAL-BOOT-INFO.txt` and **verify `usbrecv`'s reported `crc32` matches `TRIAL-BOOT-INFO.txt` before running `boot`**:

```text
usbrecv 0x26000000 0x<KERNEL_LEN_HEX>
# Verify console prints exact byte count and crc32=<KERNEL_CRC32>; abort if mismatched!
usbrecv 0x23000000 0x<DTB_LEN_HEX>
# Verify console prints exact byte count and crc32=<DTB_CRC32>; abort if mismatched!
boot
```

Because `Image-hs200-ramonly-legacy-uboot.gz` has `CONFIG_CMDLINE_FORCE=y` (`rdinit=/init root=/dev/null ro`) and `CONFIG_INITRAMFS_FORCE=y` with the matched maintenance initramfs built in, even if U-Boot imports production `bootargs` (`root=/dev/mmcblk0p2 ... rw`) or external initrd is omitted/corrupted, the kernel stays strictly in RAM and never mounts `/dev/mmcblk0p2`.

Wait for `adb devices -l` on macOS to show `QuaMaintenance`.

### Step 2: Inspect Boot Diagnostics, `VERID`/`HCON`, HS200 Timing & `EXT_CSD` (Bootstrap-Safe Tools Only)

```sh
adb -s QuaMaintenance shell '
  set -e
  echo "=== cmdline ==="
  cat /proc/cmdline
  echo "=== mountinfo ==="
  cat /proc/self/mountinfo
  echo "=== swaps ==="
  cat /proc/swaps
  echo "=== dmesg (rtkemmc/mmc0) ==="
  dmesg | grep -iE "rtkemmc|mmc0|hs200|tuning|fault|hcon"
  mount -t debugfs none /sys/kernel/debug 2>/dev/null || true
  echo "=== mmc0/ios ==="
  cat /sys/kernel/debug/mmc0/ios
  echo "=== 98012000.emmc/status ==="
  cat /sys/kernel/debug/98012000.emmc/status
  echo "=== ext_csd (bytes 185=HS_TIMING, 183=BUS_WIDTH, 196=CARD_TYPE) ==="
  for f in /sys/kernel/debug/mmc0/mmc0:*/ext_csd; do
    [ -r "$f" ] && { echo "$f"; cat "$f"; }
  done
  echo "=== config ==="
  zcat /proc/config.gz | grep -E "^CONFIG_(CMDLINE_FORCE|INITRAMFS_FORCE|DEBUG_FS|IKCONFIG|MMC_RTK_QUASTATION)="
'
```

Verify:
- `/proc/cmdline` has `rdinit=/init root=/dev/null ro` and NO `mmcblk0p2` or `rw`
- `/proc/self/mountinfo` and `/proc/swaps` have zero eMMC (`179:*` / `mmcblk0`) entries
- `timing spec: 9 (mmc HS200)`, `bus width: 3 (8 bits)`, `signal voltage: 1 (1.80 V)`
- `hs200_verified=yes`, `fault_flags: 0x0 (rejects=0)`, `errors: crc=0 timeout=0 dma=0 clk_fail=0`
- Record actual `dw_cached: verid=... hcon=... hdata_width=... fifo_width=...`, `tx_window (at_rx=...)`, and `rx_window (at_tx=...)`.

### Step 3: Single-Stream Byte-Counted Read-Only SHA-256 Verification Against SDR Baseline

```sh
# Compare 256 MiB prefix (exact same CID, start_lba=0, 256 MiB)
python3 scripts/verify-emmc-ro.py \
  --serial QuaMaintenance --mode hs200 \
  --start-lba 0 --bytes $((256 * 1024 * 1024)) --passes 3 \
  --output hs200-trial-256m.json \
  --compare sdr-baseline-256m.json

# Compare full disk (exact same CID, start_lba=0, full disk; requires sdr-baseline-full.json)
python3 scripts/verify-emmc-ro.py \
  --serial QuaMaintenance --mode hs200 \
  --start-lba 0 --full-disk --passes 2 \
  --output hs200-trial-full.json \
  --compare sdr-baseline-full.json
```

### Step 4: Cold/Warm Reboot Loops, Peripheral Concurrency & Later-Stage Benchmarking

1. Verify `>= 10` warm reboots and `>= 5` full cold power cycles (disconnect **both** DC barrel plug and USB-A cable for 10 seconds to prevent 5 V USB back-feeding), recording `dw_verid/hcon`, TX/RX windows, and zero driver errors on every boot.
2. Measure physical card `CLK` frequency and `VCCQ` rail under idle and sustained HS200 read load if hardware probe equipment is available.
3. Only after Steps 0–3 pass with zero errors and verified matching digests should you move to optional stage-2 / full userspace read-only benchmarks (`fio`, `mmc extcsd read`) or expendable-scratch-partition write tests (never `mmcblk0p1`, `mmcblk0p2`, or firmware LBA `0..196607`).
