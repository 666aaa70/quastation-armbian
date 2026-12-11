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
  - The driver honors `speed-step` when present in DT, lifting `f_max` to 200 MHz if HS200 is enabled on a DTB with `max-frequency <= 52 MHz` (still overridable via `rtkemmc_quastation.hs200=0/1`).
- **`pddrive_nf_s0` / `pddrive_nf_s2`** (`4.1.17/rtkemmc.c:497-506, 2702-2705, 2758-2761`):
  - 5-cell format `<enable clk_drv cmd_drv data_drv ds_drv>`
  - `s0`: High Speed / SDR50 pad drive (`0x77` CLK/CMD/DAT, `0x33` DS); when `enable=0` or property absent, falls back to BSP default `0x33` x4.
  - `s2`: HS200 pad drive (`0xbb` CLK/CMD/DAT, `0x33` DS); when `enable=0` or property absent, falls back to BSP default `0xbb` x4.
  - Written to `EMMC_PDRIVE_NF1` (`+0x624`, DAT0..3), `EMMC_PDRIVE_NF2` (`+0x628`, DAT4..7),
    `EMMC_PDRIVE_NF3` (`+0x62c`, `[15:8]` CLK, `[31:24]` CMD), `EMMC_PDRIVE_NF4` (`+0x630`, DS).
- **`phase_tuning = <tx_en rx_en>`** (`4.1.17/rtkemmc.c:2583-2671, 4911-4926`):
  - `0` inherits the bootloader's `SYS_PLL_EMMC1` TX/RX phase (`PHASE_INHERITED` captured at probe); `1` sweeps `0..31`; absent defaults to `<1 1>` (4.9.119 BSP behavior).
  - With `<0 0>`, `execute_tuning()` verifies the inherited phases with 3 consecutive JEDEC `CMD21` reads and automatically falls back to a full TX/RX sweep if verification fails.
  - Runtime retunes (triggered automatically by MMC core on `-EILSEQ` CRC errors) and CRT-reset retries always force a full TX/RX sweep.
  - During a TX sweep, RX starts at the inherited/previous phase (not fixed at 0); if the TX window is empty, a coarse 2-D fallback (RX step 4) locates a usable RX first. Failed tuning attempts issue `mmc_send_abort_tuning()` (`CMD12`).

### 1.2 Register Map & Hardware Constraints

| Block / Offset | Register | Key Bitfields & Evidence |
| --- | --- | --- |
| `0x98000004` | `SYS_SOFT_RESET2` | `[11]` `rstn_emmc` (active-low eMMC CRT reset) |
| `0x9800000c` | `SYS_CLOCK_ENABLE1` | `[24]` `clk_en_emmc` (`biu`), `[28]` `clk_en_emmc_ip` (`ciu`) |
| `0x98000018` | `SYS_GROUP1_CK_SEL` | `[0]` `sclk_sel` (used only on rev `< A01`) |
| `0x980001f0` | `SYS_PLL_EMMC1` | `[0]` `bias_en`, `[1]` `phrt0` (phase reset, active-low), `[7:3]` `phsel0` (VP0 TX, 0..31), `[12:8]` `phsel1` (VP1 RX, 0..31), `[21:16]` LDO bits (preserved). Modified only via `qua_set_phase()` with 4 MHz clock switch. |
| `0x980001f4` | `SYS_PLL_EMMC2` | SSC & charge-pump settings (factory `0x04517893`) |
| `0x980001f8` | `SYS_PLL_EMMC3` | `[25:16]` `ssc_div_n`: `0x46` (~82.125 MHz, BSP 80M), `0x57` (~101.25 MHz, BSP 100M), `0xa6` (~190.125 MHz, BSP 200M HS200); $f_{\text{PLL}} \approx 27\text{ MHz}\times(\text{ssc\_div\_n}+3)/24$ |
| `0x980001fc` | `SYS_PLL_EMMC4` | `[0]` `ssc_rstb`, `[1]` `ssc_pll_rstb`, `[2]` `ssc_pll_pow` (PLL switch clears only `ssc_rstb`, preserving `[2:1]` exactly as BSP `rtkemmc_set_freq()`) |
| `0x98000450` | `SYS_DUMMY` | `[1]` `test_mux_main2` soft reset (rev `>= A01`) |
| `0x9801a020` | `SB2_SYNC` | Write 0 to flush posted CPU writes to DDR before DMA/MMIO |
| `0x9801a204` | `SB2_CHIP_REV` | Chip revision (`>= 0x00010000` is A01+; Qua Station is B00 `0x00020000`) |
| `0x98012008` | `EMMC_CLKDIV` | `0` = pass-through (`/1`, required for HS200); `N >= 1` = `/(2*N)`. BSP verifies write readback. |
| `0x98012074` | `EMMC_UHSREG` | `[0]` `UHS_18V = 1` (1.8 V SDR / HS200), `[16]` `UHS_DDR = 0` |
| `0x98012200` | `EMMC_DATA` | 64-bit DW-MSHC FIFO accessed as paired 32-bit RBUS reads (`+0x200` low, `+0x204` high; traced to Armbian RTD1295 DW-MSHC patch) |
| `0x9801242c` | `EMMC_DUMMY_SYS` | `[30]` A01+ ECO: toggle after changing `SYS_PLL_EMMC3` or CRT reset, then wait 400 us |
| `0x98012474` | `EMMC_PAD_CTL` | `[0]` `tune3318`: `0` = 1.8 V pads (factory fixed VCCQ), `1` = 3.3 V |
| `0x98012478` | `EMMC_CKGEN_CTL` | `[18:16]` `0x70000` switches clocks to 4 MHz during phase reset; `[13:12]=2` (VP1 sample), `[9:8]=1` (VP0 push), `[2:0]=0` (wrapper div 1) -> normal `0x00002100` |

### 1.3 Critical Hardware Limitations Handled by the Driver

1. **Fixed 1.8 V VCCQ**: Factory DTB has no PMIC/GPIO VCCQ switch for eMMC, and the
   Qua Station raw DTB slot is strictly 31 sectors (15872 bytes, with only 33 bytes of
   headroom in the baseline DTB). The driver calls `mmc_regulator_get_supply()` (optional
   `vqmmc-supply`) and, in `native-pll` (HS200) mode, enforces fixed 1.8 V in
   `start_signal_voltage_switch()` (accepting `MMC_SIGNAL_VOLTAGE_180` only and keeping
   `EMMC_PAD_CTL = 0`, `EMMC_UHSREG = 1`). In `legacy-ciu` mode (default DTB without HS200),
   the callback is a no-op matching the pre-HS200 driver.
2. **Short `< 512` B reads (CMD21 128 B / 64 B tuning block)**: RTD1295 IDMAC targets
   512-byte blocks; short CMD21 reads (`< 512` B, multiple of 8 B) use PIO directly from the
   64-bit FIFO (`+0x200` / `+0x204`) with `CTRL_USE_IDMAC` disabled and `EMMC_CARD_THR_CTL`
   programmed to `(blksz << 16) | 1` (`0x00800001` for 128 B) during CMD21, then restored to
   `0x02000001` (512 B) on both success and failure.
3. **IDMAC descriptor lookahead & reset safety**: An extra zeroed non-`OWN` sentinel
   descriptor terminates every chain (`QUA_DESC_ALLOC = 129`), only the active `count + 1`
   descriptors are cleared per transfer, and `IDSTS_FBE` (`BIT(2)`) aborts DMA immediately
   (while `DU` `BIT(4)` is expected on the sentinel). Full 2-stage IDMAC halt/reset
   (`DMA_RESET` + `BMOD_SWR`) runs before reusing `bounce`/`descs` on init, PIO→DMA switch,
   or error recovery; any reset timeout sets `QUA_FAULT_DMA_STUCK` and refuses further DMA
   until a clean CRT reset succeeds.
4. **Shared reset provider & RBUS guard**: CRT reset toggles `RTD1295_RSTN_EMMC` strictly
   through `&reset2` (`reset_control_assert`/`deassert`, never raw `SYS_SOFT_RESET2` RMW) so
   PCIe/USB reset bits cannot be clobbered, and saves/restores only eMMC-owned pad registers
   (never clobbering SD-owned `MUXPAD1`/`PFUNC_CR`). Early `< A01` `GROUP1_CK_SEL` updates
   only bit 0 (`sclk_sel`) atomically under `rtd129x_rbus_guard_lock()` (preserving bit 1
   `voclk_sel`). All `debugfs` snapshots serialize with `state_lock` and skip eMMC MMIO while
   clocks are gated.
5. **Fault isolation**: If clock/PLL update fails (`QUA_FAULT_CLK_FAILED`), DMA/FIFO reset
   times out (`QUA_FAULT_DMA_STUCK`), or runtime HS200 retune + previous-phase 3x CMD21
   verification both fail (`QUA_FAULT_TUNING_LOST`), normal data/write I/O is rejected with
   `-EIO` before reaching `QUA_CMD` until low-speed re-initialization (25 MHz SDR) or clean
   recovery completes.

---

## 2. Enabling HS200 Safely (Default Stable Boot Preserved)

The default `rtd1295-quastation.dtb` keeps the existing proven 25 MHz High Speed configuration
and is what `build-deb.sh` / `install-package-kernel-slots.py` installs to eMMC boot slots.
When HS200 is not enabled, the driver operates in `legacy-ciu` mode: it leaves the bootloader's
PLL, phases, `EMMC_CKGEN_CTL`, `EMMC_PAD_CTL`, and pad driving untouched, divides `ciu_clk`
only, and caps `f_max` at `25 MHz` — preserving the pre-HS200 baseline (`0bfa037`).

Two independent opt-in switches are provided for HS200 testing (both enter `native-pll` mode):

1. **Standalone HS200 DTB** (recommended for RAM-only USB trial):
   - `build/output/rtd1295-quastation-hs200.dtb` (`mmc-hs200-1_8v`, `max-frequency = <200000000>`, `phase_tuning = <1 1>`, `resets = <&reset2 RTD1295_RSTN_EMMC>`)
   - Self-contained RAM-only trial bundle: `build/output/usb-rescue-hs200/` (`rescue-profile.json` uses `rdinit=/init root=/dev/null ro` with **no** `root=/dev/mmcblk0p2` or `rw` fallback)
2. **Kernel command-line override**:
   - Force HS200 on default DTB: `rtkemmc_quastation.hs200=1` (inherits/verifies bootloader phases first because default DTB has `phase_tuning = <0 0>`, falling back to full sweep if verification fails)
   - Emergency disable HS200 on HS200 DTB: `rtkemmc_quastation.hs200=0` (reverts to `legacy-ciu` mode capped strictly at 25 MHz SDR)
   - Optional frequency cap override: `rtkemmc_quastation.max_freq=52000000`
   - Optional minimum tuning eye width gate: `rtkemmc_quastation.min_tuning_window=3` (default `1`, warns `< 3`)

---

## 3. On-Device RAM-Only Trial & Validation Playbook (macOS Host)

> **Safety rule**: Test via RAM-only maintenance boot first. Do **not** flash eMMC boot slots
> or mount `/dev/mmcblk0p2` read-write until all read-only hash comparisons, fault-recovery
> checks, reboot loops, and isolated-scratch-area write tests pass.
>
> **Unverified hardware assumptions requiring on-board measurement**:
> - Actual card-side `CLK` frequency with `SYS_PLL_EMMC3 = 0xa6` (software computes `190.125 MHz`, nominal `200 MHz`; unmeasured by oscilloscope/logic analyzer).
> - Actual `VCCQ` voltage on PCB at idle and under sustained HS200 load (fixed 1.8 V inferred from factory DTB/BSP, not yet probed on PCB).
> - RTD1295 128-byte `CMD21` PIO `CARD_THR_CTL` / `HCON` / FIFO behavior and real TX/RX eye width across temperature and cold/warm reboots.

### Step 0: Capture Trusted Frozen SDR Read Baseline (Before Any HS200 Trial)

1. Boot the proven SDR kernel (`0bfa037` or default DTB with `rtkemmc_quastation.hs200=0`) into
   the RAM-only `QuaMaintenance` initramfs (`adb devices -l` shows `QuaMaintenance`).
2. Confirm eMMC is completely unmounted and unused (no swap, no background writes):
   ```sh
   adb -s QuaMaintenance shell 'cat /proc/cmdline; findmnt; cat /proc/swaps'
   ```
3. Capture exact byte counts and SHA-256 digests of frozen read-only regions onto the macOS host:
   ```sh
   set -euo pipefail
   adb -s QuaMaintenance shell '
     set -euo pipefail
     blockdev --getsize64 /dev/mmcblk0
     dd if=/dev/mmcblk0 bs=1M count=256 iflag=direct status=none | wc -c
     dd if=/dev/mmcblk0 bs=1M count=256 iflag=direct status=none | sha256sum
   ' | tee sdr-baseline-256m.txt
   ```

### Step 1: Boot HS200 Trial Kernel & DTB in RAM-Only Mode (macOS)

1. Connect macOS to Qua Station via USB-A male-to-male cable (USB 2.0 port) and UART serial
   console (`115200 8N1`) to capture full cold-boot logs.
2. Inspect `build/output/usb-rescue-hs200/TRIAL-BOOT-INFO.txt` and `rescue-profile.json` on
   macOS to verify `ram_only_trial: true`, `writable_emmc_root_prohibited: true`, and exact hex
   sizes / SHA-256 checksums for `Image-legacy-uboot.gz`, `rtd1295-quastation-hs200.dtb`, and
   `QuaStation-maintenance-initramfs.uImage`.
3. Open the Qua rescue U-Boot CDC ACM console on macOS (e.g. `/dev/cu.usbmodemQuaRescue1`) and
   load all three artifacts into RAM via `usbrecv` (never touching eMMC slots; if initramfs is
   omitted, `rdinit=/init root=/dev/null ro` halts cleanly rather than mounting `/dev/mmcblk0p2`):
   - Kernel (`Image-legacy-uboot.gz`), HS200 DTB (`rtd1295-quastation-hs200.dtb`), and
     maintenance initrd (`QuaStation-maintenance-initramfs.uImage` at `0x30000000`) with
     `bootargs` set from `usb-rescue-hs200/rescue-profile.json`.
   - Wait for `adb devices -l` on macOS to enumerate `QuaMaintenance`.
4. Immediately confirm `mmcblk0` is unmounted and `/proc/cmdline` has `rdinit=/init root=/dev/null ro`:
   ```sh
   adb -s QuaMaintenance shell 'cat /proc/cmdline; findmnt | grep mmcblk0 || echo "OK: mmcblk0 unmounted"'
   ```

### Step 2: Confirm HS200 Initialization, Clock State, and Tuning Window

```sh
adb -s QuaMaintenance shell '
  dmesg | grep -iE "rtkemmc|mmc0|hs200|tuning|fault"
  mount -t debugfs none /sys/kernel/debug 2>/dev/null || true
  echo "=== mmc0/ios ==="
  cat /sys/kernel/debug/mmc0/ios
  echo "=== 98012000.emmc/status ==="
  cat /sys/kernel/debug/98012000.emmc/status
  echo "=== config ==="
  zgrep -E "CONFIG_DEBUG_FS|CONFIG_IKCONFIG|CONFIG_MMC_RTK_QUASTATION" /proc/config.gz
  echo "=== extcsd ==="
  mmc extcsd read /dev/mmcblk0 | grep -E "HS_TIMING|BUS_WIDTH|CARD_TYPE"
'
```

Verify:
- `timing spec: 9 (mmc HS200)`, `bus width: 3 (8 bits)`, `signal voltage: 1 (1.80 V)`
- `EXT_CSD HS_TIMING == 0x02`
- `rstc=bound`, `fault_flags: 0x0 (rejects=0)`
- `rx_window` `at_tx` matches `active_phases TX`, and note `dw_verid/hcon` and eye widths (`tx_len`, `rx_len`).

### Step 3: Byte-Counted Read-Only SHA-256 Verification Against SDR Baseline (P3-2)

Never pipe `dd | sha256sum` without checking producer exit status and exact byte count:

```sh
adb -s QuaMaintenance shell '
  set -euo pipefail
  EXPECTED_256M=$((256 * 1024 * 1024))
  for i in 1 2 3; do
    out=$(dd if=/dev/mmcblk0 bs=1M count=256 iflag=direct status=none \
          | tee >(wc -c > /tmp/bytes.$i) | sha256sum)
    bytes=$(cat /tmp/bytes.$i)
    [ "$bytes" -eq "$EXPECTED_256M" ] || { echo "SHORT READ: $bytes != $EXPECTED_256M"; exit 1; }
    echo "pass $i: bytes=$bytes sha256=${out%% *}"
  done

  DISK_BYTES=$(blockdev --getsize64 /dev/mmcblk0)
  for i in 1 2; do
    out=$(dd if=/dev/mmcblk0 bs=1M iflag=direct status=none \
          | tee >(wc -c > /tmp/full.$i) | sha256sum)
    bytes=$(cat /tmp/full.$i)
    [ "$bytes" -eq "$DISK_BYTES" ] || { echo "FULL SHORT READ: $bytes != $DISK_BYTES"; exit 1; }
    echo "full $i: bytes=$bytes sha256=${out%% *}"
  done

  cat /sys/kernel/debug/98012000.emmc/status | grep -E "fault_flags|errors|recovery"
'
```

Compare every `sha256` against `sdr-baseline-256m.txt` captured in Step 0 and verify
`errors: crc=0 timeout=0 dma=0 clk_fail=0`, `fault_flags: 0x0`.

### Step 4: `fio` Read Benchmarks & Concurrent Peripheral Check

```sh
# Sequential read (1 MiB, direct, read-only) and random 4 KiB QD1/QD16 read
fio --name=seqread --filename=/dev/mmcblk0 --rw=read --bs=1M --iodepth=4 \
    --ioengine=libaio --direct=1 --readonly --size=1G --runtime=30 --time_based
fio --name=randread-qd1 --filename=/dev/mmcblk0 --rw=randread --bs=4k --iodepth=1 \
    --ioengine=libaio --direct=1 --readonly --size=256M --runtime=30 --time_based
```

Also verify SD card (`mmcblk1` if inserted), PCIe/Wi-Fi, SATA, and USB remain healthy under
concurrent I/O and that `rtkemmc_quastation.hs200=0` on the HS200 DTB reverts cleanly to
`clock_mode: legacy-ciu`, `f_max: 25000000 Hz`.

### Step 5: Cold Boot, Warm Reboot, and Isolated Write + Cross-Kernel Readback

1. Run >= 10 warm reboots and >= 5 full cold power cycles (disconnect **both** DC barrel plug
   and USB-A cable for 10 seconds to prevent 5 V USB back-feeding), recording TX/RX windows
   and zero errors on every boot.
2. Only after Steps 0–5 pass with zero errors, write LBA-tagged test data to a verified
   expendable scratch partition (NEVER `mmcblk0p1`, `mmcblk0p2`, or firmware LBA `0..196607`),
   sync, cold power-cycle, and read back with the **stable SDR kernel** to confirm byte-for-byte
   integrity before considering any production slot promotion.

