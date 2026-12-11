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
2. **No IDMAC for `< 512` bytes (CMD21 128 B tuning block)**: RTD1295 IDMAC cannot handle
   transfers shorter than 512 bytes and corrupts internal descriptor state if used for 128 B
   CMD21. Short reads (`< 512` B, multiple of 8 B) use PIO directly from the 64-bit FIFO
   (`+0x200` / `+0x204`) with `CTRL_USE_IDMAC` disabled during the command.
3. **IDMAC descriptor lookahead**: An extra zeroed non-`OWN` sentinel descriptor terminates
   every chain (`QUA_DESC_ALLOC = 129`), and IDMAC is reset (`CTRL_DMA_RESET` + `BMOD_SWR` +
   `DBADDR` + `BMOD_DE`) before each DMA transfer.
4. **RBUS guard & SB2 sync**: All core and CRT accesses are serialized with
   `rtd129x_rbus_guard_lock()` and flushed via `SB2_SYNC`.

---

## 2. Enabling HS200 Safely (Default Stable Boot Preserved)

The default `rtd1295-quastation.dtb` keeps the existing proven 25 MHz High Speed configuration
and is what `build-deb.sh` / `install-package-kernel-slots.py` installs to eMMC boot slots.
When HS200 is not enabled, the driver operates in `legacy-ciu` mode: it leaves the bootloader's
PLL, phases, `EMMC_CKGEN_CTL`, `EMMC_PAD_CTL`, and pad driving untouched and only divides
`ciu_clk`, preserving the pre-HS200 register footprint.

Two independent opt-in switches are provided for HS200 testing (both enter `native-pll` mode):

1. **Standalone HS200 DTB** (recommended for USB rescue boot):
   - `build/output/rtd1295-quastation-hs200.dtb` (`mmc-hs200-1_8v`, `max-frequency = <200000000>`, `phase_tuning = <1 1>`)
   - Self-contained USB rescue bundle: `build/output/usb-rescue-hs200/`
2. **Kernel command-line override**:
   - Force HS200 on default DTB: `rtkemmc_quastation.hs200=1` (inherits/verifies bootloader phases first because default DTB has `phase_tuning = <0 0>`, falling back to full sweep if verification fails)
   - Emergency disable HS200 on HS200 DTB: `rtkemmc_quastation.hs200=0` (reverts to `legacy-ciu` mode)
   - Optional frequency cap override: `rtkemmc_quastation.max_freq=52000000`

---

## 3. On-Device USB Rescue Boot & Validation Playbook

> **Safety rule**: Test via RAM / USB rescue boot first. Do **not** overwrite eMMC boot slots
> or the active Armbian root filesystem (`mmcblk0p1`/`mmcblk0p2`) until all read, reboot,
> and isolated-partition write tests pass.

### Step 1: Boot HS200 Trial Kernel & DTB via Rescue U-Boot (RAM-Only)

Using the Qua rescue U-Boot USB CDC ACM console (without flashing eMMC):

1. Transfer `build/output/usb-rescue-hs200/Image-legacy-uboot.gz`,
   `build/output/usb-rescue-hs200/rtd1295-quastation-hs200.dtb`, and
   `QuaStation-maintenance-initramfs.uImage` into RAM via `usbrecv` (or boot your
   USB-attached test rootfs with `rtd1295-quastation-hs200.dtb` or default DTB +
   `rtkemmc_quastation.hs200=1`).
2. Keep `loglevel=8` in `bootargs` for full bring-up logs.

### Step 2: Confirm HS200 Initialization, 200 MHz Clock, and Tuning Window

```sh
# 1. Inspect driver logs (PLL, clock, timing, bus width, VCCQ, TX/RX tuning windows)
dmesg | grep -iE "rtkemmc|mmc0|hs200|tuning"

# Expected key lines:
#   ios: timing=mmc-hs200 width=8-bit vccq=1.8V req=200000000Hz act=190125000Hz (pll=0xa6 nom=200MHz calc=190125000Hz div=0 bypass ckgen=0x2100 ...)
#   HS200 tuning OK: TX win=0x... ref=0x... (start=... len=... -> ...), RX win=0x... (start=... len=... -> ...)

# 2. Verify MMC core ios state via debugfs
mount -t debugfs none /sys/kernel/debug 2>/dev/null || true
cat /sys/kernel/debug/mmc0/ios
# Expect:
#   clock:          200000000 Hz
#   actual clock:   190125000 Hz
#   bus width:      3 (8 bits)
#   timing spec:    9 (mmc HS200)
#   signal voltage: 1 (1.80 V)

# 3. Verify driver hardware register & error status via debugfs
cat /sys/kernel/debug/98012000.emmc/status

# 4. Confirm IKCONFIG & EXT_CSD HS_TIMING == 0x02 (HS200)
zgrep -E "CONFIG_DEBUG_FS|CONFIG_IKCONFIG|CONFIG_MMC_RTK_QUASTATION" /proc/config.gz
mmc extcsd read /dev/mmcblk0 | grep -E "HS_TIMING|BUS_WIDTH|CARD_TYPE"
```

### Step 3: Repeated Read-Only Sequential Read & SHA-256 Hash Stability

```sh
# Read 256 MiB from /dev/mmcblk0 three times with direct I/O and verify identical hashes
for i in 1 2 3; do
  dd if=/dev/mmcblk0 bs=1M count=256 iflag=direct status=progress | sha256sum
done

# Full-device read-only pass (8 GB) to exercise sustained HS200 throughput & zero bit-flips
sha256sum /dev/mmcblk0
sha256sum /dev/mmcblk0

# Verify zero CRC / timeout / DMA errors in driver status and dmesg
cat /sys/kernel/debug/98012000.emmc/status | grep -E "errors|recovery"
dmesg | grep -iE "mmc0|rtkemmc|error|crc|timeout|dma|btrfs|ext4"
```

### Step 4: `fio` Sequential & Random Read Benchmarks

```sh
# Sequential read (1 MiB blocks, direct I/O, read-only)
fio --name=seqread --filename=/dev/mmcblk0 --rw=read --bs=1M --iodepth=4 \
    --ioengine=libaio --direct=1 --readonly --size=1G --runtime=30 --time_based

# Random 4 KiB read (direct I/O, read-only)
fio --name=randread --filename=/dev/mmcblk0 --rw=randread --bs=4k --iodepth=16 \
    --ioengine=libaio --direct=1 --readonly --size=1G --runtime=30 --time_based
```

Expected: sequential read should jump substantially above the previous 18.8 MB/s (8-bit 25 MHz
SDR) baseline (typically ~90–160 MB/s depending on the 8GME4R NAND and bounce copy overhead),
with `errors: crc=0 timeout=0 dma=0 clk_fail=0`.

### Step 5: Cold Boot, Warm Reboot, and Long-Running Stability

1. Perform >= 10 warm reboots (`reboot`) and >= 5 full cold power cycles (disconnect **both**
   DC barrel plug and USB-A cable for 10 seconds to avoid 5 V USB back-feeding).
2. After each boot, record `tx_window`, `rx_window`, selected `(TX, RX)` phases, and confirm
   `errors: crc=0 timeout=0 dma=0`.
3. Run a multi-hour read verification loop (checking `sha256sum` stability and thermal drift /
   retune behavior under CPU load).

### Step 6: Isolated Test Partition Write & Data Integrity Verification

Only after Steps 2–5 pass cleanly with zero errors:

1. Identify an unused/dedicated scratch partition (never `mmcblk0p1`, `mmcblk0p2`, or firmware
   sectors `0..196607`). Back up its contents first if unsure.
2. Run `fio` write+verify strictly on that dedicated partition (e.g. `/dev/mmcblk0pX`):

```sh
# Replace /dev/mmcblk0pX with your verified isolated scratch partition!
fio --name=hs200-verify --filename=/dev/mmcblk0pX --rw=randrw --rwmixread=50 \
    --bs=4k,64k,512k --size=256M --direct=1 --verify=crc32c --verify_fatal=1 \
    --do_verify=1 --loops=5
```

3. Check `cat /sys/kernel/debug/98012000.emmc/status` and `dmesg` to confirm zero CRC,
   timeout, DMA, or filesystem errors before considering HS200 promotion to default eMMC slots.
