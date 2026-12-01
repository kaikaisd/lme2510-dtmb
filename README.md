# lme2510-dtmb

Linux DVB driver for **DTMB (GB20600) USB sticks** built on:

| Part | Chip |
|---|---|
| USB bridge | Leaguer **LME2510C** (USB ID `3344:1120`) |
| Demodulator | Legend Silicon **LGS8GL5** |
| Tuner | Maxim **MAX2165** |

The module (`lme2510_dtmb`) registers a normal `/dev/dvb/adapterN`, so it works
with tvheadend, `dvbv5-zap`, VLC, etc. It delivers a clean, already-aligned
188-byte MPEG-TS, so no raw capture / `tsresync` / TSDuck post-processing
is needed.

## What this driver adds

This driver started from the reverse-engineered kernel driver in
[xuyizai/dtmb-linux](https://gitee.com/xuyizai/dtmb-linux). On top of it:

- **Full-rate streaming.** The original driver lost about 50 % of the packets on
  20 Mbps muxes, which showed up as continuity-counter errors in tvheadend.
  The cause was demodulator I2C traffic while streaming: every status poll
  stalls the bridge's TS output, and the 50 ms `06 00` keepalive that
  restarted it threw away the buffered data. Now the demod isn't touched
  while a stream is running, and the stream is armed only once.
- **Tuning on any frequency.** The original replayed captured tuning blobs
  from a table, so only a few frequencies locked. The demod now uses the
  mainline `lgs8gxx` driver (LGS8GL5, zero-IF) through an I2C adapter on the
  bridge. The MAX2165 is programmed directly: it sits behind the GL5's I2C
  repeater and uses a 12 MHz reference, which the mainline `max2165` driver
  doesn't support.
- **Real signal / SNR / lock reporting.** These come from the demod's AGC
  and noise registers. While streaming they're taken from the bridge's EP
  0x8A status messages, so no I2C is needed.

## Installation

### 1. Firmware (required)

The LME2510C firmware is loaded into the bridge's RAM at every plug-in. It is
proprietary and **not included** in this repository. The driver looks for these
files in `/lib/firmware`, in this order:

1. **`dvb-usb-lme2510c-mvb3885.fw` (recommended).** Extract it from the Windows
   driver `MVB3885_driver_v10beta` (`LME_DTV.sys`):

   ```bash
   python3 tools/extract-firmware.py /path/to/LME_DTV.sys dvb-usb-lme2510c-mvb3885.fw
   sudo cp dvb-usb-lme2510c-mvb3885.fw /lib/firmware/
   ```

2. **`dvb-usb-lme2510c-dtmb.fw`:** the 5300-byte image shipped by
   [xuyizai/dtmb-linux](https://gitee.com/xuyizai/dtmb-linux) as
   `userspace/firmware/dvb-usb-lme2510c-dtmb-5300.fw`. **It can only stream one
   mux.** Its bridge CPU stops answering commands within half a second of the
   stream starting and never recovers, so the first retune (every tvheadend
   mux scan, every channel change to another mux) hangs the stick until it is
   unplugged. The driver logs a warning when it falls back to this image.

`fw_file=<name>` forces a specific file.

### 2. Driver package (deb / rpm)

Download from the **Releases** page of this repository:

```bash
# Debian / Ubuntu
sudo apt install ./lme2510-dtmb-dkms_<version>_all.deb

# Fedora / RHEL / openSUSE
sudo dnf install ./lme2510-dtmb-dkms-<version>-1.noarch.rpm
```

The packages are DKMS based: they install the source to
`/usr/src/lme2510-dtmb-<version>` and build the module for your running kernel
(kernel headers or `kernel-devel` must be installed). DKMS rebuilds it
automatically for new kernels. The package also installs
`/etc/modprobe.d/lme2510-dtmb.conf`, which **blacklists the in-kernel
`dvb_usb_lmedm04`** driver. That DVB-S driver matches the same USB ID and
would grab the stick whenever it re-enumerates after the firmware upload.
Remove that file if you also own an LME2510C DVB-S (DM04) box.

**Secure Boot:** on Ubuntu/Debian, DKMS signs the module with the machine's MOK
key (`/var/lib/shim-signed/mok`). Enroll it once with `sudo mokutil --import`
if you haven't already. Other distributions need their own module-signing setup.

### 3. From source

```bash
# quick build/test against the running kernel
make -C src
sudo insmod src/lme2510_dtmb.ko

# or build your own packages
packaging/build-packages.sh            # -> dist/*.deb dist/*.rpm  (needs dpkg-deb, rpmbuild)
```

If you previously installed the original driver through DKMS, remove it
first, e.g. `sudo dkms remove lme2510-dtmb/1.0 --all`.

## Usage

Replug the stick (or `sudo modprobe lme2510_dtmb`) and check:

```bash
dmesg | grep lme_dtmb          # ... 初始化完成 → /dev/dvb/adapterN
ls /dev/dvb/
```

Record a whole multiplex with `dvbv5-zap`:

```bash
cat > dtmb.conf <<'CONF'
[586]
	DELIVERY_SYSTEM = DTMB
	FREQUENCY = 586000000
	BANDWIDTH_HZ = 8000000
CONF
dvbv5-zap -a 1 -c dtmb.conf -r -P -o mux.ts -t 30 586
```

### tvheadend

The frontend advertises **DVB-T** (tvheadend is more stable that way), so add
the adapter to a DVB-T network. Only the frequency is used; the demodulator
detects all DTMB parameters automatically. The first 1–2 seconds after a tune
can show a few continuity errors while the demod settles. That's normal.

## Module parameters

| Parameter | Default | Meaning |
|---|---|---|
| `fe_mainline` | `1` | `1` = lgs8gxx + direct MAX2165 tuning (any frequency); `0` = original captured-table tuning |
| `no_i2c_streaming` | `1` | Don't touch the demod over I2C while streaming (required for full-rate TS) |
| `ts_keepalive_once_ms` | `500` | Re-arm the bridge stream once, this many ms after start; `0` = legacy periodic keepalive |
| `ts_int_urb` | `1` | Read EP 0x8A status (signal / SNR / lock while streaming) |
| `fw_file` | – | Alternative firmware file name in `/lib/firmware` |
| `force_cold` | `0` | Force a cold reset + firmware reload at attach |
| `same_probe_wait_ms` | `5000` | Wall-clock time to wait for the bridge after the firmware upload before relying on re-enumeration |
| `ml_ref_khz` | `12000` | MAX2165 PLL reference |
| `ml_lock_wait_ms` | `3000` | How long `set_frontend` waits for lock |
| `dead_after_timeouts` | `6` | Give up on a stick after this many consecutive command timeouts (fail fast until replugged); `0` = never |
| `pid_filter` | `0` | Use the bridge's hardware PID filter (not needed) |
| `debug` | `0` | `1` = verbose log, `2` = register-level log |

Example: `echo "options lme2510_dtmb debug=1" | sudo tee /etc/modprobe.d/lme2510-dtmb-debug.conf`

## Signal reporting

- **Strength** = `(1024 − AGC) / 1024`, where AGC is the GL5 AGC level
  (regs 0x3F:0x3E, 13-bit signed; about 0x400 with no signal).
- **SNR** = `(256 − noise) / 256` from the GL5 average-noise register 0x95,
  the same formula as mainline `lgs8gxx`.

Both are **relative** values (`FE_SCALE_RELATIVE`). There's no dB calibration
for this chip, so use them to compare muxes or antennas, not as absolute C/N.

## Several sticks / virtual machines

Every message in `dmesg` is prefixed with the stick's USB port
(`lme_dtmb 9-4: ...`), so you can tell several sticks apart.

The sticks share one USB ID (`3344:1120`) and, at least in the units tested,
the same serial number. They also drop off the bus and re-enumerate once after
the firmware upload. **In a VM, pass each stick through by its host USB port**
(or pass a whole USB controller through via PCI), never by vendor:product ID.
With ID-based passthrough, two identical sticks get swapped or lost during that
re-enumeration. The symptoms are `can't set config #1, error -32`, a stick that
asks for firmware again seconds after receiving it, commands timing out, and
tvheadend hanging in a tune.

If a stick stops responding anyway, the driver marks it dead after
`dead_after_timeouts` consecutive timeouts and fails further commands
immediately, so tvheadend can move on to another tuner. Replug the stick to
recover. tvheadend may miss an adapter that disappears and comes back within a
few seconds at start-up; restart tvheadend once all sticks have settled.

A stick whose bridge CPU has hung keeps that state across a host or VM reboot,
because USB power is not cut. The driver then logs `bridge does not accept
firmware packets ... its CPU is hung` at probe and gives up within a couple of
seconds. A USB reset, port power toggle or controller rebind from inside a VM
does not help; unplug the stick (or power-cycle its port on the hypervisor).

### Power

These sticks draw a lot of current while tuning and streaming. Several sticks
on one bus-powered hub, especially next to a 4G/LTE modem, can sag the supply
enough to wedge them: every USB command then times out (`bulk OUT ret=-110`),
and only unplugging the stick recovers it. Use a powered hub, or separate host
ports.

## Known limitations

- The MAX2165 track filter is interpolated from the few tuning values in the
  original captures. Every HK mux from 474 to 610 MHz locks fine; the band
  edges (above about 750 MHz) are untested.
- The bridge firmware must be supplied by the user (see above).
- Tested on Ubuntu 24.04, kernel 6.8. Other kernels are built in CI but
  haven't been tested with hardware.

## Special thanks

- **[xuyizai/dtmb-linux](https://gitee.com/xuyizai/dtmb-linux)**: the
  reverse-engineered LME2510C + LGS8GL5 + MAX2165 kernel driver, userspace
  libusb tool and firmware this project is built on. Its raw-capture tool
  showed that the hardware can deliver the full 20 Mbps stream, which led to
  the streaming fix.
- **[nxdong520/DtmbUSB](https://github.com/nxdong520/DtmbUSB)**: the Linux DVB
  driver for the Letv/Aiwa/CVB "DtmbUSB" DTMB dongle, whose clean DVB-USB
  approach for Chinese DTMB sticks guided this work.
- The Linux `lgs8gxx` demodulator driver (David T. L. Wong, Timothy Lee) and
  the `lmedm04` driver (Malcolm Priestley), which documented the LGS8GL5 and
  the LME2510C command set.

## License

GPL-2.0. See [LICENSE](LICENSE). `src/lgs8gxx.h` is copied from the Linux kernel
(GPL-2.0-or-later).
