# CourierEmu modem integration (experimental)

This branch is based on upstream **86Box v6.0**. It adds two separate ways to
connect a real USRobotics Courier firmware/DSP emulator to a guest computer:

* **External Courier**: a signal-aware `CourierEmu (COM)` character device
  carries UART data, DTR/RTS, baud/framing, and modem status rather than forcing
  carrier and handshake lines high. It allows the native firmware to perform
  serial Plug and Play.
* **Internal Courier**: a separate ISA PnP logical card with a virtual 16550 UART
  dynamically assigned by the guest. The vendor's actual INF IDs USR0009 and
  USR0101 are supported. The resource table is a compatible reconstruction,
  not a byte-for-byte physical EEPROM dump.

The data path requires a [CourierEmu 86box-integration branch](https://github.com/cryan209/courier-emu/tree/86box-integration)
worker with `--serial-socket` support, plus your own legally obtained firmware
and 86Box BIOS ROMs. No ROMs, Windows disks or EEPROM captures are bundled.
The socket adapter is currently implemented for macOS/Linux; the default 86Box
configuration is unchanged unless the adapter is explicitly selected.

## External UART

Start the CourierEmu worker before launching 86Box (an unused Unix socket
path is required). For native serial PnP with the 302 ROM, use board strap 7:

```sh
./courier run /path/to/IDSDL302.ROM --board-id 7 --serial-socket /tmp/courier-ext.sock --summary
```

Set COM1's device to CourierEmu (COM), or use the VM configuration:

```ini
[Ports (COM & LPT)]
serial1_enabled = 1
serial1_device = courier
[CourierEmu (COM) #1]
path = /tmp/courier-ext.sock
```

## Internal ISA PnP

For the 403 analog supervisor, strap 2 produces the firmware's *Internal*
product type and ATI0 `5607`; strap 7 produces *External* / `5607A`.
The 403 fixture uses the captured settings layout but is not an internal
card-specific EEPROM image.

```sh
./courier run /path/to/Courier403.ROM --board-id 2 --nvram-fixture idsdl403 --with-dsp --serial-socket /tmp/courier-int.sock --summary
```

```ini
[Ports (COM & LPT)]
courier_isa = 9
serial2_enabled = 0
[CourierEmu (COM) #8]
path = /tmp/courier-int.sock
```

The slot 8 index identifies the independent virtual UART; it is not a fixed guest
COM8 device. `courier_isa = 9` presents USR0009; `257` presents USR0101; `0`
(default) disables it. The guest allocates the actual address and IRQ via ISA
PnP. Release conflicting legacy ports on the guest. Replug/restart the worker
before launching another 86Box process; this prototype socket accepts one
connection.

## Development status

- Actual 86Box 8088 guest received the native external 61-byte serial PnP
  identifier USR0100, checksum verified, without host-generated AT replies.
- Actual 8088 guest enumerated the internal card, configured COM3 then COM4 via
  ISA PnP and consumed four firmware OKs with no transport drops.
- Actual Windows 95 automatically matched the internal Courier INF and assigned
  COM2/IRQ3 after clearing a stale legacy COM2 resource. With USR0101 and
  the revised PNPC107 descriptor, Windows 95 lists `Courier V.Everything INT
  PnP (V.90&x2)` in Modems Properties, and More Info identifies the NS16550AN
  at 0x2F8, IRQ 3. Actual ATI1–ATI7 and fax-class query responses come from
  the internal-strapped firmware. Windows 95 Dial-Up Networking then dialed
  the lab peer through COM2: the answering firmware reported V.34 33,600
  bps/ARQ/LAPM/V.42bis, and PPP completed LCP, PAP and IPCP at 100.64.0.2
  with zero frame-check errors. A second cold guest boot repeated the 33.6k
  connection and completed four peer-originated ICMP echo round trips (71,
  256, 512 and 1,024 payload bytes, 1,863 bytes per direction). Every returned
  payload and IP/ICMP checksum matched, including all 256 byte values; PPP
  recorded 16 transmitted/16 received frames and zero frame-check errors.
  The guest network interface was disabled, so the packets used the modem
  dial-up link, not Ethernet. A separate automated RasDial attempt reached
  LCP but returned Windows error 645 (internal authentication error); the
  successful tests used the normal Dial-Up Networking UI.
- The internal USR0101 Windows 95 guest also connected to the actual
  [v90modem](https://github.com/cryan209/v90modem) digital answerer (not a
  second Courier): **52,000 downstream / 31,200 upstream, V.90/LAPM**.
  The engine's own DATA transition recorded both negotiated rates and
  completed V.42 LAPM. PPP authenticated and assigned 100.64.0.2, then
  returned four exact peer-originated ICMP payloads (71, 256, 512 and
  1,024 bytes), with zero PPP FCS errors. The 9,600-baud guest DTE setting
  was retained for this qualification; it is not the physical line rate.
  For this test use 403 board strap 2, `COURIER_LINE_FRAME_MS=5`,
  `COURIER_LINE_DIGITAL=1` and the calibrated analog-to-digital line bridge;
  v90modem's engine uses `ME_MODE=v90` and
  `ME_V90_DIL_AUTOTERMINATE_CYCLES=0`. Disable DUN compression, require error
  correction, enable hardware flow control and use modem extra settings
  `S39=8S54=0S58=1X0`. A standalone internal-strapped firmware control also
  returned 4,700/4,699 exact bytes at V.90 52k. This proves initial carrier
  and bounded end-to-end IP traffic, not V.92.
- Windows 95 subsequently downloaded two deterministic, incompressible files
  from an isolated HTTP server through the same V.90/LAPM digital answerer,
  with the guest NIC disabled. Native 32-bit Winsock code compiled for the
  i486 wrote both files to the guest FAT filesystem; the saved contents were
  read back and matched the server originals byte-for-byte (SHA-256 verified).
  The guest UART was set to 115,200 bps, 8N1, hardware flow control; DUN's
  connection timeout was 180 seconds, allowing for the full carrier training.
  The PPP server negotiated an MRU of 1,500 and the local TCP relay allowed
  an 8 KiB window. On one fresh 52,000/31,200 bps V.90 call:

  | Payload | Guest elapsed | Application throughput | Integrity |
  | --- | ---: | ---: | --- |
  | 16,384 bytes | 7.167 s | 18.3 kbit/s | exact |
  | 65,536 bytes | 28.376 s | 18.5 kbit/s | exact |

  Both TCP connections closed normally; PPP recorded 88 transmitted and 84
  received frames with zero FCS errors. This verifies guest-originated HTTP
  downloads using the real firmware modulation path, not a virtual Ethernet
  shortcut. The achieved TCP rate is below the negotiated modem line rate;
  throughput tuning and longer-duration testing remain open.

  Follow-up cold-boot comparisons (all 52,000/31,200 V.90/LAPM, both files
  byte-exact and zero PPP FCS errors):

  | Media frame | TCP window cap | 16 KiB | 64 KiB | 64 KiB goodput |
  | --- | ---: | ---: | ---: | ---: |
  | 5 ms | 8 KiB | 7.167 s | 28.376 s | 18.5 kbit/s |
  | 10 ms | 8 KiB | 6.918 s | 27.051 s | 19.4 kbit/s |
  | 10 ms | 32 KiB | 12.699 s | 60.306 s | 8.7 kbit/s |

  The 32 KiB test changed the guest Winsock receive buffer and relay window
  cap together; the captured guest ACKs confirmed a 32,768-byte window.
  A larger burst therefore did not improve throughput. The 5 ms baseline
  TCP stream contained no duplicated payload bytes; packet retransmission
  was not responsible for the low application throughput in that run.
  Retain the 8 KiB cap for this test while investigating modem-layer pacing
  and LAPM buffering. These are individual fresh calls, not statistical
  performance guarantees.

  A standalone internal-strapped 403 control (no Windows or PPP) then
  transferred 65,536 deterministic printable bytes from the same V.90
  answerer exactly, with compression disabled. In the engine's sample-derived
  LAPM clock, 512 full 128-octet I-frames occupied 10.618 s from first to last
  frame start (approximately 49.4 kbit/s, before the final frame drains).
  Maximum outstanding frames was five, with no gaps above 22 ms, retransmits,
  RNR, REJ or bad FCS. This is accelerated bearer-time throughput, **not**
  Win95 wall-clock goodput. It demonstrates that 128-octet LAPM frames alone
  are not the bottleneck in the direct modem path.

  A second 32 KiB-window Win95 call logged the actual LAPM I/S frames.
  Both files again matched exactly; guest timings varied to 4.110 s and
  31.010 s. The 64 KiB HTTP burst occupied 539 I-frames carrying 68,979
  information octets over 11.272 s of sample-derived LAPM time, without
  gaps above 50 ms, receiver-busy events, retransmissions or bad FCS.
  The approximately 49 kbit/s on-wire burst thus ran much slower on the
  guest clock (16.9 kbit/s application goodput). Brief host samples showed
  the Courier worker and 86Box both CPU-bound, including Python/native
  emulation overhead and 86Box's serial polling. These are timing/host
  performance measurements, not evidence that the negotiated modulation
  has failed; increasing TCP window size alone is not a reliable fix.

  An isolated native-worker-poll A/B ran the same 260-million-instruction
  standalone call. With `COURIER_WORKER_POLL=0` the timed control took
  122.81 s; with `COURIER_WORKER_POLL=1` it took 168.19 s (800,939 native
  worker polls). Both had the same 5,622 bearer frames and byte-identical
  G.711 streams in both directions, with the same exact payloads and LAPM
  timings. This opt-in path is not a throughput fix for this analog workload;
  retain the default cooperative path. The original standalone observation
  took approximately 90 s, so host performance also varied across individual
  runs. No threading defaults were changed.

  Two further opt-in scheduling experiments were kept out of the working
  release. First, the cooperative fast path was permitted between existing
  signal-console poll deadlines. Both direct 32 KiB binary transfers matched
  and both complete G.711 streams were identical; the candidate visited the
  quiet path 477,956 times, but transfer time was 6.963 s instead of 6.594 s.
  Second, an experimental 100 microsecond idle-receive backoff in the 86Box
  Unix socket adapter avoided 39.1 million of 40 million poll actions,
  without changing the guest UART bit clock. Actual ISA PnP remapping and
  four genuine AT replies passed. Both Win95 HTTP files remained byte-exact,
  at V.90 52,000/31,200 with zero PPP FCS errors, but took 10.783 s and
  62.860 s; the 10 ms/8 KiB-window baseline was faster. Host timing varies
  across runs, so this is not a causal claim that idle backoff slowed the
  modem. Neither experiment is enabled or shipped as a speed fix.
- Prior Windows 95 external Courier DUN with the byte relay negotiated V.34
  33.6 kbps/LAPM, completed PPP PAP/IPCP and exchanged four byte-exact IP echoes.
  Automatic Windows INF installation on the signal-aware external path remains
  to be verified separately.
- Stock 403 firmware with internal strap 2 established a genuine V.34 call
  against an external-strap 403 firmware peer and transferred exact bytes both
  ways in the standalone line-link bench.

The UART and PnP bus are 86Box devices; AT command responses and modem tones are
produced by the Courier firmware/DSP worker. This branch does not implement a
synthetic Hayes modem or ship original firmware.
