# ESP32-S3 serial console for the Märklin 60114

The [Arduino sketch](ESP32.MaerklinUsbRemote.ino) monitors the Mobile Station 2 CAN bus at **250 kbit/s** and sends commands entered in a serial terminal. It uses the ESP32-S3's built-in TWAI controller and **one** external SN65HVD230 transceiver. Every build includes Thrustmaster TCA Quadrant support and requires **EspUsbHost**. Quadrant control is off at boot.

## Identify the connector before wiring

The following pin numbers use [S. Krauss's MS2 convention](https://www.skrauss.de/modellbahn/canbus_stecker.html). The SVG shows the view **looking into the box socket**, oriented as in the source drawing. Looking at the mating face of the male plug mirrors this view left-to-right.

![Märklin MS2 10-pin Mini-DIN socket pinout viewed from the box](docs/connector-pinout.svg)

| Socket pin in this drawing | MS2 signal | Connection |
|---|---|---|
| 4 | CAN H | Transceiver `CANH` |
| 8 | CAN L | Transceiver `CANL` |
| 2 | Signal ground | ESP32/transceiver common `GND` |
| 1 | Accessory supply positive | Box-powered build only: regulated buck input |
| 3, 5, 6, 7, 9, 10 | Not used here | Leave disconnected and insulated |

Your cable was reported as `3 red / 10 black / 1 brown`, `5 yellow / 8 purple / 2 gray / 7 blue`, `9 white / 6 green / 4 orange`. That layout does **not** match the reference socket numbering, so the diagrams do **not** assign signals by wire color. With everything unplugged, orient the plug by its key and use a continuity meter to trace the four **physical mating contacts** to the loose wires. Mark those wires by signal. Don't assume black is ground. Verify supply polarity and voltage between the identified supply and ground at the box with a DC voltmeter before connecting a regulator. Avoid probing adjacent live contacts with loose wires or exposed probe tips.

## Transceiver and termination

- Use either SN65HVD230 breakout, including a module marked `VP230` if it is confirmed to be the 3.3 V SN65HVD230 variant. Do not connect both modules or apply 5 V to a 3.3 V breakout.
- Connect ESP32 **GPIO17 (TWAI TX)** to the transceiver's driver input (`D`, `TXD`, or `CTX`), and the transceiver's receiver output (`R`, `RXD`, or `CRX`) to **GPIO18 (TWAI RX)**. Check the breakout's labels; these are CAN logic signals, not UART signals. If `RS` is exposed and not already configured by the breakout, connect it to ground for high-speed mode.
- Use a short twisted pair for CAN H/L. Keep the stub short. Check whether the breakout has a fitted 120 Ω resistor across CAN H/L. With all power and USB disconnected, about **60 Ω** across the assembled bus normally means two 120 Ω end terminators are already present; do not add a third. If you measure about **120 Ω**, determine where the existing terminator is, and fit or enable the second only at the opposite bus end. Disable/remove the breakout terminator if it would be on a stub or add a third terminator.

## Wiring A: ESP32 powered by the Märklin box

![Wiring diagram: ESP32 powered from the Märklin box through a buck converter, with isolated USB-UART console](docs/wiring-box-power.svg)

- Pin 1 is **not** a regulated 5 V output. Use a buck rated for your measured input and its worst-case voltage, with enough output current for your ESP32 board's peak demand and the transceiver. Set and verify **5.0 V** at the buck output before attaching the ESP32. Use a dev board with an explicitly rated 5 V input, not a bare ESP32-S3 module.
- Use this option only if you can confirm the box's accessory output has enough spare current with any Mobile Station connected. If the current budget is unknown or the box/ESP32 resets under load, use USB power instead. Do not use the track terminals as a DC source.
- Do **not** connect the ESP32's USB port while feeding its 5 V pin from the buck. To use the PC console, use an isolated 3.3 V USB-to-UART adapter on UART0, with its target side wired per the adapter instructions. Do not link the adapter's USB 5 V to the ESP32 or buck. Build with **USB CDC On Boot: Disabled** for UART0.

## Wiring B: ESP32 powered by USB (recommended for first use)

![Wiring diagram: ESP32 powered from its USB port and connected to Märklin CAN through an SN65HVD230](docs/wiring-usb-power.svg)

To use the Quadrant, connect the PC to the board's onboard USB-to-UART bridge, with **USB Mode: USB-OTG (TinyUSB)** and **USB CDC On Boot: Disabled**. For serial-only use, you can instead use the native USB port with **USB Mode: Hardware CDC and JTAG** and **USB CDC On Boot: Enabled**; do not run `quadrant on` with that setup. Insulate the unused box supply wire. This setup shares ground with the box; if the layout or PC is already grounded elsewhere, check for a ground loop and use an isolated interface if needed.

## Build and use

The sketch keeps its classes in [`src/`](./src):

- [`CanController.h`](./src/CanController.h) owns TWAI setup, CAN logging, and queued/retried transmission.
- [`MfxManager.h`](./src/MfxManager.h) owns mfx discovery, registration, and the saved loco roster.
- [`SerialConsole.h`](./src/SerialConsole.h) parses serial commands and selects/drives locos.
- [`QuadrantController.h`](./src/QuadrantController.h) reads USB throttle reports and controls mfx SIDs 1 and 2.
- [`LocoSelection.h`](./src/LocoSelection.h) defines the selected-loco state shared by the console and mfx manager.
- `ESP32.MaerklinUsbRemote.ino` constructs the classes and runs their polling loops.

1. Install **EspUsbHost** (built with version 2.11.1). Select **ESP32S3 Dev Module** (or your exact S3 dev board) in Arduino IDE. Verify that it exposes GPIO17 and GPIO18. Match the USB settings to your wiring. The [VS Code configuration](.vscode/arduino.json) defaults to USB-OTG with the console on UART0.
2. Upload the sketch. For box power, disconnect the buck while uploading over USB, then unplug USB before reconnecting the buck.
3. Open a terminal at **115200 baud, 8N1**, with no flow control and a newline or carriage return after each command. In VS Code Serial Monitor, set **Line Ending** to **LF** rather than **None**, then send `help`. A `Sent utf8 encoded message` entry is a local monitor message, not a reply from the ESP32. The baud setting is nominal for native USB CDC. On UART0, heavy CAN traffic can exceed the serial output rate.
4. With an MS2 attached, start in listen-only mode and operate a control to verify RX. Listen-only does not transmit or ACK frames; without another active node to ACK the box, a quiet or retrying bus is possible. Once RX and wiring are proven, enter `active`, then `ping`. Start testing with the track clear or disconnected; `go` can energize the track and locomotives may move.

Arduino CLI compile examples from the repository root (USB host with UART0, then native USB for serial-only use):

```powershell
arduino-cli compile --fqbn "esp32:esp32:esp32s3:USBMode=default,CDCOnBoot=default" .
arduino-cli compile --fqbn "esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=cdc" .
```

### Serial commands

| Command | Effect |
|---|---|
| `help` | List commands. |
| `listen` | Restart CAN in passive mode. This is the power-up default. |
| `active` | Restart CAN in normal mode. The ESP32 can ACK and transmit. Also sends `wake`, because after power-up the 60114 ignores all commands until it receives it. |
| `ping` | Send a Märklin discovery request: ID `00300300`, no data. |
| `stop` | Send system STOP: ID `00000300`, data `00 00 00 00 00`. |
| `go` | Send system GO: ID `00000300`, data `00 00 00 00 01`. |
| `wake` | Send the bootloader start command: ID `00360300`, data `00 00 00 00 11`. `active` sends it automatically. |
| `quadrant [on\|off]` | Show Quadrant status, enable throttle control, or disable it and request zero speed for the armed locos. Use USB-OTG and a UART0 console as described below. |
| `scan` | Bind all saved mfx locos again, then search for new mfx locos (discovery ID `00020300`). Each new loco is bound to the next free session ID (SID) and saved. The search ends after 10 s without a new loco; then all locos are listed and the first one is selected. |
| `locos` | List the saved mfx locos. The list is kept in flash and survives reflashing and power loss. |
| `mfx [sid]` | Register only the next new mfx loco and select it. Without `sid`, the next free session ID is used. |
| `bind <hex-uid> [sid]` | Register an mfx loco whose UID you know (for example from an earlier log line `mfx loco found: UID …`), save and select it. Use this for a loco that was registered before the list was saved. |
| `forget` | Clear the saved mfx loco list. |
| `reset` | Register all mfx locos from scratch. Sends a new mfx re-registration counter (system sub-command `09`, ID `00000300`, data `00 00 00 00 09 <counter>`), which makes every mfx decoder drop its registration. The box then searches by itself; each loco it reports is bound to the next session ID starting at 1. Ends 10 s after the last loco and saves the new list. Needs track power (`go`). |
| `loco mm\|dcc\|mfx <address>` | Select a loco without discovery: Motorola 1–255, DCC 1–10239, or an mfx session ID that is already bound. Without arguments, show the selection. |
| `drive [loco] <speed> [fwd\|rev]` | Set the loco's speed, 0–1000. With `fwd` or `rev`, change direction first. |
| `fwd [loco]` / `rev [loco]` | Change direction. The box stops the loco when the direction changes. |
| `fn [loco] <0-31> on\|off` | Switch a loco function, for example `fn 0 on` for the lights. |
| `send <hex-id> [hex-byte ...]` | Send one extended CAN data frame. ID range: `0`–`1FFFFFFF`; zero to eight hex bytes, optionally prefixed by `0x`. DLC is inferred from the number of bytes. |

The optional `[loco]` is `mm:<address>`, `dcc:<address>` or `mfx:<sid>`. It selects that loco before the command runs, and the selection stays for later commands without `[loco]`.

For example, `send 00300300` is equivalent to `ping`. Change `RequestHash` in the sketch if the chosen `0300` hash conflicts with another node. For accessories and other commands, use `send` with the command ID and payload from the [Märklin CAN protocol reference](https://www.marklin.com/fileadmin/media/produkte/CS2_can-protokoll_1-0.pdf).

Typical session with mfx locos on the track:

```text
active
go
scan               re-bind saved locos and add new ones; or "reset" to register all from scratch
drive mfx:1 300 fwd
fn mfx:2 0 on      lights of another loco; mfx 2 is now selected
drive 0            applies to mfx 2
drive mfx:1 0
stop
```

Only mfx locos can be found. Motorola and DCC locos do not report themselves; select them with `loco mm <address>` or `loco dcc <address>`. The session ID is the short address the box uses to drive a registered mfx loco; the 32-bit UID is only used for registration. An mfx decoder remembers its registration and no longer answers the search, which is why the sketch saves the list and `scan` binds the saved locos again instead of searching for them.

Commands that need several frames, such as `drive 300 fwd`, are queued and sent one after another; up to 40 frames can wait. After an mfx bind or verify, the next frame waits 400 ms, because the box drops frames while it talks to the decoder. `TX SUBMITTED` means the driver accepted a frame; `TX OK` means a node acknowledged it, not that the box carried out the command. A failed frame is retried up to three times; after that the remaining queue is dropped, so check the wiring, bitrate, and the presence of another active node. For a bus-off error, fix the cause before entering `listen` or `active` again.

### Optional: control two mfx locos with a USB TCA Quadrant

1. Use **USB Mode: USB-OTG (TinyUSB)** and **USB CDC On Boot: Disabled**. Use the board's separate USB-to-UART port or the UART0 adapter described under Wiring A for flashing and the 115200-baud console. The ESP32-S3 native USB pins cannot host the Quadrant and act as the PC console at the same time.
2. Connect the Quadrant to a **host-capable** port on the board. If the native port is device-only, use a USB host breakout: **D− → GPIO19, D+ → GPIO20, GND → GND, VBUS → a single suitable 5 V rail**. A USB-C host breakout needs source pull-ups on CC1/CC2. Check that the board's power source can supply the Quadrant; do not feed VBUS from multiple supplies or use both the native socket and breakout on those same data pins.
3. Enter `active`, `go`, then `scan`. Check `locos` to confirm which trains are currently assigned SIDs **1** and **2**.
4. Enter `quadrant on` and move both levers to idle. **THR 1 and ENG 1 control mfx SID 1; THR 2 and ENG 2 control mfx SID 2.** Set ENG to **ON for forward** or **OFF for reverse**. Each lever arms independently at or below 30%. Moving it above that range raises speed toward 1000 at full travel; pulling the lever below idle means zero speed in either direction.
5. To change direction, return the lever to idle, flip its ENG switch, and wait for the lever to arm before raising it. If you flip the switch while moving, the sketch requests zero speed and waits for idle before applying the new direction. Direction and speed commands are sent at most once every 100 ms across both trains.

The console prints both throttle positions and ENG states on the first valid report after connecting, and whenever a rounded percentage or switch state changes. Use `quadrant` to see these readings and the arming status. You can check the switches with track power off; if ENG shows `unknown`, the Quadrant cannot arm. Logging runs independently of CAN and continues after `quadrant off`, which disables train control but leaves the USB host running.

The Quadrant never turns on track power. Unplugging it or entering `quadrant off` requests zero speed for armed locos while CAN is available. Reconnecting requires returning both levers to idle. The serial `stop`, `reset`, `listen`, and `active` commands turn off Quadrant control; use `quadrant on` again to resume. Use `stop` for track power-off, and cut track power at the box if CAN is unavailable. Avoid sending other speed commands to these two locos while the Quadrant controls them.

The supported device reports VID `044F`, PID `0407`, with HID report ID 1 and little-endian throttle axes in bytes 3–4 and 5–6. The switch positions come from HID Button usages 3 and 4, using the bit offsets from the device's report descriptor.

#### TCA Quadrant button reference

The button numbering below follows the [TCA Quadrant Airbus Edition user manual](https://ts.thrustmaster.com/download/accessories/Manuals/TCA_Quadrant/TCA_Quadrant_Airbus_Edition_user_manual.pdf), page 4 ("Mapping for the 16 buttons and 2 axes"). Keep this table as the physical-control lookup when adding future button mappings. The firmware should resolve usages from the HID report descriptor rather than assume fixed byte offsets; currently it reads usages 3 and 4.

| HID button usage | Physical control | Current mapping |
|---:|---|---|
| 1 | Left engine lever end button | Unmapped |
| 2 | Right engine lever end button | Unmapped |
| 3 | ENG 1 master switch | mfx SID 1 direction: ON forward, OFF reverse |
| 4 | ENG 2 master switch | mfx SID 2 direction: ON forward, OFF reverse |
| 5 | Square button left of the engine-mode knob | Unmapped |
| 6 | Square button right of the engine-mode knob | Unmapped |
| 7 | Engine-mode knob, CRANK position | Unmapped |
| 8 | Engine-mode knob, IGN/START position | Unmapped |
| 9–12 | Left throttle lever detent markers | Not physical buttons; do not map as controls |
| 13–16 | Right throttle lever detent markers | Not physical buttons; do not map as controls |

### Reading the log

```text
1250 RX EXT 00310741 DLC=8 DATA 12 34 56 78 01 00 00 10 | P=0 CMD=18 ping R=1 HASH=0741
```

The first field is milliseconds since ESP32 boot (when the frame was logged, not a hardware timestamp). The monitor uses an accept-all filter: it logs frames from **all** nodes on this bus, with ID, DLC, and data. For extended data frames it also displays the Märklin priority (`P`), command, response bit (`R`), and hash, even for command codes it does not recognize. Standard and remote frames are logged without Märklin decoding. The monitor cannot see box-internal or track-only events, and it is not a lossless analyzer: `WARN CAN RX overrun` reports dropped frames when reception outruns the serial output.

### References

- [Märklin 60114 product and manual](https://www.marklin.com/products/details/article/60114)
- [MS2 socket pinout](https://www.skrauss.de/modellbahn/canbus_stecker.html) and [Gleisbox CAN wiring example](https://mobatron.4lima.de/2022/05/esp8266-und-ms2)
- [TI SN65HVD230 datasheet](https://www.ti.com/lit/ds/symlink/sn65hvd230.pdf)
