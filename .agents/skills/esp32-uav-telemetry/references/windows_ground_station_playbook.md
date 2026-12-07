# Windows Ground Station `.exe` Build, Comms & HiDPI GUI Playbook

Proven rules for building fast, zero-dependency (~75 KB), glitch-free Windows Ground Station executables with `.NET Framework 4.x csc.exe`.

---

## 1. Offline Compilation with Built-In `csc.exe` (C# 5.0 Rules)

Windows 10/11 ships with `C:\Windows\Microsoft.NET\Framework64\v4.0.30319\csc.exe` (C# **5.0** compiler). Unlike PyInstaller (80+ MB, slow unpack, Defender false positives, Python 3.14 compatibility risk), `csc.exe` compiles offline in <1 second into a tiny native `.exe`.

### Mandatory C# 5.0 & `build.bat` Glitch Guards
- **NO C# 6+ syntax:** Never use `$""` string interpolation, `?.` null-conditional, `nameof()`, `out var`, `=>` expression bodies, or auto-property initializers. Use `string.Format(CultureInfo.InvariantCulture, ...)` everywhere so decimal separators are always `.` regardless of Windows regional settings.
- **FATAL `FormatException` Trap:** Never put `+` in the alignment slot (`{6,+6:F1}` crashes at runtime with `System.FormatException` on the first telemetry packet!). Put signs strictly in the format section: **`{6,6:+0.0;-0.0;0.0}`**.
- **Batch File `&` Bug:** Never put an unescaped `&` inside `echo` lines in `build.bat` (e.g., `echo Building (NRF24 & GY-271)` executes `GY-271)` as a shell command!). Use `+` or `and`.
- **Locked `.exe` (`error CS0016`):** If the user currently has `UAV_GroundStation.exe` open, `csc.exe` fails with `CS0016: The process cannot access the file because it is being used by another process.` Verify into a scratch `.exe` first, then **ask the user to close their open window** before running `build.bat` — never kill a user's running desktop app without permission.

---

## 2. USB Serial & Wi-Fi Socket Glitches Solved

1. **ESP32 Bootloader Reset on COM Port Open:** On `System.IO.Ports.SerialPort`, **always set `DtrEnable = false; RtsEnable = false;`** before `Open()`. Leaving them enabled toggles the ESP32's auto-reset circuit on CP2102/CH340 boards and resets the Ground Station ESP32 into bootloader mode!
2. **Windows UDP `SO_REUSEADDR` Localhost Hijacking:** If implementing UDP telemetry, **never** set `ReuseAddress = true` on Windows `UdpClient` — two sockets binding the same port on `127.0.0.1` steal each other's packets silently (`RECEIVED=0, ERRORS=0`). Always bind ephemeral port `0` when `IPAddress.IsLoopback(targetIp)` is true, and use `ExclusiveAddressUse = true` on real Wi-Fi interfaces (falling back to port `0` on `SocketException`).
3. **Thread-Safe Crash-Proof CSV/TXT Logging:** Call `TelemetryLogger.WritePacket(pkt)` on the background receiver thread under a `lock` and `Flush()` immediately on every packet so a crash or power loss loses zero received telemetry. Always flush and write the TXT session summary footer inside `OnFormClosing`.

---

## 3. 125%–150% Windows HiDPI & Avionics HUD Layout Rules

Most Windows laptops run at **125% or 150% DPI scaling**, which silently clips fixed-width WinForms controls unless designed properly:

1. **Sharp HiDPI Setup:** Call P/Invoke `SetProcessDPIAware()` in `Program.Main()` and set `AutoScaleMode = AutoScaleMode.None` on `MainForm`, sizing the default window cleanly for 1080p @ 150% (e.g., `1400 × 810`).
2. **Zero-Clipping Toolbars:** Place buttons and sensor health pills inside `FlowLayoutPanel` (`WrapContents = false`) with **`AutoSize = true; AutoSizeMode = AutoSizeMode.GrowAndShrink;`** and compact `Padding` — never hardcode narrow fixed button/pill widths!
3. **Prevent `&` Mnemonic Underlining:** On any WinForms `Label` containing `&` (e.g., `"STREAM & LOG"`), set `UseMnemonic = false` (or use `|`).
4. **Two-Row Chart Headers:** In custom GDI+ `TelemetryChart` controls, draw the chart title on row 1 (`y = 3`) and right-aligned multi-series live legend values on row 2 (`y = 20`, plot starting at `y = 38`) so titles and 3-series legends never collide when narrowed into a side column.
5. **Compact Multi-Axis Sensor Readouts:** Use `36% / 64%` label/value splits and tight slash notation (`+0.01/+0.00/+1.00`) in `Consolas 8.2f` so 3-axis triplets never wrap onto two lines inside right-hand telemetry cards.
6. **Large Square Primary Flight Display (`AttitudeIndicator`):** Center a crisp square PFD (`squareSide = Min(w, h) - 2*pad`), scale fonts/reticle/tapes by `scale = squareSide / 460f`, draw full-bleed sky & ground gradients with perspective ground grid, dashed negative pitch ladder, top magnetic heading compass tape, right scrolling Altitude AGL / VSpeed tape, left G-Load bar, and bottom `ROLL / PITCH / ALT AGL / G-LOAD` HUD strip with generous vertical padding (`stripH = 44f * scale`).

---

## 4. Mandatory Pre-Delivery Verification Gate

Always embed two non-intrusive CLI modes in `Program.cs` (zero impact when double-clicked normally):
1. **`--selftest <outDir>`:** Parses an exact sample JSON frame from `ground_receiver.ino` + an ACK frame, drives `FlightSimulator` + `TelemetryLogger` through all remote commands (`TARE`, `CALIB`, `MAGCAL`, `PA`, `RATE`), and asserts exact CSV column count (e.g. `35`), valid numeric rows, and aligned TXT summary footer (exit `0` on pass).
2. **`--smoke-gui [screenshot.png]`:** Sets `Application.SetUnhandledExceptionMode(UnhandledExceptionMode.ThrowException)`, opens real `MainForm`, runs `FlightSimulator` for ~2 seconds rendering `AttitudeIndicator`, all 4 `TelemetryChart`s, cards, and console, optionally saves `DrawToBitmap(...)` to PNG, and closes cleanly (exit `0`). **Always open and visually inspect the captured PNG** to catch any DPI clipping or overlap before shipping!
