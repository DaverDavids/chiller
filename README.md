# chiller

ESP32-C3 Super Mini firmware (Arduino IDE, ESP32 core 3.x) for an emergency wine
chiller made from an ice cream machine. A 4-position switch picks what runs, a
mechanical timer decides whether anything may run, and a web page shows what is
happening and tests each output.

## Switch positions

| Position | Runs |
|---|---|
| 1 Off | nothing (not wired: no other position active means Off) |
| 2 Pump | pump |
| 3 Chiller | compressor and condenser fan |
| 4 Both | pump, compressor and condenser fan |

What happens when the switch moves:

1. **Straight away:** a click, and the lights go to full brightness.
2. **2 seconds later** (`MODE_DELAY_MS`): the outputs change, with a beep. The
   compressor contacts close once the capacitor has charged.

| Lights | Meaning |
|---|---|
| breathing slowly | off |
| steady at full brightness | switch moved, until the mode takes effect with a beep |
| pulsing between 40% and 100% | mode in effect, nothing running yet (also while the timer is off or the capacitor drains) |
| breathing faster | running |
| 3 quick blinks every 10 seconds | compressor fault or pump cutoff |

Both breathing paces are set on the web page. Running is always faster than off.

| Beep | Meaning |
|---|---|
| click | switch moved |
| one long | now on |
| one short | now off |
| two short | cannot run, normally because the timer is off |

## Lockouts

- **Mechanical timer (GPIO4).** Nothing starts while its contact is open. If it
  opens during a run, whatever is already running carries on for 2 minutes so the
  timer can be wound up again. Moving the switch restarts those 2 minutes. This
  never starts a load that is off.
- **Capacitor.** The compressor contacts close only after the capacitor has been
  seen drained (at or below the lower level for a full second) and then charged
  (at or above the upper level). The drain is the rest period between compressor
  runs, so there is no separate timer. A lower drained level makes the rest longer.
  This is for the compressor only. The pump does not wait for the capacitor and
  joins or leaves at any time without disturbing the compressor.
- **Capacitor fault.** If it does not charge within 5 seconds, the compressor is
  stopped and the fault stays until the switch is turned to Off or it is cleared
  on the web page, and for at least 5 seconds. The last fault stays listed under
  Setup and diagnostics until a restart.
- **Slow drain.** Not a fault. The start waits, and the page says so after 10
  seconds.
- **Compressor stop.** Contacts stay closed for at least 5 seconds after a start
  and 5 seconds after a stop is requested. Switching back within that time
  resumes the same run.
- **Condenser fan.** Always on while the compressor is on.
- **Pump current.** A 12 V reading above the cutoff stops the pump on the same
  loop, and it is tried again after 5 clean seconds. The compressor keeps running.
- **Two switch positions at once.** Treated as Off, and reported as a wiring
  problem.

`updateCompressor()` is the only function that writes the charge and compressor
pins. Do not write them anywhere else.

## Web page

Open `http://chiller.local/` or the device IP.

- **Top:** the state in words, and a dial that points the same way as the knob: Off
  up, Pump right, Chiller down, Both left.
- **Outputs:** what is on, with a Test button for each. Tests run one at a time,
  only with the switch at Off, and stop by themselves. The pump and
  compressor tests also need the timer on. The compressor test goes
  through every compressor lockout.
- **Capacitor voltage:** the live voltage and the two levels, saved in flash.
- **Setup and diagnostics:** charge the capacitor (compressor contacts stay open,
  no timer needed) and time how long it takes to drain. Also pump current cutoff,
  light breathing paces, beep pitch, last fault, last
  restart and WiFi.

The page stops asking for updates while it is hidden, and asks less often while
nothing is changing.

## WiFi

- First-boot credentials come from `Secrets.h`. Ones saved from the page replace them.
- After 3 failed tries (about 40 seconds) the device also opens an access point
  named `chiller`. Join it to set up WiFi or open the same controls.
- It never stops retrying the saved network: every 30 seconds while the access
  point is up, or every 5 minutes while a phone is on it, because each try can drop
  the phone. Saving new details tries them at once.
- When the network is back, the access point closes once nobody is on it, or after
  5 minutes.
- WiFi, the web page and updates run in their own task at a lower priority than the
  control loop. A slow or lost connection cannot hold up the lockouts. If the
  control loop itself ever hangs for 5 seconds, the chip restarts with outputs off.

## Wireless updates (OTA)

Pick the `chiller` network port in the Arduino IDE and upload. There is no password;
if the IDE insists on one, type anything. The pump and compressor stop when an
upload starts, and carry on by the normal rules if it fails.

`No response from device` means the board answered but could not connect back to the
computer. Allow `espota.exe` through Windows Firewall, for Private and Public
networks. Each ESP32 core version has its own copy, in
`%LOCALAPPDATA%\Arduino15\packages\esp32\hardware\esp32\<version>\tools\`. Setup
and diagnostics on the web page shows why the last update failed.

## Pin map

| GPIO | Function | At boot |
|---|---|---|
| 0 | ADC, capacitor voltage | input |
| 1 | Capacitor charge output | LOW |
| 2 | ADC, 12 V rail current (pump and fan) | input |
| 3 | Switch position 3, active low | pull-up |
| 4 | Mechanical timer contact, active low | pull-up |
| 5 | Condenser fan | LOW |
| 6 | Compressor | LOW |
| 7 | 12 V enable, pump only | LOW |
| 8 | Buzzer, always driven with a tone and never held at DC | LOW |
| 9 | 5 V enable | HIGH |
| 10 | Switch position 4, active low | pull-up |
| 20 | Switch position 2, active low | pull-up |
| 21 | Red status LEDs, PWM, HIGH = lit | LOW |

Hardware notes:

- **GPIO2, 8 and 9 are strapping pins.** GPIO2 must read HIGH at reset for the
  board to boot, so a current sense output that rests LOW can stop it starting.
  Nothing external may pull GPIO9 LOW at reset.
- GPIO21 is also UART0 TX, so the LEDs may flicker at boot. Use the native USB port
  for serial. Drive the LEDs through a transistor or MOSFET unless it is one small
  LED with a resistor.
- The board photo labels the 5 V output "high is off", but the code holds GPIO9
  HIGH and calls it on. The 5 V test switches the pin LOW for 5 seconds, which
  shows which is right.

## Still to calibrate

- **Capacitor levels** (defaults 0.40 V and 2.42 V) against the real charge curve.
  Displayed volts are indicative, because the C3 ADC is not linear near the rails.
- **Pump current cutoff** (default 0.40 V) is a guess. Run the pump and fan, read
  "Highest seen", and set the cutoff a little above it. Setting 0 turns the cutoff
  off until the next restart, so a normal reading can be taken first.
- The times at the top of `chiller.ino`.

## Files

- `chiller.ino`: the firmware
- `html.h`: the web pages
- `Secrets.h.example`: copy to `Secrets.h` and fill in WiFi credentials
