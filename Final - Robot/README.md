# Final - Robot (ME30 Project 5)

A robot that drives along the gantry rail carrying a payload, controlled from a web page over Wi-Fi.

```
Final - Robot/
├── circuit/
│   ├── circuit_diagram.png / .pdf    full Pi + L298N + motors schematic
│   └── make_circuit_diagram.py       regenerates it (reads pins from pi/robot_server.py)
├── analysis/analyze_trials.py        calibration + accuracy + noise report from recorded trials
├── kb2040/code.py                    load cell firmware (CircuitPython), prints readings over USB
└── pi/                               copy this folder to the Pi
    ├── robot_server.py               web server + motor control
    ├── motor_test.py                 wiring check, no web page
    └── robot.service                 optional: start at boot
```

## 1. Wiring

See [circuit/circuit_diagram.png](circuit/circuit_diagram.png). Wire with the motor battery switched off and the Pi unplugged.

| L298N | Pi physical pin | BCM GPIO | Purpose |
|---|---|---|---|
| ENA | 32 | GPIO12 | drive speed (PWM) |
| IN1 | 16 | GPIO23 | drive direction |
| IN2 | 18 | GPIO24 | drive direction |
| IN3 | 36 | GPIO16 | lift direction |
| IN4 | 38 | GPIO20 | lift direction |
| ENB | 22 | GPIO25 | lift speed (PWM) |
| GND (screw terminal) | 34 (GND) | — | **common ground, required** |

- **OUT1 / OUT2 → M1 drive motor**, **OUT3 / OUT4 → M2 lift motor** (Stage 2).
- **+12V terminal** ← battery + (through a switch). **GND terminal** ← battery − *and* Pi pin 34.
- **Pull the ENA and ENB jumpers off** (otherwise speed is stuck at 100 %). **Leave the 5V-EN jumper on.**
- **L298N +5V terminal: leave it empty.** Never connect it to the Pi.
- The Pi is powered only by its USB power bank.
- **KB2040 (load cell board) → any Pi USB-A port with a normal USB cable.** That one cable carries the readings and powers the KB2040. No GPIO wires are needed.

## 2. Connecting to the Pi

| | |
|---|---|
| Hostname / login | `leroy` / user `leroy` |
| Wi-Fi IP (campus) | **10.243.86.182**. This can change; check with `hostname -I` |
| Over the USB-C cable | `ssh leroy@leroy.local` (needs Raspberry Pi's [rpi-usb-gadget Windows driver](https://github.com/raspberrypi/rpi-usb-gadget/releases/latest)) |
| Over Wi-Fi | `ssh leroy@10.243.86.182` · robot page `http://10.243.86.182:8000` |

If the IP changes, log in over USB-C and run:

```bash
hostname -I        # first number is the IP, e.g. 10.5.12.34
hostname           # name for the alternative http://<name>.local address
```

The laptop and the Pi must be on the same Wi-Fi network. If `hostname -I` prints nothing, the Pi isn't on Wi-Fi yet. Run `sudo raspi-config` → System Options → Wireless LAN.

## 3. Copy the code to the Pi

From the laptop (PowerShell), with `<user>` = your Pi login and `<ip>` from step 2:

```powershell
scp -r "Final - Robot/pi" <user>@<ip>:~/robot
```

(No network yet? Paste the files in over serial with `nano ~/robot/robot_server.py` instead.)

## 4. Test the wiring (robot propped up, wheels off the rail)

```bash
cd ~/robot
systemctl --user stop robot     # the boot service holds the GPIO pins; free them first
python3 motor_test.py drive     # forward 1.5 s, then reverse 1.5 s
python3 motor_test.py lift
systemctl --user start robot    # back to web control
```

## 5. Drive from the web page

```bash
python3 robot_server.py
```

It prints the address, e.g. `http://10.5.12.34:8000`. Open that on the laptop or a phone.

- **Hold** Forward / Back (or ← → / A D) to drive. Releasing stops it.
- ↑ ↓ / W S run the lift. **Space**, **Esc** or the red button stop everything at once.
- The speed slider sets the max speed. Starts and stops ramp over 0.4 s so the payload doesn't swing.
- **Watchdog:** if the page loses contact with the Pi for 0.6 s (Wi-Fi drops, tab closed, laptop sleeps), the motors stop on their own. Switching windows or tabs also stops them.
- If "Forward" goes backwards, set `DRIVE_INVERT = True` at the top of `robot_server.py` (or swap the two M1 wires).

To try it on a laptop without a Pi: `pip install gpiozero`, then `python robot_server.py --mock`.

## Load cell graph

1. Connect the amplifier output to KB2040 `A1`, then copy [kb2040/code.py](kb2040/code.py) onto the KB2040's `CIRCUITPY` drive.
2. Plug the KB2040 into a Pi USB port. Within about a second the page's **LOAD CELL** panel says *connected*. It finds the board automatically and reconnects if you unplug it.
3. **Tare** with the hook unloaded. Then hang a known weight, type its grams, and press **Calibrate**. The units switch from mV to g.
4. The graph shows the last 30 s: grey = raw, blue = filtered. "stable" is the KB2040's settled reading. The log shows every `#` message from the board.

To keep a calibration after a reboot, copy the `SAVED_CAL = (...)` line from the log into `code.py`.

The page can only send `t s v h l x f`, `a <g>` and `c <g>`. Anything else, including Ctrl-C, is refused, so the page can't stop the KB2040 program. While the Pi is connected, use the page to send commands rather than a second serial monitor.

## Load cell trials (calibration and noise data)

The page's **Trial** row records 3 s of readings per trial and appends a row to `~/robot/trials.csv` on the Pi. Download it from the **CSV** link. Each row stores the mean and spread of the readings, the KB2040's tare voltage, and whether either motor ran during the trial.

1. **Keep the KB2040 uncalibrated (mV) while collecting.** The analysis then fits the calibration from raw data.
2. **Hang the spring scale from the hook, zero it, and press Tare** with nothing pulling. The scale's own weight is then part of the zero.
3. **For each trial:** pull to a mark, hold it steady, type the scale reading as **ref g**, and press **Record 3 s** (Enter also works).
   - Cover 0-1000 g in 100 g steps.
   - Go up and back down, and repeat the whole sweep 3 times.
4. **For noise trials,** prop the wheels off the rail and hold **Forward** while recording. Add a note such as `motor 60%`.
5. **Analyze** on the laptop: `python "Final - Robot/analysis/analyze_trials.py"`.
   - It downloads the CSV from the Pi and prints a `SAVED_CAL = (...)` line for `code.py`.
   - It also lists each trial's error and checks the weight categories (thresholds 550 g / 850 g).
   - It reports noise per condition, and flags typos or unsettled trials as outliers.
   - It saves a plot as `trials_report.png`.

The robot page also provides a **Fit report** link at `/fit`. It fits the
firmware-compatible quadratic model `weight = a·volts + b·volts²` and displays
MSE, RMSE, MAE, maximum error, R², leave-one-out validation RMSE, coefficients,
and per-weight bias.

After motor-off trials exist for 200 g, 600 g, and 1000 g, the main page
automatically classifies each new filtered load-cell sample every 250 ms as
**LIGHT**, **MEDIUM**, or **HEAVY**. The boundaries are 400 g and 800 g.
Predictions based on a leave-one-out RMSE of 200 g or more are marked
**LOW CONFIDENCE**.

To start a fresh data set, rename or delete `~/robot/trials.csv` on the Pi.

## 6. Run at boot (already set up on leroy)

The server runs as a **per-user systemd service**, so no `sudo` is needed. It starts at power-on and restarts itself if it crashes. It was set up with:

```bash
mkdir -p ~/.config/systemd/user
cp ~/robot/robot.service ~/.config/systemd/user/
loginctl enable-linger $USER          # start user services at boot, without logging in
systemctl --user daemon-reload
systemctl --user enable --now robot
```

Everyday commands (on the Pi):

```bash
systemctl --user status robot          # is it running?
systemctl --user restart robot         # after copying new code to ~/robot
systemctl --user stop robot            # free the GPIO pins, e.g. to run motor_test.py
systemctl --user disable --now robot   # stop starting at boot
```

**Updating the code** from the laptop: `scp "Final - Robot/pi/robot_server.py" leroy@10.243.86.182:robot/`, then `ssh leroy@10.243.86.182 "systemctl --user restart robot"`.

On battery: plug in the power bank, wait about 30 s, then open `http://10.243.86.182:8000`.

## Troubleshooting

| Symptom | Check |
|---|---|
| Page loads, motor doesn't move | Common GND wire; ENA/ENB jumpers removed; battery switch on; L298N power LED on |
| Motor only runs at full speed | ENA jumper still on |
| Motor hums but won't turn | Speed slider too low (DC motors need ~30-40 % to start) |
| Page says NO CONNECTION | Pi IP changed (`hostname -I`), different Wi-Fi network, server not running |
| `Address already in use` / `GPIO busy` | The boot service is already running: `systemctl --user stop robot` |
| Pi reboots when motors start | Pi and motors must have separate supplies, joined only by GND |
| Load cell reading doesn't change with weight | Press hard on the cell's free end with the page open; it should move by hundreds of mV. No movement means an electrical fault: check amp power, excitation (E+/E-) voltage, the signal changing by ~1 mV at S+/S- when pressed, and amp output on A0. Movement only by hand means the load isn't reaching the cell: one end bolted, load on the free end, pulling along the arrow |
| Load cell zero not 0.2-0.5 V | Turn the Vref pot (watch **Volts**), then **Tare** |
