# Variac Voltage Controller (CC:Tweaked)

Self-tuning voltage controller for a Create: Power Grid variac. Reads output and source
voltage from a `create_target`, drives the wiper through a directional gearshift,
and holds a target output voltage despite source drift. Auto-calibrates, then
controls with a live dashboard on an attached monitor.

## Mods Used

* [CC:Tweaked](https://modrinth.com/mod/cc-tweaked)
* [Create](https://www.curseforge.com/minecraft/mc-mods/create)
* [CC:C Bridge](https://www.curseforge.com/minecraft/mc-mods/cccbridge)
* [Create Aeronautics](https://www.curseforge.com/minecraft/mc-mods/create-aeronautics)
* [Create: Connected](https://www.curseforge.com/minecraft/mc-mods/create-connected)
* [Create: Power Grid](https://www.curseforge.com/minecraft/mc-mods/power-grid)
* [More Red](https://www.curseforge.com/minecraft/mc-mods/more-red)
* [More Red x CC:Tweaked Compat](https://www.curseforge.com/minecraft/mc-mods/more-red-x-cc-tweaked-compat)

## Screenshots

### Setup
![Setup 1](assets/setup.png)
![Setup 2](assets/battery_setup.png)

### UI
![UI 1](assets/settled.png)
![UI 2](assets/settling.png)

## How it works

Position is tracked as the ratio `r = output / source`, which cancels source
fluctuation. Each speed gear (4/8/16 RPM) is calibrated to a linear model
(`dr = k·(d − d0)`); the controller picks a gear by error size - fast when far,
4 RPM with sub-minimum "trim" pulses near target - to settle within ~0.5 V. It
parks on the least-error position and re-engages if drift pushes the measured
output more than 0.7 V off target.

## Files

- `controller.lua` - the full controller: calibration, control loop, and TUI. Run this.
- `calibrate.lua` - standalone calibration (optional; the controller calibrates itself).
- `probe.lua` / `range_detect.lua` - diagnostics for wiring and range checks.

## Wiring (bundled cable on `back`)

- `yellow` raise, `brown` lower (auto-detected if swapped)
- `white` = 4 RPM, `lightBlue` = 8 RPM, `lime` = 16 RPM (clutch off = hold)
- `green` = output relay
- `magenta` = fires when output ≤ 1 V (battery-backup hook)
- `create_target`: line 1 = output V, line 2 = source V, lines 3–5 = battery %

## Usage

1. Run `controller.lua`. With no profile it calibrates automatically (CAL re-runs it).
2. Tap the lock button to **OPEN**, set the target with −5 / −1 / +1 / +5.
3. Tap **PAUSED**. It homes, drives to target, and closes the relay once stable.

Target voltage persists across reboots. RELAY can be toggled manually.