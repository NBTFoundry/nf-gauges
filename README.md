<!-- SPDX-License-Identifier: MPL-2.0 -->
<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/assets/logo-dark.svg">
    <img src="docs/assets/logo-light.svg" alt="NBTFoundry" height="44">
  </picture>
</p>

<h1 align="center">Gauges for NBT Manager</h1>

> **Warning: installing or modifying this software can brick your head unit. Recovery may require professional service or replacement, at your expense. Provided AS IS; use at your own risk, subject to applicable law.** [Read the risk and liability disclaimer](DISCLAIMER.md).

<p align="center"><img src="docs/screens/engine.webp" alt="The ENGINE page" width="720"></p>

Live engine gauges on the iDrive screen, read from the car's computers through
its own gateway: no OBD adapter. An application of
[NBT Manager](https://github.com/NBTFoundry/manager) on the
[NBT App SDK](https://github.com/NBTFoundry/sdk), drawn with its UI kit
([LVGL](https://lvgl.io)) in NBT Manager's theme (BMW, MINI, Supra) and
language (English, French, German, Italian, Spanish, Chinese, Japanese). For
BMW NBT EVO (iDrive 6) in F-series cars, and the NBT (its own
package, `gauges-<version>-x86.nbt`; [below](#the-nbt)).

**Status:** test build, not yet run in a car ([car test](docs/car-test.md)).
Never interact with the screen while driving.

Part of [NBTFoundry](https://github.com/NBTFoundry). Not affiliated with or
endorsed by BMW AG or BlackBerry Limited. BMW, iDrive and NBT are trademarks of
BMW AG; QNX is a trademark of BlackBerry Limited.

## Controls

- **Pages:** turn the controller or tilt it; on the touch screen, drag up or
  down, or tap the left or right third.
- **Number keys 1-8** (NBT EVO): iDrive's own, a press runs the driver's favourite
  (NBT Manager 0.57).
- **Reset peaks** (and the torque/power curves): push the controller, or
  hold a finger on the screen.
- **Close:** BACK, or swipe right across the screen.

This package requires bridge 1.25.

**RPM and gear in HUD** is off by default. Select a matching display profile
in Manager under **Settings → Display → HUD / KOMBI** (G30 on a G-series car, also with the 6WB cluster;
6WB needs Manager 0.55.0 or later), then enable the setting while parked.
Gauges supplies current engine speed and gear while its screen is active.
The app's log (`hud:`) says when Manager offers no display.
Missing readings are omitted. Demo mode never feeds the HUD. A route or
a direct cluster writer takes priority. The installation review includes
**send car commands** for the display request. The app receives no raw
cluster access.

## Phone page

In the NBT Manager phone app (Car › Gauges › Phone page), for a passenger:

- the values of the page the car shows, with their highest since the reset;
- **Page on the car**: changes the page on the iDrive screen;
- **Reset peaks**, and where the values come from.

The phone reads it every 2 seconds: a readout, not live gauges. Needs NBT
Manager 0.4.0 or newer; the driver sees "phone screen" before the install.

## Pages

<table>
<tr>
<td width="50%" align="center"><img src="docs/screens/engine.webp" alt="ENGINE page, animated"><br><b>ENGINE</b> (diesels without timing: soot load, else oil; lambda automatically scales to 1–10)</td>
<td width="50%" align="center"><img src="docs/screens/fuel-air.webp" alt="FUEL &amp; AIR page, animated"><br><b>FUEL &amp; AIR</b></td>
</tr>
<tr>
<td align="center"><img src="docs/screens/temperatures.webp" alt="TEMPERATURES page, animated"><br><b>TEMPERATURES</b></td>
<td align="center"><img src="docs/screens/ignition.webp" alt="IGNITION page, animated"><br><b>IGNITION</b></td>
</tr>
<tr>
<td align="center"><img src="docs/screens/dpf.webp" alt="DPF page, animated"><br><b>DPF</b> (diesels, in place of IGNITION)</td>
<td align="center"><img src="docs/screens/transmission.webp" alt="TRANSMISSION page, animated"><br><b>TRANSMISSION</b></td>
</tr>
<tr>
<td align="center"><img src="docs/screens/more.webp" alt="MORE page, animated"><br><b>MORE</b></td>
<td align="center"><img src="docs/screens/connection.webp" alt="CONNECTION page, animated"><br><b>CONNECTION</b></td>
</tr>
</table>

On **TRANSMISSION**, tilt the controller down for the last 60 seconds of
torque and power, or up for the RPM graph. Turning the knob still changes
pages. Gauges remembers the last page and graph mode across restarts.
The RPM graph shows readings in 100 RPM steps, including steady speeds.
The time graph uses paired torque and RPM samples from the current
session and leaves gaps when readings are missing.

## Data

- **DME via the gateway** (HSFZ, UDS, read-only): the standard OBD values
  (`22 F4xx`), the fast ones batched in dynamically defined identifiers
  (`F300` and up; three values each through the MOST tunnel, whose requests
  hold 16 bytes; defined again after a while when the DME drops one); for a
  DME without those identifiers, OBD mode 01
  (`01 PID`, six a request, engine speed, boost and speed every cycle;
  through NBT Manager 0.9.0 or later). Only the PIDs the DME's support
  bitmaps list; of several giving one value, the best that answers. Diesels:
  rail pressure, lambda, injection timing, exhaust gas (TEMPERATURES, in place
  of the catalyst), EGR, NOx (once its sensor is warm) and the DPF when the
  DME has them. A DDE 7 or 8 (known by its diagnostic index) also gives its
  own boost target (`42C8`), DPF inlet temperature (`44EF`), distance since
  the last regeneration (`44BF`) and between them (`44C7`), its engine oil
  temperature (`4517`; `428E` on a DDE 8) when no standard value does, in
  place of iDrive's, and on a DDE 8 the
  third exhaust sensor is the DPF's outlet. That index also says diesel: the
  DPF page and lambda from 1 to 10 without a fuel type (`01 51`) or a filter.
  A DDE with only the narrow lambda (`01 24`) shows **2.00+** when leaner than
  2, where that reply ends, and none while its sensor is cold. A DDE value or
  a definition file's that the DME refuses alone (`22`) is read through the
  defined identifier BMW's own files use (`2C 01 F303`). TEMPERATURES shows the gearbox's
  oil in place of CHARGE AIR when no charge air temperature comes. The four wheel speeds from the DSC (`29`, `DBE4`, as an F36
  gives them) when it answers. From an 8HP gearbox (`18`, `DA27` the
  selector lever, `4423` the shift program, in turn): GEAR shows **M** in
  manual mode, **S** in sport, **D** in drive; without them, S or D from
  iDrive's drive mode. Its oil temperature too (`DA12`): GEARBOX OIL. Anything
  else from definition files. Through NBT
  Manager's diagnostics (bridge 1.26) for the ECUs the package declares (12,
  13, 18, 19, 29). Without a gateway, NBT
  Manager goes through the head unit's MOST tunnel (NBT Manager 0.7.0): an
  ECU it does not reach is left out, the DME's values go on. The CONNECTION
  page and the phone page say which of the two answered.
- **iDrive car data**: rpm, temperatures, torque, speed, acceleration, steering,
  gear, drive mode, the battery's charge, the fuel left (litres) and the
  range. Fills in when the DME is not reachable. With the data source `dme`,
  only what the DME never gives: gear, drive mode, steering, acceleration,
  the battery's charge, fuel and range.
- **Demo**: a simulated drive.

<a id="the-original-nbt"></a>

### The NBT

The same application, built for its Intel CPU: the pages are drawn by the CPU
(that unit's graphics have no shader compiler). It reads the DME and iDrive's
car data the same ways, through NBT Manager. Which of iDrive's car-data
values that unit gives, and whether its gateway answers the head unit, are
not known yet: what does not answer stays empty, CONNECTION says what was
searched, and the status line shows SEARCHING or NO CAR DATA.

## Settings

| Setting | Choices |
| --- | --- |
| Data source | auto, dme (the engine's values from the DME alone), cardata, demo |
| Units | metric, imperial |
| Lambda as | lambda, afr |
| Boost gauge top | 1 to 3 bar |
| Drivetrain | auto (xDrive once the transfer case answers, else asks), rwd, xdrive |
| Debug log | off, on |

## Definition files

CSV files sent to the app's files from the phone add values the standard ones
lack (per-cylinder corrections, wheel speeds, xDrive split, gearbox, DPF...):

```csv
id,label,unit,ecu,did,pos,type,mul,div,add,min,max,rate
corr1,,,12,XXXX,1,s8,0.375,1,0,,
wastegate,Wastegate,%,12,XXXX,3,u16,100,65535,0,0,100,fast
boost_target_abs,,,12,XXXX,1,u16,1,100,0,,
```

- `id`: a built-in value (see `src/channels.cpp`) or a new one for MORE (8 at
  most).
- `ecu` and `did` in hex; `pos` 1-based; `type` u8/s8/u16/s16/u32/s32
  big-endian; value = raw × mul / div + add.
- `rate` (optional, older 12-column files stay valid): `fast` read every
  cycle, `slow` in turn with the others. Empty: a built-in value's own rate,
  `slow` for a new one. Each fast value slows every other one down.
- `boost_target_abs`: BOOST TARGET (relative, as on the boost gauge) from an
  absolute pressure in kPa: the DME's barometric pressure is taken off
  (101.3 kPa until the DME gives one).
- `battery_soc`: BATTERY CHARGE on MORE, after BATTERY: the 12 V battery's
  state of charge in %. iDrive's car data gives it on most cars; a line here
  takes its place.
- `fuel_level` (litres) and `range` (km): FUEL LEVEL and RANGE on MORE,
  after BATTERY CHARGE. iDrive's car data gives them; a line here takes
  their place.
- `wheel_fl`, `wheel_fr`, `wheel_rl`, `wheel_rr`: any of them replaces the
  four built-in wheel speeds (DSC `DBE4`).
- `gear_lever` and `shift_program`: either replaces both built-in gearbox
  values (`DA27`, `4423`). Codes as an 8HP gives them: lever 4-6 (M-, M+,
  M/S gate) or 7 (M), with program 2 or 3 (S, XS) S, with 0 or 8 (XE, STEPTR)
  M; lever 0 or 3 for D.
- `gearbox_temp`: GEARBOX OIL on TRANSMISSION, in place of the built-in one
  (`DA12`).

No BMW files are included: identifiers and scalings are
in each ECU's SGBD (`SG_FUNKTIONEN`), decoded by
[bmw-unified-db](https://github.com/gediz/bmw-unified-db).

## Build

```sh
make -j"$(nproc)" host && make test   # the SDK (with LVGL) is ../sdk
make module vm-test                   # head unit build, run in the SDK's VM
make module vm-test package QNX_CPU=x86 BUILD_DIR=build/x86   # the NBT
make text                             # after editing text/*.txt
make anims                            # docs/screens/*.webp (NBT_THEME, NBT_LANGUAGE)
```

Texts live in `text/<language>.txt`; `make text` regenerates `src/text.*` and
the fonts of their Chinese, Japanese and Korean characters (`src/fonts`, Noto Sans
CJK).

CI and `vX.Y.Z` releases build against the SDK commit in `release/sdk.ref`
(SDK 0.26.0). A release carries `gauges-X.Y.Z.nbt` (NBT EVO) and
`gauges-X.Y.Z-x86.nbt` (the NBT, the same sources).

## License

MPL-2.0; the fonts in `src/fonts` OFL-1.1. Third-party notices (the SDK,
LVGL, Montserrat, Noto Sans CJK) in [legal/NOTICE.txt](legal/NOTICE.txt).
