# Space Calibrator jb-lock

A private build of OpenVR Space Calibrator v1.4-bd_-af-r7 (from tag `v1.4-bd_+af-r7`) with three additions for a
Lighthouse-trackers-plus-other-headset setup:

- **Base-station lock**: undoes Lighthouse universe changes (SteamVR re-levels and re-solves) so the trackers stay
  where they were relative to the headset.
- **Drift-monitor interface**: a local UDP interface through which a separate drift monitor can nudge the calibration.
- **Body tracker lead**: reports the Lighthouse body trackers a little ahead in time to match the headset pose that
  ALVR predicts to display time. This one needs this build's SteamVR driver.

The zip holds the app, this build's driver (`driver\01spacecalibrator`) and `spacecal-driver.ps1`. The app also runs on
the Steam copy's driver (same IPC protocol, version 4), just without the body tracker lead, so installing the driver is
optional. The window title is "OpenVR-SpaceCalibrator (jb-lock)", the version line reads
"v1.4-bd_-af-r7 + jb-lock (build)", and the dashboard button is "Space Cal (lock)".

## Base-station lock

Base station poses are exactly constant between Lighthouse universe solves, so any change in them marks an event.
Recordings of a real setup showed that the base stations are a poor guide to what the trackers do at those events:

- Single base stations are refined every few minutes by 1-24 cm and 0.2-4 degrees. Trackers lying still don't move at
  all when that happens (0.0-0.6 mm), so a lock that followed the base stations would add 3-58 mm of error each time.
- At a re-level ("Setting universe tilt" in vrserver.txt) every base station turns by a shared transform and the
  trackers jump too, but by a different rigid transform: at one 0.41 degree re-level, two still controllers jumped
  39-40 mm, while the base stations' shared transform predicted 6-9 mm of movement.
- A universe re-anchor (an 87 degree turn) reached one base station almost 4 minutes before the other three.

So the lock measures the jump on the trackers themselves. When a base station's pose changes, it looks at every
tracked Lighthouse controller and tracker around that moment, predicts each one's pose from its motion just before,
and finds the step in its pose. If at least two thirds of the measurable devices jumped by the same rigid transform,
that transform is undone in the calibration (`calibration = calibration * jump^-1`) and the profile is saved. If two
thirds of them stayed put, nothing changes. Anything in between is logged as inconsistent and left alone. Only when no
device can be measured (all off, or not tracking) does it fall back to the transform shared by the base stations that
moved together; a single base station moving on its own is never treated as a universe change.

The base station poses are saved with the profile (`base_stations` in the registry JSON). When SteamVR starts, the
saved set is compared with the current one, and if most base stations moved by one shared transform of more than
10 cm or 2 degrees (a universe re-anchor between sessions), the calibration is corrected before you notice.

Turn it off with the "Base-station lock" checkbox (on by default). Every event, correction and decision is listed in
the window and appended to `%LOCALAPPDATA%Low\OpenVR-SpaceCalibrator\Logs\jb-lock-events.txt`.

The lock only acts while a one-shot calibration is active (not during calibration, editing, or continuous
calibration), and not when the profile's scale isn't 1.

## Drift-monitor interface

UDP JSON datagrams to `127.0.0.1:9966`; each request gets one reply datagram sent back to the sender's address and
port.

Status:

```
-> {"v":1,"type":"status"}
<- {"v":1,"type":"status","calibrated":true,"calibration_changed_at":1796549904,"auto_correct":true,
    "lock":{"enabled":true,"events":2},"last_correction":null}
```

- `calibrated`: a calibration is active and idle (corrections can be applied).
- `calibration_changed_at`: unix seconds of the last change to the applied calibration (new calibration, edit, lock
  correction, or the end of a drift correction's blend); the app's start time if unknown.
- `lock.events`: corrections the base-station lock applied since the app started.
- `last_correction`: the last accepted drift correction, or null:
  `{"id":7,"state":"blending|applied|cancelled","accepted_at":...,"applied_at":...|null,"rotation":[qw,qx,qy,qz],"translation":[x,y,z],"blend_seconds":2.0,"reason":"..."}`.

Correction:

```
-> {"v":1,"type":"correct","id":7,"rotation":[qw,qx,qy,qz],"translation":[x,y,z],"blend_seconds":2.0,"reason":"text"}
<- {"v":1,"type":"correct","id":7,"accepted":true,"error":null}
```

The transform is a delta in SteamVR's standing universe, pre-multiplied into the calibration (`new = delta * old`),
blended in over `blend_seconds` (optional, default 2, 0-30), then saved with the profile. Translation is in metres,
the rotation a unit quaternion. A correction is rejected, with every reason listed in `error`, when:

- the translation is over 5 cm or the rotation over 3 degrees;
- it arrives within 2 minutes of the last accepted correction;
- no calibration is active;
- "Accept drift-monitor corrections" is unchecked (on by default).

Malformed requests get `accepted: false` and an error (or `{"v":1,"type":"error","error":"..."}` for an unknown type
or version). Every correction, accepted or not, is logged.

## Body tracker lead

ALVR predicts the headset pose to the moment it will be displayed (up to 100 ms ahead) and reports it with no
velocity, while SteamVR reports Lighthouse devices at the present plus its own short prediction. Measured with a
controller held rigidly to the headset, the head ran about 90 ms ahead of every Lighthouse device, so during fast moves
the avatar's body solver sees the head ahead of the hips. The lead pushes the body trackers forward by a set amount.
The Index controllers are never touched: they stay accurate, and they're the reference for the calibration and for the
drift monitor.

The jb-lock driver subtracts the lead from each body tracker pose's `poseTimeOffset`, so SteamVR treats the pose as
that much older and extrapolates it that much further along its velocity. It applies only to Lighthouse generic
trackers (not the headset, controllers, base stations or other drivers' trackers), only to valid, connected, tracking
poses whose velocities are finite and plausible (at most 10 m/s and 40 rad/s), and never more than 150 ms.

There's one lead per group, each 0-150 ms and 0 (off) by default:

- **Waist**: `TrackerRole_Waist`.
- **Feet**: `TrackerRole_LeftFoot` and `TrackerRole_RightFoot` (and the ankle roles).
- **Other trackers**: chest, shoulders, elbows, knees, wrists, and trackers without a SteamVR role.

Trackers set to held in hand, camera, keyboard or disabled get no lead. Roles come from SteamVR's tracker roles
(`steamvr.vrsettings`, section `trackers`, keys like `/devices/htc/vive_trackerLHR-XXXXXXXX`, values like
`TrackerRole_Waist`), which you set in SteamVR Settings > Controllers > Manage Trackers. With no roles set, every
tracker uses "Other trackers". The driver re-reads roles and leads once a second.

The values are stored in SteamVR's settings, section `jb_spacecal`: `tracker_lead_waist_ms`, `tracker_lead_feet_ms` and
`tracker_lead_other_ms`. The app's "Body tracker lead" tab writes them (when you let go of a slider), lists each tracker
with its role and lead, and says whether SteamVR is running the jb-lock driver: the driver records `driver_build`,
`driver_pid` and `driver_status` in the same section when it starts. Steam's driver ignores the section.

Extrapolating further also extrapolates noise and overshoot, so high values can make feet slide or float after a fast
move. Start low, around 30-50 ms, and raise it while watching the avatar.

The lead doesn't reach the base-station lock or the calibration: the driver hands each raw pose to the app before it
changes `poseTimeOffset`, and the app only uses positions and the sample's time stamp.

## Switching from the Steam copy

1. Download the zip from the newest `jb-lock-*` pre-release on
   [github.com/jbeanexAI/OpenVR-SpaceCalibrator/releases](https://github.com/jbeanexAI/OpenVR-SpaceCalibrator/releases)
   and extract it to a folder of your own, e.g. `C:\SpaceCalibrator-jb-lock`. It needs the Visual C++ 2015-2022
   runtime, which SteamVR already installs.
2. Back up the current profile:
   `reg export "HKCU\Software\Classes\Local Settings\Software\OpenVR-SpaceCalibrator" "%USERPROFILE%\spacecal-profile.reg"`
3. Start SteamVR. Close the Steam copy of Space Calibrator if it's running: both use the same dashboard overlay, so
   only one of them can run at a time (the second says "Another instance ... is already running").
4. Stop SteamVR from starting the Steam copy: SteamVR Settings > Startup / Shutdown > Choose Startup Overlay Apps, turn
   off "Space Calibrator". SteamVR starts it through Steam (`steam://launch/3368750/openvroverlay`, app key
   `steam.overlay.3368750`); the switch is stored as `"autolaunch": false` in
   `Steam\config\vrappconfig\steam.overlay.3368750.vrappconfig`.
5. Register this build and make it start with SteamVR: in its folder run `OpenVR-SpaceCalibrator.exe -installmanifest`.
   That adds its `manifest.vrmanifest` (app key `jbeanexai.SpaceCalibratorLock`, shown as "Space Calibrator (jb-lock)")
   to `Steam\config\appconfig.json` and turns autolaunch on. The command ends with exit code -2 even when it worked
   (an upstream quirk); check that "Space Calibrator (jb-lock)" is on in Choose Startup Overlay Apps.
6. Start `OpenVR-SpaceCalibrator.exe` (or restart SteamVR) and check the title and version line. Your existing
   calibration is picked up from the registry. The first time, it saves the current base station poses with it.

## Switching back

1. Quit this build (or SteamVR).
2. SteamVR Settings > Startup / Shutdown > Choose Startup Overlay Apps: turn off "Space Calibrator (jb-lock)" and turn
   "Space Calibrator" back on. To unregister this build completely, run `OpenVR-SpaceCalibrator.exe -removemanifest`
   from its folder while SteamVR is running.
3. The Steam copy reads the same registry profile, so it continues with the latest calibration, including any lock or
   drift corrections (which may have added a small tilt to the transform). It ignores the extra keys and drops them
   the next time it saves. To get back the calibration from before the switch, import the backup from step 2.

## Installing the jb-lock driver

Only needed for the body tracker lead. SteamVR must load exactly one Space Calibrator driver: with two registered it
may load both, each hooking the same pose function, so poses can get transformed twice and the app's raw pose stream
gets mixed up. The jb-lock driver stays inactive if another Space Calibrator driver was loaded before it, and reports a
conflict (shown in the app) if one is loaded after it, but don't rely on that.

Steam's driver is the folder `C:\Program Files (x86)\Steam\steamapps\common\01spacecalibrator`, part of Steam app
3368750, registered as an external driver in `%LOCALAPPDATA%\openvr\openvrpaths.vrpath`; there's no copy in SteamVR's
own `drivers` folder. The Steam app doesn't register it itself, so the Steam client does. The jb-lock driver lives in
its own folder and takes over the registration; Steam's files are left alone, since Steam would restore them anyway.

1. Quit SteamVR.
2. Back up `%LOCALAPPDATA%\openvr\openvrpaths.vrpath` (the script below also makes a dated copy next to it),
   `C:\Program Files (x86)\Steam\config\steamvr.vrsettings`, and the profile (`reg export`, as above).
3. Unblock the downloaded zip (Properties > Unblock), then extract it to a folder that stays put: SteamVR loads the
   driver from `<folder>\driver\01spacecalibrator` every session.
4. Run `powershell -ExecutionPolicy Bypass -File <folder>\spacecal-driver.ps1 -Use jb`. It refuses while SteamVR is
   running, backs up openvrpaths.vrpath, unregisters every other Space Calibrator driver with SteamVR's `vrpathreg`,
   registers this one, and checks that exactly one is left. By hand, the same is:
   ```
   cd "C:\Program Files (x86)\Steam\steamapps\common\SteamVR\bin\win64"
   vrpathreg show
   vrpathreg removedriver "C:\Program Files (x86)\Steam\steamapps\common\01spacecalibrator"
   vrpathreg adddriver "C:\SpaceCalibrator-jb-lock\driver\01spacecalibrator"
   vrpathreg show
   ```
5. Start SteamVR and check that it took: `Steam\logs\vrserver.txt` says
   `Loaded server driver 01spacecalibrator ... from <folder>\driver\01spacecalibrator\...`, the driver's own log
   (`<folder>\driver\01spacecalibrator\bin\win64\space_calibrator_driver.log`) has `... + jb-lock (<build>) loaded`, and
   the app's Body tracker lead tab shows "Applied by the jb-lock driver" in grey rather than a red line.

Either app works with either driver: the Steam app runs on the jb-lock driver, and this app runs on Steam's driver
without the lead.

### If Steam brings its driver back

The Steam client owns the `01spacecalibrator` folder and its registration. Installing, updating, verifying or changing
the beta branch of app 3368750 can restore the folder's files and add it back to `external_drivers` (exactly when
Steam does this doesn't show in its logs). To guard against it:

- In Steam, Space Calibrator > Properties > Updates: choose "Only update this game when I launch it", and keep it out of
  SteamVR's startup overlay apps so it never launches.
- After any Steam update, or whenever the Body tracker lead tab turns red, run `spacecal-driver.ps1` without arguments
  (it only reports) and run it with `-Use jb` again if Steam's driver is listed.
- For good: uninstall the Steam copy, which removes its folder and its registration. Going back then means reinstalling
  it from Steam on the `v1.4-r7` beta branch.

### Going back to Steam's driver

1. Quit SteamVR.
2. Run `powershell -ExecutionPolicy Bypass -File <folder>\spacecal-driver.ps1 -Use steam`, or by hand
   `vrpathreg removedriver "<folder>\driver\01spacecalibrator"` and
   `vrpathreg adddriver "C:\Program Files (x86)\Steam\steamapps\common\01spacecalibrator"`, or put back an
   openvrpaths.vrpath backup.
3. Start SteamVR and check vrserver.txt. The lead stops: Steam's driver ignores the `jb_spacecal` section, so its keys
   can stay.

## Building and testing

- CI (`.github/workflows/windows.yml`) builds the app, the driver (with the `lib/minhook` submodule) and
  `tools/lock-replay` with MSBuild on windows-latest, runs the tests below, and publishes a `jb-lock-<commit>-r<run>`
  pre-release.
- `LockReplay --selftest` checks the drift-monitor request handling and the body tracker lead's pure functions in
  `TrackerLead.h` (role parsing, role keys, which devices qualify, clamping, when the lead is applied), which the driver
  and the app share. `LockReplay <watch.csv> --check` replays a
  Lighthouse watcher recording through the same `BaseStationLock.cpp` the app uses and checks the fixture's
  expectations: `fixtures/synthetic.csv` (generated by `make_synthetic.py`) and `fixtures/relevel-excerpt.csv` (an
  anonymized excerpt of a real recording around a re-level). For a full recording, `--exclude SERIAL` leaves a device
  out of the lock so it can be judged independently, and `--startup T_SAVED T_CURRENT` runs the startup comparison
  between two moments.
- Outside Windows: `clang++ -std=c++14 -fdelayed-template-parsing -I lib tools/lock-replay/LockReplay.cpp
  OpenVR-SpaceCalibrator/BaseStationLock.cpp OpenVR-SpaceCalibrator/DriftCorrection.cpp -o LockReplay` (the vendored
  Eigen 3.3.4 needs delayed template parsing on recent clang).
