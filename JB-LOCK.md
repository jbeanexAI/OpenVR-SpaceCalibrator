# Space Calibrator jb-lock

A private build of OpenVR Space Calibrator v1.4-bd_-af-r7 (the app only, from tag `v1.4-bd_+af-r7`) with two
additions for a Lighthouse-trackers-plus-other-headset setup:

- **Base-station lock**: undoes Lighthouse universe changes (SteamVR re-levels and re-solves) so the trackers stay
  where they were relative to the headset.
- **Drift-monitor interface**: a local UDP interface through which a separate drift monitor can nudge the calibration.

It keeps using the SteamVR driver installed by the Steam copy (`01spacecalibrator`, IPC protocol version 4), so the
Steam copy has to stay installed. The window title is "OpenVR-SpaceCalibrator (jb-lock)", the version line reads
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

## Building and testing

- CI (`.github/workflows/windows.yml`) builds the app and `tools/lock-replay` with MSBuild on windows-latest, runs the
  tests below, and publishes a `jb-lock-<commit>-r<run>` pre-release.
- `LockReplay --selftest` checks the drift-monitor request handling. `LockReplay <watch.csv> --check` replays a
  Lighthouse watcher recording through the same `BaseStationLock.cpp` the app uses and checks the fixture's
  expectations: `fixtures/synthetic.csv` (generated by `make_synthetic.py`) and `fixtures/relevel-excerpt.csv` (an
  anonymized excerpt of a real recording around a re-level). For a full recording, `--exclude SERIAL` leaves a device
  out of the lock so it can be judged independently, and `--startup T_SAVED T_CURRENT` runs the startup comparison
  between two moments.
- Outside Windows: `clang++ -std=c++14 -fdelayed-template-parsing -I lib tools/lock-replay/LockReplay.cpp
  OpenVR-SpaceCalibrator/BaseStationLock.cpp OpenVR-SpaceCalibrator/DriftCorrection.cpp -o LockReplay` (the vendored
  Eigen 3.3.4 needs delayed template parsing on recent clang).
