# Toyota TSS-P radar pre-faults ("Radar Temporarily Unavailable")

## Symptom

On TSS-P (pre-TSS2) Toyota cars with openpilot longitudinal control, sunnypilot 2026.003 can show
**"TAKE CONTROL IMMEDIATELY – Radar Temporarily Unavailable"** and disengage for a few seconds at a time, usually at
highway speed. On 2026.002 and earlier the same car didn't do this.

Seen on a 2017-era **Toyota Prius** (`TOYOTA_PRIUS`), and expected on other TSS-P cars that use the same radar
messages (`toyota_adas.dbc`).

## What triggers it

The Toyota radar reports its own health in `STATUS_MSG` (CAN `0x123`, radar bus):

| Signal | Bits (DBC) | Normal |
|---|---|---|
| `RADAR_STATUS` | `20\|2@0+` | `1` |
| `RADAR_PRE_FAULT` | `47\|2@0+` | `0` |

The fault in the logs is the radar sending `RADAR_STATUS = 1, RADAR_PRE_FAULT = 3` for several seconds. (A brief
`RADAR_STATUS = 0` right after start-up is the radar booting and is harmless.)

opendbc's Toyota `radar_interface.py` started checking `STATUS_MSG` in the version that ships with sunnypilot
2026.003. Any non-normal value sets `radarErrors.radarUnavailableTemporary`, and `selfdrived` turns that into the
`radarTempUnavailable` event, which disengages. **Older versions never read `STATUS_MSG`**, so the same pre-faults
were happening before the update but were ignored and the radar points kept being used.

Decoding `0x123` from older drives confirms it: a drive on 2026.002 had a 2.5 s pre-fault that was never shown to the
driver.

## How often, and where

From one car's stored drives (33 drives, 10.8 h; full logs decoded):

- **30 pre-fault episodes**, each about **5–15 s**, only **while engaged at 40–75 mph**. None at city speed.
- **All of them on one stretch of rural highway**, and none in several hours of driving elsewhere.
- **Location matters:** the worst spot faulted on **8 of 13 passes**, in both directions, and a few others repeated.
  But most places faulted only once out of 13–14 passes.
- **Conditions matter too:** the rate varied a lot by day, from 0 to 200 seconds of fault per hour of driving
  on the same road.

### Is it radio interference from towers?

Each fault second was compared with ordinary driving **on the same roads** (so towers aren't flagged just for being
along the route), using the FCC Antenna Structure Registration list (constructed structures only):

| Within 1.5 km of… | Fault seconds | Same-road driving | Ratio |
|---|---|---|---|
| Non-carrier towers (state, utility, wireless ISP) | 56% | 19% | **3.0×** |
| Cell carrier sites | 25% | 20% | 1.3× |
| Broadcast (TV/radio) | 0% | 0% | – |

The strongest single association was a **300-ft guyed tower owned by a regional wireless provider**, next to the
spot that faulted on 8 of 13 passes. Ordinary cell coverage and broadcast transmitters don't line up with the faults.

This is suggestive, not proof: the faults cluster at only about six places, so each figure rests on one or two
spots. One plausible mechanism is point-to-point microwave on non-carrier towers. Some links use the 71–76 GHz
"E-band", right next to the radar's 76–77 GHz band. Road features at those spots (overpasses, sign gantries) and
weather (slush, salt spray on the emblem) can't be ruled out from logs alone. If you see this, note whether your
dashboard also shows a Toyota message such as "Pre-Collision System Unavailable".

### Reproducing the analysis

- Decode `0x123` from `rlog` CAN on the radar bus (`src == 1`) per second, and join it with
  `gpsLocationExternal`, `carState.vEgo` and `selfdriveState.enabled`.
- Group consecutive pre-fault seconds into episodes, then cluster the episodes by location (400 m).
- For each cluster, count how many drives passed within 200 m and how many of them faulted there.
- For towers, compare the share of fault seconds against the share of same-road driving within a given radius.

## The change in this fork

Instead of disengaging, the Toyota radar interface now **drops the radar's points while it reports a pre-fault or
not-ready state**. `radard` then uses the camera's lead estimate (the same path radar-less cars use), and switches
back to radar automatically when the radar recovers. That's safer than simply reverting to the old behavior, which
kept trusting radar data the radar itself flagged as unreliable.

- **Code:** opendbc `opendbc/car/toyota/radar_interface.py` (see this fork's `opendbc_repo` submodule).
- **Tested:** a logged 8 s pre-fault was replayed through the interface. No errors were raised during the fault,
  there were 0 radar points while faulted, normal frames were unchanged, and radar tracking resumed within 0.5 s.
- **Trade-off:** during the pre-fault the car follows with the camera only and shows no alert. The camera judges
  distance and closing speed less precisely, especially for stopped cars far ahead, so stay attentive.
