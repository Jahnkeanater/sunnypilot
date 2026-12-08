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

![Signal path: a microwave source disturbs the radar, which sets RADAR_PRE_FAULT=3 in STATUS_MSG 0x123; stock sunnypilot disengages, this fork falls back to the camera](assets/toyota_radar_prefault/signal_path.svg)

### What one episode looks like

Here's a real pre-fault from the logs, replayed through the stock 2026.003 radar interface and through this fork's.
The radar keeps sending a few points while it's flagged, but stock code treats the whole radar as unavailable and
disengages. This fork drops the points, so `radard` follows the camera's lead until the flag clears.

![Timeline of a 7.6 s pre-fault at 66-71 mph: RADAR_PRE_FAULT goes to 3; stock raises an error and disengages, this fork uses no radar points and stays engaged](assets/toyota_radar_prefault/episode_timeline.svg)

## How often, and where

From one car's stored drives (33 drives, 10.8 h; full logs decoded):

- **30 pre-fault episodes**, each about **5–15 s**, only **while engaged at 40–75 mph**. None at city speed.
- **All of them on one stretch of rural highway**, and none in several hours of driving elsewhere.
- **Location matters:** the worst spot faulted on **8 of 13 passes**, in both directions, and a few others repeated.
  But most places faulted only once out of 13–14 passes.
- **Conditions matter too:** the rate varied a lot by day, from about 2 to 200 seconds of fault per hour of driving
  on the same road.

![Share of passes with a pre-fault per place: spot A 8 of 13, spots B and C 3 of 14, the rest 1 to 2 of 13-14](assets/toyota_radar_prefault/spot_repeat_rate.svg)

![Seconds of pre-fault per hour by speed: none below 30 mph, highest at 50-59 and 70-79 mph](assets/toyota_radar_prefault/fault_by_speed.svg)

![Seconds of pre-fault per hour on the affected highway by day, from 2 to 200](assets/toyota_radar_prefault/fault_by_day.svg)

### Is it radio interference from towers?

Each fault second was compared with ordinary driving **on the same roads** (so towers aren't flagged just for being
along the route), using the FCC Antenna Structure Registration list (constructed structures only):

| Within 1.5 km of… | Fault seconds | Same-road driving | Ratio |
|---|---|---|---|
| Non-carrier towers (state, utility, wireless ISP) | 56% | 19% | **3.0×** |
| Cell carrier sites | 25% | 20% | 1.3× |
| Broadcast (TV/radio) | 0% | 0% | – |

![Share of time within 1.5 km of towers: non-carrier 56% of fault seconds vs 19% of driving, cell 25% vs 20%, broadcast 0](assets/toyota_radar_prefault/tower_comparison.svg)

The strongest single association was a **300-ft guyed tower owned by a regional wireless provider**, next to the
spot that faulted on 8 of 13 passes. Ordinary cell coverage and broadcast transmitters don't line up with the faults.

This is suggestive, not proof: the faults cluster at only about six places, so each figure rests on one or two
spots. One plausible mechanism is point-to-point microwave on non-carrier towers. Some links use the 71–76 GHz
"E-band", right next to the radar's 76–77 GHz band. Road features at those spots (overpasses, sign gantries) and
weather (slush, salt spray on the emblem) can't be ruled out from logs alone. If you see this, note whether your
dashboard also shows a Toyota message such as "Pre-Collision System Unavailable".

### A radar speed sign at one of the spots, and what that means for police radar

The driver confirmed that **one of the fault spots on the map is at a radar speed
sign** (a speed limit sign with a radar that measures passing cars). That's a second, independent kind of microwave source at a fault location,
and it points the same way as the tower result: something transmitting near the road, not the road itself.

If speed signs can trigger it, **police speed radar probably can too.** Both use the same bands: K band (24.05–24.25 GHz)
for most speed signs and older police units, and Ka band (33.4–36.0 GHz) for most current police radar. A police
car running radar is a stronger and closer transmitter than most signs, and it moves, which would also fit faults
that show up at a spot on some days and not others.

![Frequency bands: speed signs and police K at 24 GHz, police Ka at 33-36 GHz, E-band links at 71-76 GHz, Toyota radar at 76-77 GHz](assets/toyota_radar_prefault/spectrum.svg)

How much weight to give this:

- **The bands don't overlap.** K and Ka are far below the radar's 76–77 GHz, so the radar shouldn't "see" them
  directly. The plausible paths are a strong nearby transmitter overloading the radar's receiver, or harmonics
  (the 3rd harmonic of K band lands near 72.5 GHz). The radar's self-test may read either as noise or blockage and
  raise `RADAR_PRE_FAULT`. None of this has been measured.
- **One sign at one spot is one data point.** Other repeat spots have no known transmitter, and the tower link
  above is still the stronger statistical signal.
- **A way to test it:** pass a known speed sign (or a radar gun, held by a passenger, aimed at the front of the car
  while stopped) with the car on and look for `RADAR_PRE_FAULT` in `0x123`. Toyota's own "Pre-Collision System
  Unavailable" message on the dash at the same moment would also be telling.

This would affect any TSS-P car, not just ones running openpilot: openpilot only made the radar's existing warning
visible.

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
