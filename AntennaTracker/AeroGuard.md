# AeroGuard radar tracking and DataFlash logs

This AntennaTracker extension receives AeroGuard V1.0.2 UART reports using serial protocol 51.
It defaults to the DroneerX6 build and can be selected with the AEROGUARD_RX custom build option.
The implementation and documentation were AI-assisted.

## Setup and reference frames

Use one serial port with protocol 51 and the radar baud rate (921 selects 921600 baud).
AG_AUTO 0 preserves standard tracking. Modes 1 and 2 select north-referenced or radar-referenced
XYZ. Mode 2 requires AG_HEADING. Mode 3 captures the first stable startup yaw as radar +Y,
after AHRS initialisation and two seconds of stable samples. Keep the camera and board aligned
with radar forward and level until the zero message appears. Restart to establish a new zero.

AUTO uses only a unique selected, fresh observation. The camera and board must move together
for the existing attitude controller. A fixed board with independently moving camera needs
a separate feedback implementation. Modes 1–3 do not require geographic GPS/HOME checks.
AHRS health and output safety checks still apply. Position outputs hold their previous command
on missing, stale, ambiguous or invalid observations. STOP disables outputs with SAFE_DISARM_PWM 0.

At most 32 tracks per snapshot are retained. Larger snapshots inhibit pointing and increment
the error counter. CRC and frame structure must pass before updating the snapshot.
Repeated or out-of-order frames from the same radar boot do not refresh its age.
The receiver does not log in or start the radar and does not extrapolate coordinates from velocity.

## Log records

TimeUS is always the flight controller monotonic clock in microseconds.
BootUS, FID, UploadMS and UpdateMS belong to the radar and must not be subtracted from TimeUS.
AGFR, AGTR, AGQL and AGTG share TimeUS for each accepted snapshot. Each observation has one
AGTR, AGQL and AGTG row in wire order. Use TimeUS and ID to join them. IDs may be reused after
a radar reboot, so also inspect BootUS. ID zero is allowed.

| Record | Fields and units | Rate |
| --- | --- | --- |
| AGRX | Bytes received, Frames CRC/structure-valid reports within capacity, Errors rejected frames, LastN last transport count | 1 Hz |
| AGFR | BootUS radar monotonic startup token, FID processing frame number, UploadMS upload time in ms, Start/End scan angles in 0.0001 degrees, Ref 0 north or 1 radar zero, Mode radar waveform, N observation count | Accepted snapshots |
| AGTR | ID uint32, X/Y/Z in cm, VX/VY/VZ in cm/s, UpdateMS radar observation time in ms, Sel 0 unselected or 1 selected | Each observation |
| AGQL | ID, SNR/Echo in 0.01 dB, Points signed cluster count, Type signed vendor class, Life signed vendor life value, Az/El signed beam angles in 0.1 degrees | Each observation |
| AGTG | ID, Horiz horizontal distance in m, Slant spatial distance in m, Speed vector magnitude in m/s, Lag radar upload minus observation time in seconds | Each observation |
| AGHD | Heading captured startup yaw in degrees | Once per controller boot when captured |
| AGST | ID unique selected ID or zero, Age accepted snapshot age in ms, Flags below, Bearing/Pitch in degrees, Dist horizontal distance in m, Heading effective radar zero in degrees, Auto AG_AUTO, Mode controller mode number | 5 Hz |

AGTG adds derived display values without replacing original integer observations.
Lag is -1 when the observation timestamp is missing or later than upload time.
Age is UINT32_MAX before any accepted snapshot. Bearing/Pitch/Dist are NaN when the observation
cannot be used. Heading is NaN while startup reference is unavailable. AGST angles are calculated
before trims, limits and servo control, so they are not measured or applied servo angles.
North-referenced mode ignores Heading.

## AGST flag bits

Bits are independent diagnostics, not an overall ready mask. In particular GPS/HOME is not a
condition. Startup delay is still enforced by the existing output task.

| Bit | Meaning when set |
| --- | --- |
| 0 | Receiver snapshot is valid and younger than 1000 ms |
| 1 | Exactly one observation has a nonzero selection field |
| 2 | Startup reference is ready, or startup reference is not required by this mode |
| 3 | Pointing calculation accepted the selected observation, reference, timestamps and minimum distance |
| 4 | AHRS is healthy |
| 5 | Neither axis is under manual override |
| 6 | Controller is in AUTO |
| 7 | Controller servos are soft-armed |
| 8 | Hardware/software safety permits output |

A selection field other than 1 can set bit 1 but will not pass bit 3.
One nonzero selected ID is meaningful only with bit 1. ID zero alone never proves no target.
Snapshot age continues increasing during missing input, including while STOP is selected.
Observation freshness also includes UploadMS minus UpdateMS and local snapshot age.

Use existing ATT for measured and desired AHRS attitude, RCOU for channel PWM microseconds,
MODE for transitions, and PARM for servo ranges, reversals, trims and mode settings.
Log reception alone does not prove a physical pin waveform, servo movement or pointing accuracy.
SD logger capacity and throughput can limit persisted records; inspect DSF when looking for losses.
Enable LOG_DISARMED for STOP/idle diagnostics.

## Validation

The host test Tools/scripts/test_aeroguard_rx.cpp covers the vendor sample, integer decoding,
CRC/length errors, timeouts, repeated snapshots, target selection, coordinate reference,
capacity and startup heading capture. Build it using g++ with address/undefined sanitizers.
Run `python3 Tools/scripts/test_aeroguard_logs.py <log.BIN>` to validate snapshot joins,
SI distance/speed/lag calculations and validity of status fields in a new log. It requires pymavlink.
SITL validation also checks no-GPS/no-HOME AUTO tracking, one-time zero capture,
observation and derived log joins, stale-input status and PWM bounds.
