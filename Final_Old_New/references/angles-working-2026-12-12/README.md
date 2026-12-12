# Working angle reference — December 12, 2026

The user confirmed that all angles work with this version. These are exact
snapshots of the saved workspace files, not a new control implementation.
The mounted D: copies had matching angle targets, angle-control signs, gains,
and tolerance when this reference was recorded. Full board-file identity was
not established. This confirmation applies to the angles, not all course logic.

## Preserve these settings

| Operation | Mode | Absolute target (degrees) | Wheel-speed cap (rad/s) |
| --- | --- | --- | --- |
| Initial garage entry alignment | angle point | 90 | 1 |
| Turn after entry forward drive | angle point | 175 | 2 |
| Garage traverse exit alignment | angle point | 90 | 2 |

- Entry forward drive: 16.5 cm, speed 2 rad/s.
- Angle tolerance: `HEADING_TOLLERANCE = 3.0` degrees.
- Angle proportional gain: `HEADING_KP = 0.1`.
- Wrapped error: `((target_heading - current_heading + 180) % 360) - 180`.
- Angle motor command: `self.set_targets(turn_speed, -turn_speed)`.
- Blind-drive heading correction in this confirmed version:
  `omega = 0.02 * heading_error`, limited to +/-0.5 rad/s.
- Explicit nonzero requested omega takes precedence over heading holding.
- IMU mode: `0x08`; unit selection: `0x00`; axis mapping: `0x24`, sign: `0x00`.
- IMU tuple: heading in degrees, raw gyro Z converted to rad/s, timestamp in ms.
- Targets use the raw reported heading frame. `course_heading` is not applied
  to the literal garage turn targets.

Do not reverse signs, change targets to conventional round numbers, change the
IMU mode or mapping, or retune these gains merely to match older suggestions.
Use this reference when evaluating subsequent intentional angle changes.
In particular, the working 175-degree target is intentional tuning; do not
silently replace it with 180 degrees.

## Snapshots and SHA-256

| File | SHA-256 |
| --- | --- |
| taskcourse.py | 5037B5F8E479837BA53757A2F251FF1A3C33FF5B547D35F30C7A62D2C19EFA21 |
| taskmaneuver.py | B813F841F05422ED64DC1564EDA3881A64869C43B7F22F8975B10EB01A927246 |
| IMU.py | DBD6F160664A722AEE2152B7733EED34FCFE2560EA3B08ED888C73D25771CF8A |
| taskimu.py | B9B53E4FFB83631C50B15CFD7D0C390565CB03E2162F24C2ED5DB99A83BEF82F |

The snapshots preserve the complete files for comparison. Restore only the
relevant sections if subsequent non-angle course changes must be retained.
