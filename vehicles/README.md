# Vehicle files, format 2

One JSON file says what a vehicle is and what it can do: an LTV, a satellite, an
aircraft, ground equipment, a hosted payload or an attachment. QS/Mobility and the
LTV Planner read the same file. `vehicle_format_2.schema.json` has every field with
its limits; this page says what they mean. Draft: it may change.

| File | What it is |
| --- | --- |
| `ltv-sim-1.json` | the simulated LTV |
| `cubesat-ref-3u.json` | a made-up 3U cubesat that carries a hosted payload |
| `payload-ref-camera.json` | that payload |

Every value here is simulated, made up or public. A real vehicle's file may hold
export-controlled data and then stays in approved systems.

## Rules

- **Units** are the end of the name: `width_m`, `power_w`, `max_tilt_deg`. Names
  without one, such as `efficiency`, are plain numbers. A percentage ends in `_pct`.
- **Directions:** x forward, y left, z up, from the vehicle's center. Mounting angles
  are roll, pitch, yaw in degrees, turned about the fixed x, then y, then z.
- **Unknown values** are left out. An unknown field is refused, so a typing mistake
  cannot pass.
- **`basis`** says how good each number is: `measured`, `data sheet`, `estimated` or
  `guessed`, with its source. Its keys are dotted places, such as
  `surface.max_tilt_deg`; entries of lists go by their id, except radios, which go by
  number (`radios.0.range_m`). `*` stands for anything. An exact place counts before a
  pattern, and an earlier pattern before a later one.
- **`revision`** goes up with every change, and `changes` says when, who and why. A plan
  names the revision it was made for, and the LTV refuses a plan made for another.

## Parts

| Part | Who has it | What it holds |
| --- | --- | --- |
| `type`, `id`, `name`, `revision`, `handling` | all | `type`: surface, satellite, aircraft, ground_equipment, hosted_payload, attachment |
| `size` | all | outline and mass |
| `mass_properties` | optional | one set for each configuration (stowed, deployed, tanks full) |
| `power`, `radios`, `computers`, `environment`, `defaults` | all, as far as they apply | |
| `surface`, `satellite`, `aircraft` | that type only | |
| `sensor_models`, `sensors` | optional | one specification for each model; each sensor names its model, place and use |
| `items` | all | equipment and what it can be told to do (the plan format's items and actions) |
| `hosted_payloads`, `attachments` | hosts | what it carries, see below |
| `attachment_points` | hosts | where attachments go, with the most mass and power there |
| `isobus` | optional | numbers that match ISO 11783, see below |

**Mass, not weight.** Weight is `mass_kg` times the gravity at the site. `scrub_m` is the
effort of turning on the spot for each newton of weight.

**Inertia** is in kg·m², about the center of mass, along the vehicle's axes. `ixy`, `ixz`
and `iyz` are the terms of the inertia matrix, with the minus sign already in them. Some
programs give them without it. A set that no real object can have is refused.

## Hosted payloads and attachments

Each has a file of its own, with its own computers, sensors, radios and items. The host
lists it with `id`, `file` (a name without a folder; it is beside the host's file),
`revision`, `mount`, `mass_kg`, `power_max_w`, `data` and `commanded_by`. A file that is
missing, for something else, of another revision, heavier or hungrier than the host counts
on is reported on QS/Mobility's payload faults and in its vehicle file window.

## ISOBUS (ISO 11783)

Farm implements describe themselves to a tractor over ISOBUS. An attachment's file can hold
the matching numbers, so that a smart attachment could work on an LTV or on a vehicle on
Earth: `isobus.name` has the parts of its 64-bit ISOBUS name, and `isobus.values` ties a
place in this file to an entry (`ddi`) of the public ISOBUS data dictionary
(https://www.isobus.net). This only leaves room: nothing here talks ISOBUS yet, and the
standard's text is not copied here.

## A new revision

The vehicle has the master copy.

1. Correct a value on the planner's Vehicle tab, or edit the file and raise `revision`.
2. In QS/Mobility open Schedule, then Vehicle file, then "Load a new revision". It checks
   the file and lists every change. A person approves it, while the LTV stands still.
3. Start QS/Mobility again. The console and the route follower then use it. The file is in
   `~/.local/share/qs_mobility/sim.vehicle.json`, with a log beside it.
4. In the planner press "Get it from QS/Mobility", and export plans again.

Files of format 1 still open.

## For programmers

`ltv_path_planner/route/vehicle_file.py` reads and checks both formats, with Python alone.

## License

The files in this folder and `vehicle_file.py` may be used under either license, as you
choose: GPL version 2 or later, or Apache 2.0 (`LICENSES/Apache-2.0.txt`).
