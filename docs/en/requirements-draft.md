> English translation of [../requirements-draft.md](../requirements-draft.md). The Japanese version is authoritative.

# Requirements Draft — “Patrol by Address” Drone for Non-Engineers

> A **working draft** to be finalized by the team. It is expected to be expanded and revised at the meeting.
> See [design-decisions.md](../design-decisions.md) for the background behind these decisions.

## Required Features (MVP: Without These, There Is No Demo)

| No | Layer | Feature | Description | Notes |
|---|---|---|---|---|
| M1 | ① | Address-to-coordinate conversion | Convert an address/place name to latitude and longitude (geocoding) | Assumes a free service such as Nominatim |
| M2 | ① | Automatic patrol-route generation | Generate a default-size perimeter (square) mission from the center coordinates | The existing square generation in `mission_basic` serves as the foundation |
| M3 | ② | Mission assembly | Create a command sequence of takeoff → each waypoint → return (RTL) | Constructed with dronekit `Command` |
| M4 | ② | Upload & execute | Send to SITL and begin flight in **AUTO mode** | The complete arm → AUTO sequence |
| M5 | ③ | Safety monitoring during flight | Monitor attitude/altitude/armed state and detect deviations | **Implementation form requires design** (see below and design-decisions D7/unresolved items) |
| M6 | All | End-to-end demonstration in SITL | Address input → generation → flight → monitoring → log review | Must be reproducible as a demo procedure |

## Additional Features (If Time Permits / Next Phase = Roadmap)

| No | Layer | Feature | Description | Priority |
|---|---|---|---|---|
| A1 | ① | Route customization | Adjust size/altitude/number of laps/shape (square or circle) numerically | Medium |
| A2 | ① | Specify perimeter by tracing a map | Click on a map UI to draw an exact perimeter (Lv2) | Medium |
| A3 | ① | Save and recall routes | Register as “Farmland A” → execute again (same route every time) | Medium |
| A4 | ① | AI natural-language instructions | Interpret “Patrol Farmland A at an altitude of 15 m” | Low |
| A5 | ③ | Automatic actions during anomalies | Monitoring detects an anomaly → automatic RTL/landing, etc. | Low |
| A6 | ③ | Additional monitoring items | Ground speed / battery / GPS fix, etc. | Low |

## What We Will Not Do (Out of Scope for This Iteration)

| No | Item | Reason |
|---|---|---|
| N1 | Real-aircraft flight | SITL is sufficient; safety and time constraints |
| N2 | AI coordinate estimation from screenshots | Screenshots contain no coordinate information and lack sufficient accuracy = safety risk (design-decisions D3) |
| N3 | Map UI, AI instructions, and route customization | First complete the “address → automatic patrol” flow. Move these to future features |
| N4 | Automatic actions during anomalies | High difficulty. This iteration stops at monitoring |
| N5 | Pull Request to upstream | Keep within our own repository; item requiring confirmation |

## Unresolved Items (Confirmation Required)

- **Implementation form of Layer ③ safety monitoring (highest priority)**: For monitoring while flying in AUTO, decide among
  (a) continuous monitoring/failsafe in flight code / (b) patrol + monitoring in a custom mode / (c) a parallel monitoring script.
- Geocoding provider (such as Nominatim) and its terms of use
- How to align the SITL home coordinates with the geocoding result
- Initial values for the default patrol size, altitude, and number of laps
- Submission format (share our own repository URL / PR to a specified repository) = confirm with instructor
- Whether our understanding that no upstream PR is required is correct = confirm with instructor

## Items the Team Must Decide

1. MVP scope (how much of M1–M6 to include in the presentation demo)
2. Implementation form for Layer ③ safety monitoring (which of a/b/c)
3. Initial values for default patrol parameters
4. Role assignments (see `role-assignment-draft.md`; revision is required for the new direction)
5. Schedule and milestones
6. Person responsible for confirming the submission format, and the deadline
