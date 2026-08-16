> English translation of [../ux-flow.md](../ux-flow.md). The Japanese version is authoritative.

# UX Flow — “Patrol by Address” Experience for Non-Engineers

> UX prototype as of 2026-07-04. Polygon perimeter specification, size and altitude adjustment, and takeoff/landing point specification are now implemented.

> First deliverable from the person responsible for ① UI/UX (leader). The flow of “what a non-engineer does on screen” in the demo version.
> See [design-decisions.md](../design-decisions.md) (D4, D14, D15) for the direction.

## Design Principles (For Non-Engineers)

1. **One screen = one primary action** (avoid confusion)
2. **Zero technical terminology** (do not show MAVLink / waypoint / mode on screen)
3. **Present safety as “reassurance,” not a “warning”** (example: “Within range ✓”)

## Demo-Version Experience Flow (Six Steps)

| # | Screen | What Is Visible | User Action | What the System Does Behind the Scenes | Layer |
|---|---|---|---|---|---|
| 1 | Where do you want to patrol? | One input field | Enter an address/place name | Obtain coordinates through geocoding | ① → ② |
| 2 | Confirm the area | Map + automatically drawn patrol area | Press “This is OK” (adjustment is future work) | Generate a default-size patrol route from the center | ① → ② |
| 3 | Safety check | “Checking…” → easy-to-understand results | View the results | Explain plan checks (battery/distance/altitude) in plain language | ③ Pillar 1 (friendly version) |
| 4 | Execute | Large “Execute” button | Press it | Send mission → begin flight in AUTO | ② |
| 5 | In flight | “Patrolling, point 3/4” + “Attitude OK / within range” | Watch | Display in-flight attitude monitoring as reassurance | ③ Pillar 2 (friendly version) |
| 6 | Complete | “Completed” | Finish/view record | Save logs | All |

## Demo Tradeoffs (What We Will Not Do This Time)

- Exact perimeter specification by tracing a map (🅑 Lv2) → Future
- Manual adjustment of route size/altitude/number of laps → Future
- C++ safety monitoring (full-fledged version) → Show the friendly version (Python/telemetry) in the demo
- Keep the screen minimal (CLI/simple display is acceptable). First prioritize “getting the whole system working”

## “Requests to Other Layers” Determined by This Screen Flow

The UX flow serves as the order sheet for ② and ③ (D15):
- To ② plumbing: address → coordinates, square mission generation, upload, AUTO execution, telemetry acquisition
- To ③ safety: pre-takeoff plan checks (Pillar 1), in-flight attitude monitoring (Pillar 2)
