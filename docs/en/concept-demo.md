> English translation of [../concept-demo.md](../concept-demo.md). The Japanese version is authoritative.

# Concept Demo — “Patrol by Address” Drone for Non-Engineers

> This document is not a “finished product specification,” but an explanation of a **demo for aligning expectations before team development begins**.
> Its purpose is for the team to see “what we are building” and establish a shared vision.
> Note: See [design-decisions.md](../design-decisions.md) for the background behind these decisions.

## Purpose of the Demo

- Show the idea in a working form (SITL demo)
- Give every team member a shared picture of what the finished product will look like
- Use the demo as a starting point to identify essential features, missing elements, difficulty, role assignments, and bottlenecks
- Gather additional ideas and concerns at the next meeting

## Background

- Submit a team development demo as the graduation project for Course 3 (Developer Course: Flight Code Track)
- Complex UIs such as Mission Planner present a high barrier to non-engineers
- “Patrolling the perimeter of farmland or a facility along the same route every time” is a recurring patrol need that can be **reused once registered**
- The **understanding of ArduPilot flight code** assessed in Course 3 is demonstrated in Layer ③, the safety mechanism

## Problem We Want to Solve

- Non-engineers cannot plan and execute drone flights without specialized tools
- At the same time, planning and flying on their own involves risks from “oversights caused by inexperience”
- → We need a mechanism that **makes planning easy while the aircraft itself watches over safety**

## Product Overview (Three-Layer Model)

| Layer | Role | How This Product Implements It |
|---|---|---|
| ① Plan | Where and how to fly | **Enter an address → automatically turn the surrounding area into a patrol route** |
| ② Execute | Send the plan to the aircraft and fly | Generate mission → upload → **fly in AUTO mode** |
| ③ Protect | Monitor safety during flight | Monitor attitude, altitude, and armed state (**on the flight-code side**) |

> **In one sentence**: Simply enter an address, and a non-engineer can safely fly a patrol around that area.

## What the Demo Will Show (Scope for This Iteration)

1. Enter an address (or place name)
2. Obtain center coordinates from the address and generate a mission that **automatically patrols the surrounding area at a default size**
3. Upload the mission to ArduCopter in SITL
4. Show the automatic patrol flight in SITL using **AUTO mode**
5. Show that aircraft-side safety monitoring is active during flight (attitude, altitude, etc.)
6. Confirm the complete sequence through logs (tlog / messages)

## What We Will Not Show This Time (Intentionally Excluded / Roadmap)

- Flight with a real aircraft (SITL only)
- Fine-grained patrol-route customization (manual adjustment of size, altitude, and number of laps) → Future
- Drawing an exact perimeter by tracing a map (Lv2 map UI) → Future
- Automatic field-boundary suggestions from an address using AI → Future
- Instructions in natural language (“Patrol Farmland A”) → Future
- Automatic actions during anomalies (automatic RTL/landing) → Future
- A Pull Request to upstream ArduPilot (everything remains within our own repository)

## Clarifying the Positioning

| Perspective | This Demo | Envisioned Final Form of the Graduation Project |
|---|---|---|
| Planning | Address → automatic patrol at a default size | Route customization, map tracing, and AI instructions |
| Safety | Monitoring during flight | Monitoring + automatic actions during anomalies |
| Implementation | Minimal configuration or partial mock | End-to-end implementation of ①–③ |
| Presentation | Internal team alignment | For instructors and evaluators |
