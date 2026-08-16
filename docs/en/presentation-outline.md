> English translation of [../presentation-outline.md](../presentation-outline.md). The Japanese version is authoritative.

# Presentation Outline — DIY Patrol Drone (Completely Revised 2026-07-04)

> Outline for the presentation materials. Five-minute and ten-minute versions. This will serve as the foundation to expand upon for the graduation presentation.
> Note: Rewritten from the former “SAFEWATCH Mode” version to match the current product. The spoken script is in speaker-notes.md.

## Five-Minute Version (For Internal Team / Progress Updates)

| # | Slide | Key Point | What to Say (Notes) |
|---|---|---|---|
| 1 | Title | DIY patrol drone: patrol safely by simply entering an address | One-sentence product description (D20) |
| 2 | Three-layer model | ① Plan (simplicity) ② Execute (automation) ③ Protect (flight code = core) | The dual pillars of audience appeal and the core evaluation criterion |
| 3 | Demo | Address → real-data safety checks → SITL flight → logbook | Run it live (demo-script.md) |
| 4 | Inside Layer ③ Protect | Automatic FS/fence configuration + Lua monitoring (verified in SITL) | “Monitor → automatically switch modes” is AP's native design |
| 5 | Next step / discussion | Custom C++ pre-arm / role assignments | Guide the group into the meeting discussion |

## Ten-Minute Version (Graduation Presentation / Detailed Version)

| # | Slide | Key Point | What to Say (Notes) |
|---|---|---|---|
| 1 | Title | Theme name and team name | Hook: “Simply enter an address” |
| 2 | Background / problem | Existing GCSs are complex for non-engineers / plans made by novices risk dangerous oversights | Prior-art research (D11): the features already exist; the unfilled need is “ease of understanding” |
| 3 | Solution idea | Three-layer model | ① Simplicity × ③ The aircraft watches over safety |
| 4 | Demo (1) Planning | Address → map → polygon route → takeoff/landing point | Show what operation feels like for a non-engineer |
| 5 | Demo (2) Safety checks | 11 checks using real data (OSM railways, power lines, and cultural properties / live weather / derived range limit) | The Kyoto Imperial Palace ⚠ example. “This is real data, not decoration” |
| 6 | Demo (3) Flight–logbook | Automatic safety configuration → AUTO flight → AP internal log → flight logbook | Can also show abort → automatic return |
| 7 | Technology: Layer ③ Protect | There is always only one mode → follow the “monitor → switch with set_mode” design / block takeoff with Lua aux-auth / automatically fit the fence | Findings verified against the actual source (D21) |
| 8 | Rationale | Range limit = min(visual line of sight, distance that permits return with battery reserve) × 0.9 / ASCII conversion due to the 50-byte limit, etc. | A design that can answer “why this value?” |
| 9 | Development approach | Walking skeleton / decision log / SITL verification → push | team-process.md. Evidence of team development |
| 10 | Summary / future work | Custom C++ pre-arm, real building-height data, deployment to a real aircraft | Closing and outlook |

## Sources Reused for Each Slide

- Product and decision history → `design-decisions.md` (citing D numbers adds credibility)
- Safety design and threshold rationale → `safety-design.md` (for example, §8 rationale for the range limit)
- Demo procedure → `demo-script.md` / verification evidence → `sitl-test-log.md`
- Organization and development approach → `role-assignment-draft.md` / `team-process.md`
- Spoken script → `speaker-notes.md`

## Notes for Creating the Slides

- Do not cram in too much text (one message per slide)
- **The demo is the star**. The slides support what comes before and after the demo
- Repeatedly emphasize that it “runs on real data” (even a weather ⚠ on the day becomes evidence)
- Be honest about weaknesses: building heights and terrain are mocked (already disclosed), and a real aircraft has not been tested — do not hide these; present them as the “next step”
