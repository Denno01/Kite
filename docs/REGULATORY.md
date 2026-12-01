# EASA / ENAC notes for Kite

**This is engineering guidance, not legal advice.** It comes from one research pass over EASA's Easy Access Rules,
the EASA FAQ and ENAC documents (November 2026). A second, independent fact-check could not be completed. Confirm
every point with the current official texts and with ENAC before flying. Rules are changing (see "Pending changes").

## Where Kite stands

* Kite is a **privately built** UAS (Reg. (EU) 2019/947 Art. 2(16)) of about 1.5 to 2 kg with a camera. It has no
  class label (C0 to C6), so the only Open subcategory available to it is **A3** (UAS.OPEN.040). A1 needs < 250 g; A2
  needs a C2 label.
* EASA's FAQ says a drone under development may be flown as privately built in A3 without an authorisation. Selling or
  transferring units would trigger the product rules of Reg. (EU) 2019/945.
* Automatic operation, where the pilot can intervene at any time, is allowed in the Open category. **Autonomous**
  operation, where the pilot cannot intervene, is not (Art. 2(17), GM1 UAS.OPEN.060(2)(d)). The architecture is built
  around this: AI objectives only run while the pilot's switch allows it, and any stick movement takes over.
* Follow-me derogations (50 m, no VLOS) exist only in A1. In A3 the pilot must keep visual line of sight, and tracking
  a subject is an automatic function bounded by the VLOS distance.

## A3 operating conditions the FBW and the site set-up must respect

| Rule | Value | How Kite handles it |
|---|---|---|
| Max height (UAS.OPEN.010(2)) | 120 m above the closest point of the surface | hard ceiling 120 m, targets kept 5 m below. **Prototype limitation: flat terrain assumed.** |
| VLOS (UAS.OPEN.060(2)(b)) | no fixed distance; depends on size and visibility | `MaxDistanceFromPilot` leash (300 m default; set it per site and pilot) |
| Distance from residential, commercial, industrial, recreational areas (UAS.OPEN.040) | >= 150 m | load those areas as no-fly zones **including the 150 m buffer** (the default scene's village does this) |
| Uninvolved people (AMC1 UAS.OPEN.040(1)) | >= max(30 m, height, 2 s at max speed) | `bystanders` in objectives become dynamic keep-out circles; the pilot's own lookout remains mandatory |
| Involved people (UAS.OPEN.050(7)) | explicitly briefed and consenting | the tracked subject must be an involved person; keep a crew list per shoot |
| Manned traffic (GM1 UAS.OPEN.060(2)(b)) | descend, keep 500 m away | `trafficAvoid` command: abort the shot, descend to 10 m |
| Geographical zones (Art. 15) | check D-Flight before every flight | geofence supports polygon or cylinder zones with floor and ceiling heights; import from D-Flight is still to do |

## Design targets taken from the class requirements (2019/945)

Kite has no class label, but the C1/C2/C5 technical requirements are good targets and are expected by any future
Specific-category authorisation.

| Requirement | Implemented |
|---|---|
| Height limiter, height shown to the pilot | yes (ceiling, telemetry, sandbox HUD) |
| Max speed 19 m/s (C1; also proposed for privately built A3 drones) | yes, absolute cap 18 m/s |
| Low-speed mode, 3 m/s (C2) or 5 m/s (C5/STS-01) | yes, pilot switch, `LowSpeedLimit` |
| Predictable loss-of-link behaviour | yes, for the laptop link, the RC link and both (scenarios S30, S31, S34) |
| Low-battery warning with time to land | yes: the time until the battery forces a landing is estimated from the drain rate and shown to the pilot (warnings at 60 and 30 s); battery low = return home; critical = stop, 10 s countdown in which the pilot can take over and land elsewhere, then land in place; 5 % reserve = land in place |
| Geo-awareness | partial: zones and fence are enforced; no zone-database loader or integrity check yet |
| Remote ID broadcast (Part 6) | not implemented: fit a Part 6 direct-RID add-on module. The FBW already validates the operator registration string |
| Flight termination independent of the flight controller (C5) | **not yet**: the kill switch is handled by the FBW. A real build needs an independent path (receiver channel to a separate cut-off and, for Specific operations, a parachute) |

## Pending changes to watch

* **EASA Opinion 06/2026** (September 2026, awaiting adoption by the Commission). For privately built drones in A3 it
  proposes direct remote ID, max speed below 19 m/s, and refusing take-off when the registration-number consistency
  check fails. It also lowers the registration and RID threshold to 100 g. The FBW already has the speed cap and the
  arming interlock (`RequireOperatorRegistration`, scenario S40). Verify the checksum algorithm against EN 4709-002
  with your real D-Flight number.
* ENAC drafts: Regolamento UAS-IT Edition 2 and the geographical-zones regulation of June 2026 may change zone heights.

## Italy: before the first real flight

1. Register as an operator on **D-Flight** and put the QR code on the airframe. Self-built drones can be defined
   there.
2. Get the ENAC **A1/A3 attestato** (online course and exam). Start the **A2 attestato** early: Italy requires it for
   any Specific-category authorisation.
3. Get **third-party liability insurance** (mandatory in Italy). Check that it explicitly covers a self-built,
   experimental, automated drone.
4. Write the builder's instructions: limits, lost-link behaviour, how to load the operator ID.
5. Fly first at a rural site outside all D-Flight zones, at least 150 m from built-up and recreational areas, with only
   briefed crew, in VLOS, low and slow. Fly manual and stabilised modes before enabling AI objectives. Keep a safety
   pilot on the sticks. Fly only missions that passed in the sandbox for that site. An ENAC-authorised model-aircraft
   club field (Art. 16) may be an option if its authorisation covers this kind of aircraft.
6. Report occurrences to ENAC within 72 h, and accidents or serious incidents to ANSV within 60 min (UAS-IT Art. 25).
   Keep the flight logs.

## When you will need the Specific category

* Shooting near or inside built-up areas, or closer to uninvolved people than A3 allows. **PDRA-S01** is the
  closest fit: controlled ground area, below 5 m/s, termination at least 10 m before the operational-volume limit.
* Beyond visual line of sight: PDRA-S02, PDRA-G01 or SORA 2.5.
* Truly autonomous operation (pilot unable to intervene): SORA-based authorisation.
* Never over assemblies of people without a dedicated risk assessment.

Main sources: EASA Easy Access Rules for UAS (Reg. 2019/947 and 2019/945, AMC/GM), EASA drone FAQ, EASA Opinion
06/2026, ENAC Regolamento UAS-IT (Ed. 1), ENAC Circolare ATM-09A.
