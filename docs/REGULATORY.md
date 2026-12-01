# EASA / ENAC notes for Kite

**This is engineering guidance, not legal advice.** It was rewritten on 1 December 2026 after a second research pass.
Each point says how it was checked:

* **[text]**: read in the regulation text. EUR-Lex itself could not be loaded, so this means the copy of Reg. (EU)
  2019/947 on legislation.gov.uk, taken before the UK amended its own version.
* **[EASA]**: from an EASA page or document (FAQ, Opinion, draft regulation).
* **[secondary]**: from national authorities' or industry sources. Confirm these with ENAC.

Confirm every point with the current official texts, and with ENAC, before flying.

## The most important open question: is the airframe "privately built"?

* A privately built UAS is one assembled or manufactured for the builder's own use, **not including UAS assembled
  from sets of parts placed on the market as a single ready-to-assemble kit** [EASA]. Spain's AESA adds that building
  from **parts or subassemblies sold separately** counts as privately built [secondary].
* Only privately built drones (or class-marked ones) can fly in the Open category. A privately built drone under 25 kg
  flies in **A3** [EASA FAQ 116513; text UAS.OPEN.040(4)].
* A drone without a class label that is **not** privately built, and was placed on the market after 1 January 2024,
  has no Open subcategory available. That would mean the Specific category (an operational authorisation).
* **Consequence for the hardware:** an "all-in-one" development kit such as the Holybro X500 V2 PX4 Development Kit
  may count as a ready-to-assemble kit. Either buy frame, motors, ESCs, flight controller, GNSS and radios as separate
  items, or ask ENAC before buying. You will declare the drone as self-built on D-Flight anyway.

## Where Kite stands

* Kite is meant to be a privately built UAS of about 1.5 to 2 kg with a camera, with no class label. It flies in
  **A3** [text UAS.OPEN.040]. A1 needs < 250 g; A2 needs a C2 label.
* **Automatic, not autonomous.** EASA's FAQ distinguishes the two:
  * automatic drones fly pre-determined routes defined by the operator, and are allowed in all categories;
  * autonomous drones handle unforeseen events without the pilot, and are not allowed in the Open category [EASA FAQ
    116449].

  Kite's AI reacts to the subject in real time, so it must stay on the automatic side. The remote pilot must always be
  able to intervene: the pilot's switch gates AI authority, any stick movement or switch takes over, and the AI can
  neither arm nor take off. The regulation's own test is whether the pilot keeps control, except after a lost link
  [text UAS.OPEN.060(2)].
* **Follow-me** (the drone follows the *remote pilot*, out of VLOS up to 50 m) exists only in A1
  [text UAS.OPEN.020]. Tracking a subject in A3 is an automatic function, flown in VLOS.

## A3 operating conditions and how Kite handles them

| Rule | Value | How Kite handles it |
|---|---|---|
| Max height [text UAS.OPEN.010] | 120 m from the closest point of the surface. The 15 m-above-an-obstacle exception (obstacles over 105 m, at the owner's request) is not used | hard ceiling 120 m, targets kept 5 m below. **Prototype limitation: height is measured from the take-off point (flat terrain assumed)** |
| No uninvolved person endangered [text UAS.OPEN.040(1)] | the pilot must reasonably expect it for the whole flight | pilot's judgement; the planner can't know who is around |
| Distance from residential, commercial, industrial, recreational areas [text UAS.OPEN.040(2)] | >= 150 m horizontally | **map planner**: scenes carry land-use areas, and in *Open A3* the pre-flight check refuses a route within 150 m of them. The default scene's village is also a no-fly zone with the buffer. An isolated farmhouse is not tagged as an "area" (ask ENAC) |
| Uninvolved people passing by [EASA AMC1 UAS.OPEN.040(1)] | at least 30 m and at least the flying height (the "1:1 rule") | `bystanders` in objectives become keep-out circles of max(30 m, height, 2 s at max speed). The 2 s term is our own margin. The pilot's lookout remains mandatory |
| Involved people [text UAS.OPEN.050] | informed of the risks and explicitly agreed to take part | **map planner**: a tracked target (person or vehicle) must be marked *Briefed and agreed*, or the route is refused. Simulated passers-by cannot be marked. Keep a signed crew list per shoot |
| Assemblies of people | never overfly [text UAS.OPEN.020; implied by A3] | pilot's judgement. Mark event areas as no-fly zones in the site |
| VLOS [text UAS.OPEN.060(2)] | keep the drone in sight; observers allowed beside the pilot | `MaxDistanceFromPilot` leash (300 m default: set it to what you can actually see) |
| Manned traffic [EASA FAQ 116468] | give way, keep well away, land if in doubt | `trafficAvoid` command: abort the shot, descend to 10 m |
| Geographical zones [text UAS.OPEN.060(1), Art. 15] | check D-Flight before every flight | the geofence supports polygon and cylinder zones with height bands. Importing from D-Flight is still to do |
| Emergency response areas [text UAS.OPEN.060(2)] | do not fly near or in them | pilot's judgement |
| **Night** [text UAS.OPEN.060(2)] | **a green flashing light on the drone must be on** (all Open-category night flights) | **not fitted.** Fly by day only, or fit a green strobe |
| Moving vehicles [AMC1 UAS.OPEN.060(2)(d), UK CAA copy] | don't fly while driving; from a moving vehicle only if it is slow enough to keep VLOS and control | pilot stands still; subject tracking moves the drone, not the pilot |
| One remote pilot per flight [text UAS.OPEN.050] | the operator designates one remote pilot | the RC holder is the remote pilot. The laptop person (operator) can still command take-off, land, return and forced landing: **write in the procedures that the laptop person acts only at the pilot's instruction** (or gate those commands behind the pilot's switch) |
| Radio spectrum [text UAS.OPEN.050] | use spectrum so as to avoid harmful interference | 915 MHz telemetry radios are not an EU band: use 433 / 868 MHz, Wi-Fi or ELRS 2.4 GHz within EU power limits |
| Personal data | camera drones register their operator [Art. 14]; filming people is processing personal data (GDPR) | consent comes with the involved-person briefing; keep footage only as long as needed |

## Design targets taken from the class requirements (2019/945)

Kite has no class label, but the C1/C2 technical requirements are good targets, and the pending rules (below) make
some of them mandatory for privately built drones.

| Requirement | Implemented |
|---|---|
| Height limiter, height shown to the pilot | yes (ceiling, telemetry, sandbox HUD) |
| Max speed < 19 m/s (C1; **proposed for privately built A3 drones**) | with GNSS: absolute ground-speed cap 18 m/s. **Gap:** in altitude-hold mode without GNSS (25° tilt) nothing caps ground speed; check it against a tailwind |
| Low-speed mode, 3 m/s (C2) | yes, pilot switch, `LowSpeedLimit` |
| Predictable loss-of-link behaviour | yes, for the laptop link, the RC link and both (S30, S31, S34) |
| Low-battery warning with time to land | yes: time to the forced landing estimated from the drain rate (warnings at 60 and 30 s); low = return home; critical = 10 s countdown in which the pilot can take over, then land in place; 5 % = land in place |
| Green flashing light for night (C0 to C3 hardware) | **not yet**: hardware item |
| Geo-awareness | partial: zones and fence are enforced; no D-Flight loader or integrity check yet |
| Direct remote ID (Part 6) | **not yet**: fit a Part 6 module. The FBW already validates the operator registration string and can refuse take-off without it, but `RequireOperatorRegistration` is **off by default** in `FlightControlConfig` (on in the simulator) |
| Flight termination independent of the flight controller | **not yet**: the kill switch is handled by the FBW. A real build needs an independent path (receiver channel to a separate cut-off; a parachute for Specific operations) |

## Pending changes (not yet law)

**EASA Opinion 06/2026** (18 September 2026, publication status "pending") [EASA, draft amending regulation read in
full]. For privately built drones in A3, the draft UAS.OPEN.040(4) requires all of the following:

* a maximum speed **below 19 m/s**;
* a **direct remote identification** function with the operator registration number uploaded (new
  UAS.OPEN.050(9), for 100 g and above);
* **no take-off if the consistency check** of the registration number fails (Part 6 (3)(b) of 2019/945).

These parts would apply **12 months after entry into force**. The draft also:

* makes Member States verify an operator's identity before registering them;
* lowers the registration and remote-ID threshold to 100 g;
* requires a remote-ID add-on on drones over 900 g after 48 months (new Article 20(4));
* adds "national conditions" to geographical zones.

Kite already has the 18 m/s cap and the take-off interlock (scenario S40). Turn the interlock on by default for the
real build, fit a remote-ID module, and check the checksum algorithm against EN 4709-002 with your real D-Flight
number.

**ENAC:** a draft regulation on UAS geographical zones (22 June 2026) and the UAS-IT Edition 2 draft may change zone
rules.

## Italy

* **D-Flight**: register as an operator and put the QR code on the airframe; self-built drones can be declared there.
* **Attestato A1/A3**: ENAC online course and exam. Start the A2 attestato early if you will need Specific operations.
* **Insurance**: third-party liability is mandatory in Italy for any drone. Sources cite UAS-IT art. 27 and a minimum
  of 750,000 SDR [secondary]. Check that the policy covers a self-built, automated, experimental drone.
* **Remote ID**: since 1 January 2024 required in the Specific category (including national standard scenarios).
  Sources say it is not mandatory today for self-built drones in the Open category [secondary]. That changes with the
  pending rules above.
* **Milan**: the city has prohibited and restricted zones (e.g. LI-P182, LI-P259, LI-R9) [secondary], and CityLife is
  residential, commercial and recreational. The CityLife environment is a **Specific-category scenario**: the sandbox
  labels it so and refuses its routes in Open A3.
* Occurrence reporting: to ENAC within 72 h, accidents and serious incidents to ANSV within 60 min (UAS-IT art. 25;
  from the first research pass, not re-checked).

## Before the first real flight

1. Settle the "privately built" question for the airframe (see the top of this document).
2. Register on D-Flight, put the QR code on the drone, get the A1/A3 attestato and insurance.
3. Write the operator's procedures:
   * the RC holder is the single remote pilot;
   * the laptop person acts only on the pilot's instruction;
   * lost-link and low-battery behaviour;
   * the involved-person briefing, with a signed list;
   * fly by day only until a green strobe is fitted.
4. Pick a rural site outside all D-Flight zones, at least 150 m from built-up, commercial, industrial and recreational
   areas, with only briefed crew. Load its zones and land use, and plan in the sandbox with **Category: Open A3**.
5. Fly manual and stabilised modes first, low and slow, with a safety pilot, before enabling AI objectives. Fly only
   missions that passed in the sandbox for that site.

## When you will need the Specific category

* Near or inside built-up areas, or closer to uninvolved people than A3 allows (e.g. CityLife). **PDRA-S01** is the
  closest fit: controlled ground area, below 5 m/s, termination at least 10 m before the edge of the operational volume.
* Beyond visual line of sight: PDRA-S02, PDRA-G01 or SORA.
* A drone that is not privately built and has no class label.
* Truly autonomous operation (pilot unable to intervene): SORA-based authorisation.
* Never over assemblies of people without a dedicated risk assessment.

## Questions for ENAC

1. Does a drone assembled from a manufacturer's development kit count as privately built?
2. Does an isolated inhabited farmhouse count as a "residential area" for the A3 150 m rule?
3. Is a second person at the laptop who can command take-off, land and return compatible with "one remote pilot per
   flight" if they act only at the pilot's instruction?

## Sources

* Reg. (EU) 2019/947 Annex, as of 2 June 2020 (EU text; legislation.gov.uk copy):
  https://legislation.gov.uk/eur/2019/947/annex/part/A/2020-06-02/data.htm
* EASA FAQ 116513, privately built drones: https://www.easa.europa.eu/en/faq/116513
* EASA Open category page (kit exclusion): https://www.easa.europa.eu/en/node/119320
* AESA (Spain), privately built definition: https://www.seguridadaerea.gob.es/en/node/1535
* EASA FAQ 116449, automatic vs autonomous: https://www.easa.europa.eu/en/faq/116449
* EASA FAQ 116468, remote pilot responsibilities: https://www.easa.europa.eu/en/faq/116468
* EASA Opinion 06/2026 and draft amendment to 2019/947:
  https://www.easa.europa.eu/en/document-library/opinions/opinion-no-062026
* UK CAA copies of AMC/GM: green flashing light (GM1 UAS.OPEN.060(2)(g)), 1:1 rule (GM1 UAS.OPEN.040(1)), moving
  vehicles (AMC1 UAS.OPEN.060(2)(d)): https://regulatorylibrary.caa.co.uk/2019-947/
* Luftfartstilsynet (Norway), night operation:
  https://www.luftfartstilsynet.no/en/drones/faq---drones---all/new-eu-regulations/can-i-operate-my-drone-at-night/
* Quadricottero, ENAC on Remote ID: https://www.quadricottero.com/2023/12/enac-conferma-remote-id-obbligatorio.html
* Dronezine, Milan zones and insurance: https://www.dronezine.it/?p=29775, https://www.dronezine.it/faq-droni-250-grammi
* ENAC draft regulation on geographical zones (June 2026):
  https://www.enac.gov.it/app/uploads/2026/06/2026_06_22-Bozza-Reg-Zone-geografiche-UAS.pdf
