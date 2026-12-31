/** The help window's text. Written for someone who has never read about the AGC. */

export interface HelpTerm {
  readonly term: string;
  readonly text: string;
  readonly href?: string;
  readonly linkLabel?: string;
}

export interface HelpBlock {
  readonly heading?: string;
  readonly paragraphs?: readonly string[];
  readonly terms?: readonly HelpTerm[];
}

export interface HelpSection {
  readonly id: string;
  readonly title: string;
  readonly blocks: readonly HelpBlock[];
}

export const HELP_SECTIONS: readonly HelpSection[] = [
  {
    id: "about",
    title: "What this is",
    blocks: [
      {
        paragraphs: [
          "Perilune is a simulator of Apollo 11 with the lid off. You see the spacecraft fly, and next to it you see the computer that is flying it.",
          "Two simulations run side by side. One is the physical world: gravity, engines, fuel, and the way the vehicle turns and moves. The other is the Apollo Guidance Computer, or AGC, emulated one instruction at a time.",
          "The two are connected only the way the real hardware was. The computer reads sensors and switches, and sends signals to engines and thrusters. It is never told where the spacecraft really is, so it can be wrong, and it can run out of time.",
          "Perilune flies the entire 195-hour Apollo 11 mission in one continuous flight, from Pad 39A to Tranquility Base, back up to dock with Columbia in lunar orbit, and home to splashdown in the Pacific. Eagle rides folded inside the Saturn V from liftoff, fuel stays with each stage across the whole mission, and each leg carries directly into the next.",
          "The name comes from perilune, the lowest point of an orbit around the Moon. That is where Eagle began its landing.",
        ],
      },
      {
        heading: "How real is it?",
        paragraphs: [
          "The computer's instructions, memory layout, and timing follow the original machine. The flight programs running on it were written for this project in the AGC's own language. They are modeled on the originals, but they are not the 1969 code.",
          "During Saturn V launch and the burn that sends the spacecraft to the Moon, both real flight computers run side by side. IBM's Instrument Unit computer (the LVDC) steers the rocket and sequences staging, while Columbia's emulated AGC monitors from its own guidance platform in P11 and P15. In MANUAL, the AGC takes over as backup: immediately during launch, and for the Moon-departure burn if P15 is running. Once the third stage separates, the AGC flies the rest of the mission.",
        ],
      },
    ],
  },
  {
    id: "learning",
    title: "Finding your way",
    blocks: [
      {
        heading: "Explanations on everything",
        paragraphs: [
          "Point at almost any readout, lamp or button and wait a moment. On a touch screen, press and hold it instead. A note appears with four parts:",
        ],
        terms: [
          { term: "WHAT", text: "What the thing is." },
          { term: "READ", text: "How to read it or use it." },
          {
            term: "NOW",
            text: "Its value at this moment. It keeps updating while the note is open.",
          },
          { term: "MEANS", text: "What that value tells you, in words." },
        ],
      },
      {
        heading: "Mission Whiteboards & Learning Studio (LEARN)",
        paragraphs: [
          "Click LEARN in the top bar (or LEARN · WHITEBOARDS inside MENU on a phone) to open four live-synced mission whiteboards: Mission & Stack, AGC & Info Flow, Orbits & Rendezvous, and Reentry Corridor. The last three also include interactive labs for the 1202 alarm and autopilot, rendezvous phasing, and the reentry corridor.",
          "In Mission & Stack, trace the route with the slider, compare rocket stages, and drag the aim point ahead of the Moon. The green dot tracks your flight. Sync to Live returns the slider to the flight, and Follow Live changes chapters as the mission advances.",
        ],
      },
      {
        heading: "A good first ten minutes",
        paragraphs: [
          "FULL MISSION starts on Pad 39A and flies all five legs from liftoff to splashdown near USS Hornet. Leave AUTO speed on to fast-forward through the long coasts (up to 4,096×) while slowing down for staging, burns, landing, and entry. The LAUNCH, CISLUNAR, DESCENT, ASCENT, and RETURN buttons highlight your current leg and let you jump straight to any checkpoint.",
          "When you want to explore specific moments, jump to LUNAR DOI to watch Eagle undock and unfold its legs, pick 1202 ALARM to see the computer overload and recover, launch off the Moon from LIFTOFF or TPI RNDZ to dock with Columbia, ride the heat shield from ENTRY EI through blackout and parachutes, or start at HOVER, switch to MANUAL, and try to land it yourself.",
        ],
      },
    ],
  },
  {
    id: "missions",
    title: "The continuous flight & checkpoints",
    blocks: [
      {
        heading: "FULL MISSION & CHECKPOINTS",
        paragraphs: [
          "Apollo 11 runs as one continuous 195-hour flight across five legs. Every leg tab (LAUNCH, CISLUNAR, DESCENT, ASCENT, RETURN) and preset button jumps straight to a key moment, and the mission continues forward from there.",
        ],
      },
      {
        heading: "LAUNCH",
        paragraphs: [
          "16 July 1969. The Saturn V leaves Pad 39A in Florida and reaches Earth parking orbit in a little under twelve minutes, carrying Columbia and a folded Eagle inside the third-stage adapter. Each stage burns until empty and drops away until the third stage reaches Earth orbit.",
          "Pad 39A is modeled in 3D with its hold-down clamps, umbilical tower swing arms, flame trench, and surrounding Kennedy Space Center landmarks, including the Vehicle Assembly Building, Launch Control Center, Crawler-Transporter, and Pad 39B down the coast.",
        ],
        terms: [
          {
            term: "FULL MISSION",
            text: "The full 195-hour flight from Pad 39A to Tranquility Base, lunar orbit docking, and Pacific Ocean splashdown.",
          },
          {
            term: "MAX-Q",
            text: "The moment the air pushes hardest on the rocket. It is going fast, but the air is still thick.",
          },
          { term: "S-IC SEP", text: "The huge first stage finishes and falls away." },
          { term: "S-II BURN", text: "The second stage pushes on, almost out of the atmosphere." },
          {
            term: "ORBIT INS",
            text: "The third stage adds the last of the speed. The engine stops once the vehicle is fast enough to keep falling around the Earth.",
          },
        ],
      },
      {
        heading: "CISLUNAR",
        paragraphs: [
          "The trip from the Earth to the Moon. The rocket's third stage fires once more to leave Earth orbit using the propellant left after launch. Columbia then turns around, docks with Eagle and pulls it free. About three days of coasting follow (with a midcourse trim), a far-side burn (LOI-1) captures them into lunar orbit followed by LOI-2 circularization, and Eagle undocks, unfolds its landing legs, and fires DOI to drop toward the surface.",
        ],
        terms: [
          {
            term: "TLI",
            text: "Trans-Lunar Injection, the burn that sends the spacecraft to the Moon. TLI FULL starts ten seconds before it, and TLI BURN as the engine lights.",
          },
          {
            term: "TD&E",
            text: "Transposition, Docking and Extraction: turning around to collect Eagle from the top of the rocket.",
          },
          {
            term: "COAST",
            text: "Falling toward the Moon with the engines off, turning slowly so the Sun heats every side evenly.",
          },
          {
            term: "LOI-1 & LOI-2",
            text: "Lunar Orbit Insertion. LOI-1 fires behind the Moon to capture into elliptical lunar orbit, and LOI-2 circularizes the orbit near 110 km ahead of undocking.",
          },
          {
            term: "LUNAR DOI",
            text: "Jump-in checkpoint in 110 km lunar orbit: watch Eagle undock from Columbia and lock its four landing legs. Ten minutes later its own computer flies the Descent Orbit Insertion burn that the crew keyed in, and Powered Descent follows.",
          },
        ],
      },
      {
        heading: "DESCENT",
        paragraphs: [
          "20 July 1969. Eagle, the lunar module, starts about 15 km up and some 480 km from its landing site. It is moving far too fast to land, so most of the next twelve minutes is one long braking burn.",
        ],
        terms: [
          {
            term: "PDI FULL",
            text: "The whole landing. PDI is Powered Descent Initiation, when the engine lights.",
          },
          {
            term: "1202 ALARM",
            text: "Just before the famous alarm, when the computer had more work than time.",
          },
          {
            term: "HIGH GATE",
            text: "About 2.3 km up. Eagle tips upright and the crew see the landing site for the first time.",
          },
          { term: "LOW GATE", text: "About 150 m up, passing a boulder field on the way in." },
          { term: "HOVER", text: "The last half minute or so before touchdown." },
        ],
      },
      {
        heading: "ASCENT",
        paragraphs: [
          "21 July 1969. Explosive bolts separate Eagle's upper cabin from its lower landing stage on Tranquility Base, and the fixed-thrust ascent engine climbs into lunar orbit under program P12. Eagle then tracks Columbia with its rendezvous radar (P20) and flies a sequence of thruster burns (P32–P35 and P41) to catch up, before the crew brakes and docks by hand.",
        ],
        terms: [
          {
            term: "ASCENT FULL",
            text: "Starts on Tranquility Base waiting for Columbia to pass overhead, then flies liftoff, rendezvous, and docking.",
          },
          {
            term: "LIFTOFF",
            text: "Eagle's upper stage separates from the landing legs and fires its ascent engine into lunar orbit.",
          },
          {
            term: "CSI BURN",
            text: "First catch-up burn at the top of Eagle's orbit, setting up a lower path that steadily closes on Columbia.",
          },
          {
            term: "TPI RNDZ",
            text: "Terminal Phase Initiation: when Columbia rises 26.6° above Eagle's horizon, Eagle fires onto an intercept path.",
          },
          {
            term: "DOCKING",
            text: "Final braking and nose-to-nose thruster maneuvers to dock with Columbia in 110 km lunar orbit.",
          },
        ],
      },
      {
        heading: "RETURN",
        paragraphs: [
          "22–24 July 1969. Once the crew and lunar samples are aboard Columbia, Eagle's ascent stage is cast off and the service module engine fires behind the Moon to head home (Trans-Earth Injection). After a 60-hour coast and a small course trim, Columbia drops the service module about 14 minutes before hitting the upper atmosphere. The capsule turns its heat shield forward, banks with its thrusters to steer lift through radio blackout, and drops under parachutes to splash down near USS Hornet.",
        ],
        terms: [
          {
            term: "TEI FULL",
            text: "Starts in 110 km lunar orbit before Eagle is released and the return burn fires behind the Moon.",
          },
          {
            term: "TEC COAST",
            text: "The 60-hour coast back toward Earth, including the midcourse trim onto the narrow entry corridor (up to 4,096× speed).",
          },
          {
            term: "SM JETT",
            text: "Service module separation about 14 minutes before atmospheric entry, exposing the capsule's heat shield.",
          },
          {
            term: "ENTRY EI",
            text: "Entry Interface at 400,000 ft (122 km) and 11 km/s: banking maneuvers to manage heat and G-load (peaking near 6.5 G) through radio blackout.",
          },
          {
            term: "CHUTES",
            text: "Drogue chutes open at 24,000 ft, three main parachutes follow at 10,000 ft, and Columbia splashes down in the Pacific near USS Hornet.",
          },
        ],
      },
    ],
  },
  {
    id: "view",
    title: "The 3D view",
    blocks: [
      {
        paragraphs: [
          "The middle of the screen is the flight itself. Drag to look around. Scroll or pinch to zoom.",
          "The camera buttons jump between useful views: following the vehicle (CHASE), looking out the crew's window, watching from the ground (including Pad 39A), and pulling out to the 1:1 System MAP (Earth, Moon, and spacecraft at true scale, zoomable out to 3,500,000 km). The available cameras adapt to each mission leg.",
          "During deep-space coasts and fast parking orbits (32× and above), Perilune automatically switches out to the 1:1 System MAP, then returns to CHASE for burns, docking, landing, ascent, and entry. Press M or click any camera button to override at any time. In System MAP, use the bottom-left SYS | EARTH | SHIP | MOON bar (or press Tab) to focus a body or return to CHASE.",
          "The scale bar shows how long the drawn line would be in real life at the current zoom.",
          "LAYERS turns drawn extras on and off, such as the path flown, the path predicted, speed arrows, and engine plumes.",
          "GFX opens the 3D Rendering & Shaders panel, where you can switch between ULTRA (ALL ON) and CLASSIC (WIREFRAME), or toggle each of the 8 visual effects individually.",
        ],
      },
      {
        heading: "Messages from Mission Control",
        paragraphs: [
          "The ground tracks the spacecraft, works out each engine burn and radios up the numbers. A list of numbers for one burn is called a PAD. The crew copies it down and keys it into the computer. Some data goes straight into a computer by radio instead, which is called an uplink.",
          "Open MESSAGES (MSGS on a phone) to read what has arrived. The message to act on is at the top, with the time left and every key to press, in order. A notice tells you when a new one comes in.",
          "You see a message only once it has reached the spacecraft. Radio takes over a second to come from the Moon, and none gets through while the Moon is in the way. When the time for a burn has gone, the message says so, and Mission Control does not repeat it. Data sent straight into a computer are marked as taken only once the computer has them, or not taken if the computer was busy.",
          "Mission Control sends the liftoff PAD and Columbia's position for leaving the Moon; once in orbit, Eagle's own computer works out the rendezvous burns from the radar.",
        ],
      },
      {
        heading: "Radio calls",
        paragraphs: [
          "FULL MISSION opens at T−16 seconds on Pad 39A. NASA public affairs officer Jack King (PAO) calls the countdown and liftoff. Keep the speed at 1× to hear the count. At other speeds, the numbers follow the pad clock in captions.",
          "Flight events trigger the crew and Mission Control recordings. The strip shows subtitles even when muted. SIM marks written dialogue.",
        ],
      },
    ],
  },
  {
    id: "graphics",
    title: "3D rendering & shaders (GFX)",
    blocks: [
      {
        heading: "Switch between Ultra and Classic",
        paragraphs: [
          "Open GFX in the top bar (or GRAPHICS ENGINE inside MORE / MENU on a phone) to compare Perilune's 8 WebGL2 lighting, atmosphere, shadow, and plume effects against the plain wireframe look.",
          "Click CLASSIC (WIREFRAME) to turn all 8 off at once, or ULTRA (ALL ON) to turn them back on. Your choices are saved automatically in your browser.",
        ],
        terms: [
          {
            term: "LIT SURFACES",
            text: "Adds shaded hulls, soft rim lighting, and low-angle sunlight across the spacecraft, Earth, and Moon.",
          },
          {
            term: "DYNAMIC LIGHT",
            text: "Casts live light onto the hull and pad from engine plumes, reentry plasma, and surface bounce.",
          },
          {
            term: "ATMOSPHERE",
            text: "Adds Earth's blue atmospheric limb, sunset glow along the day-night edge, and faint Earthshine on the Moon.",
          },
          {
            term: "RAY SHADOWS",
            text: "Casts eclipse shadows from Earth and the Moon, plus low-sun crater shadows across Tranquility Base.",
          },
          {
            term: "VOLUMETRIC FX",
            text: "Renders layered atmospheric rocket plumes, wide vacuum nozzle glow, and the reentry bow shock.",
          },
          {
            term: "SILHOUETTES",
            text: "Draws ink outlines along curved hulls, nozzles, parachutes, and globes.",
          },
          {
            term: "SURFACE FX",
            text: "Draws terrain contour lines along with Pad 39A flame-trench wash, lunar landing dust below 30 m, and splashdown ripples.",
          },
          {
            term: "HDR BLOOM",
            text: "Adds filmic tone mapping and soft glow around bright plumes, sunlight, and reentry plasma.",
          },
        ],
      },
    ],
  },
  {
    id: "stats",
    title: "The summary bar",
    blocks: [
      {
        paragraphs: [
          "The bar above the 3D view answers the first questions anyone asks: how fast, how high, how far, and how much fuel. These are the simulator's true values, not the computer's estimate.",
        ],
        terms: [
          {
            term: "VEL",
            text: "Speed over the ground, or past the Earth or Moon on the way between them. V↓ is the up-and-down part, and is negative when descending. V→ is the sideways part.",
          },
          {
            term: "ALT",
            text: "Height. Above sea level during launch and Pacific reentry, above the terrain below during lunar landing, and above whichever body (Earth or Moon) dominates during cislunar/return spaceflight.",
          },
          { term: "DNR", text: "Launch only: how far the rocket has traveled from the pad." },
          {
            term: "MOON, DOCK, PERI",
            text: "Trip to the Moon only: the distance to the Moon, the gap left while docking, or how close to the Moon the present path will pass.",
          },
          { term: "TGT", text: "Landing only: how far away the landing site is, and which way." },
          {
            term: "RNG / CLS",
            text: "Lunar Ascent & Rendezvous only: slant range and closing rate to CSM-107 Columbia tracked by the Rendezvous Radar.",
          },
          {
            term: "ERTH / HRNT / G-LD / SINK",
            text: "Return only: distance to Earth during coast (ERTH), distance to USS Hornet (HRNT), deceleration G-load (G-LD), heat-shield temperature and radio blackout, Mach number, and parachute sink rate (SINK).",
          },
          {
            term: "THR",
            text: "Engine thrust. TWR compares it with the vehicle's weight: above 1, a vehicle pointing straight up can climb. VGO, on cislunar and return burns, is the change of speed the burn still has to make.",
          },
          {
            term: "FUEL / RCS",
            text: "Propellant left in the current stage, plus the ΔV it can still produce. After Service Module separation during Return, this switches to Columbia's 12-jet RCS reserve.",
          },
          {
            term: "ORB",
            text: "The orbit you would be in if the engine stopped now. Ap is its highest point, Pe its lowest. If Pe is below the surface, you are coming down.",
          },
        ],
      },
    ],
  },
  {
    id: "time",
    title: "Time controls",
    blocks: [
      {
        terms: [
          { term: "PLAY / PAUSE", text: "Freezes the computer and the spacecraft together." },
          {
            term: "Speed",
            text: "Runs the flight slower or faster than real life. Multi-day Translunar and Transearth Coasts can run up to 4,096×, and the surface stay and lunar rendezvous orbits up to 1,024×, clamping automatically near Entry Interface and major burns.",
          },
          {
            term: "AUTO speed",
            text: "Hurries through the quiet stretches (up to 4,096× across deep space and 1,024× in lunar orbit and on the surface) and slows back down to 1×–16× before staging, burns, alarms, docking, landing, Entry Interface, and splashdown.",
          },
          {
            term: "STEP 1 CYC",
            text: "Runs exactly one computer instruction. Pause first, then watch the AGC panel. On a phone this is 1 INSTRUCTION in the menu.",
          },
          {
            term: "STEP FRM",
            text: "Moves everything on by a sixtieth of a second. On a phone this is 1 FRAME in the menu.",
          },
          { term: "RESET", text: "Goes back to the start of the chosen starting point." },
          {
            term: "GET and MET",
            text: "Two clocks. GET, Ground Elapsed Time, counts from the launch from Earth. MET counts from the start of this part of the flight.",
          },
        ],
      },
    ],
  },
  {
    id: "dsky",
    title: "The DSKY",
    blocks: [
      {
        paragraphs: [
          "The DSKY (say “diss-key”) is the display and keyboard the astronauts used to talk to the computer. There was no screen of text, only numbers, so they used a code of verbs and nouns.",
          "A verb is what to do and a noun is what to do it to. Verb 06 means “show me” and noun 62 picks a set of launch numbers, so V06 N62 is “show me the launch numbers”. The answer appears in the three rows of digits.",
        ],
        terms: [
          { term: "PROG", text: "The program that is running, meaning the phase of flight." },
          { term: "VERB / NOUN", text: "The current action and its subject." },
          { term: "R1, R2, R3", text: "Three numbers. What they mean depends on the noun." },
          {
            term: "COMP ACTY",
            text: "Flickers while the computer is busy. A steady light means it has little time to spare.",
          },
          { term: "ENTR", text: "Finishes what you typed, like Enter." },
          { term: "PRO", text: "“Proceed”: yes, go ahead." },
          { term: "KEY REL", text: "Gives the display back to the program that wants it." },
          { term: "RSET", text: "Clears the warning lamps." },
        ],
      },
      {
        heading: "Shortcut buttons (MANUAL mode)",
        paragraphs: [
          "Switch the top bar to MANUAL to reveal shortcut buttons beneath the keypad. Verb/Noun shortcuts type the 7-key commands for you, KEY REL sends a single key-release press, and during Lunar Descent RR OVERLOAD makes the Rendezvous Radar steal computer time so you can trigger a live 1202 or 1201 alarm.",
        ],
      },
      {
        heading: "Programs, Verbs & Nouns by leg",
        terms: [
          {
            term: "P11 / P15",
            text: "CMC Colossus Launch & TLI Monitor while IBM LVDC steers Saturn V (and CMC BACKUP in MANUAL, for TLI only with P15 running).",
          },
          {
            term: "P20 / P30 / P40",
            text: "P20 runs CMC hand-controller TD&E docking or LGC Rendezvous Radar tracking; P30 targets keyed main-engine burns (MCC-2, LOI-1, LOI-2, DOI, TEI, MCC-5); P40 fires them.",
          },
          {
            term: "P63 – P68 (Descent)",
            text: "Luminary Powered Descent: P63 Braking, P64 Approach, P65 Auto Land, P66 Manual ROD, P68 Touchdown.",
          },
          {
            term: "P12 / P32 – P35 / P41 (Ascent)",
            text: "Luminary Lunar Ascent (P12) and Coelliptic Rendezvous: P32 CSI, P33 CDH, P34 26.6° TPI, P35 midcourse corrections (TPM), with P20 radar tracking and P41 executing each RCS burn. The crew flies braking & docking by hand.",
          },
          {
            term: "P61 – P67 (Return)",
            text: "Colossus Atmospheric Entry: P61 Prep, P62 SM Jettison (~14 min before EI), P63 400,000 ft Entry Init, P64 Lifting Entry Guidance, P67 Final Phase.",
          },
          {
            term: "V25 / V42 / V99",
            text: "PAD-entry and burn Verbs: V25 loads R1–R3 data from Mission Control PADs; V42 torques the CMC IMU platform by the N93 angles; V99 asks PROCEED to enable engine ignition.",
          },
          {
            term: "N40 / N62 / N68",
            text: "N40 burn monitor (TIG/TGO, Vgo, accumulated ΔV); N62 velocity monitor (Launch: Vi, Hdot & Alt; Cislunar/Return: Speed, Alt & Moon Range); N68 lunar landing slant range, TGO & speed.",
          },
          {
            term: "N54 / N64 / N67 / N76 / N81",
            text: "N54 range, rate & elevation of Columbia; N64 Approach LPD or Entry G-load/Vi/range; N67 Final Phase Range-to-go to Hornet (km), Alt (0.1 km) & Speed (m/s); N76 P12 lunar ascent monitor; N81 burn ΔV load (CMC) or next rendezvous burn (LGC).",
          },
          {
            term: "N11 / N22 / N33 / N37 / N65 / N74 / N93 / N95",
            text: "PAD-entry & timing Nouns: N11 CSI time; N22 burn/separation gimbal angles; N33 ignition or liftoff time; N37 TPI time; N65 computer clock (h/min/s); N74 P12/P41 ignition countdown & Vgo; N93 IMU platform torquing angles; N95 injection velocity-to-be-gained (ft/s).",
          },
        ],
      },
    ],
  },
  {
    id: "alarm",
    title: "The 1202 alarm",
    blocks: [
      {
        paragraphs: [
          "Minutes before landing, Eagle's computer reported alarm 1202. It meant: I have been given more jobs than I have room for.",
          "The cause was a radar that was not needed for the landing. Its electronics kept interrupting the computer, stealing a slice of its time. Jobs that should have finished were still waiting when new ones arrived.",
          "The computer was built for this. It dropped everything, restarted, and picked up only the important work: steering and the engine. That is why the landing could go on.",
          "Nothing here is scripted to show an alarm. The radar steals time from the emulated computer, and its software runs out of room by itself. Watch CORE SETS and EXEC LOAD climb in the AGC panel, then RESTARTS go up by one.",
        ],
      },
    ],
  },
  {
    id: "attitude",
    title: "The 8-ball and the stick",
    blocks: [
      {
        heading: "The 8-ball",
        paragraphs: [
          "The FDAI, nicknamed the 8-ball, shows which way the spacecraft is pointing. It does the job of the artificial horizon in an airplane.",
          "The numbers beside it show the angles, how far off the computer thinks they are, and how fast the vehicle is turning.",
          "GIMBAL LOCK is a warning that the vehicle has turned to an angle where the guidance platform could lose track of direction.",
        ],
      },
      {
        heading: "AUTO and MANUAL",
        paragraphs: [
          "In AUTO, the flight computer flies while a scripted crew presses the DSKY keys. It keys in the numbers that Mission Control sends, starts the programs, calls up displays and answers alarms. If a message never arrives, the crew has nothing to key in and the burn is not made. The stick on screen moves to show what the autopilot is doing.",
          'In MANUAL, the scripted crew stops and both the stick and the DSKY keys are yours. Nobody enters the next burn or throws crew switches unless you do: open MESSAGES and follow the keys shown there. If you switch back to AUTO while off-program or rotating faster than 10°/s, Perilune logs "AUTO RESUMED OUT OF ALIGNMENT" in the event log and continues without resetting.',
          "The mode switch below the stick says how much the computer does. At PGNS AUTO it turns the ship itself. At ATT HOLD it holds the angle you leave it at. At MANUAL you fire the thrusters yourself. Choosing MANUAL at the top of the page moves this switch away from PGNS AUTO, and Eagle's computer will not light the descent engine until you set it back. MESSAGES reminds you and has a button for it.",
          "During docking and rendezvous in MANUAL, hold the 6-way translation buttons (FWD, AFT, X+, X−, Y+, Y−) to nudge the ship with thrusters (during Cislunar TD&E, select P20 first so Columbia's computer accepts hand-controller translation). Crew separation and arming switches appear beside them when needed. The red ENG STOP button latches in and cuts off every burn until you click RELEASE STOP.",
          "Drag the stick or use the keyboard to fly by hand. What MANUAL controls depends on the leg:",
        ],
        terms: [
          {
            term: "Launch & TLI",
            text: "Hands steering from the rocket's own computer to Columbia's (CMC BACKUP). For TLI, it takes over only if P15 is running.",
          },
          {
            term: "Lunar Descent",
            text: "Unless the switch is at PGNS AUTO, you fly P66 rate-of-descent with ±1 ft/s clicks while the computer throttles the engine.",
          },
          {
            term: "Lunar Ascent",
            text: "The ascent engine has fixed thrust and cannot be throttled. Steer with the 16-jet RCS, or cut the engine with ENG STOP.",
          },
          {
            term: "Earth Reentry",
            text: "After Service Module separation there is no main engine. Use A/D (or left/right stick) to roll Columbia's lifting bank angle with the 12-jet RCS to steer range and peak G-load.",
          },
        ],
      },
      {
        heading: "Physics lab",
        paragraphs: [
          "Below the stick, the physics lab switches real-world complications on and off, such as fuel sloshing in the tanks or noise on the radar. Turn one off to see how much difference it makes.",
        ],
      },
    ],
  },
  {
    id: "agc",
    title: "Inside the computer",
    blocks: [
      {
        paragraphs: [
          "The AGC CORE panel shows the working parts of the computer. It ran about 85,000 basic steps a second and had 2,048 words of memory it could change. A present-day phone is millions of times faster.",
          "Most values are in octal, counting with the digits 0 to 7, because that is how AGC engineers wrote them.",
        ],
        terms: [
          {
            term: "CPU registers",
            text: "The handful of numbers the processor is working on. A holds the current result. Z holds the address of the next instruction.",
          },
          {
            term: "Executive",
            text: "The part that decides which job runs next. The most important job always goes first.",
          },
          {
            term: "CORE SETS and VACS",
            text: "The limited slots a job needs in order to run. Run out and you get a program alarm.",
          },
          {
            term: "Waitlist",
            text: "Short tasks booked to run at an exact time, like an alarm clock.",
          },
          {
            term: "Instruction trace",
            text: "The latest instructions, one per row, with the routine each belongs to.",
          },
          {
            term: "Channels",
            text: "The wires to the outside world. Each small light is one signal, such as “fire this thruster”.",
          },
        ],
      },
    ],
  },
  {
    id: "guidance",
    title: "Guidance and vehicle",
    blocks: [
      {
        heading: "GUIDANCE",
        paragraphs: [
          "DAP is the Digital Autopilot, the part of the software that keeps the vehicle pointing the right way. The three square phase-plane plots show angle error across and angular rate up; whenever the dot crosses a switching line, the autopilot fires thrusters or gimbals to push it back.",
          "Below the plots, the guidance panel adapts to each leg: Saturn V launch guidance during ascent, landing guidance and the four-beam radar during descent, rendezvous radar and catch-up burns during lunar ascent, and entry corridor and bank-angle guidance during return.",
        ],
      },
      {
        heading: "VEHICLE",
        paragraphs: [
          "This is the physical truth: mass, center of gravity, engines, thruster firings, and the hardware active on the current leg, from Saturn V staging and docking to Eagle's landing legs, ascent separation, and Columbia's heat shield, radio blackout, and parachutes.",
          "At the bottom of every vehicle view, the Continuous Mission panel tracks your progress across all five legs, the fuel remaining in every tank, and the event log.",
        ],
      },
    ],
  },
  {
    id: "keys",
    title: "Keyboard and sound",
    blocks: [
      {
        terms: [
          { term: "Space", text: "Play or pause." },
          { term: ". (period)", text: "Run one computer instruction." },
          { term: "1 to 5", text: "Choose a camera." },
          {
            term: "M",
            text: "Switch between close-up CHASE view and the 1:1 System MAP (overrides auto-switching for the current phase).",
          },
          {
            term: "Tab",
            text: "Cycle SYS, EARTH, SHIP, and MOON focus targets while in System MAP view.",
          },
          { term: "[ and ]", text: "Show or hide the left and right panels." },
          { term: "W and S", text: "Pitch, in MANUAL." },
          {
            term: "A and D",
            text: "Roll in MANUAL (and roll CM-107's lifting bank angle during hypersonic reentry).",
          },
          { term: "Q and E", text: "Yaw, in MANUAL." },
        ],
      },
      {
        heading: "Sound",
        paragraphs: [
          "A live adaptive modular synthesizer plays 14 continuous arrangements across the five legs of the mission. Listen for the launch melody in the lunar landing fanfare and again at splashdown. A quieter passage covers the parachute descent.",
          "Thrust, computer alarms, lunar signal loss and reentry blackout change the instruments as you fly. Echoes and reverb carry across transitions. The music dips when a radio recording plays.",
          "Procedural effects include DSKY keys, alarms, engine vibration, staging, radar lock, docking, plasma roar, blackout static, parachutes and splashdown.",
          "Browsers keep a page silent until you click or press something. After that you can toggle music (BGM) and effects (SFX) separately, or mute everything.",
        ],
      },
    ],
  },
  {
    id: "credits",
    title: "Packages & inspiration",
    blocks: [
      {
        heading: "Packages used",
        paragraphs: [
          "Perilune runs entirely in your browser and uses three standalone engines for its learning diagrams and adaptive music:",
        ],
        terms: [
          {
            term: "Volvelle",
            text: "Draws the interactive mission route, changing spacecraft, and experiments in Mission & Stack.",
            href: "https://volvelle.ahara.io",
            linkLabel: "volvelle.ahara.io",
          },
          {
            term: "Arconis",
            text: "Powers the AGC, orbits, and reentry whiteboards in LEARN, including vector diagrams, equations, live telemetry, and walkthrough slides.",
            href: "https://arconis.ahara.io",
            linkLabel: "arconis.ahara.io",
          },
          {
            term: "Voltaflora",
            text: "Plays the 14-state adaptive modular soundtrack in real time via Web Audio and AudioWorklet, shifting with each mission leg and flight event.",
            href: "https://voltaflora.ahara.io",
            linkLabel: "voltaflora.ahara.io",
          },
        ],
      },
      {
        heading: "Inspired by",
        paragraphs: ["Perilune's wireframe look was inspired by:"],
        terms: [
          {
            term: "Chimera",
            text: "Jameson Hodge's physically modeled vocal-tract synthesizer plugin, whose high-contrast vector display inspired Perilune's 3D spacecraft and orbital views.",
            href: "https://www.chimera.audio/",
            linkLabel: "chimera.audio",
          },
        ],
      },
    ],
  },
];
