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
          "Perilune flies the entire 195-hour Apollo 11 mission continuously from Pad 39A to Tranquility Base, back up to lunar orbit hard dock with CSM-107 Columbia, and all the way home through TEI, atmospheric plasma reentry, and Pacific Ocean splashdown with zero resets. Eagle rides folded inside the Saturn V from liftoff, fuel is carried across every stage, and every transition between Earth launch, Earth–Moon space, the lunar surface, lunar orbit rendezvous, and Pacific reentry is an exact mathematical coordinate handoff.",
          "The name comes from perilune, the lowest point of an orbit around the Moon. That is where Eagle began its landing.",
        ],
      },
      {
        heading: "How real is it?",
        paragraphs: [
          "The computer's instructions, memory layout and timing follow the original machine. The flight programs running on it were written for this project in the AGC's own language. They are modelled on the originals, but they are not the 1969 code.",
          "During Saturn V launch and the S-IVB trans-lunar injection burn, both real flight computers run side by side: IBM's Instrument Unit LVDC (with its own ST-124M inertial platform) steers the rocket and sequences staging, while the emulated Block II CMC monitors on its own IMU in P11/P15. In MANUAL it takes over as CMC BACKUP: at once during the launch, and for the injection burn if P15 is running. Once the S-IVB detaches after TLI, the Block II AGC has 100% primary command for TD&E, translunar coast, LOI-1, the lunar landing, lunar ascent & rendezvous, and TEI, atmospheric reentry & Pacific splashdown.",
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
          "Click LEARN in the top bar (or LEARN · WHITEBOARDS inside MENU on a phone) to open Perilune's Learning Studio with 4 live-synced Mission Whiteboards — Mission & Stack, AGC & Info Flow, Orbits & Rendezvous, and Reentry Corridor — alongside 5 interactive labs (Rocket Equation, Launch Window, AGC Executive / 1202 Alarm, Rendezvous Phasing, and Reentry Corridor).",
          "In Mission & Stack, trace the route with the slider, compare rocket stages and drag the aim point ahead of the Moon. The green dot tracks your flight. Sync to Live returns the slider to the flight, and Follow Live changes chapters as the mission advances.",
        ],
      },
      {
        heading: "A good first ten minutes",
        paragraphs: [
          "By default, FULL MISSION starts on Pad 39A and flies straight through all 195 hours to Tranquility Base, lunar orbit hard dock, and Pacific Ocean splashdown near USS Hornet — let AUTO speed carry you from launch through Earth orbit, TLI, cislunar coast (up to 4,096×), lunar orbit, undocking, touchdown, lunar liftoff, rendezvous, TEI, Transearth Coast, glowing plasma entry, and chutes. The LAUNCH, CISLUNAR, DESCENT, ASCENT, and RETURN buttons track your live leg automatically and double as jump-in checkpoints whenever you want to skip ahead.",
          "Next, jump straight to LUNAR DOI to watch Eagle undock and deploy its landing legs, pick 1202 ALARM to see the computer overload and recover, launch off the Moon from LIFTOFF or TPI RNDZ to dock with Columbia, ride the glowing AVCOAT heat shield from ENTRY EI through S-band blackout and parachutes, or start from HOVER, switch to MANUAL, and try to land it yourself.",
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
          "Apollo 11 runs as one continuous 195-hour flight from Pad 39A to the Sea of Tranquility, back to lunar orbit docking with CSM-107 Columbia, and home to Pacific Ocean splashdown near USS Hornet (CV-12). Every stage tab (LAUNCH, CISLUNAR, DESCENT, ASCENT, RETURN) and preset button lets you jump directly into a key moment for exploration or debugging, and the mission continues seamlessly forward from there.",
        ],
      },
      {
        heading: "LAUNCH",
        paragraphs: [
          "16 July 1969. The Saturn V leaves Pad 39A in Florida and reaches Earth parking orbit in a little under twelve minutes, carrying Columbia and a folded Eagle inside the third-stage adapter. Each stage burns until empty, drops away, and hands off seamlessly to Earth orbit and TLI.",
          "Pad 39A models Kennedy Space Center Launch Complex 39A in 3D: articulated hold-down clamps, Tail Service Masts, all 9 Launch Umbilical Tower (LUT) swing arms and the White Room, the water deluge ring and flame trench, plus the surrounding Vehicle Assembly Building (VAB), Launch Control Center (LCC), Crawler-Transporter, Mobile Service Structure (MSS), cryogenic propellant farms, and Pad 39B down the coast.",
        ],
        terms: [
          {
            term: "FULL MISSION",
            text: "The primary continuous 195-hour flight from KSC Pad 39A to Tranquility Base, lunar orbit docking, TEI, reentry, and Pacific Ocean splashdown with zero resets.",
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
            text: "Falling towards the Moon with the engines off, turning slowly so the Sun heats every side evenly.",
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
          "21 July 1969. Pyrotechnic bolts separate Eagle's Ascent Stage from the left-behind Descent Stage on Tranquility Base, and the fixed-thrust RS-18 Ascent Engine climbs into lunar orbit under Block II LGC Program 12. Eagle then tracks CSM-107 Columbia with its Rendezvous Radar (P20) and flies Coelliptic Rendezvous (P32 CSI → P33 CDH → P34 26.6° TPI → P35 midcourse corrections TPM, with P41 executing each RCS burn) while the crew flies braking and docking by hand to hard-dock in lunar orbit.",
        ],
        terms: [
          {
            term: "ASCENT FULL",
            text: "Starts on Tranquility Base awaiting Columbia's overflight window, then executes staging, P12 ascent, coelliptic rendezvous, and docking.",
          },
          {
            term: "LIFTOFF",
            text: "Pyrotechnic separation and fixed 15.57 kN RS-18 APS ignition off the Descent Stage into lunar orbit.",
          },
          {
            term: "CSI BURN",
            text: "Concentric Sequence Initiation at first apolune to establish the lower coelliptic catch-up corridor below Columbia.",
          },
          {
            term: "TPI RNDZ",
            text: "Terminal Phase Initiation when Columbia rises to 26.6° above Eagle's local horizon, firing the Lambert intercept arc.",
          },
          {
            term: "DOCKING",
            text: "Final braking gates and nose-to-nose RCS closure to hard-dock with CSM-107 Columbia in 110 km lunar orbit.",
          },
        ],
      },
      {
        heading: "RETURN",
        paragraphs: [
          "22–24 July 1969. With crew and lunar samples aboard CSM-107 Columbia, Eagle's Ascent Stage is jettisoned and the AJ10-137 SPS fires behind the Moon for Trans-Earth Injection (TEI). After a 60-hour Transearth Coast and MCC-5 trim, Columbia jettisons the Service Module about 14 minutes before 400,000 ft Entry Interface, rides its ~2,700 K AVCOAT heat shield through S-band plasma blackout under CMC P63–P67 bank-angle lifting control (12-jet CM-RCS), and descends under 2 drogues and 3 Ringsail main chutes to Pacific Ocean splashdown near USS Hornet (CV-12).",
        ],
        terms: [
          {
            term: "TEI FULL",
            text: "Starts in 110 km lunar orbit prior to LM jettison and far-side TEI SPS ignition, flying continuously home to Pacific splashdown.",
          },
          {
            term: "TEC COAST",
            text: "Transearth Coast across Earth–Moon space with MCC-5 midcourse targeting onto the -6.48° Entry Interface corridor (warpable up to 4,096×).",
          },
          {
            term: "SM JETT",
            text: "Service Module separation about 14 minutes before Entry Interface, exposing CM-107's blunt AVCOAT heat shield on 12-jet CM-RCS.",
          },
          {
            term: "ENTRY EI",
            text: "Entry Interface at 400,000 ft (121.92 km) and 11.0 km/s: hypersonic lifting bank reversals, ~6.5 G peak deceleration, ~2,700 K plasma heating, and S-band blackout.",
          },
          {
            term: "CHUTES",
            text: "24,000 ft conical ribbon drogues, 10,000 ft triple 25.4 m Ringsail main parachutes, and ~9 m/s Pacific Ocean splashdown near USS Hornet.",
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
          "The camera buttons jump between useful places: following the vehicle (CHASE), looking out of the crew's window, watching from the ground (including KSC LC-39A with its articulated hold-down clamps, Tail Service Masts, 9 LUT swing arms & White Room, deluge ring, VAB, LCC, Crawler-Transporter, MSS, propellant farms, and Pad 39B), and switching to the KSP-style 1:1 real-scale System MAP (Earth 6,371 km radius, Moon 1,737 km radius, zoomable out to 3,500,000 km). The choices adapt automatically to each mission leg.",
          "During deep-space coasts (Translunar Coast, Transearth Coast) and high-warp parking orbits (32× and above), Perilune automatically pulls out to the 1:1 System MAP and returns smoothly to close-up CHASE for burns, docking, lunar landing/ascent, and reentry. Press M (or click any camera button) to override at any time; in System MAP, use the bottom-left SYS | EARTH | SHIP | MOON strip (or press Tab) to focus any body or jump straight back to CHASE.",
          "The scale bar shows how long the drawn line would be in real life at the current zoom.",
          "LAYERS turns drawn extras on and off, such as the path flown, the path predicted, speed arrows and engine plumes.",
          "GFX opens the 3D Rendering & Shaders panel where you can switch in one click between ULTRA (ALL ON) and CLASSIC (WIREFRAME), or toggle each of the 8 shader upgrades individually.",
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
        heading: "1-click ULTRA / CLASSIC A/B switch",
        paragraphs: [
          "Open GFX in the top bar (or GRAPHICS ENGINE inside MORE / MENU on a phone) to compare Perilune's 8 WebGL2 lighting, atmosphere, shadow, and volumetric shader upgrades against the pure matte-void wireframe look in real time.",
          "Click CLASSIC (WIREFRAME) to turn all 8 GPU upgrades off at once, and ULTRA (ALL ON) to turn all 8 back on. Your choices are saved automatically in your browser.",
        ],
        terms: [
          {
            term: "LIT SURFACES",
            text: "Dark matte analytical normals, Fresnel silhouette rims, and 13.8° grazing solar relief on spacecraft and planetary globes.",
          },
          {
            term: "DYNAMIC LIGHT",
            text: "Real-time spill light cast onto hulls and structures from F-1/J-2/DPS engine plumes, incandescent reentry plasma, and surface bounce.",
          },
          {
            term: "ATMOSPHERE",
            text: "Ray-marched Earth Rayleigh/Mie limb scattering, warm sunset terminator glow, and subtle lunar Earthshine rim.",
          },
          {
            term: "RAY SHADOWS",
            text: "Analytical Sun–Earth/Moon eclipse umbra & penumbra plus grazing-sun lunar crater shadows across Tranquility Base.",
          },
          {
            term: "VOLUMETRIC FX",
            text: "Ray-marched atmospheric Mach-diamond rocket plumes, expanded vacuum nozzle glow, and detached hypersonic reentry bow shock.",
          },
          {
            term: "SILHOUETTES",
            text: "View-dependent GPU outer contour and crease ink edges around curved hulls, engine nozzles, chutes, and globes.",
          },
          {
            term: "SURFACE FX",
            text: "Infinite-resolution shader iso-contours plus Pad 39A flame-trench wash, LM lunar dust spray (<30 m), and Pacific splashdown ripples.",
          },
          {
            term: "HDR BLOOM",
            text: "Full-scene RGBA16F floating-point HDR framebuffer with AgX filmic tone mapping and 4-level Dual-Kawase optical bloom.",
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
          { term: "DNR", text: "Launch only: how far the rocket has travelled from the pad." },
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
            text: "Return & Reentry only: distance to Earth during Transearth Coast (ERTH), surface range to USS Hornet CV-12 (HRNT), sensed atmospheric deceleration G-load (G-LD), AVCOAT heat-shield temperature & comm blackout, Mach number, and chute sink rate (SINK).",
          },
          {
            term: "THR",
            text: "Engine thrust. TWR compares it with the vehicle's weight: above 1, a vehicle pointing straight up can climb. VGO, on cislunar and return burns, is the change of speed the burn still has to make.",
          },
          {
            term: "FUEL / RCS",
            text: "Propellant left in the current stage, plus ΔV it can still produce. After Service Module jettison in Stage 5, this cell switches to CM-107's 12-jet RCS propellant reserve.",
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
          "Switch the top bar to MANUAL to reveal stage-specific shortcut buttons directly beneath the keypad. Verb/Noun macros type paced 7-key Apollo command sequences for you, KEY REL sends a single key-release press, and during Lunar Descent RR OVERLOAD injects Rendezvous Radar cycle-stealing interrupts so you can trigger and observe a live 1202/1201 program alarm.",
        ],
      },
      {
        heading: "5-Stage Programs, Verbs & Nouns Cheat Sheet",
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
          "The FDAI, nicknamed the 8-ball, shows which way the spacecraft is pointing. It does the job of the artificial horizon in an aeroplane.",
          "The numbers beside it show the angles, how far off the computer thinks they are, and how fast the vehicle is turning.",
          "GIMBAL LOCK is a warning that the vehicle has turned to an angle where the guidance platform could lose track of direction.",
        ],
      },
      {
        heading: "AUTO and MANUAL",
        paragraphs: [
          "In AUTO, the flight computer flies while a scripted crew presses the DSKY keys. It keys in the numbers that Mission Control sends, starts the programs, calls up displays and answers alarms. If a message never arrives, the crew has nothing to key in and the burn is not made. The stick on screen moves to show what the autopilot is doing.",
          'In MANUAL, the scripted crew stops and both the stick and the keys are yours. Nobody keys in the next burn or throws crew switches unless you do: open MESSAGES and follow the keys shown there. If you switch back from MANUAL to AUTO while off-program or rotating faster than 10°/s, Perilune logs "AUTO RESUMED OUT OF ALIGNMENT" in the event log and continues forward without resetting.',
          "The mode switch below the stick says how much the computer does. At PGNS AUTO it turns the ship itself. At ATT HOLD it holds the angle you leave it at. At MANUAL you fire the thrusters yourself. Choosing MANUAL at the top of the page moves this switch away from PGNS AUTO, and Eagle's computer will not light the descent engine until you set it back. MESSAGES reminds you and has a button for it.",
          "During docking and rendezvous in MANUAL, hold the 6-way translation buttons (FWD, AFT, X+, X−, Y+, Y−) to translate with RCS jets (during Cislunar TD&E, select P20 first so the CMC accepts hand-controller translation). Crew-thrown separation and arming switches appear alongside them when applicable: CSM/LV SEP and SIVB/LM SEP during TD&E, ABORT STAGE, ENG ARM ASC, and RR POWER during Lunar Ascent, and CM/SM SEP before Earth reentry. The red ENG STOP button latches in — while latched, the computer terminates every burn immediately until you click RELEASE STOP to unlatch it.",
          "Drag the stick or use the keyboard to fly by hand. During the Saturn V launch, MANUAL hands the steering from the rocket's own computer to Columbia's (CMC BACKUP). For the injection burn it does so only if P15 is running; otherwise the rocket's computer flies the burn. During Lunar Descent, unless the switch is at PGNS AUTO, you fly P66 Rate-of-Descent with ±1 ft/s clicks while the AGC regulates the throttleable DPS. During Lunar Ascent, the RS-18 APS is fixed-thrust and non-throttleable — you steer with the 16-jet LM RCS (plus ENG STOP). During Earth Reentry after Service Module jettison, there is no main engine: A/D (or left/right stick) rolls CM-107's offset-CG lifting bank angle via the 12-jet CM-RCS to steer range and peak G-load.",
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
          "Below the plots, the guidance panel adapts to each mission leg: IBM LVDC / ST-124M IGM steering & IU discretes during Launch and TLI, Klumpp landing guidance & 4-beam Landing Radar during Descent, P12 / P32–P35 Coelliptic Rendezvous & Rendezvous Radar during Lunar Ascent, and CMC P61–P67 lifting bank-angle guidance & Entry Interface (-6.48°) corridor predictions during Earth Return.",
        ],
      },
      {
        heading: "VEHICLE",
        paragraphs: [
          "This is the physical truth: 6-DOF mass, center of gravity, engines, RCS thruster matrices, and stage-specific hardware — Saturn V Max-Q aero & staging, CSM/LM TD&E docking, LM landing struts, Ascent Stage pyrotechnic separation, and CM-107's glowing AVCOAT heat shield, S-band comm blackout, and Earth Landing System (2× drogues & 3× Ringsail main chutes).",
          "At the bottom of every vehicle view, the Continuous Mission panel tracks the 5-leg progress strip, exact frame handoffs, the T+0 carried propellant tree across every tank in the stack, and the chronological event log.",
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
          { term: ". (full stop)", text: "Run one computer instruction." },
          { term: "1 to 5", text: "Choose a camera." },
          {
            term: "M",
            text: "Toggle between close-up CHASE view and 1:1 real-scale System MAP view (overrides auto-switch for the current flight phase).",
          },
          {
            term: "Tab",
            text: "Cycle SYS / EARTH / SHIP / MOON focus targets while in 1:1 System MAP view.",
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
        heading: "Utilized packages",
        paragraphs: [
          "Perilune runs entirely as a static browser application and embeds two standalone client-side engines for its learning diagrams and adaptive music:",
        ],
        terms: [
          {
            term: "Volvelle",
            text: "Draws the interactive mission route, changing spacecraft and experiments in Mission & Stack.",
            href: "https://volvelle.ahara.io",
            linkLabel: "volvelle.ahara.io",
          },
          {
            term: "Arconis",
            text: "Powers the AGC, orbits and reentry whiteboards in LEARN, including vector diagrams, equations, live telemetry and walkthrough slides.",
            href: "https://arconis.ahara.io",
            linkLabel: "arconis.ahara.io",
          },
          {
            term: "Voltaflora",
            text: "Powers the 14-state live adaptive modular soundtrack, morphing across mission legs and telemetry layers in real time via Web Audio and AudioWorklet.",
            href: "https://voltaflora.ahara.io",
            linkLabel: "voltaflora.ahara.io",
          },
        ],
      },
      {
        heading: "Inspired by",
        paragraphs: [
          "Perilune's high-contrast vector wireframe rendering style draws direct visual inspiration from:",
        ],
        terms: [
          {
            term: "Chimera",
            text: "Jameson Hodge's physically modeled vocal-tract synthesizer plugin, whose crisp high-contrast vector display aesthetic inspired Perilune's 3D wireframe spacecraft and orbital views.",
            href: "https://www.chimera.audio/",
            linkLabel: "chimera.audio",
          },
        ],
      },
    ],
  },
];
