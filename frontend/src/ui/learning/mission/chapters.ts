import type { SceneDef } from "volvelle";
import type { Parameter } from "./parameters";

type Chapter = SceneDef & {
  heading: string;
  controls: readonly Parameter[];
};
const legs = ["earthLoop", "outArc", "lunarLoop", "returnArc"];
export const chapters: readonly Chapter[] = [
  {
    id: "overview",
    title: "Overview",
    heading: "What makes it all the way back?",
    caption:
      "Three rocket stages and two spacecraft leave Florida together. Move the slider to see which parts reach the Moon, and how little comes back. Select Earth or the Moon for details.",
    panels: ["route", "vehicle"],
    controls: ["position"],
  },
  {
    id: "staging",
    title: "Staging",
    heading: "Why drop an engine that still works?",
    caption:
      "Once its tanks run dry, a stage becomes dead weight. Slide past the first separation so the next engines push only the lighter stack. Select a block to see its job.",
    panels: ["route", "vehicle"],
    controls: ["launch"],
    dimIds: legs.filter((id) => id !== "earthLoop"),
  },
  {
    id: "fuel",
    title: "Empty stage",
    heading: "What do you gain by dropping an empty stage?",
    caption:
      "Both rockets start 60 km up, climbing at 1.5 km/s. One keeps its empty first stage (orange). The other drops it, so the same engines push less mass. Try setting the empty stage mass to zero.",
    panels: ["height", "consumption"],
    controls: ["emptyStage", "burned"],
  },
  {
    id: "timing",
    title: "Windows",
    heading: "Why orbit Earth before leaving?",
    caption:
      "Earth’s rotation aligns the launch pad with the Moon’s path only briefly, creating a launch window. Delay liftoff to shift the pad out of the green band. Once in parking orbit, the crew checks the spacecraft and waits for the right point to restart the engine.",
    panels: ["window", "parking"],
    controls: ["delay", "loops"],
  },
  {
    id: "aim",
    title: "Aim ahead",
    heading: "Why does aiming at the Moon miss?",
    caption:
      "At 0°, you aim straight at where the Moon is now, but in three days it travels nearly 40° around Earth. Drag the handle toward its future position; the line shows your lead angle, while gravity curves the actual path.",
    panels: ["aiming", "arrival"],
    controls: ["lead"],
  },
  {
    id: "arrival",
    title: "Arrival",
    heading: "How close did you get?",
    caption:
      "Nudge the angle by one degree either way and watch the miss distance jump at lunar range. Getting close is not enough: the crew still has to brake to enter lunar orbit.",
    panels: ["aiming", "detail"],
    controls: ["lead"],
  },
  {
    id: "docking",
    title: "Docking",
    heading: "How do you reach a lander packed behind you?",
    caption:
      "Eagle rides below Columbia’s engine inside an adapter. After the third stage finishes its burn, Columbia pulls clear, turns around to dock, and extracts the lander.",
    panels: ["route", "vehicle"],
    controls: ["dock"],
    dimIds: legs.filter((id) => id !== "outArc"),
  },
  {
    id: "moon",
    title: "Landing",
    heading: "Why leave one astronaut in orbit?",
    caption:
      "Every kilogram that lands costs fuel to slow down, and fuel again if it has to climb back up. Collins keeps Columbia in orbit while Armstrong and Aldrin descend in Eagle, leaving the legs and landing engine on the surface.",
    panels: ["route", "vehicle"],
    controls: ["lunar"],
    dimIds: legs.filter((id) => id !== "lunarLoop"),
  },
  {
    id: "home",
    title: "Return",
    heading: "Which part can survive the trip home?",
    caption:
      "The service module supplies the push out of lunar orbit, along with power and oxygen for the coast back. Before entry the crew discards it, turns the capsule’s blunt heat shield into the airflow, and lets parachutes slow the final drop.",
    panels: ["route", "vehicle"],
    controls: ["homeward"],
    dimIds: legs.filter((id) => id !== "returnArc"),
  },
  {
    id: "recap",
    title: "Review",
    heading: "What gets left behind",
    caption:
      "Trace the full flight from launch to splashdown and watch each discarded piece drop away: three Saturn V stages, both halves of Eagle, and the service module. Only the command module carries the crew and lunar samples into the Pacific.",
    panels: ["route", "vehicle"],
    controls: ["position"],
  },
];

export const concepts = {
  equation: {
    title: "Why the lighter rocket climbs higher",
    category: "Ideal speed change",
    summary:
      "Both rockets start with the same upper stages and propellant. Keeping the empty tanks and engines adds mass without adding thrust. That reduces the ideal speed gain (Δv) from each tonne burned.",
    formula: "\\Delta v = I_{sp} g_0 \\ln(m_{start}/m_{end})",
    keyTakeaway:
      "This vertical test assumes the Saturn V second stage can fire either way. We include gravity and the coast after cutoff, and ignore drag. The real rocket turns toward orbit.",
  },
  eagle: {
    title: "LM · Lunar module",
    summary:
      "Eagle carries two astronauts down to the surface. Its upper stage has a separate engine for the climb back to Columbia.",
  },
  serviceModule: {
    title: "SM · Service module",
    summary:
      "The large engine at the back of Columbia slows both spacecraft into lunar orbit and fires again for the journey home. Fuel cells supply electricity and water.",
  },
  commandModule: {
    title: "CM · Command module",
    summary:
      "The crew rides here during launch and entry. The heat shield on the blunt base protects the cabin as Earth’s atmosphere slows it down.",
  },
  parking: {
    title: "Parking orbit",
    category: "Earth",
    summary:
      "The rocket is falling toward Earth, but moves sideways fast enough to keep missing it. That gives the crew time to check the spacecraft before committing to the Moon.",
    keyTakeaway: "The third stage can wait in orbit without firing its engine.",
  },
  landing: {
    title: "Lunar orbit rendezvous",
    category: "Moon",
    summary:
      "Eagle carries the legs and landing engine; Columbia carries the heat shield and return fuel. Splitting the jobs keeps the lander light, as long as both craft meet again in lunar orbit.",
    keyTakeaway: "Only Eagle’s small upper cabin has to climb back off the Moon.",
  },
  firstStage: {
    title: "S-IC · First stage",
    summary:
      "Five F-1 engines burn kerosene and liquid oxygen to lift the whole stack through the thickest part of the atmosphere.",
  },
  secondStage: {
    title: "S-II · Second stage",
    summary:
      "Five J-2 engines burn liquid hydrogen and oxygen, adding most of the sideways speed needed for orbit.",
  },
  restart: {
    title: "S-IVB · Third stage",
    summary:
      "One J-2 engine fires twice: first to reach Earth orbit, then to stretch that orbit out to the Moon.",
  },
};
