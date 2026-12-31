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
      "Six pieces leave Florida together. Move the slider to see which ones reach the Moon and which one splashes down. Select Earth or the Moon to learn more.",
    panels: ["route", "vehicle"],
    controls: ["position"],
  },
  {
    id: "staging",
    title: "Staging",
    heading: "Why drop an engine that still works?",
    caption:
      "Once its tanks run dry, a stage becomes cargo. Slide past the first separation. The next engines can put all their effort into accelerating the smaller stack. Select a block to see its job.",
    panels: ["route", "vehicle"],
    controls: ["launch"],
    dimIds: legs.filter((id) => id !== "earthLoop"),
  },
  {
    id: "fuel",
    title: "Delta-v",
    heading: "What does throwing away a tank buy you?",
    caption:
      "Delta-v (Δv) measures how much speed a rocket can gain. Double the payload and both bars shrink. Now raise the specific impulse of the single-stage engine. Select the dot for the rocket equation.",
    panels: ["comparison", "curve"],
    controls: ["payload", "isp"],
  },
  {
    id: "timing",
    title: "Windows",
    heading: "Why orbit Earth before leaving?",
    caption:
      "Earth turns the launch pad through the right plane only briefly. That’s a launch window. Delay liftoff to move the pad out of the green band. Once in orbit the crew can check the spacecraft and wait for the right place to restart the engine.",
    panels: ["window", "parking"],
    controls: ["delay", "loops"],
  },
  {
    id: "aim",
    title: "Aim ahead",
    heading: "Why does aiming at the Moon miss?",
    caption:
      "Set the angle to zero. In three days the Moon travels nearly 40° around Earth. Drag the bright handle toward its future position. The line shows your target direction, while gravity curves the actual flight.",
    panels: ["aiming", "arrival"],
    controls: ["lead"],
  },
  {
    id: "arrival",
    title: "Arrival",
    heading: "How close did you get?",
    caption:
      "Your angle carries over. Move it just one degree either way and compare the gap at lunar distance. Matching the Moon’s direction is only the first step. The crew still has to slow down to stay in orbit.",
    panels: ["aiming", "detail"],
    controls: ["lead"],
  },
  {
    id: "docking",
    title: "Docking",
    heading: "How do you reach a lander packed behind you?",
    caption:
      "Eagle rides below Columbia’s engine, inside an adapter. After the last rocket burn, Columbia pulls clear, turns its nose toward Eagle and docks. Slide through the turn to see how the crew pulls the lander free.",
    panels: ["route", "vehicle"],
    controls: ["dock"],
    dimIds: legs.filter((id) => id !== "outArc"),
  },
  {
    id: "moon",
    title: "Landing",
    heading: "Why leave one astronaut in orbit?",
    caption:
      "Every kilogram that lands needs fuel to get down and back up. Collins keeps Columbia in orbit while Armstrong and Aldrin descend in Eagle. Slide past touchdown. The legs and landing engine stay behind.",
    panels: ["route", "vehicle"],
    controls: ["lunar"],
    dimIds: legs.filter((id) => id !== "lunarLoop"),
  },
  {
    id: "home",
    title: "Return",
    heading: "Which part can survive the trip home?",
    caption:
      "The service module supplies the push out of lunar orbit, then power and oxygen on the way home. Before entry the crew discards it. The capsule turns its blunt heat shield into the airflow, then opens parachutes.",
    panels: ["route", "vehicle"],
    controls: ["homeward"],
    dimIds: legs.filter((id) => id !== "returnArc"),
  },
  {
    id: "recap",
    title: "Review",
    heading: "Where did the rest of the rocket go?",
    caption:
      "Retrace the trip. Find the last rocket stage, Eagle’s landing gear and the service module as each finishes its job. The command module alone carries the crew and lunar samples into the Pacific.",
    panels: ["route", "vehicle"],
    controls: ["position"],
  },
];

export const concepts = {
  equation: {
    title: "The rocket equation",
    category: "Ideal speed change",
    summary:
      "Divide the mass just before the burn by the mass just after it, before dropping any hardware. The logarithm makes each further gain in speed cost more fuel.",
    formula: "\\Delta v = I_{sp} g_0 \\ln(m_{start}/m_{end})",
    keyTakeaway:
      "Higher specific impulse means more thrust per unit of propellant flow. The curve ignores gravity and drag.",
  },
  eagle: {
    title: "LM · Lunar module",
    summary:
      "Eagle carries two astronauts down to the surface. Its upper stage has a separate engine for the climb back to Columbia.",
  },
  serviceModule: {
    title: "SM · Service module",
    summary:
      "The large engine at the back of Columbia slows both spacecraft into lunar orbit. It fires again for the journey home. Fuel cells supply electricity and water.",
  },
  commandModule: {
    title: "CM · Command module",
    summary:
      "The crew rides here during launch and entry. The heat shield on the wide end protects the cabin as Earth’s atmosphere slows it down.",
  },
  parking: {
    title: "A pause at orbital speed",
    category: "Earth",
    summary:
      "The rocket is falling toward Earth, but moves sideways fast enough to keep missing it. The crew can check the spacecraft before committing to the Moon.",
    keyTakeaway: "The third stage can wait in orbit without burning fuel for thrust.",
  },
  landing: {
    title: "Two spacecraft, two jobs",
    category: "Moon",
    summary:
      "Eagle has legs and a landing engine. Columbia has the heat shield and the fuel for the return to Earth. They need to meet again in lunar orbit.",
    keyTakeaway: "Only the lightest part of Eagle has to climb back up.",
  },
  firstStage: {
    title: "S-IC · First stage",
    summary:
      "Five F-1 engines burn kerosene and liquid oxygen. They lift the whole stack through the thickest part of the atmosphere.",
  },
  secondStage: {
    title: "S-II · Second stage",
    summary:
      "Five J-2 engines burn liquid hydrogen and oxygen. Most of the speed they add is sideways, building toward orbit.",
  },
  restart: {
    title: "S-IVB · Third stage",
    summary:
      "One J-2 engine fires twice. The first burn completes Earth orbit. The second stretches that orbit all the way out to the Moon.",
  },
};
