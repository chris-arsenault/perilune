/**
 * Earth Landing System logic: barometric switches that deploy the parachutes.
 *
 * The switches feel static pressure only. The pair set for 24,000 ft fires the drogues and cuts off
 * the reaction jets; the pair set for 10,000 ft then releases the drogues and pulls the mains. No
 * computer takes part, and the crew can fire either by hand.
 */

import { CM_REENTRY_SPEC } from "../contracts";
import { evaluateUs76Atmosphere } from "./atmosphere";

const DROGUE_SWITCH_PA = evaluateUs76Atmosphere(CM_REENTRY_SPEC.drogueDeployAltM).pressurePa;
const MAIN_SWITCH_PA = evaluateUs76Atmosphere(CM_REENTRY_SPEC.mainDeployAltM).pressurePa;

export interface LandingSystemState {
  readonly drogues: boolean;
  readonly mains: boolean;
}

export interface LandingSystemButtons {
  readonly deployDrogue?: boolean;
  readonly deployMains?: boolean;
}

/** The parachutes fired once the switches have felt this static pressure. Firing is final. */
export function landingSystemLogic(
  state: LandingSystemState,
  staticPressurePa: number,
  buttons: LandingSystemButtons = {}
): LandingSystemState {
  const mains =
    state.mains ||
    Boolean(buttons.deployMains) ||
    (state.drogues && staticPressurePa >= MAIN_SWITCH_PA);
  const drogues =
    state.drogues || mains || Boolean(buttons.deployDrogue) || staticPressurePa >= DROGUE_SWITCH_PA;
  return { drogues, mains };
}
