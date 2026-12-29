/** Apollo 11 flight-plan times, in seconds after liftoff, that Mission Control targets toward. */

const get = (h: number, m: number, s = 0): number => h * 3600 + m * 60 + s;

export const FLIGHT_PLAN = {
  translunarInjectionSec: get(2, 44, 16),
  /** Second scheduled midcourse correction, the first one Apollo 11 needed. */
  mcc2Sec: get(26, 44, 58),
  /** Closest approach to the Moon, where LOI-1 is centred. */
  lunarArrivalSec: get(75, 53),
  /** Second orbit-insertion burn, two revolutions after the first. */
  loi2Sec: get(80, 11, 37),
  /** Undocking, early enough for the crew to key in the DOI PAD. */
  undockBeforeDoiSec: 600,
  descentOrbitInsertionSec: get(101, 36, 14),
  poweredDescentSec: get(102, 33, 5),
  landingSec: get(102, 45, 40),
  lunarLiftoffSec: get(124, 22, 1),
  transEarthInjectionSec: get(135, 23, 42),
  /** Return midcourse correction. */
  mcc5Sec: get(150, 29, 57),
  entryInterfaceSec: get(195, 3, 6),
} as const;
