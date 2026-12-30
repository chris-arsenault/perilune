/** What the program alarms raised by the flight software mean, for the log and the panel help. */

export interface ProgramAlarmMeaning {
  readonly name: string;
  readonly detail: string;
}

const MEANINGS: Readonly<Record<number, ProgramAlarmMeaning>> = {
  0o1201: {
    name: "Executive overflow, no VAC areas",
    detail:
      "The computer was given more work than it has room for. It restarted, dropped the queued jobs and kept its navigation.",
  },
  0o1202: {
    name: "Executive overflow, no core sets",
    detail:
      "The computer was given more work than it has room for. It restarted, dropped the queued jobs and kept its navigation.",
  },
  0o1302: {
    name: "Division by zero",
    detail:
      "The rendezvous mathematics divided by zero, so what it was working out cannot be trusted. The computer went on with zero in its place and did not restart.",
  },
  0o1410: {
    name: "Guidance has no solution",
    detail:
      "By its own navigation, the ship will not be where powered descent can start at the ignition time. The computer left P63 and did not restart.",
  },
  0o1703: {
    name: "Ignition time cannot be used",
    detail:
      "It is too close or has passed, burn data is missing, or the ship was not turned to the burn attitude in time. The computer called the burn off and did not restart.",
  },
};

export function programAlarmMeaning(code: number): ProgramAlarmMeaning {
  return (
    MEANINGS[code] ?? { name: "Unknown alarm", detail: "The flight software does not define it." }
  );
}

/** Alarms with which the LGC gives up P63. Any other alarm leaves the program running. */
export const P63_REFUSAL_ALARMS: ReadonlySet<number> = new Set([0o1410, 0o1703]);

/** Alarm codes are read as four octal digits. */
export const formatAlarmCode = (code: number): string => code.toString(8).padStart(4, "0");
