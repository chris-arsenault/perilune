import { ModalDialog } from "./ModalDialog";

export interface SplashScreenProps {
  phone: boolean;
  onClose: () => void;
  onHidePermanently: () => void;
  onTakeTour: () => void;
}

/** Shown on arrival: what this is, how to learn more, and the way into the tour. */
export function SplashScreen({ phone, onClose, onHidePermanently, onTakeTour }: SplashScreenProps) {
  return (
    <ModalDialog
      labelledBy="splash-title"
      className="obs-splash"
      testId="splash-screen"
      onClose={onClose}
    >
      <div className="obs-splash-body">
        <DescentSketch />
        <h1 id="splash-title" className="obs-splash-title perilune-title">
          PERILUNE
        </h1>
        <p className="obs-splash-lead">
          Apollo 11, flown continuously across all 195 hours from Pad 39A to the Moon and home to
          Pacific splashdown by its working guidance computers.
        </p>
        <p>
          Perilune flies the whole mission continuously from Saturn V liftoff and three days of
          cislunar coast to landing at Tranquility Base, lifting off to dock with Columbia in lunar
          orbit, and returning through atmospheric entry to splash down near USS Hornet. IBM&apos;s
          launch computer steers the Saturn V while an emulated Block II Apollo Guidance Computer
          monitors, backs it up in MANUAL, and takes over once the third stage separates. Jump to
          any checkpoint at any time, or take the controls yourself.
        </p>
        <ul className="obs-splash-learn">
          <li>
            <strong>{phone ? "Press and hold" : "Point at"} almost anything</strong> to see what it
            is, how to read it, and what it is telling you right now.
          </li>
          <li>
            <strong>Open LEARN</strong> ({phone ? "inside MENU" : "at the top right"}) for 4
            live-synced Mission Whiteboards with hands-on experiments.
          </li>
          <li>
            <strong>
              Open the help with the{" "}
              <span className="obs-help-glyph" role="img" aria-label="question mark">
                ?
              </span>{" "}
              button
            </strong>{" "}
            {phone ? "next to the camera picker" : "at the top right"} for the full story in plain
            English.
          </li>
        </ul>
      </div>
      <div className="obs-splash-actions">
        <button
          type="button"
          className="obs-btn is-active"
          onClick={onTakeTour}
          data-testid="splash-tour"
        >
          TAKE TOUR
        </button>
        <button type="button" className="obs-btn" onClick={onClose} data-testid="splash-ok">
          OK
        </button>
        <button
          type="button"
          className="obs-btn obs-splash-hide"
          onClick={onHidePermanently}
          data-testid="splash-hide"
        >
          HIDE PERMANENTLY
        </button>
      </div>
    </ModalDialog>
  );
}

/** Eagle's path from its lowest orbital point, the perilune, down to the surface. */
function DescentSketch() {
  return (
    <svg className="obs-splash-sketch" viewBox="0 0 520 96" aria-hidden="true">
      <path className="obs-sketch-moon" d="M0 92 Q260 60 520 92" />
      <path className="obs-sketch-orbit" d="M0 44 Q260 -4 520 44" />
      <path className="obs-sketch-descent" d="M150 24 C260 14 352 24 384 79" />
      <circle className="obs-sketch-start" cx="150" cy="24" r="3.5" />
      <path className="obs-sketch-site" d="M376 79 h16 M384 71 v16" />
    </svg>
  );
}
