import { useRef, useState } from "react";
import { HELP_SECTIONS } from "./helpContent";
import { ModalDialog } from "./ModalDialog";

export interface HelpModalProps {
  phone: boolean;
  onClose: () => void;
  onTakeTour: () => void;
}

/** In-depth, plain-English help, one section at a time. */
export function HelpModal({ phone, onClose, onTakeTour }: HelpModalProps) {
  const [sectionId, setSectionId] = useState(HELP_SECTIONS[0].id);
  const contentRef = useRef<HTMLDivElement | null>(null);
  const section = HELP_SECTIONS.find((s) => s.id === sectionId) ?? HELP_SECTIONS[0];
  const next = HELP_SECTIONS[HELP_SECTIONS.indexOf(section) + 1];

  const openSection = (id: string) => {
    setSectionId(id);
    if (contentRef.current) contentRef.current.scrollTop = 0;
  };

  return (
    <ModalDialog labelledBy="help-title" className="obs-help" testId="help-modal" onClose={onClose}>
      <header className="obs-help-header">
        <h1 id="help-title" className="obs-help-title perilune-title">
          HELP
        </h1>
        <button type="button" className="obs-btn" onClick={onTakeTour} data-testid="help-tour">
          TAKE TOUR
        </button>
        <button type="button" className="obs-btn" onClick={onClose} data-testid="help-close">
          CLOSE
        </button>
      </header>

      <div className="obs-help-main">
        {phone ? (
          <select
            className="obs-btn obs-phone-select obs-help-select"
            aria-label="Help topic"
            value={section.id}
            onChange={(e) => openSection(e.target.value)}
            data-testid="help-topic"
          >
            {HELP_SECTIONS.map((s) => (
              <option key={s.id} value={s.id}>
                {s.title}
              </option>
            ))}
          </select>
        ) : (
          <nav className="obs-help-nav" aria-label="Help topics">
            {HELP_SECTIONS.map((s) => (
              <button
                key={s.id}
                type="button"
                className={`obs-help-topic ${s === section ? "is-active" : ""}`}
                aria-current={s === section ? "true" : undefined}
                onClick={() => openSection(s.id)}
                data-testid={`help-topic-${s.id}`}
              >
                {s.title}
              </button>
            ))}
          </nav>
        )}

        {/* Focusable so that the keyboard can scroll it */}
        <div
          ref={contentRef}
          className="obs-help-content"
          role="region"
          aria-label={section.title}
          tabIndex={0}
          data-testid="help-content"
        >
          <h2 className="perilune-title">{section.title}</h2>
          {section.blocks.map((block, i) => (
            <section key={`${section.id}-${i}`}>
              {block.heading && <h3 className="perilune-heading">{block.heading}</h3>}
              {block.paragraphs?.map((text) => (
                <p key={text}>{text}</p>
              ))}
              {block.terms && (
                <dl>
                  {block.terms.map(({ term, text, href, linkLabel }) => (
                    <div key={term}>
                      <dt>{term}</dt>
                      <dd>
                        {text}
                        {href && (
                          <>
                            {" "}
                            <a
                              className="obs-help-link"
                              href={href}
                              target="_blank"
                              rel="noopener noreferrer"
                            >
                              {linkLabel ?? href}
                            </a>
                          </>
                        )}
                      </dd>
                    </div>
                  ))}
                </dl>
              )}
            </section>
          ))}
          {next && (
            <button
              type="button"
              className="obs-btn"
              onClick={() => openSection(next.id)}
              data-testid="help-next"
            >
              NEXT: {next.title.toUpperCase()}
            </button>
          )}
        </div>
      </div>
    </ModalDialog>
  );
}
