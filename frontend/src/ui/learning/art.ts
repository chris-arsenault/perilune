import type { VolvelleFigure, ConceptDef } from "volvelle";

export const ice = "#81e8f4",
  mint = "#7ce5d0",
  gold = "#ffc17d",
  dim = "#b5cddc",
  white = "#edf6ff",
  line = "#35566d",
  red = "#ff9a89";

// Volvelle owns the popover, keyboard activation and focus return.
export function explain(
  title: string,
  summary: string,
  keyTakeaway: string,
  formula?: string
): ConceptDef {
  return { title, summary, keyTakeaway, formula };
}

export function inspect(concept: string, label: string, svg: string) {
  return `<g data-concept="${concept}" aria-label="${label}">${svg}</g>`;
}

export function panel(
  figure: VolvelleFigure,
  id: string,
  title: string,
  label: string,
  svg: string,
  width = 560,
  onConceptTrigger?: (concept: string, triggerId: string) => void
) {
  return figure.svgPanel({
    id,
    title,
    onConceptTrigger,
    viewBox: [0, 0, width, 300],
    scaleBadge: { mode: "schematic", label },
    svg: `<g font-family="system-ui,sans-serif" font-size="16" fill="${white}">${svg}</g>`,
  });
}

export const repeat = (count: number, make: (i: number) => string) =>
  Array.from({ length: count }, (_, i) => make(i)).join("");
export const move = (x: number, y: number, angle = 0) => ({
  attrs: { transform: `translate(${x} ${y}) rotate(${angle})` },
});
export const ink = (text: string, fill = white) => ({ text, attrs: { fill } });
export function text(
  x: number,
  y: number,
  content: string,
  color = white,
  size = 16,
  anchor = "start"
) {
  return `<text x="${x}" y="${y}" fill="${color}" text-anchor="${anchor}" font-size="${size}">${content}</text>`;
}
export function field(id: string, x: number, y: number, size = 16, anchor = "start", weight = 400) {
  return `<text id="${id}" x="${x}" y="${y}" text-anchor="${anchor}" font-size="${size}" font-weight="${weight}"/>`;
}
export function link(concept: string, x = 324, y = 33, label = "How it works") {
  return `<text x="${x}" y="${y}" data-concept="${concept}" text-anchor="end" fill="${ice}" font-size="14" text-decoration="underline">${label}</text>`;
}
export function result(id: string, center = 280) {
  return `<path d="M24 232H${2 * center - 24}" stroke="${line}"/>${field(id + "Answer", center, 261, 22, "middle", 600)}${field(id + "Note", center, 285, 15, "middle")}`;
}
export function answer(id: string, headline: string, note: string, color = mint) {
  return { [id + "Answer"]: ink(headline, color), [id + "Note"]: ink(note, dim) };
}

// Two quantities on one scale. Labels and values stay outside the bars, including at zero.
export function comparison(
  figure: VolvelleFigure,
  id: string,
  title: string,
  unit: string,
  topic: string,
  concept: string,
  explanations: readonly [string, string]
) {
  const chart = panel(
    figure,
    id,
    title,
    unit,
    `
 ${text(24, 33, topic, white, 17)}${link(concept)}
 ${repeat(
   2,
   (i) => `<g data-concept="${explanations[i]}" transform="translate(24 ${80 + i * 85})">
 <rect y="-23" width="302" height="60" fill="transparent"/>
 ${field(id + "Key" + i, 0, 0)}${field(id + "Value" + i, 302, 0, 17, "end", 600)}
 <rect width="302" y="13" height="20" rx="3" fill="#203c50"/>
 <rect id="${id}Bar${i}" y="13" height="20" rx="3"/>
 </g>`
 )}
 ${result(id, 175)}`,
    350
  );
  type Row = [label: string, value: number, format: string, color: string];
  return (
    first: Row,
    second: Row,
    headline: string,
    note: string,
    color = mint,
    max = Math.max(first[1], second[1])
  ) => {
    const row = ([label, value, format, fill]: Row, i: number) => ({
      [id + "Key" + i]: ink(label),
      [id + "Value" + i]: ink(format, fill),
      [id + "Bar" + i]: { attrs: { width: max > 0 ? (302 * value) / max : 0, fill } },
    });
    chart.setBindings({
      ...row(first, 0),
      ...row(second, 1),
      ...answer(id, headline, note, color),
    });
  };
}

export function readings(
  figure: VolvelleFigure,
  id: string,
  title: string,
  badge: string,
  topic: string,
  concept: string,
  explanations?: readonly [string, string, string, string]
) {
  const meter = panel(
    figure,
    id,
    title,
    badge,
    `
 ${text(24, 33, topic, white, 17)}${link(concept)}
 ${repeat(
   4,
   (
     i
   ) => `<g transform="translate(24 ${79 + i * 42})" ${explanations ? `data-concept="${explanations[i]}"` : ""}>
 <rect y="-24" width="302" height="36" fill="transparent"/>
 ${field(id + "Name" + i, 0, 0, 15)}${field(id + "Data" + i, 302, 0, 17, "end", 600)}
 </g>`
 )}
 ${result(id, 175)}`,
    350
  );
  return (rows: [string, string, string?][], headline: string, note: string, color = mint) => {
    meter.setBindings({
      ...Object.fromEntries(
        rows.flatMap(([key, value, fill], i) => [
          [id + "Name" + i, ink(key, dim)],
          [id + "Data" + i, ink(value, fill)],
        ])
      ),
      ...answer(id, headline, note, color),
    });
  };
}

export const moon = `<circle r="50" fill="#65788e" stroke="#bacbd9"/>
<path d="M-22-45A50 50 0 0 1-22 45Q30 0-22-45" fill="#364e66"/>
<g fill="#1a364d" opacity=".45"><circle cx="-26" cy="-12" r="12"/><circle cx="-18" cy="15" r="6"/><circle cx="18" cy="25" r="13"/><circle cx="23" cy="-20" r="8"/></g>`;
export const earth = `<circle r="50" fill="#24648d" stroke="#81e8f4" stroke-width="2"/>
<path fill="#699f9e" d="M-47 -15L-22 -26L-19 -39L5 -38L-7 -22L-1 -13L-22 -1L-27 11L-39 6ZM-23 8L-11 5L5 16L-10 38L-16 27ZM48 -7L33 -19L16 -14L13 -4L25 1L34 31L47 13Z"/>
<path d="M-25-43A50 50 0 0 1-25 43Q42 0-25-43" fill="#091d39" opacity=".48"/>`;
export const eagle = `<g stroke="#f9d297" stroke-width="1.5"><path d="M-16 9L-20-6H-12M16 9L20-6H12M-6-12L-11-21" fill="none"/>
<path d="M-14-6L-9-15H7L14-6V5L8 10H-10L-14 6Z" fill="#eaa754"/>
<path d="M-7 10L-11 17H11L7 10" fill="#97644b"/></g><path d="M-10-6L-3-9V-1H-10ZM10-6L3-9V-1H10Z" fill="#23354c"/>`;
export const capsule = `<path d="M-20 9L-5-14H5L20 9Q0 19-20 9" fill="#daeaf6" stroke="#96b4cf"/>
<path d="M0-14H5L20 9Q14 13 0 14Z" fill="#839eba"/>
<path d="M-19 9Q0 19 19 9" fill="none" stroke="#ce9260" stroke-width="4"/>
<path d="M-6-3H-1V2H-9Z" fill="#314667"/>`;
export const serviceModule = `<path d="M-16 8H16V39H-16Z" fill="#8ca4bd"/><path d="M-13 10H-3V37H-13Z" fill="#daeaf6"/>
<path d="M-16 21H16M-16 34H16" stroke="#435d78" stroke-width="2"/>
<path d="M-6 39H6L11 50H-11Z" fill="#8496a4"/>`;
export const columbia = serviceModule + capsule;
