import js from "@eslint/js";
import eslintConfigPrettier from "eslint-config-prettier";
import reactHooks from "eslint-plugin-react-hooks";
import reactRefresh from "eslint-plugin-react-refresh";
import globals from "globals";
import tseslint from "typescript-eslint";

/**
 * Which sibling modules each `src/` module may import. This is the architecture diagram:
 * dependencies only point down this list, and only `sim` sees both the computer and the vehicle.
 * Tests are exempt. DOM access is rejected by `tsconfig.pure.json`.
 */
const ALLOWED_IMPORTS = {
  contracts: [],
  "vector-engine": [],
  agc: ["contracts"],
  lvdc: ["contracts"],
  physics: ["contracts"],
  fsw: ["contracts", "agc"],
  crew: ["contracts"],
  "mission-control": ["contracts", "physics"],
  radio: ["contracts", "physics"],
  sim: ["contracts", "agc", "lvdc", "physics", "fsw", "crew", "mission-control", "radio"],
  renderer: ["contracts", "vector-engine"],
  audio: ["contracts"],
  ui: ["contracts", "renderer", "audio"],
};

const REACT_FREE = new Set([
  "contracts",
  "vector-engine",
  "agc",
  "lvdc",
  "physics",
  "fsw",
  "crew",
  "mission-control",
  "radio",
  "sim",
  "renderer",
  "audio",
]);

function moduleBoundaryPatterns(module, allowed) {
  const banned = Object.keys(ALLOWED_IMPORTS).filter((m) => m !== module && !allowed.includes(m));
  const patterns = [
    {
      regex: `^(\\.\\./)+(${banned.join("|")})(/|$)`,
      message: `src/${module} may only import from: ${allowed.join(", ") || "nothing"}.`,
    },
    {
      regex: "^(\\.\\./)+mission-control/",
      message: "Mission Control's solvers are private; its answers arrive by radio.",
    },
    {
      regex: "^(\\.\\./)+(App|main)$",
      message: "Modules must not import the application shell.",
    },
  ];
  if (REACT_FREE.has(module)) {
    patterns.push({
      regex: "^react(-dom)?(/|$)",
      message: `src/${module} must stay free of React.`,
    });
  }
  return patterns;
}

function moduleBoundary(module, allowed) {
  return {
    files: [`src/${module}/**/*.{ts,tsx}`],
    ignores: ["**/*.test.{ts,tsx}"],
    rules: {
      "no-restricted-imports": ["error", { patterns: moduleBoundaryPatterns(module, allowed) }],
    },
  };
}

const LIVE_FLIGHT_BANNED_CHECKPOINTS = [
  "ascentCheckpoint",
  "cislunarCheckpoint",
  "lunarOrbitCheckpoint",
  "returnCheckpoint",
  "planEntry",
  "stateUplink",
];

export default tseslint.config(
  { ignores: ["dist-web", "dist", "coverage", "node_modules"] },
  {
    extends: [js.configs.recommended, ...tseslint.configs.recommended, eslintConfigPrettier],
    files: ["**/*.{ts,tsx}"],
    languageOptions: {
      ecmaVersion: 2022,
      globals: globals.es2022,
    },
    rules: {
      "@typescript-eslint/no-explicit-any": "error",
      "@typescript-eslint/no-unused-vars": [
        "error",
        { argsIgnorePattern: "^_", varsIgnorePattern: "^_" },
      ],
    },
  },
  {
    files: ["**/*.tsx", "src/{ui,renderer,audio}/**/*.{ts,tsx}", "src/main.tsx", "src/App.tsx"],
    languageOptions: {
      ecmaVersion: 2022,
      globals: globals.browser,
    },
    plugins: {
      "react-hooks": reactHooks,
      "react-refresh": reactRefresh,
    },
    rules: {
      ...reactHooks.configs.recommended.rules,
      "react-refresh/only-export-components": ["warn", { allowConstantExport: true }],
    },
  },
  {
    files: ["src/vector-engine/**/*.ts"],
    languageOptions: {
      ecmaVersion: 2022,
      globals: globals.browser,
    },
  },
  {
    files: ["src/{contracts,agc,lvdc,physics,fsw,crew,mission-control,radio,sim}/**/*.ts"],
    languageOptions: {
      ecmaVersion: 2022,
      globals: globals.es2022,
    },
  },
  ...Object.entries(ALLOWED_IMPORTS).map(([module, allowed]) => moduleBoundary(module, allowed)),
  // E1: Root application shell may only import contracts, renderer, audio, ui, and sibling App
  {
    files: ["src/App.tsx", "src/main.tsx"],
    rules: {
      "no-restricted-imports": [
        "error",
        {
          patterns: [
            {
              regex: "^(\\./|\\.\\./)+(sim|physics|mission-control|agc|lvdc|fsw|crew|radio)(/|$)",
              message:
                "Root shell (App.tsx / main.tsx) may only import from contracts, renderer, audio, ui, and sibling App.",
            },
          ],
        },
      ],
    },
  },
  // E2: Prevent ui/ from bypassing static import boundaries via dynamic import() or new URL()
  {
    files: ["src/ui/**/*.{ts,tsx}"],
    ignores: ["src/ui/simClient.ts", "**/*.test.{ts,tsx}"],
    rules: {
      "no-restricted-syntax": [
        "error",
        {
          selector:
            "ImportExpression[source.value=/^(\\.\\.\\/)+(sim|physics|mission-control|agc|lvdc|fsw|crew|radio)(\\/|$)/]",
          message:
            "src/ui may not dynamically import sim, physics, mission-control, agc, lvdc, fsw, crew, or radio modules.",
        },
        {
          selector:
            "ImportExpression > TemplateLiteral[quasis.0.value.raw=/^(\\.\\.\\/)+(sim|physics|mission-control|agc|lvdc|fsw|crew|radio)(\\/|$)/]",
          message:
            "src/ui may not dynamically import sim, physics, mission-control, agc, lvdc, fsw, crew, or radio modules.",
        },
        {
          selector:
            "NewExpression[callee.name='URL'][arguments.0.value=/^(\\.\\.\\/)+(sim|physics|mission-control|agc|lvdc|fsw|crew|radio)(\\/|$)/]",
          message:
            "Only src/ui/simClient.ts may construct a URL referencing sim or backend modules.",
        },
        {
          selector:
            "NewExpression[callee.name='URL'] > TemplateLiteral[quasis.0.value.raw=/^(\\.\\.\\/)+(sim|physics|mission-control|agc|lvdc|fsw|crew|radio)(\\/|$)/]",
          message:
            "Only src/ui/simClient.ts may construct a URL referencing sim or backend modules.",
        },
      ],
    },
  },
  // E4a: Live-flight sim modules may not import jump-in checkpoint/oracle helpers from mission-control
  {
    files: ["src/sim/**/*.ts"],
    ignores: ["src/sim/scenarioFactory.ts", "**/*.test.ts", "**/*.test-helper.ts"],
    rules: {
      "no-restricted-imports": [
        "error",
        {
          patterns: [
            ...moduleBoundaryPatterns("sim", ALLOWED_IMPORTS.sim),
            {
              regex: "^(\\.\\./)+mission-control$",
              importNames: LIVE_FLIGHT_BANNED_CHECKPOINTS,
              message:
                "Live-flight sim modules may not import checkpoint/oracle helpers from mission-control (only src/sim/scenarioFactory.ts may load jump-in checkpoints).",
            },
          ],
        },
      ],
    },
  },
  // E4b: Live-flight sim modules must never write directly to AGC erasable memory
  {
    files: ["src/sim/**/*.ts"],
    ignores: ["src/sim/agcCheckpoint.ts", "**/*.test.ts", "**/*.test-helper.ts"],
    rules: {
      "no-restricted-syntax": [
        "error",
        {
          selector:
            "AssignmentExpression[left.type='MemberExpression'][left.object.property.name='erasable']",
          message:
            "Live-flight simulation code must never write directly to AGC erasable memory (only src/sim/agcCheckpoint.ts may seed checkpoint memory).",
        },
        {
          selector:
            "AssignmentExpression[left.type='MemberExpression'][left.object.name='erasable']",
          message:
            "Live-flight simulation code must never write directly to AGC erasable memory (only src/sim/agcCheckpoint.ts may seed checkpoint memory).",
        },
      ],
    },
  },
  {
    files: ["src/sim/**/*.worker.ts"],
    languageOptions: {
      ecmaVersion: 2022,
      globals: {
        ...globals.es2022,
        ...globals.worker,
      },
    },
  }
);
