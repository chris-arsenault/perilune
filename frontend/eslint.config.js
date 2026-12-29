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
  agc: ["contracts"],
  lvdc: ["contracts"],
  physics: ["contracts"],
  fsw: ["contracts", "agc"],
  crew: ["contracts"],
  "mission-control": ["contracts", "physics"],
  radio: ["contracts", "physics"],
  sim: ["contracts", "agc", "lvdc", "physics", "fsw", "crew", "mission-control", "radio"],
  renderer: ["contracts"],
  audio: ["contracts"],
  ui: ["contracts", "renderer", "audio"],
};

const REACT_FREE = new Set([
  "contracts",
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

function moduleBoundary(module, allowed) {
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
  return {
    files: [`src/${module}/**/*.{ts,tsx}`],
    ignores: ["**/*.test.{ts,tsx}"],
    rules: { "no-restricted-imports": ["error", { patterns }] },
  };
}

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
    files: ["src/{contracts,agc,lvdc,physics,fsw,crew,sim}/**/*.ts"],
    languageOptions: {
      ecmaVersion: 2022,
      globals: globals.es2022,
    },
  },
  ...Object.entries(ALLOWED_IMPORTS).map(([module, allowed]) => moduleBoundary(module, allowed)),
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
