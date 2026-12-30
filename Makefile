.PHONY: ci lint lint-fix format format-check typecheck test test-sim test-all build phone-check dev

ci: lint format-check typecheck test build

lint:
	pnpm --dir frontend lint

lint-fix:
	pnpm --dir frontend lint:fix

format:
	pnpm --dir frontend format

format-check:
	pnpm --dir frontend format:check

typecheck:
	pnpm --dir frontend typecheck

test:
	pnpm --dir frontend test

test-sim:
	pnpm --dir frontend test:sim

test-all:
	pnpm --dir frontend test:all

build:
	pnpm --dir frontend build

# Needs Chrome; set CHROME to its path if it is not on PATH as google-chrome
phone-check: build
	pnpm --dir frontend phone-check

dev:
	pnpm --dir frontend dev
