.PHONY: ci lint lint-fix format format-check typecheck test build dev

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

build:
	pnpm --dir frontend build

dev:
	pnpm --dir frontend dev
