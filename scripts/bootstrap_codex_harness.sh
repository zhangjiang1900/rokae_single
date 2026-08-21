#!/usr/bin/env bash
set -euo pipefail

task_name="${1:-codex-harness}"
repo_root="$(git rev-parse --show-toplevel 2>/dev/null || pwd)"
cd "$repo_root"

mkdir -p docs/agent-plans

if [ ! -f AGENTS.md ]; then
  cat > AGENTS.md <<'AGENTS'
# Repository Instructions

## Project Overview
- Fill in the main language/framework:
- Fill in package manager/runtime:
- Fill in important entry points:
- Fill in test framework:

## Commands
- Install dependencies:
- Run app:
- Run tests:
- Run lint:
- Run typecheck:
- Build:

## Coding Rules
- Follow existing architecture and naming conventions.
- Prefer minimal diffs.
- Add or update tests when behavior changes.
- Do not introduce new production dependencies without recording why.
- Work with the current dirty tree; do not revert unrelated user changes.

## Long Task Protocol
For long-running Codex work:
1. Use `docs/agent-plans/<task-name>.md` as the task ledger.
2. Keep the ledger current after every milestone.
3. Record decisions, files changed, validation commands, and results.
4. Before `/compact`, `/resume`, branch switches, or handoff, update the ledger.
5. On resume, read `AGENTS.md`, the ledger, and `git diff` before changing files.
AGENTS
  echo "Created AGENTS.md"
else
  echo "AGENTS.md already exists; left unchanged"
fi

if [ -f .gitignore ] && grep -Eq '^docs/?$' .gitignore && ! grep -q 'Codex task ledgers' .gitignore; then
  cat >> .gitignore <<'GITIGNORE'

# Codex task ledgers are project memory and should be trackable.
!docs/
docs/*
!docs/agent-plans/
!docs/agent-plans/**
GITIGNORE
  echo "Updated .gitignore to allow docs/agent-plans"
fi

if [ ! -f docs/agent-plans/_template.md ]; then
  cat > docs/agent-plans/_template.md <<'TEMPLATE'
# Task Ledger: <task-name>

## 0. Current Objective
State the current goal in one sentence.

## 1. Success Criteria
- [ ] User-visible behavior:
- [ ] Tests:
- [ ] Typecheck / lint:
- [ ] Build:
- [ ] Must not change:

## 2. Scope
### In scope
-

### Out of scope
-

## 3. Plan
### Phase 1: Discovery
- [ ]

### Phase 2: Implementation
- [ ]

### Phase 3: Verification
- [ ]

### Phase 4: Cleanup / Handoff
- [ ]

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| YYYY-MM-DD | | | |

## 5. Important Context
- Relevant files:
- Related issue / PR:
- Related docs:
- Known risks:

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | | | |

## 7. Validation Commands
```bash
# Fill in exact commands here.
```

## 8. Open Questions / Blockers
- [ ]

## 9. Next Step
Codex next does exactly one thing:
TEMPLATE
  echo "Created docs/agent-plans/_template.md"
else
  echo "docs/agent-plans/_template.md already exists; left unchanged"
fi

ledger="docs/agent-plans/${task_name}.md"
if [ ! -f "$ledger" ]; then
  sed "s/<task-name>/${task_name}/g" docs/agent-plans/_template.md > "$ledger"
  echo "Created $ledger"
else
  echo "$ledger already exists; left unchanged"
fi

cat <<NEXT

Next:
1. Edit AGENTS.md with project-specific commands.
2. Fill $ledger with objective, success criteria, plan, validation commands, and next step.
3. In Codex, run: Use \$long-task-ledger.
NEXT
