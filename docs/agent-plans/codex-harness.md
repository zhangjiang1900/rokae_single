# Task Ledger: codex-harness

## 0. Current Objective
Set up a minimal Codex harness for this repository and the user's machine so long tasks are easier to plan, resume, validate, and migrate.

## 1. Success Criteria
- [x] User-visible behavior: Codex has repository instructions, a task ledger template, and a reusable long-task workflow.
- [x] Tests: Harness files can be located and the skill validates structurally.
- [x] Typecheck / lint: Shell script syntax is checked.
- [x] Build: Not applicable because no robot runtime code is changed.
- [x] Must not change: Robot business code, SDK files, ROS package behavior, hardware behavior, credentials.

## 2. Scope
### In scope
- Repository `AGENTS.md`.
- `docs/agent-plans/_template.md`.
- This setup ledger.
- User-level `~/.codex/AGENTS.md`.
- User-level `~/.agents/skills/long-task-ledger`.
- Reusable bootstrap and migration notes.
- Context7 MCP setup.

### Out of scope
- GitHub MCP activation without a token.
- Robot code changes.
- ROS build/test fixes.
- Committing or pushing changes.

## 3. Plan
### Phase 1: Discovery
- [x] Inspect repository shape, existing docs, `.gitignore`, Codex config, and skill directories.
- [x] Check current Codex manual for AGENTS, skills, MCP, and slash command locations.

### Phase 2: Implementation
- [x] Add repository `AGENTS.md`.
- [x] Add task ledger template and setup ledger.
- [x] Update `.gitignore` so `docs/agent-plans/**` can be tracked while other generated docs remain ignored.
- [x] Add user-level global `AGENTS.md`.
- [x] Add user-level `long-task-ledger` skill.
- [x] Add reusable bootstrap and migration notes.
- [x] Configure Context7 MCP.

### Phase 3: Verification
- [x] Validate skill structure.
- [x] Check shell script syntax.
- [x] Confirm Context7 appears in `codex mcp list`.
- [x] Review diff is limited to harness files.

### Phase 4: Cleanup / Handoff
- [x] Summarize changed files and next daily workflow.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-02 | Keep task ledgers under `docs/agent-plans/`. | Matches the requested workflow and keeps durable task state close to the repo. | Chat-only planning; hidden local-only notes. |
| 2026-07-02 | Unignore only `docs/agent-plans/**`. | The repo ignores `docs`; task ledgers should be trackable without changing the rest of that policy. | Unignore all `docs`; move ledgers to an unrelated folder. |
| 2026-07-02 | Put the canonical skill in `~/.agents/skills` and add a compatibility symlink under `~/.codex/skills`. | Current Codex manual documents `~/.agents/skills`; this machine also has existing skills under `~/.codex/skills`. | Only one path, which risks either new-doc or local compatibility gaps. |
| 2026-07-02 | Do not enable GitHub MCP until a token exists. | Avoid starting future Codex sessions with an unauthenticated remote MCP server. | Add an active GitHub MCP config with no token. |

## 5. Important Context
- Relevant files: `AGENTS.md`, `.gitignore`, `docs/agent-plans/_template.md`, `scripts/bootstrap_codex_harness.sh`.
- User-level files: `~/.codex/AGENTS.md`, `~/.agents/skills/long-task-ledger/SKILL.md`, `~/.codex/harness/README.md`.
- Current repo had many unrelated dirty files before this task started; do not revert them.
- Current Codex manual cache used: `/tmp/openai-docs-cache/codex-manual.md`.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Inspected repo, Codex config, skill directories, and official manual cache. | README, `.gitignore`, `~/.codex/config.toml`, Codex manual cache | Manual fetch reported local manual current. |
| 2 | Created long-task-ledger skill skeleton with the official skill initializer. | `~/.agents/skills/long-task-ledger`, `~/.codex/skills/long-task-ledger` symlink | Pending final validation. |
| 3 | Wrote repository and user-level harness files. | `AGENTS.md`, `.gitignore`, `docs/agent-plans/*`, `~/.codex/AGENTS.md`, skill files | Pending final validation. |
| 4 | Installed Context7 MCP. | `~/.codex/config.toml` | `codex mcp list` shows `context7` enabled with `npx -y @upstash/context7-mcp`. |
| 5 | Validated harness files. | `~/.agents/skills/long-task-ledger`, `scripts/bootstrap_codex_harness.sh`, `docs/agent-plans/*` | Skill validator passed; `bash -n` passed; git status shows only harness repo files from this task. |

## 7. Validation Commands
```bash
python3 /home/zj/.codex/skills/.system/skill-creator/scripts/quick_validate.py /home/zj/.agents/skills/long-task-ledger
bash -n scripts/bootstrap_codex_harness.sh
codex mcp list
git status --short
git diff -- AGENTS.md .gitignore docs/agent-plans/_template.md docs/agent-plans/codex-harness.md scripts/bootstrap_codex_harness.sh
```

## 8. Open Questions / Blockers
- [ ] Add GitHub MCP after `GITHUB_PAT_TOKEN` is available.

## 9. Next Step
Use `Use $long-task-ledger` for the next multi-step task, or run `scripts/bootstrap_codex_harness.sh <task-name>` from a new repository root.
