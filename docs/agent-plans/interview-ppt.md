# Task Ledger: interview-ppt

## 0. Current Objective
Rewrite the interview PPT as a plain, project-centered technical introduction under `/home/zj/rokae_single/output`, grounded in `/home/zj/rokae_single/docs/研究生简历-张江.pdf`, `/home/zj/rokae_single`, and `/home/zj/ElasticRL`, using the downloaded `pptx` skill from `anthropics/skills`.

## 1. Success Criteria
- [x] User-visible behavior: replace the `.pptx` interview deck in `/home/zj/rokae_single/output`.
- [x] Content: slides introduce projects in order, with less self-packaging and more concrete project work.
- [x] Style: use a plain technical-report layout with light background, simple tables/flows, few colors, and no decorative dark cover/card-heavy design.
- [x] Visual QA: render the deck to PDF/JPEG and inspect slides for text overflow, overlap, margins, and legibility.
- [x] Content QA: extract deck text or inspect generated slide content for missing sections and placeholder text.
- [x] Must not change: robot safety behavior, source code under `src/`, shared-memory layouts, hardware limits, training/eval code, or project dependency manifests.

## 2. Scope
### In scope
- Download/install the external `pptx` skill requested by the user.
- Read the resume PDF and relevant local project docs/skills.
- Rewrite the PPTX deck from scratch or by replacing the current generation script.
- Use project images/figures when useful.
- Validate the PPTX by rendering and visual inspection.

### Out of scope
- Editing robot code or ElasticRL code.
- Claiming unverifiable metrics or results.
- Publishing or committing changes.

## 3. Plan
### Phase 1: Discovery
- [x] Read AGENTS instructions and relevant skills.
- [x] Extract text from resume PDF.
- [x] Read rokae_single and ElasticRL project context.
- [x] Install/read requested `pptx` skill.

### Phase 2: Implementation
- [x] Install local PPT generation dependencies outside project manifests.
- [x] Create PPT generation script.
- [x] Generate revised PPTX into `/home/zj/rokae_single/output`.

### Phase 3: Verification
- [x] Convert PPTX to PDF.
- [x] Render slides to PNG/JPEG.
- [x] Inspect slides and fix at least one QA issue if found.
- [x] Re-render affected slides/deck.

### Phase 4: Cleanup / Handoff
- [x] Keep useful preview artifacts for final review.
- [x] Record validation results and final file paths.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-08 | Use an 8-slide technical interview deck. | Enough structure for interview self-introduction without becoming a thesis defense. | 5-slide version too shallow; 12-slide version too long for interview. |
| 2026-07-08 | Install `anthropics/skills` `skills/pptx` into `/home/zj/.codex_openai/skills/pptx`. | User explicitly requested this skill. | Only downloading the single `SKILL.md`, which would miss referenced guides/scripts. |
| 2026-07-08 | Use local npm dependencies rather than editing project dependency manifests. | PPT generation is an artifact task, not a production dependency change. | Adding dependencies to repo package files. |
| 2026-07-08 | Rewrite deck as a plain project introduction. | User said the previous version should be redone, project-content based, and more modest visually. | Keeping the previous dark/card-heavy interview positioning style. |
| 2026-07-08 | Replace PPTX bullet rendering with manual dot/text layout. | LibreOffice rendered default PPT bullets with overly large indentation in Chinese text boxes. | Keeping PptxGenJS built-in bullets, which made several lists look unpolished. |

## 5. Important Context
- Resume PDF: `/home/zj/rokae_single/docs/研究生简历-张江.pdf`
- Output directory: `/home/zj/rokae_single/output`
- Installed PPTX skill: `/home/zj/.codex_openai/skills/pptx`
- Useful images:
  - `/home/zj/rokae_single/fig_teleop_ep01_3view_10frames.png`
  - `/home/zj/rokae_single/logs/vla_latest_trace.png`
  - `/home/zj/ElasticRL/docs/elasticrl_arch.png`
  - `/home/zj/ElasticRL/output/paper_figures/fig01_elasticvla_overview.png`
  - `/home/zj/ElasticRL/output/paper_figures/fig04_latent_noise_rl.png`
- Known risk: PPTX first render commonly has overflow or layout issues; use render-inspect-fix loop.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Downloaded/installed user-requested PPTX skill. | `/home/zj/.codex_openai/skills/pptx` | Read `SKILL.md`, `pptxgenjs.md`, and `editing.md`. |
| 2 | Created task ledger. | `docs/agent-plans/interview-ppt.md` | Ledger records scope, plan, risks, and validation commands. |
| 3 | Generated an 8-slide interview PPT. | `output/张江-具身智能面试PPT.pptx`, `output/interview_ppt_work/create_interview_ppt.js` | `node output/interview_ppt_work/create_interview_ppt.js` completed and wrote the PPTX. |
| 4 | Ran content and visual QA, then fixed issues. | `output/interview_ppt_work/create_interview_ppt.js`, `output/interview_ppt_work/rendered/*` | Text extraction found 8 slides, required terms present, no placeholders. Visual QA found and fixed slide 2 `LIBERO` wrapping and slide 7 overlap/log-prob wrapping. |
| 5 | Removed local npm dependency artifacts from output. | `output/interview_ppt_work/node_modules`, `package.json`, `package-lock.json` removed | `du -sh output/interview_ppt_work` reduced from 11M to 2.5M. |
| 6 | Started rewrite request: read AGENTS, ledger, resume PDF text, PPTX skill docs, and project context from `rokae_single` and `ElasticRL`. | `docs/agent-plans/interview-ppt.md` | Discovery confirms the rewrite should emphasize ROKAE data/execution, VLA inference, ElasticVLA-RL, HIL-SERL/Isaac Lab, and RGB-D 6D pose. |
| 7 | Rewrote the deck as a plain 8-slide project introduction. | `output/interview_ppt_work/create_interview_ppt.js`, `output/张江-具身智能面试PPT.pptx` | `node output/interview_ppt_work/create_interview_ppt.js` completed and wrote the revised PPTX. |
| 8 | Rendered and QA checked the revised deck, then fixed bullet indentation. | `output/interview_ppt_work/rendered/*`, `output/interview_ppt_work/create_interview_ppt.js` | PDF has 8 pages. Visual inspection found default bullet indentation issue; fixed with manual dot/text layout and re-rendered. |
| 9 | Cleaned temporary npm dependency artifacts again. | `output/interview_ppt_work/node_modules`, `package.json`, `package-lock.json` removed | Work directory keeps only script and rendered previews. |

## 7. Validation Commands
```bash
cd /home/zj/rokae_single/output/interview_ppt_work
npm init -y
npm install pptxgenjs
cd /home/zj/rokae_single
node output/interview_ppt_work/create_interview_ppt.js
python /home/zj/.codex_openai/skills/pptx/scripts/office/soffice.py --headless --convert-to pdf output/张江-具身智能面试PPT.pptx --outdir output/interview_ppt_work/rendered
pdftoppm -jpeg -r 150 output/interview_ppt_work/rendered/张江-具身智能面试PPT.pdf output/interview_ppt_work/rendered/slide
python -m markitdown output/张江-具身智能面试PPT.pptx
```

## 8. Open Questions / Blockers
- [x] `markitdown` is not currently installed; used PPTX XML text extraction fallback for content QA.

## 9. Next Step
Codex next does exactly one thing: report final paths and validation results to the user.
