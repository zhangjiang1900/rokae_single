# Task Ledger: resume-optimization

## 0. Current Objective
Optimize `/home/zj/rokae_single/研究生简历.docx` into a two-page, embodied-intelligence-focused graduate resume draft and prepare interview questions/answers grounded in `/home/zj/ElasticRL` and `/home/zj/rokae_single`.

## 1. Success Criteria
- [x] User-visible behavior: provide a two-page optimized DOCX resume copy that makes the user look like a strong embodied intelligence / VLA / robot learning candidate.
- [x] Interview prep: provide likely interview questions and concise answer frameworks tied to the resume content.
- [x] Tests: extract and inspect DOCX text after editing.
- [ ] Typecheck / lint: not applicable.
- [ ] Build: not applicable.
- [ ] Must not change: robot safety behavior, code, shared-memory/message contracts, training/evaluation code, or the original resume unless explicitly needed.

## 2. Scope
### In scope
- Read the existing resume content and layout.
- Read project docs/skills from ElasticRL and rokae_single to ground resume wording.
- Create optimized resume DOCX copies under `output/doc/`.
- Create interview-prep material under `output/doc/`.
- Render the DOCX for a visual smoke check when possible.

### Out of scope
- Changing project code or experiment artifacts.
- Inventing unverifiable awards, metrics, publications, or employment history.
- Inventing unverifiable metrics, publications, awards, or employer claims.

## 3. Plan
### Phase 1: Discovery
- [x] Extract current resume content.
- [x] Inspect rokae_single and ElasticRL project docs/skills/stack summaries.

### Phase 2: Implementation
- [x] Draft a two-page Chinese resume that foregrounds embodied intelligence capability.
- [x] Generate an optimized DOCX copy while preserving a professional layout.
- [x] Generate interview questions and answer frameworks tied to each project/skill area.

### Phase 3: Verification
- [x] Re-extract optimized DOCX text.
- [x] Render DOCX to PDF/PNG and inspect page output.
- [x] Review git diff / changed files.

### Phase 4: Cleanup / Handoff
- [x] Record validation results and final file path.
- [x] Report remaining review items to the user.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-03 | Create an optimized copy under `output/doc/` instead of overwriting the source resume first. | Safer with a dirty worktree and preserves the original document for comparison. | Directly editing the original DOCX. |
| 2026-07-03 | Use `/usr/bin/python3` for DOCX work. | The default Python environment can find `python-docx` but lacks `lxml`; `/usr/bin/python3` has both. | Installing a new user-level dependency. |
| 2026-07-03 | Switch from one-page concise resume to two-page embodied-AI capability resume plus interview prep. | User wants interviewers to recognize stronger embodied intelligence ability and wants questions/answers for learning. | Keeping the first one-page version as the only output. |

## 5. Important Context
- Relevant files:
  - `/home/zj/rokae_single/研究生简历.docx`
  - `/home/zj/rokae_single/AGENTS.md`
  - `/home/zj/ElasticRL/AGENTS.md`
  - `/home/zj/ElasticRL/skills/ppo-elastic-vla/SKILL.md`
  - `/home/zj/ElasticRL/skills/elastic-agent/SKILL.md`
  - `/home/zj/rokae_single/src/skill/SKILL.md`
- Related issue / PR: none.
- Related docs: project READMEs and planning stack/architecture docs in both repositories.
- Known risks:
  - Existing resume may use tables/text boxes that need visual checks after rewriting.
  - Some project outcomes may lack numeric metrics; wording must avoid overclaiming.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Started task ledger and recorded safe-copy approach. | `docs/agent-plans/resume-optimization.md` | Read AGENTS and confirmed DOCX tooling availability via `/usr/bin/python3`. |
| 2 | Generated first one-page optimized resume copy. | `output/doc/研究生简历-优化版.docx` | Extracted DOCX text; rendered to one-page PDF/PNG. |
| 3 | Generated two-page embodied-intelligence resume and interview prep materials. | `output/doc/研究生简历-具身智能两页版.docx`, `output/doc/研究生简历-面试问答准备.md`, `output/doc/研究生简历-面试问答准备.docx` | Extracted DOCX text; rendered resume to 2-page PDF/PNG; rendered Q&A DOCX to 6-page PDF; visually inspected resume pages. |
| 4 | Cleaned temporary render files. | `tmp/docs/*` | Removed temporary PDFs/PNGs used for visual validation. |
| 5 | Created a compact enhanced resume version with less whitespace and a stronger frontier-technology learning/reproduction section. | `output/doc/研究生简历-具身智能一页紧凑增强版.docx` | Rendered to A4 PDF, confirmed 1 page, visually inspected PNG preview, and verified VAE/CLIP/ViT/BERT/MoCo/ALBEF/World Model/Agent/Vibe Coding content is present. |

## 7. Validation Commands
```bash
/usr/bin/python3 - <<'PY'
from docx import Document
doc = Document('/home/zj/rokae_single/output/doc/研究生简历-具身智能两页版.docx')
print(len(doc.paragraphs), len(doc.tables))
PY

soffice -env:UserInstallation=file:///tmp/lo_profile_resume --headless --convert-to pdf --outdir /home/zj/rokae_single/tmp/docs /home/zj/rokae_single/output/doc/研究生简历-具身智能两页版.docx
pdftoppm -png /home/zj/rokae_single/tmp/docs/研究生简历-具身智能两页版.pdf /home/zj/rokae_single/tmp/docs/研究生简历-具身智能两页版
soffice -env:UserInstallation=file:///tmp/lo_profile_resume_qa --headless --convert-to pdf --outdir /home/zj/rokae_single/tmp/docs /home/zj/rokae_single/output/doc/研究生简历-面试问答准备.docx
git diff -- docs/agent-plans/resume-optimization.md
git status --short
```

## 8. Open Questions / Blockers
- [ ] Need confirm whether the user wants to replace the original DOCX after reviewing the optimized copy.

## 9. Next Step
Codex next does exactly one thing: wait for user review of the compact enhanced resume and decide whether to replace the earlier two-page copy.
