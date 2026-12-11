# GR00T 2 agent and skill reading

## Objective and success criteria
Explain the paper's agent and skill concepts, foundations, implementation, and relationship to its robot policy using primary-source section/page references. Separate published details from interpretation.

## Scope and risks
Read NVIDIA's official whitepaper and project page. No robot code or runtime changes. Main risks: conflating GR00T 2 with N1, or treating unspecified implementation choices as facts.

## Plan
1. Locate official paper (complete).
2. Extract agent/skill passages and inspect relevant figures.
3. Explain architecture, training, execution loop, and disclosed limitations in Chinese.

## Validation
Cross-check claims against PDF text and diagrams; inspect `git diff --stat` before finishing. No code tests needed.

## Decisions
- Follow-up comparison includes CaP-X's own agent and skill synthesis, avoiding the false distinction that only ASPIRE has feedback or skill memory.
- Use https://research.nvidia.com/labs/gear/gr00t-2/assets/gr00t2_whitepaper.pdf as primary source.
- Existing README changes and untracked files belong to user and are preserved.

## Progress
- Learning-guide follow-up: rechecked G.1 recovery details and G.2 Tables 22–24, counterfactual guidance pairs, and G.3. Separate evidence for agent recovery, RL executor improvement, and marker-conditioned steering. Record limits: slow S2, subtle-state verification failures, late/unrecoverable interventions, points do not encode full motion strategy, one acting arm per visual-guidance step, real-robot novel scene/object generalization untested, integrated autonomous self-improvement remains future work.
- Follow-up: read CaP-X v2 (https://arxiv.org/html/2603.22435v2) sections 2–5 and official repository README. Confirmed CaP-Gym/Bench/Agent0/RL roles; Agent0 already has multi-turn feedback, skill synthesis, and parallel reasoning. Published skill synthesis is one pass producing 9 task-agnostic primitives; ASPIRE emphasizes repeated trace-guided repair and cross-task knowledge accumulation. CaP-RL trains the coding LM, while GR00T 2's manipulation RL trains the motor policy (or its residual).
- Read GR00T 2 sections 2, 3.4, G.1, G.2, and J.2.4; visually inspected Figure 6 on page 10.
- Read the cited ASPIRE paper (https://arxiv.org/html/2607.00272v1), especially sections 2.1–2.3 and 3.1.
- Confirmed distinction: learned WAM manipulation, CaP executable behaviors, and ASPIRE library entries as compact in-context repair knowledge with optional code sketches.
- Confirmed models without conflation: GR00T 2 G.2 names GPT-6 Astra; G.1 describes a frontier multimodal coding agent without naming its model in that section. ASPIRE's own experiments use Claude Code/Opus 4.6 in simulation and Codex/GPT-5.5 for real transfer.
- Validation: extracted official PDF text; rendered Figure 6 using /usr/bin/pdftoppm (bundled binary failed due to GLIBC version); inspected the image. No implementation or code tests.

## Files changed
- This reading ledger only.

## Next step
Deliver source-linked Chinese explanation. Research complete; no robot changes.
