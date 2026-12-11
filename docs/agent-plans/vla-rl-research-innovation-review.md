# VLA/RL research innovation review

## Objective

Critically evaluate the ICBC and RECA research proposals in `/home/zj/ElasticRL`, identify why they do or do not have a strong paper shape, and derive a better research direction grounded in the user's VLA, RL, world-model, and real-robot RL experience.

## Success criteria

- Read both proposal documents completely and preserve their stated kill/hold decisions.
- Separate problem novelty, mechanism novelty, mathematical validity, and empirical identifiability.
- Search recent and foundational prior art across VLA post-training, intervention learning, real-world robot RL, and world models.
- Produce a small set of differentiated direction families, then one recommended idea with equations, assumptions, falsification test, and reviewer-risk analysis.
- Clearly distinguish verified citations from hypotheses requiring further search.

## Scope

- Read-only analysis of `/home/zj/ElasticRL`, `/home/zj/ResearchStudio`, and `/home/zj/EvoScientist` outputs.
- No robot behavior, safety limit, training code, schema, or dependency changes.
- The only workspace change is this task ledger and the paper-search report required by the search workflow.

## Phased plan

1. Audit both proposal documents and surrounding project evidence.
2. Diagnose why each proposal feels below paper specification.
3. Search literature by mechanism rather than project vocabulary.
4. Construct and compare 2–3 research theses.
5. Stress-test the recommended thesis mathematically and against nearest prior art.
6. Deliver a research memo with a concrete next experiment.

## Risks

- Recent 2025–2026 VLA papers may be preprints with unstable titles or claims.
- A mathematically sophisticated estimator can still be unidentifiable or only an application of standard machinery.
- Simulator-only evidence may not support a real-robot causal claim.
- Broad searches can miss renamed mechanisms from causal inference, safe RL, or offline RL.

## Validation

- Re-read proposal decision logs and stated assumptions.
- Verify paper metadata through multiple scholarly sources where possible.
- Use explicit nearest-prior comparisons and a minimal kill experiment.
- Inspect `git diff` before finalizing.

## Progress log

- 2026-08-26: Started. Confirmed both requested files are readable. Loaded the brainstorming, paper-search, and idea-spark research workflows.
- 2026-08-26: Read both proposals completely and audited their novelty claims, assumptions, kill tests, and decision logs against the local ResearchStudio/EvoScientist outputs.
- 2026-08-26: Searched the recent intervention/VLA-RL neighborhood. Verified close 2026 work including GAINS, PACT, TORL-VLA, FlowDAgger, PREFAIL, ALOE, HABC, AutoIntervene, UniIntervene, and FARL from arXiv metadata and selected full texts.
- 2026-08-26: Checked the delayed-human-feedback lineage. Deep TAMER already assigns feedback to preceding state-action intervals by integrating an assumed delay density, so delay-weighting alone is not a defensible primary novelty.
- 2026-08-26: Identified a stronger VLA-specific thesis: stopping-time-correct RL for action chunks that are only partially executed because of replanning, temporal aggregation, safety filtering, or human takeover. Confirmed ElasticRL already uses flow-generated chunks of length 8 and has known action-log-probability/unit concerns, making a small falsification study locally feasible.

## Files changed

- `docs/agent-plans/vla-rl-research-innovation-review.md` — task ledger only.

## Decisions

- Treat the two existing proposals as evidence about failure modes, not as concepts that must be salvaged.
- Search using mechanism aliases (selection bias/censoring, intervention data, invariance/equivariance, consequence representations, policy improvement with world models), not only ICBC/RECA names.
- Do not recommend ICBC as the main paper thesis: its doubly robust completion is standard missing-data machinery, its positivity/ignorability assumptions are weakest near real interventions, and TORL-VLA/ALOE/HABC now crowd the intervention-boundary critic space.
- Preserve RECA only as the zero-update oracle consequence diagnostic. Shared generative noise does not identify a shared semantic mode across resets, so the present alignment loss is not a sound primary learning object.
- Downgrade latent intervention-delay deconvolution to a secondary or benchmark direction because TAMER/Deep TAMER already establish delay-density credit assignment; it would need learned, state-dependent, possibly signed intervention timing plus action-chunk-specific evidence to survive.
- Recommend stopping-time-correct action-chunk post-training as the first kill-test candidate; retain recovery-burden/viability learning as the strongest real-robot alternative and update-risk certification as a high-risk world-model direction.

## Next step

Deliver the comparative research memo, then—if the user selects the recommended direction—write a one-page problem specification and run only the simulator truncation oracle test before any real-robot or long RL experiment.
