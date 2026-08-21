# Task Ledger: ROKAE 7-DoF IK Code Explanation

## 0. Current Objective
Explain, from both mathematics and runtime control flow, how the iterative and geometric solvers in the four requested files compute FK/IK for this redundant 7-axis arm, and contrast them with a 6-axis arm.

## 1. Success Criteria
- [ ] Map the implemented FK, analytic geometric IK, numerical fallback, and standalone iterative IK to explicit equations.
- [ ] Explain how the seventh redundant degree of freedom is selected or preserved in each implementation.
- [ ] Trace actual inputs, frames, units, branch selection, singularity handling, joint limits, and outputs through the code.
- [ ] Explain the mathematical and practical differences from a non-redundant 6-axis arm.
- [ ] Must not change solver or robot-control source files.

## 2. Scope
### In scope
- `src/system/src/motion/rokae_kinematic_solver_iter.cpp/.hpp`
- `src/system/src/motion/rokae_kinematic_solver.cpp/.hpp`
- Read-only inspection of direct callers and focused tests needed to establish runtime behavior.

### Out of scope
- Changing IK behavior, safety limits, robot motion, SDK code, or public interfaces.
- Runtime motion on hardware.

## 3. Plan
### Phase 1: Discovery
- [x] Read repository instructions, applicable skills, current git status, and target headers.
- [x] Inventory FK/IK functions, call graph, units, frames, configuration, and tests.

### Phase 2: Mathematical Mapping
- [x] Derive code-aligned FK and geometric 7-DoF IK equations.
- [x] Derive code-aligned SE(3) iterative IK / LM-DLS equations and redundancy behavior.

### Phase 3: Verification
- [x] Validate interpretations against call sites, CMake wiring, and existing focused solver test sources.

### Phase 4: Handoff
- [x] Deliver a structured Chinese explanation with clickable code references and record completion.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-08-12 | Perform read-only source analysis | User asked for explanation, not implementation; robot IK is safety-sensitive | Editing or tuning the solver |
| 2026-08-12 | Treat the standalone iterative solver and geometric solver's internal numerical fallback as distinct algorithms | Both are present and use different error/Jacobian conventions and tuning | Calling all numerical paths simply “DLS” |
| 2026-08-12 | Describe standalone iteration as LM-regularized Gauss-Newton in the DLS family | Its damping is `mu = lm_damping * ||weighted_error||^2` plus a small fixed diagonal term | Calling it only the classical fixed-lambda task-space DLS formula |
| 2026-08-12 | State that redundancy is resolved implicitly by the seed in the numerical solver and explicitly by previous-frame arm angle `phi` in the analytic solver | No null-space secondary objective is implemented in either target path | Claiming active joint-centering, manipulability, or collision avoidance |

## 5. Important Context
- Target solver uses millimetres for its public transforms/FK, radians for joints, and converts to metres internally in the standalone SE(3) iterative solver.
- The worktree contains extensive unrelated user changes; preserve all of them.
- Relevant direct caller is expected under `qwheel_motion` and selects the solver via header inclusion/macros.
- Known risk: comments can drift from code, so final claims must follow executable statements and actual call sites.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Established analysis scope and safety boundary; inspected target declarations and initial implementation sections | This ledger only | `git status --short`; focused `git diff` showed no changes in four target files |
| 2 | Traced FK, standalone iterative IK, analytic IK, numerical fallback, runtime caller, and build inclusion | This ledger only | `rg` call-site inventory; line-numbered source inspection; CMake source glob inspection |
| 3 | Mapped implementation to SE(3), Jacobian, LM/DLS, elbow-circle, branch-selection, limit, and continuity equations | This ledger only | Cross-checked executable statements rather than relying on comments |
| 4 | Completed read-only handoff validation | This ledger only | `git diff --check`; focused target-source diff empty |

## 7. Validation Commands
```bash
rg -n "vfa7_(iter_)?ik_|vfa7_fk_|rokae_kinematic_solver" src/system src/tools
git diff --check -- docs/agent-plans/rokae-7dof-ik-code-explanation.md
git diff -- src/system/src/motion/rokae_kinematic_solver_iter.cpp src/system/src/motion/rokae_kinematic_solver_iter.hpp src/system/src/motion/rokae_kinematic_solver.cpp src/system/src/motion/rokae_kinematic_solver.hpp
```

## 8. Open Questions / Blockers
- None for the requested explanation. Hardware behavior and numerical success rates were deliberately not exercised in this read-only analysis.

## 9. Next Step
Codex next does exactly one thing: wait for the user's follow-up or, if requested, turn this explanation into annotated diagrams/examples without changing robot behavior.
