# Task Ledger: Bottle HIL-SERL Reading Map

## Objective

Produce a read-only, source-verified sequential reading map for the active
Bottle HIL-SERL experiment: v8 action contract, data conversion, 20k Demo
warmup, SAC online learning, actor execution, VR/LB intervention, and the
Arm-facing absolute Cartesian endpoint.

## Scope

- Read only `/home/zj/rokae_single/src/reinforcement_learning/` and existing
  task ledgers for prior verified diagnosis.
- Cite exact current lines for the active Bottle path.
- Exclude robot driver implementation except where its interface explains the
  Python-side data flow.

## Success Criteria

- Explain the v7 failure and the v8 correction without conflating BC warmup
  with the normal SAC objective.
- Provide a linear reading order that starts at Bottle launch/config and ends
  at Actor motion/replay and Learner checkpoint publication.
- Identify which Python files are core, which are support, and which are only
  optional BC/HG-DAgger/evaluation paths.

## Progress

- 2026-08-18: started source-only execution-spine trace; no code, data,
  process, ROS, SHM, or robot state changed.
- 2026-08-18: verified the active v8 Bottle launch/config, H5-to-PKL EEF
  converter, shared cube-to-ball action contract, SAC warmup/online loop,
  policy gate/checkpoint provenance, Actor/VR passive replay path, and
  offline evaluator. Ready to hand off as an ordered source reading route.

## Verified Reading Spine

1. `run_{learner,actor}.sh` -> `bottle_preflight.py` -> `train_rlpd.py:main`.
2. `config.py` + `action_contract.py` -> v8 bounded EEF action contract.
3. `rl_data_reward_classifer.py` -> H5 absolute armIn commands -> adjacent
   normalized EEF-labelled Demo PKLs.
4. `train_rlpd.py` -> 20k Demo NLL bootstrap -> held-out Policy gate -> pure
   50/50 SAC-RLPD updates and checkpoint provenance.
5. `rokae_intervention.py` / `rokae_env.py` -> Policy or LB/VR ownership,
   EEF decode/compose, replay label recovery, and shared-memory endpoint.
