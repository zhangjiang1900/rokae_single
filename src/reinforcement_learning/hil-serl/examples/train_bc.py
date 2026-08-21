#!/usr/bin/env python3

import glob
import json
import time
import jax
import jax.numpy as jnp
import numpy as np
import tqdm
from absl import app, flags
from flax.training import checkpoints
import os
import pickle as pkl
from gymnasium.wrappers.record_episode_statistics import RecordEpisodeStatistics

from serl_launcher.agents.continuous.bc import BCAgent

from serl_launcher.utils.launcher import (
    make_bc_agent,
    make_wandb_logger,
)
from serl_launcher.data.data_store import MemoryEfficientReplayBufferDataStore

from experiments.mappings import CONFIG_MAPPING
from experiments.config import DefaultTrainingConfig
from experiments.bottle_insertion.bottle_preflight import (
    preflight_imitation_entrypoint,
)
FLAGS = flags.FLAGS

flags.DEFINE_string("exp_name", None, "Name of experiment corresponding to folder.")
flags.DEFINE_integer("seed", 42, "Random seed.")
flags.DEFINE_string("ip", "localhost", "IP address of the learner.")
flags.DEFINE_string("bc_checkpoint_path", None, "Path to save checkpoints.")
flags.DEFINE_multi_string("demo_path", None, "Path to the demo data. Defaults to ./demo_data/*.pkl.")
flags.DEFINE_string(
    "demo_split",
    None,
    "Canonical Bottle v8 train/policy-gate split JSON.",
)
flags.DEFINE_integer("eval_n_trajs", 0, "Number of trajectories to evaluate.")
flags.DEFINE_integer(
    "eval_checkpoint_step",
    0,
    "Exact BC checkpoint step to evaluate; 0 restores the latest checkpoint.",
)
flags.DEFINE_bool("eval_argmax", True, "Use deterministic mode actions during evaluation.")
flags.DEFINE_bool("eval_debug", False, "Print per-step action and actual joint movement during evaluation.")
flags.DEFINE_integer("eval_debug_every", 1, "Print eval debug info every N environment steps.")
flags.DEFINE_integer("train_steps", 20_000, "Number of pretraining steps.")
flags.DEFINE_bool("save_video", False, "Save video of the evaluation.")


flags.DEFINE_boolean(
    "debug", False, "Debug mode."
)  # debug mode will disable wandb logging


devices = jax.local_devices()
num_devices = len(devices)
sharding = jax.sharding.PositionalSharding(devices)


def print_green(x):
    return print("\033[92m {}\033[00m".format(x))


def print_yellow(x):
    return print("\033[93m {}\033[00m".format(x))


def _episode_end_reason(reward, truncated, info):
    if bool(info.get("manual_failure_requested", False)):
        return "manual_failure"
    if bool(info.get("manual_success_requested", False)):
        return "manual_success"
    if float(reward) > 0.0 or bool(info.get("succeed", False)):
        return "reward_success"
    if truncated:
        return "timeout"
    return "environment_done"


def _stop_episode_motion(env, reason):
    """Use the ROKAE hardware stop barrier when the environment provides it."""
    base_env = getattr(env, "unwrapped", env)
    stop = getattr(base_env, "stop_episode_motion", None)
    if stop is None:
        return False
    result = stop(reason=reason)
    if result is False:
        raise RuntimeError(
            f"BC episode boundary {reason!r} failed to stop robot motion"
        )
    return True


##############################################################################


def _flatten_state_from_obs(obs):
    state = np.asarray(obs["state"], dtype=np.float64)
    if state.ndim == 0:
        return state.reshape(1)
    return state.reshape(-1, state.shape[-1])[-1]


def _base_env_config(env):
    base = getattr(env, "unwrapped", env)
    return getattr(base, "config", None)


def _print_eval_debug(env, episode, step, action, obs_before, obs_after, reward, done, truncated):
    base_env = getattr(env, "unwrapped", env)
    cfg = getattr(base_env, "config", None)
    joint_scale = float(getattr(cfg, "JOINT_SCALE", 1.0))
    max_step = float(getattr(cfg, "MAX_STEP_RAD", np.inf))
    action_mode = str(getattr(cfg, "ACTION_MODE", "delta")).lower()

    action = np.asarray(action, dtype=np.float64).reshape(-1)
    continuous_dim = 6 if action_mode == "cartesian_delta" else 7
    arm_action = action[:continuous_dim]
    gripper_idx = continuous_dim

    step_debug = getattr(base_env, "_last_step_debug", None)
    if step_debug is not None:
        before_joints = np.asarray(step_debug["before_joints"], dtype=np.float64)
        after_joints = np.asarray(step_debug["after_joints"], dtype=np.float64)
        target_after = np.asarray(step_debug["target_joints"], dtype=np.float64)
        action_mode = str(step_debug.get("mode", action_mode))
    else:
        # Fallback for non-Rokae envs. Gymnasium Dict flatten sorts keys, so Rokae's flattened
        # state is [gripper_pose, joint_pos...]; use the last 7 values as arm joints.
        before = _flatten_state_from_obs(obs_before)
        after = _flatten_state_from_obs(obs_after)
        before_joints = before[-7:]
        after_joints = after[-7:]
        if action_mode == "cartesian_delta":
            from rokae_env.rokae_kinematics import fk_tool_pose_from_joints

            before_ee, _ = fk_tool_pose_from_joints(before_joints)
            ee_scale = np.asarray(getattr(cfg, "EE_DELTA_SCALE_M", 0.02), dtype=np.float64)
            if ee_scale.ndim == 0:
                ee_scale = np.full(3, float(ee_scale), dtype=np.float64)
            target_after = before_ee + ee_scale.reshape(3) * np.clip(
                arm_action[:3], -1.0, 1.0
            )
        elif action_mode == "absolute":
            home = np.radians(np.asarray(getattr(cfg, "HOME_JOINTS_DEG", np.zeros(7)), dtype=np.float64))
            joint_range = np.asarray(getattr(cfg, "JOINT_RANGE_RAD", 1.0), dtype=np.float64)
            if joint_range.ndim == 0:
                joint_range = np.full(7, float(joint_range), dtype=np.float64)
            target_after = home + np.clip(arm_action, -1.0, 1.0) * joint_range
        elif action_mode == "delta_quantile":
            delta_scale = np.asarray(getattr(cfg, "DELTA_SCALE_RAD", joint_scale), dtype=np.float64)
            if delta_scale.ndim == 0:
                delta_scale = np.full(7, float(delta_scale), dtype=np.float64)
            desired_delta = np.clip(arm_action * delta_scale, -max_step, max_step)
            target_after = before_joints + desired_delta
        else:
            desired_delta = np.clip(arm_action * joint_scale, -max_step, max_step)
            target_after = before_joints + desired_delta
    if action_mode == "cartesian_delta":
        from rokae_env.rokae_kinematics import fk_tool_pose_from_joints

        if step_debug is not None and step_debug.get("before_cart_pose_mm_deg") is not None:
            before_ee = np.asarray(step_debug["before_cart_pose_mm_deg"], dtype=np.float64)[:3] / 1000.0
            after_ee = np.asarray(step_debug["after_cart_pose_mm_deg"], dtype=np.float64)[:3] / 1000.0
        else:
            before_ee, _ = fk_tool_pose_from_joints(before_joints)
            after_ee, _ = fk_tool_pose_from_joints(after_joints)
        if step_debug is not None and step_debug.get("target_ee_pos_m") is not None:
            target_after = np.asarray(step_debug["target_ee_pos_m"], dtype=np.float64)
        actual_delta = after_ee - before_ee
        desired_delta = target_after - before_ee
        target_gap = target_after - after_ee
        step_unit = "mm"
        step_scale = 1000.0
    else:
        actual_delta = after_joints - before_joints
        desired_delta = target_after - before_joints
        target_gap = target_after - after_joints
        step_unit = "deg"
        step_scale = 180.0 / np.pi

    print(
        "[bc_eval_debug] "
        f"ep={episode} t={step} mode={action_mode} "
        f"action_norm={np.linalg.norm(arm_action):.4f} "
        f"cmd_step_{step_unit}={step_scale * np.linalg.norm(desired_delta):.3f} "
        f"actual_step_{step_unit}={step_scale * np.linalg.norm(actual_delta):.3f} "
        f"target_gap_{step_unit}={step_scale * np.linalg.norm(target_gap):.3f} "
        f"grip_action={action[gripper_idx]:+.3f} reward={reward} done={done} truncated={truncated} "
        f"action={np.array2string(action, precision=3, suppress_small=True)}"
    )


def eval(
    env,
    bc_agent: BCAgent,
    sampling_rng,
):
    """
    This is the actor loop, which runs when "--actor" is set to True.
    """
    pure_success_counter = 0
    raw_success_counter = 0
    contaminated_episodes = 0
    success_time_list = []
    episode_step_list = []
    episode_results = []
    for episode in range(FLAGS.eval_n_trajs):
        obs, _ = env.reset()
        done = False
        truncated = False
        step = 0
        intervention_steps = 0
        manual_success = False
        start_time = time.time()
        while not (done or truncated):
            sampling_rng, key = jax.random.split(sampling_rng)

            actions = bc_agent.sample_actions(
                observations=obs,
                seed=key,
                argmax=FLAGS.eval_argmax,
            )
            actions = np.asarray(jax.device_get(actions))
            next_obs, reward, done, truncated, info = env.step(actions)
            intervention_steps += int(bool(info.get("left", False)))
            manual_success = bool(
                manual_success
                or info.get("manual_success_requested", False)
            )
            if FLAGS.eval_debug and step % max(1, FLAGS.eval_debug_every) == 0:
                _print_eval_debug(env, episode, step, actions, obs, next_obs, reward, done, truncated)
            obs = next_obs
            step += 1
            if done or truncated:
                _stop_episode_motion(
                    env,
                    _episode_end_reason(reward, truncated, info),
                )
                elapsed_s = time.time() - start_time
                raw_success = bool(float(reward) > 0.0)
                pure_success = bool(
                    raw_success
                    and intervention_steps == 0
                    and not manual_success
                )
                raw_success_counter += int(raw_success)
                pure_success_counter += int(pure_success)
                contaminated_episodes += int(
                    intervention_steps > 0 or manual_success
                )
                episode_step_list.append(step)
                if pure_success:
                    success_time_list.append(elapsed_s)
                result = {
                    "episode": episode + 1,
                    "pure_success": pure_success,
                    "raw_reward_success": raw_success,
                    "steps": step,
                    "elapsed_s": elapsed_s,
                    "intervention_steps": intervention_steps,
                    "manual_success": manual_success,
                    "truncated": bool(truncated),
                }
                episode_results.append(result)
                print(f"[bc_eval][episode] {json.dumps(result, sort_keys=True)}")

    summary = {
        "algorithm": "bc",
        "checkpoint_step": int(FLAGS.eval_checkpoint_step),
        "episodes": int(FLAGS.eval_n_trajs),
        "pure_policy_successes": pure_success_counter,
        "pure_policy_success_rate": (
            pure_success_counter / FLAGS.eval_n_trajs
        ),
        "raw_reward_successes": raw_success_counter,
        "contaminated_episodes": contaminated_episodes,
        "mean_episode_steps": float(np.mean(episode_step_list)),
        "median_episode_steps": float(np.median(episode_step_list)),
        "mean_pure_success_time_s": (
            None
            if not success_time_list
            else float(np.mean(success_time_list))
        ),
        "median_pure_success_time_s": (
            None
            if not success_time_list
            else float(np.median(success_time_list))
        ),
    }
    print(f"[bc_eval][summary] {json.dumps(summary, sort_keys=True)}")


##############################################################################


def train(
    bc_agent: BCAgent,
    bc_replay_buffer,
    config: DefaultTrainingConfig,
    wandb_logger=None,
):

    bc_replay_iterator = bc_replay_buffer.get_iterator(
        sample_args={
            "batch_size": config.batch_size,
            "pack_obs_and_next_obs": False,
        },
        device=sharding.replicate(),
    )

    # Pretrain BC policy to get started
    for step in tqdm.tqdm(
        range(FLAGS.train_steps),
        dynamic_ncols=True,
        desc="bc_pretraining",
    ):
        batch = next(bc_replay_iterator)
        bc_agent, bc_update_info = bc_agent.update(batch)
        if step % config.log_period == 0 and wandb_logger:
            wandb_logger.log({"bc": bc_update_info}, step=step)
        if step > FLAGS.train_steps - 100 and step % 10 == 0:
            checkpoints.save_checkpoint(
                os.path.abspath(FLAGS.bc_checkpoint_path), bc_agent.state, step=step, keep=5
            )
    checkpoints.save_checkpoint(
        os.path.abspath(FLAGS.bc_checkpoint_path),
        bc_agent.state,
        step=FLAGS.train_steps,
        keep=20,
    )
    print_green("bc pretraining done and saved checkpoint")


##############################################################################


def main(_):
    eval_mode = FLAGS.eval_n_trajs > 0
    demo_path = FLAGS.demo_path or (
        None
        if eval_mode
        else glob.glob(os.path.join(os.getcwd(), "demo_data", "*.pkl"))
    )
    if FLAGS.exp_name == "bottle_insertion":
        preflight_imitation_entrypoint(
            checkpoint_path=FLAGS.bc_checkpoint_path,
            demo_split=FLAGS.demo_split,
            mode="bc_eval" if eval_mode else "bc_train",
            demo_paths=demo_path,
        )
    config: DefaultTrainingConfig = CONFIG_MAPPING[FLAGS.exp_name]()

    assert config.batch_size % num_devices == 0
    assert FLAGS.exp_name in CONFIG_MAPPING, "Experiment folder not found."
    env = config.get_environment(
        fake_env=not eval_mode,
        save_video=FLAGS.save_video,
        classifier=eval_mode,
    )
    env = RecordEpisodeStatistics(env)

    bc_agent: BCAgent = make_bc_agent(
        seed=FLAGS.seed,
        sample_obs=env.observation_space.sample(),
        sample_action=env.action_space.sample(),
        image_keys=config.image_keys,
        encoder_type=config.encoder_type,
    )

    # replicate agent across devices
    # need the jnp.array to avoid a bug where device_put doesn't recognize primitives
    bc_agent: BCAgent = jax.device_put(
        jax.tree_map(jnp.array, bc_agent), sharding.replicate()
    )

    if not eval_mode:
        assert not os.path.isdir(
            os.path.join(FLAGS.bc_checkpoint_path, f"checkpoint_{FLAGS.train_steps}")
        )

        bc_replay_buffer = MemoryEfficientReplayBufferDataStore(
            env.observation_space,
            env.action_space,
            capacity=config.replay_buffer_capacity,
            image_keys=config.image_keys,
        )

        # set up wandb and logging
        wandb_logger = make_wandb_logger(
            project="hil-serl",
            description=FLAGS.exp_name,
            debug=FLAGS.debug,
        )

        demo_path = [os.path.abspath(path) for path in demo_path]

        assert demo_path, "No demo pkl found. Pass --demo_path=/path/to/demo.pkl or put pkl files in ./demo_data."
        print("bc demo paths:")
        for path in demo_path:
            print(f"  {path}")

        for path in demo_path:
            with open(path, "rb") as f:
                transitions = pkl.load(f)
                for transition in transitions:
                    if np.linalg.norm(transition['actions']) > 0.0:
                        bc_replay_buffer.insert(transition)
        print(f"bc replay buffer size: {len(bc_replay_buffer)}")

        # learner loop
        print_green("starting learner loop")
        train(
            bc_agent=bc_agent,
            bc_replay_buffer=bc_replay_buffer,
            wandb_logger=wandb_logger,
            config=config,
        )

    else:
        rng = jax.random.PRNGKey(FLAGS.seed)
        sampling_rng = jax.device_put(rng, sharding.replicate())

        restore_kwargs = {}
        if FLAGS.eval_checkpoint_step > 0:
            restore_kwargs["step"] = FLAGS.eval_checkpoint_step
        bc_ckpt = checkpoints.restore_checkpoint(
            os.path.abspath(FLAGS.bc_checkpoint_path),
            bc_agent.state,
            **restore_kwargs,
        )
        bc_agent = bc_agent.replace(state=bc_ckpt)

        print_green("starting actor loop")
        eval(
            env=env,
            bc_agent=bc_agent,
            sampling_rng=sampling_rng,
        )


if __name__ == "__main__":
    app.run(main)
