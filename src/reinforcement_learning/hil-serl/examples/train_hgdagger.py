#!/usr/bin/env python3

import json
import time
import jax
import jax.numpy as jnp
from natsort import natsorted
import numpy as np
import tqdm
from absl import app, flags
from flax.training import checkpoints
import os
import copy
import glob
import pickle as pkl
import threading
from pathlib import Path
from gymnasium.wrappers.record_episode_statistics import RecordEpisodeStatistics
from pynput import keyboard

from serl_launcher.agents.continuous.bc import BCAgent
from serl_launcher.utils.timer_utils import Timer

from agentlace.trainer import TrainerServer, TrainerClient
from agentlace.data.data_store import QueuedDataStore

from serl_launcher.utils.launcher import (
    make_bc_agent,
    make_trainer_config,
    make_wandb_logger,
)
from serl_launcher.data.data_store import MemoryEfficientReplayBufferDataStore

from experiments.mappings import CONFIG_MAPPING
from experiments.bottle_insertion.bottle_preflight import (
    preflight_imitation_entrypoint,
)

FLAGS = flags.FLAGS

flags.DEFINE_string("exp_name", None, "Name of experiment corresponding to folder.")
flags.DEFINE_integer("seed", 42, "Random seed.")
flags.DEFINE_boolean("learner", False, "Whether this is a learner.")
flags.DEFINE_boolean("actor", False, "Whether this is an actor.")
flags.DEFINE_string("ip", "localhost", "IP address of the learner.")
flags.DEFINE_multi_string("demo_path", None, "Path to the demo data.")
flags.DEFINE_string(
    "demo_split",
    None,
    "Canonical Bottle v8 train/policy-gate split JSON.",
)
flags.DEFINE_string("demo_buffer_path", None, "Path to folder of demo buffers.")
flags.DEFINE_string("checkpoint_path", None, "Path to save checkpoints.")
flags.DEFINE_integer("eval_checkpoint_step", 0, "Step to evaluate the checkpoint.")
flags.DEFINE_integer("eval_n_trajs", 0, "Number of trajectories to evaluate.")
flags.DEFINE_integer("pretrain_steps", 20_000, "Number of pretraining steps.")
flags.DEFINE_integer(
    "max_intervention_transitions",
    0,
    "Stop one DAgger collection iteration after this many LB correction "
    "transitions; 0 keeps the legacy unbounded online loop.",
)
flags.DEFINE_integer(
    "dagger_finetune_steps",
    5_000,
    "Supervised updates after bounded DAgger collection completes.",
)
flags.DEFINE_bool(
    "policy_argmax",
    True,
    "Use deterministic mode actions for BC/HG-DAgger robot execution.",
)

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


def _set_policy_ready_event(env, event):
    current = env
    visited = set()
    while current is not None and id(current) not in visited:
        visited.add(id(current))
        setter = getattr(current, "set_policy_ready_event", None)
        if setter is not None:
            setter(event)
            return True
        current = getattr(current, "env", None)
    return False


def _episode_end_reason(reward, truncated, info):
    if bool(info.get("manual_failure_requested", False)):
        return "manual_failure"
    if bool(info.get("manual_success_requested", False)):
        return "manual_success"
    if float(reward) > 0.0 or bool(info.get("succeed", False)):
        return "reward_success"
    if bool(info.get("manual_reset_requested", False)):
        return "manual_reset"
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
            f"HG-DAgger episode boundary {reason!r} failed to stop robot motion"
        )
    return True


def _actor_start_step(checkpoint_path):
    files = glob.glob(
        os.path.join(checkpoint_path or "", "demo_buffer", "transitions_*.pkl")
    )
    if not files:
        return 0
    latest = natsorted(files)[-1]
    return int(os.path.splitext(os.path.basename(latest))[0].split("_")[-1]) + 1


def _saved_intervention_transition_count(checkpoint_path):
    """Count persisted, non-overlapping DAgger correction chunks."""
    count = 0
    for path in glob.glob(
        os.path.join(checkpoint_path or "", "demo_buffer", "transitions_*.pkl")
    ):
        with open(path, "rb") as stream:
            transitions = pkl.load(stream)
        if not isinstance(transitions, list):
            raise RuntimeError(f"invalid DAgger correction chunk: {path}")
        count += len(transitions)
    return count


def _dump_intervention_transitions(checkpoint_path, actor_step, transitions):
    """Persist one correction chunk and clear it only after a successful write."""
    if not transitions:
        return None
    demo_buffer_path = os.path.join(checkpoint_path, "demo_buffer")
    os.makedirs(demo_buffer_path, exist_ok=True)
    path = os.path.join(
        demo_buffer_path,
        f"transitions_{int(actor_step)}.pkl",
    )
    if os.path.exists(path):
        raise RuntimeError(f"refusing to overwrite DAgger correction chunk: {path}")
    with open(path, "wb") as stream:
        pkl.dump(transitions, stream)
        stream.flush()
        os.fsync(stream.fileno())
    transitions.clear()
    return path


class CountingMemoryEfficientReplayBufferDataStore(
    MemoryEfficientReplayBufferDataStore
):
    """Replay store with an exact counter for new Agentlace inserts."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._count_online_inserts = False
        self._online_insert_count = 0
        self._online_insert_lock = threading.Lock()

    def begin_counting_online_inserts(self):
        with self._online_insert_lock:
            self._online_insert_count = 0
            self._count_online_inserts = True

    @property
    def online_insert_count(self):
        with self._online_insert_lock:
            return int(self._online_insert_count)

    def insert(self, data_dict):
        super().insert(data_dict)
        with self._online_insert_lock:
            if self._count_online_inserts:
                self._online_insert_count += 1


should_reset = False

def on_press(key):
    global should_reset
    if key == keyboard.Key.esc:
        should_reset = True
        print("ESC pressed. Resetting...")

# Start the keyboard listener in a non-blocking way


##############################################################################


def actor(agent: BCAgent, data_store, env, sampling_rng):
    """
    This is the actor loop, which runs when "--actor" is set to True.
    """
    if FLAGS.eval_checkpoint_step:
        global should_reset
        listener = keyboard.Listener(on_press=on_press)
        listener.start()
        pure_success_counter = 0
        raw_success_counter = 0
        contaminated_episodes = 0
        success_time_list = []
        episode_step_list = []

        ckpt = checkpoints.restore_checkpoint(
            os.path.abspath(FLAGS.checkpoint_path),
            agent.state,
            step=FLAGS.eval_checkpoint_step,
        )
        agent = agent.replace(state=ckpt)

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
                actions = agent.sample_actions(
                    observations=jax.device_put(obs),
                    argmax=FLAGS.policy_argmax,
                    seed=key,
                )
                actions = np.asarray(jax.device_get(actions))

                next_obs, reward, done, truncated, info = env.step(actions)
                intervention_steps += int(bool(info.get("left", False)))
                manual_success = bool(
                    manual_success
                    or info.get("manual_success_requested", False)
                )
                obs = next_obs
                step += 1

                if done or truncated or should_reset:
                    reason = (
                        "operator_reset"
                        if should_reset and not (done or truncated)
                        else _episode_end_reason(reward, truncated, info)
                    )
                    _stop_episode_motion(env, reason)
                    operator_reset = bool(should_reset)
                    should_reset = False
                    elapsed_s = time.time() - start_time
                    raw_success = bool(float(reward) > 0.0)
                    pure_success = bool(
                        raw_success
                        and intervention_steps == 0
                        and not manual_success
                        and not operator_reset
                    )
                    raw_success_counter += int(raw_success)
                    pure_success_counter += int(pure_success)
                    contaminated_episodes += int(
                        intervention_steps > 0
                        or manual_success
                        or operator_reset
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
                        "operator_reset": operator_reset,
                        "truncated": bool(truncated),
                    }
                    print(
                        "[dagger_eval][episode] "
                        f"{json.dumps(result, sort_keys=True)}"
                    )
                    break

        listener.stop()
        summary = {
            "algorithm": "hg_dagger",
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
        print(f"[dagger_eval][summary] {json.dumps(summary, sort_keys=True)}")
        return  # after done eval, return and exit

    start_step = _actor_start_step(FLAGS.checkpoint_path)
    target_intervention_transitions = int(
        FLAGS.max_intervention_transitions
    )
    saved_intervention_transitions = (
        _saved_intervention_transition_count(FLAGS.checkpoint_path)
    )
    if (
        target_intervention_transitions > 0
        and saved_intervention_transitions >= target_intervention_transitions
    ):
        print_green(
            f"DAgger correction target already satisfied: "
            f"{saved_intervention_transitions}/"
            f"{target_intervention_transitions}"
        )
        return

    client = TrainerClient(
        "actor_env",
        FLAGS.ip,
        make_trainer_config(),
        data_store,
        wait_for_server=True,
        timeout_ms=3000,
    )

    policy_ready = threading.Event()

    # Function to update the agent with new params
    def update_params(params):
        nonlocal agent
        agent = agent.replace(state=agent.state.replace(params=params))
        if not policy_ready.is_set():
            print_green(
                "received trained BC/HG-DAgger network; deterministic policy "
                "control is enabled when LB is released"
            )
        policy_ready.set()

    client.recv_network_callback(update_params)
    _set_policy_ready_event(env, policy_ready)
    print_green(
        "waiting for the learner to publish a restored/trained BC network "
        "before sampling the first robot action"
    )
    while not policy_ready.wait(timeout=1.0):
        pass

    demo_transitions = []

    obs, _ = env.reset()
    done = False

    # training loop
    timer = Timer()
    running_return = 0.0
    already_intervened = False
    intervention_count = 0
    intervention_steps = 0
    collected_intervention_transitions = saved_intervention_transitions

    pbar = tqdm.tqdm(range(start_step, config.max_steps), dynamic_ncols=True)
    for step in pbar:
        timer.tick("total")

        with timer.context("sample_actions"):
            sampling_rng, key = jax.random.split(sampling_rng)
            actions = agent.sample_actions(
                observations=jax.device_put(obs),
                seed=key,
                argmax=FLAGS.policy_argmax,
            )
            actions = np.asarray(jax.device_get(actions))

        # Step environment
        with timer.context("step_env"):

            next_obs, reward, done, truncated, info = env.step(actions)
            if "left" in info:
                info.pop('left')
            if "right" in info:
                info.pop('right')
            skip_replay_transition = bool(
                info.pop("skip_replay_transition", False)
            )

            # override the action with the intervention action
            actions = np.asarray(
                info.pop("executed_action", actions), dtype=np.float32
            )
            intervened = False
            if "intervene_action" in info:
                actions = np.asarray(
                    info.pop("intervene_action"), dtype=np.float32
                )
                intervened = True
                intervention_steps += 1
                if not already_intervened:
                    intervention_count += 1
                already_intervened = True
            else:
                already_intervened = False

            reward = np.asarray(reward, dtype=np.float32)
            running_return += reward
            transition = dict(
                observations=obs,
                actions=actions,
                next_observations=next_obs,
                rewards=reward,
                masks=1.0 - done,
                dones=done,
            )
            collect_intervention = bool(
                intervened
                and not skip_replay_transition
                and (
                    target_intervention_transitions <= 0
                    or collected_intervention_transitions
                    < target_intervention_transitions
                )
            )
            if collect_intervention:
                # MemoryEfficientReplayBuffer reconstructs pixels across
                # adjacent inserts. DAgger corrections are sparse and not
                # adjacent Policy steps, so make every supervised correction
                # its own one-transition sequence. BC uses observations/actions
                # only; the artificial terminal mask prevents image leakage
                # from a later, unrelated correction.
                correction_transition = copy.deepcopy(transition)
                correction_transition["masks"] = np.float32(0.0)
                correction_transition["dones"] = True
                data_store.insert(correction_transition)
                demo_transitions.append(correction_transition)
                collected_intervention_transitions += 1
                if (
                    collected_intervention_transitions == 1
                    or collected_intervention_transitions % 50 == 0
                    or (
                        target_intervention_transitions > 0
                        and collected_intervention_transitions
                        == target_intervention_transitions
                    )
                ):
                    print_green(
                        "DAgger LB correction transitions: "
                        f"{collected_intervention_transitions}/"
                        f"{target_intervention_transitions or 'unbounded'}"
                    )

            obs = next_obs
            if done or truncated:
                _stop_episode_motion(
                    env,
                    _episode_end_reason(reward, truncated, info),
                )
                info['episode']['intervention_count'] = intervention_count
                info['episode']['intervention_steps'] = intervention_steps
                stats = {"environment": info}  # send stats to the learner to log
                client.request("send-stats", stats)
                pbar.set_description(f"last return: {running_return}")
                running_return = 0.0
                intervention_count = 0
                intervention_steps = 0
                already_intervened = False
                client.update()
                target_reached = bool(
                    target_intervention_transitions > 0
                    and collected_intervention_transitions
                    >= target_intervention_transitions
                )
                if target_reached:
                    chunk_path = _dump_intervention_transitions(
                        FLAGS.checkpoint_path,
                        step,
                        demo_transitions,
                    )
                    client.update()
                    print_green(
                        "completed one DAgger collection iteration at an "
                        "episode boundary: "
                        f"{collected_intervention_transitions} correction "
                        f"transitions; final_chunk={chunk_path}"
                    )
                    return
                obs, _ = env.reset()

        if step > 0 and config.buffer_period > 0 and step % config.buffer_period == 0:
            _dump_intervention_transitions(
                FLAGS.checkpoint_path,
                step,
                demo_transitions,
            )

        timer.tock("total")

        if step % config.log_period == 0:
            stats = {"timer": timer.get_average_times()}
            client.request("send-stats", stats)


##############################################################################


def learner(
    rng,
    agent: BCAgent,
    demo_buffer,
    wandb_logger=None,
    *,
    initial_correction_count=0,
):
    """
    The learner loop, which runs when "--learner" is set to True.
    """
    learner_step = 0

    def stats_callback(type: str, payload: dict) -> dict:
        """Callback for when server receives stats request."""
        assert type == "send-stats", f"Invalid request type: {type}"
        if wandb_logger is not None:
            wandb_logger.log(payload, step=learner_step)
        return {}  # not expecting a response

    demo_iterator = demo_buffer.get_iterator(
        sample_args={
            "batch_size": config.batch_size,
            "pack_obs_and_next_obs": True,
        },
        device=sharding.replicate(),
    )

    # Pretrain BC policy to get started
    update_step = 0
    if FLAGS.pretrain_steps:
        if os.path.isdir(
            os.path.join(
                FLAGS.checkpoint_path, f"checkpoint_{FLAGS.pretrain_steps}"
            )
        ):
            print_green(
                f"BC checkpoint at {FLAGS.pretrain_steps} steps found, restoring BC checkpoint"
            )
            ckpt = checkpoints.restore_checkpoint(
                os.path.abspath(FLAGS.checkpoint_path), agent.state, step=FLAGS.pretrain_steps
            )
            agent = agent.replace(state=ckpt)
            update_step = FLAGS.pretrain_steps
        else:
            update_step = 0
            print_yellow(
                f"No BC checkpoint at {FLAGS.pretrain_steps} steps found, starting from scratch"
            )
            for step in tqdm.tqdm(
                range(FLAGS.pretrain_steps),
                dynamic_ncols=True,
                desc="bc_pretraining",
            ):
                update_step += 1
                batch = next(demo_iterator)
                agent, bc_update_info = agent.update(batch)
                if update_step % config.log_period == 0 and wandb_logger:
                    wandb_logger.log({"bc": bc_update_info}, step=update_step)
            checkpoints.save_checkpoint(
                os.path.abspath(FLAGS.checkpoint_path), agent.state, step=update_step, keep=20
            )
            print_green("bc pretraining done and saved checkpoint")

    agent = jax.block_until_ready(agent)
    learner_step = update_step
    target_correction_count = int(FLAGS.max_intervention_transitions)
    finetune_steps = int(FLAGS.dagger_finetune_steps)
    if target_correction_count < 0:
        raise ValueError("max_intervention_transitions must be >= 0")
    if finetune_steps < 0:
        raise ValueError("dagger_finetune_steps must be >= 0")
    if target_correction_count > 0 and finetune_steps <= 0:
        raise ValueError(
            "bounded DAgger requires dagger_finetune_steps > 0"
        )
    final_fixed_step = update_step + finetune_steps
    if (
        target_correction_count > 0
        and os.path.isdir(
            os.path.join(
                FLAGS.checkpoint_path,
                f"checkpoint_{final_fixed_step}",
            )
        )
    ):
        raise RuntimeError(
            f"bounded DAgger output checkpoint already exists: "
            f"checkpoint_{final_fixed_step}"
        )

    # Do not expose a randomly initialized network to the robot.  The server
    # becomes available only after a compatible BC checkpoint was restored or
    # offline pretraining completed.
    server = TrainerServer(make_trainer_config(), request_callback=stats_callback)
    server.register_data_store("actor_env", demo_buffer)
    server.start(threaded=True)
    server.publish_network(agent.state.params)
    print_green("published trained BC/HG-DAgger network to actor")

    timer = Timer()
    if target_correction_count > 0:
        progress = tqdm.tqdm(
            total=target_correction_count,
            initial=min(
                int(initial_correction_count),
                target_correction_count,
            ),
            dynamic_ncols=True,
            desc="dagger_lb_corrections",
        )
        last_count = int(initial_correction_count)
        while last_count < target_correction_count:
            current_count = min(
                int(initial_correction_count)
                + int(demo_buffer.online_insert_count),
                target_correction_count,
            )
            progress.update(current_count - last_count)
            last_count = current_count
            if last_count < target_correction_count:
                time.sleep(0.2)
        progress.close()
        print_green(
            f"received exactly {target_correction_count} DAgger LB "
            f"correction transitions; starting {finetune_steps} fixed "
            "supervised updates"
        )

        for offset in tqdm.tqdm(
            range(1, finetune_steps + 1),
            dynamic_ncols=True,
            desc="dagger_finetune",
        ):
            learner_step = update_step + offset
            with timer.context("train"):
                batch = next(demo_iterator)
                agent, update_info = agent.update(batch)
            if learner_step % config.log_period == 0 and wandb_logger:
                wandb_logger.log(update_info, step=learner_step)
                wandb_logger.log(
                    {"timer": timer.get_average_times()},
                    step=learner_step,
                )

        agent = jax.block_until_ready(agent)
        checkpoints.save_checkpoint(
            os.path.abspath(FLAGS.checkpoint_path),
            agent.state,
            step=final_fixed_step,
            keep=100,
        )
        server.publish_network(agent.state.params)
        summary = {
            "algorithm": "hg_dagger",
            "bc_checkpoint_step": int(update_step),
            "correction_transitions": target_correction_count,
            "finetune_updates": finetune_steps,
            "final_checkpoint_step": int(final_fixed_step),
            "total_replay_rows": int(len(demo_buffer)),
        }
        print_green(
            "completed bounded DAgger iteration: "
            f"{json.dumps(summary, sort_keys=True)}"
        )
        return

    for step in tqdm.tqdm(range(update_step + 1, config.max_steps), dynamic_ncols=True, desc="learner"):
        learner_step = step

        with timer.context("train"):
            batch = next(demo_iterator)
            agent, update_info = agent.update(
                batch,
            )
  
        # publish the updated network
        if step > 0 and step % (config.steps_per_update) == 0:
            agent = jax.block_until_ready(agent)
            server.publish_network(agent.state.params)

        if step % config.log_period == 0 and wandb_logger:
            wandb_logger.log(update_info, step=step)
            wandb_logger.log({"timer": timer.get_average_times()}, step=step)

        if step > 0 and config.checkpoint_period and step % config.checkpoint_period == 0:
            checkpoints.save_checkpoint(
                os.path.abspath(FLAGS.checkpoint_path), agent.state, step=step, keep=100
            )



##############################################################################


def main(_):
    global config
    if bool(FLAGS.learner) == bool(FLAGS.actor):
        raise ValueError("HG-DAgger requires exactly one learner/actor role")
    if FLAGS.exp_name == "bottle_insertion":
        expected_buffer = (
            Path(FLAGS.checkpoint_path).expanduser().resolve() / "demo_buffer"
        )
        if Path(FLAGS.demo_buffer_path).expanduser().resolve() != expected_buffer:
            raise ValueError(
                "Bottle HG-DAgger demo_buffer_path must belong to its "
                "imitation checkpoint root"
            )
        preflight_imitation_entrypoint(
            checkpoint_path=FLAGS.checkpoint_path,
            demo_split=FLAGS.demo_split,
            mode="dagger_learner" if FLAGS.learner else "dagger_actor",
            demo_paths=FLAGS.demo_path,
        )
    config = CONFIG_MAPPING[FLAGS.exp_name]()

    assert config.batch_size % num_devices == 0
    # seed
    rng = jax.random.PRNGKey(FLAGS.seed)
    rng, sampling_rng = jax.random.split(rng)

    assert FLAGS.exp_name in CONFIG_MAPPING, 'Experiment folder not found.'
    env = config.get_environment(fake_env=FLAGS.learner, 
                                 save_video=False, 
                                 classifier=FLAGS.actor)
    env = RecordEpisodeStatistics(env)

    rng, sampling_rng = jax.random.split(rng)
    agent: BCAgent = make_bc_agent(
        seed=FLAGS.seed,
        sample_obs=env.observation_space.sample(),
        sample_action=env.action_space.sample(),
        image_keys=config.image_keys,
        encoder_type=config.encoder_type,
    )

    # replicate agent across devices
    # need the jnp.array to avoid a bug where device_put doesn't recognize primitives
    agent: BCAgent = jax.device_put(
        jax.tree_map(jnp.array, agent), sharding.replicate()
    )

    if FLAGS.learner:
        sampling_rng = jax.device_put(sampling_rng, device=sharding.replicate())
        wandb_logger = make_wandb_logger(
            project="hil-serl",
            description=FLAGS.exp_name,
            debug=FLAGS.debug,
        )
        demo_buffer = CountingMemoryEfficientReplayBufferDataStore(
            env.observation_space,
            env.action_space,
            capacity=50000,
            image_keys=config.image_keys,
        )

        assert FLAGS.demo_path is not None or FLAGS.demo_buffer_path is not None

        initial_correction_count = 0
        for file in glob.glob(os.path.join(FLAGS.demo_buffer_path, "*.pkl")):
            with open(file, "rb") as f:
                transitions = pkl.load(f)
                initial_correction_count += len(transitions)
                for transition in transitions:
                    demo_buffer.insert(transition)
        print_green(
            f"Loaded {initial_correction_count} persisted DAgger correction "
            f"transitions. Replay rows: {len(demo_buffer)}"
        )
        offline_demo_count = 0
        for path in FLAGS.demo_path:
            with open(path, "rb") as f:
                transitions = pkl.load(f)
                offline_demo_count += len(transitions)
                for transition in transitions:
                    demo_buffer.insert(transition)
        demo_buffer.begin_counting_online_inserts()
        print(
            f"offline Demo transitions: {offline_demo_count}; "
            f"initial corrections: {initial_correction_count}; "
            f"replay rows: {len(demo_buffer)}"
        )
        
        # learner loop
        print_green("starting learner loop")
        learner(
            sampling_rng,
            agent,
            demo_buffer=demo_buffer,
            wandb_logger=wandb_logger,
            initial_correction_count=initial_correction_count,
        )

    elif FLAGS.actor:
        sampling_rng = jax.device_put(sampling_rng, sharding.replicate())
        data_store = QueuedDataStore(50000)  # the queue size on the actor
        
        actor(
            agent, 
            data_store,
            env, 
            sampling_rng, 
            )

    else:
        raise NotImplementedError("Must be either a learner or an actor")


if __name__ == "__main__":
    app.run(main)
