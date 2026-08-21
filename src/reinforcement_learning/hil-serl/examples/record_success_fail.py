import copy
import queue
import select
import sys
import termios
import time
import tty

from absl import app, flags
import numpy as np
from pynput import keyboard
from tqdm import tqdm

from experiments.mappings import CONFIG_MAPPING
from reward_data_utils import DEFAULT_DATA_ROOT, RewardSampleWriter, make_reward_session_dir

FLAGS = flags.FLAGS
flags.DEFINE_string("exp_name", None, "Name of experiment corresponding to folder.")
flags.DEFINE_integer("successes_needed", 200, "Number of successful transistions to collect.")
flags.DEFINE_string(
    "output_dir",
    None,
    "Explicit reward session directory. Default: <output_root>/reward/MM_DD/HH_MM.",
)
flags.DEFINE_string(
    "output_root",
    str(DEFAULT_DATA_ROOT),
    "Data root under which reward/MM_DD/HH_MM session directories are created.",
)
flags.DEFINE_integer(
    "failure_stride",
    3,
    "Record one failure every N non-success steps to keep files manageable.",
)
flags.DEFINE_integer(
    "max_failures",
    5000,
    "Maximum failure samples to save. Use 0 for unlimited.",
)
flags.DEFINE_bool(
    "confirm",
    True,
    "Require typing START before creating the live robot environment.",
)
flags.DEFINE_enum(
    "control_source",
    "keyboard",
    ["keyboard", "vr"],
    "Manual control source for classifier collection. keyboard writes small joint moves "
    "through RokaeEnv; vr observes the existing VR teleop path.",
)
flags.DEFINE_enum(
    "label_source",
    "auto",
    ["auto", "keyboard", "vr_buttons"],
    "How to label reward data. auto uses right-controller A/B buttons in VR mode "
    "and keyboard SPACE/C otherwise.",
)
flags.DEFINE_float(
    "post_reset_wait_sec",
    3.0,
    "Extra settle time after each home/reset before the next reward trajectory can start.",
)
flags.DEFINE_enum(
    "manual_reset_after_label",
    "auto",
    ["auto", "true", "false"],
    "Whether a human label ends the current reward trajectory without auto-resetting the robot. "
    "auto enables this for --control_source=vr --label_source=vr_buttons.",
)
flags.DEFINE_enum(
    "skip_initial_reset",
    "auto",
    ["auto", "true", "false"],
    "Whether reward collection should skip the startup env.reset() that homes through /arm/set_joint. "
    "auto enables this for VR-button manual-reset reward collection.",
)
flags.DEFINE_enum(
    "initial_servo_on",
    "auto",
    ["auto", "true", "false"],
    "Whether startup should enable RL servo without homing. auto enables this when startup env.reset() "
    "is skipped for VR-button reward collection.",
)
flags.DEFINE_bool(
    "reset_on_env_done",
    False,
    "Reset when the environment reward/done says success. Default false because classifier labels "
    "should come from the human pressing SPACE.",
)
flags.DEFINE_bool(
    "reset_on_truncation",
    False,
    "Reset when the RL episode horizon is reached. Default false so 30Hz classifier collection "
    "does not auto-reset every 10 seconds.",
)


success_key = False
cancel_key = False
collection_active = False


def on_press(key):
    global success_key, cancel_key
    if not collection_active:
        return
    try:
        if str(key) == 'Key.space':
            success_key = True
        elif getattr(key, "char", None) and key.char.lower() == "c":
            cancel_key = True
    except AttributeError:
        pass


class TerminalKeyPoller:
    """Nonblocking terminal key reader for SSH sessions where pynput does not see keys."""

    def __init__(self, source, *, debug=False):
        self.source = source
        self.debug = debug
        self.enabled = False
        self._old_attrs = None

    def enable(self):
        if self.enabled or not sys.stdin.isatty():
            return
        self._old_attrs = termios.tcgetattr(sys.stdin.fileno())
        tty.setcbreak(sys.stdin.fileno())
        self.enabled = True

    def disable(self):
        if not self.enabled:
            return
        if self._old_attrs is not None:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self._old_attrs)
        self.enabled = False
        self._old_attrs = None

    def poll(self):
        global success_key, cancel_key
        if not self.enabled:
            return []
        chars = []
        while select.select([sys.stdin], [], [], 0.0)[0]:
            c = sys.stdin.read(1)
            if not c:
                break
            chars.append(c)
            if c == " ":
                success_key = True
            elif c.lower() == "c":
                cancel_key = True
            elif c == "\x03":
                raise KeyboardInterrupt
            elif hasattr(self.source, "feed_key"):
                self.source.feed_key(c)
        if self.debug and chars:
            printable = "".join("SPACE" if c == " " else c for c in chars)
            print(f"[record_success_fail] keys={printable!r}")
        return chars


class LabelEventResult:
    def __init__(self, *, started=False, success=False, cancel=False):
        self.started = bool(started)
        self.success = bool(success)
        self.cancel = bool(cancel)


class RewardLabelController:
    """State machine for keyboard labels or right-controller A/B reward collection."""

    def __init__(self, mode: str):
        if mode not in ("keyboard", "vr_buttons"):
            raise ValueError("mode must be 'keyboard' or 'vr_buttons'")
        self.mode = mode
        self.trial_active = mode == "keyboard"

    def reset_after_env_reset(self):
        self.trial_active = self.mode == "keyboard"

    def apply_events(self, events):
        started = False
        success = False
        cancel = False
        for event in events:
            if self.mode == "vr_buttons" and event == "A":
                if self.trial_active:
                    success = True
                    self.trial_active = False
                else:
                    self.trial_active = True
                    started = True
            elif self.mode == "vr_buttons" and event == "B":
                if self.trial_active:
                    cancel = True
                    self.trial_active = False
            elif event == "success" and self.trial_active:
                success = True
                self.trial_active = False
            elif event == "cancel" and self.trial_active:
                cancel = True
                self.trial_active = False
        return LabelEventResult(started=started, success=success, cancel=cancel)


class VRButtonEventSource:
    """Read-only right-controller A/B edge detector on /system_vr/vr_state."""

    def __init__(self):
        self.enabled = False
        self._prev_a = False
        self._prev_b = False
        self._events = queue.Queue()
        self._subscription = None

    def attach(self, node):
        if node is None:
            return False
        try:
            from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
            from remote_common.msg import VpControl
        except Exception as exc:  # noqa: BLE001
            print(f"[record_success_fail][WARN] VR button labels unavailable: {exc}")
            return False
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self._subscription = node.create_subscription(VpControl, "/system_vr/vr_state", self._on_vr, qos)
        self.enabled = True
        return True

    def _on_vr(self, msg):
        if not bool(getattr(msg, "online", False)):
            self._prev_a = False
            self._prev_b = False
            return
        a = bool(getattr(msg, "button_a", False))
        b = bool(getattr(msg, "button_b", False))
        if a and not self._prev_a:
            self._events.put("A")
        if b and not self._prev_b:
            self._events.put("B")
        self._prev_a = a
        self._prev_b = b

    def poll(self):
        events = []
        try:
            while True:
                events.append(self._events.get_nowait())
        except queue.Empty:
            return events

    def drain(self):
        self.poll()


def resolve_label_source(control_source: str, label_source: str) -> str:
    if label_source == "auto":
        return "vr_buttons" if control_source == "vr" else "keyboard"
    return label_source


def resolve_manual_reset_after_label(control_source: str, label_source: str, value: str) -> bool:
    if value == "auto":
        return control_source == "vr" and label_source == "vr_buttons"
    return value == "true"


def resolve_skip_initial_reset(
    control_source: str,
    label_source: str,
    manual_reset_after_label: bool,
    value: str,
) -> bool:
    if value == "auto":
        return control_source == "vr" and label_source == "vr_buttons" and manual_reset_after_label
    return value == "true"


def resolve_initial_servo_on(control_source: str, label_source: str, skip_initial_reset: bool, value: str) -> bool:
    if value == "auto":
        return control_source == "vr" and label_source == "vr_buttons" and skip_initial_reset
    return value == "true"


def find_intervention_source(env):
    cur = env
    seen = set()
    while cur is not None and id(cur) not in seen:
        seen.add(id(cur))
        source = getattr(cur, "__dict__", {}).get("source")
        if source is not None:
            return source
        cur = getattr(cur, "env", None)
    return None


def find_servo_env(env):
    cur = env
    seen = set()
    while cur is not None and id(cur) not in seen:
        seen.add(id(cur))
        if hasattr(cur, "_switch_servo"):
            return cur
        cur = getattr(cur, "env", None)
    return None


def find_ros_node(env):
    cur = env
    seen = set()
    while cur is not None and id(cur) not in seen:
        seen.add(id(cur))
        node = getattr(cur, "__dict__", {}).get("node")
        if node is not None:
            return node
        cur = getattr(cur, "env", None)
    return None


def set_reward_collection_reset_options(
    env,
    *,
    human_reset_prompt=None,
    reset_settle_sec=None,
):
    cur = env
    seen = set()
    while cur is not None and id(cur) not in seen:
        seen.add(id(cur))
        cfg = getattr(cur, "__dict__", {}).get("config")
        if cfg is not None:
            if human_reset_prompt is not None and hasattr(cfg, "HUMAN_RESET_PROMPT"):
                cfg.HUMAN_RESET_PROMPT = bool(human_reset_prompt)
            if reset_settle_sec is not None and hasattr(cfg, "RESET_SETTLE_SEC"):
                cfg.RESET_SETTLE_SEC = float(reset_settle_sec)
        cur = getattr(cur, "env", None)


def get_raw_camera_images(env):
    cur = env
    seen = set()
    while cur is not None and id(cur) not in seen:
        seen.add(id(cur))
        getter = getattr(cur, "get_raw_images", None)
        if getter is not None:
            raw = getter()
            if raw is None:
                return None
            return {k: v.copy() for k, v in raw.items()}
        cur = getattr(cur, "env", None)
    return None


def attach_raw_observations(transition, env, raw_observations=None, raw_next_observations=None):
    if raw_observations is None:
        raw_observations = get_raw_camera_images(env)
    if raw_observations:
        transition["raw_observations"] = {
            k: v.copy() for k, v in raw_observations.items()
        }
    if raw_next_observations is None:
        raw_next_observations = get_raw_camera_images(env)
    if raw_next_observations:
        transition["raw_next_observations"] = {
            k: v.copy() for k, v in raw_next_observations.items()
        }
    return transition


def episode_reset_reason(
    done,
    truncated,
    human_success,
    *,
    manual_reset_after_label=False,
    reset_on_env_done=False,
    reset_on_truncation=False,
):
    if human_success:
        if manual_reset_after_label:
            return None
        return "human_success"
    if reset_on_env_done and done:
        return "env_done"
    if reset_on_truncation and truncated:
        return "truncated"
    return None


def zero_action_for(env):
    target = find_servo_env(env)
    if target is not None and hasattr(target, "hold_action"):
        return target.hold_action()
    shape = getattr(env.action_space, "shape", None)
    if shape is None:
        shape = env.action_space.sample().shape
    return np.zeros(shape, dtype=np.float32)


def observe_without_recording(env):
    return env.step(zero_action_for(env))


def engage_servo_for_collection(env) -> bool:
    target = find_servo_env(env)
    if target is None:
        print("[record_success_fail][WARN] could not find RokaeEnv servo helper; "
              "startup servo was not switched on.")
        return False
    sync = getattr(target, "_sync_joint_target_to_actual", None)
    if sync is not None:
        sync(
            "manual-reset reward collection before enabling RL servo",
            samples=2,
            sample_dt=0.03,
        )
    elif hasattr(target, "_write_joint_target") and hasattr(target, "_cur_joints"):
        target._write_joint_target(target._cur_joints())
    ok = bool(target._switch_servo(True))
    if not ok:
        return False
    if sync is not None:
        sync(
            "manual-reset reward collection after enabling RL servo",
            samples=1,
            sample_dt=0.0,
        )
    return True


def reset_for_collection(env, poller, source, label_controller, *, enable_terminal=True):
    global collection_active, success_key, cancel_key
    collection_active = False
    poller.disable()
    obs, info = env.reset()
    if hasattr(source, "clear"):
        source.clear()
    success_key = False
    cancel_key = False
    label_controller.reset_after_env_reset()
    if FLAGS.control_source == "vr":
        if label_controller.mode == "vr_buttons":
            print("[record_success_fail] VR CONTROL READY: place the object, press right A to START; "
                  "hold LB to move; press right A again for SUCCESS; right B=CANCEL this trajectory.")
        else:
            print("[record_success_fail] VR CONTROL ACTIVE: move with the VR teleop controller; "
                  "SPACE=success; C=cancel this trial. Python is observing passively.")
    else:
        print("[record_success_fail] CONTROL ACTIVE: hold q/a w/s e/d r/f t/g y/h u/j; "
              "o=open; p=close; SPACE=success; C=cancel this trial.")
    if enable_terminal:
        poller.enable()
    collection_active = True
    return obs, info


def start_collection(
    env,
    poller,
    source,
    label_controller,
    *,
    enable_terminal=True,
    skip_initial_reset=False,
    initial_servo_on=False,
    control_source="keyboard",
):
    global collection_active, success_key, cancel_key
    if not skip_initial_reset:
        return reset_for_collection(
            env,
            poller,
            source,
            label_controller,
            enable_terminal=enable_terminal,
        )

    collection_active = False
    poller.disable()
    if hasattr(source, "clear"):
        source.clear()
    success_key = False
    cancel_key = False
    label_controller.reset_after_env_reset()
    if control_source == "vr":
        print("[record_success_fail] VR MANUAL RESET READY: manually home/reset/place the object, "
              "then press right A to START. Startup env.reset() was skipped.")
    else:
        print("[record_success_fail] MANUAL RESET READY: startup env.reset() was skipped.")
    if initial_servo_on:
        print("[record_success_fail] enabling RL servo at current pose without /arm/set_joint ...")
        if not engage_servo_for_collection(env):
            raise RuntimeError("failed to enable RL servo at current pose")
    if enable_terminal:
        poller.enable()
    collection_active = True
    obs, _, _, _, _ = observe_without_recording(env)
    return obs, {"initial_reset_skipped": True}


def print_summary(writer: RewardSampleWriter, summary_path):
    print(f"[record_success_fail] session_dir={writer.session_dir}")
    print(f"[record_success_fail] success={writer.success_count} failure={writer.failure_count}")
    print(f"[record_success_fail] summary={summary_path}")


def main(_):
    global success_key, cancel_key, collection_active
    if FLAGS.exp_name is None:
        raise SystemExit("--exp_name is required")
    if FLAGS.failure_stride <= 0:
        raise SystemExit("--failure_stride must be positive")
    if FLAGS.post_reset_wait_sec < 0:
        raise SystemExit("--post_reset_wait_sec must be non-negative")
    label_source = resolve_label_source(FLAGS.control_source, FLAGS.label_source)
    manual_reset_after_label = resolve_manual_reset_after_label(
        FLAGS.control_source,
        label_source,
        FLAGS.manual_reset_after_label,
    )
    skip_initial_reset = resolve_skip_initial_reset(
        FLAGS.control_source,
        label_source,
        manual_reset_after_label,
        FLAGS.skip_initial_reset,
    )
    initial_servo_on = resolve_initial_servo_on(
        FLAGS.control_source,
        label_source,
        skip_initial_reset,
        FLAGS.initial_servo_on,
    )

    print("Reward-classifier data collection will create a LIVE RokaeEnv.")
    if FLAGS.control_source == "vr":
        print("Controls: use the existing VR teleop path; hold LB to move the left arm.")
        print("Python will not write joint actions in VR mode; it only observes and labels.")
        if label_source == "vr_buttons":
            print("Reward labels: right A=start trajectory, right A again=success, right B=cancel trajectory.")
    else:
        print("Controls: hold q/a w/s e/d r/f t/g y/h u/j for joints; o=open; p=close.")
    if label_source == "keyboard":
        print("Press SPACE only when the current observation is a true task success.")
        print("Press C to cancel the current trial and delete its saved failure samples.")
    if manual_reset_after_label:
        print("Manual reset after label: enabled. A/B ends recording only; reset/home the robot manually.")
    else:
        print(f"Post-reset settle wait: {FLAGS.post_reset_wait_sec:.1f}s after each home/reset.")
    if skip_initial_reset:
        print("Initial reset: skipped. Manually reset/home the robot before pressing right A.")
    if initial_servo_on:
        print("Initial servo: will enable RL servo at the current pose without /arm/set_joint.")
    print("Samples are saved immediately; press Ctrl+C to write summary.json and stop.")
    if not FLAGS.reset_on_truncation:
        print("Classifier collection will not auto-reset at the 10s RL horizon; human labels control reset.")
    session_dir = make_reward_session_dir(
        output_dir=FLAGS.output_dir,
        output_root=FLAGS.output_root,
    )
    writer = RewardSampleWriter(session_dir, FLAGS.exp_name)
    print(f"Reward samples will be saved one-by-one under: {writer.session_dir}")
    if FLAGS.confirm:
        text = input("Type START when estop/home/cameras/gripper/workspace are ready: ")
        if text.strip() != "START":
            raise SystemExit("aborted before creating live robot environment")

    listener = keyboard.Listener(
        on_press=on_press)
    listener.start()
    assert FLAGS.exp_name in CONFIG_MAPPING, 'Experiment folder not found.'
    config = CONFIG_MAPPING[FLAGS.exp_name]()
    env = config.get_environment(
        fake_env=False,
        save_video=False,
        classifier=False,
        intervention_source=FLAGS.control_source,
    )
    if label_source == "vr_buttons":
        set_reward_collection_reset_options(
            env,
            human_reset_prompt=False,
            reset_settle_sec=FLAGS.post_reset_wait_sec,
        )
    else:
        set_reward_collection_reset_options(
            env,
            reset_settle_sec=FLAGS.post_reset_wait_sec,
        )
    source = find_intervention_source(env)
    if source is None:
        print("[record_success_fail][WARN] could not find intervention source; "
              "terminal joint keys will not move the robot.")
    elif not sys.stdin.isatty() and label_source == "keyboard":
        print("[record_success_fail][WARN] stdin is not a TTY; terminal key fallback disabled.")
    poller = TerminalKeyPoller(source, debug=False)
    enable_terminal = label_source == "keyboard" or FLAGS.control_source == "keyboard"
    label_controller = RewardLabelController(label_source)
    vr_buttons = None
    if label_source == "vr_buttons":
        vr_buttons = VRButtonEventSource()
        if vr_buttons.attach(find_ros_node(env)):
            print("[record_success_fail] listening for right-controller A/B on /system_vr/vr_state")
        else:
            print("[record_success_fail][WARN] right-controller A/B labels are not available; "
                  "fall back to --label_source=keyboard if needed.")

    obs, _ = start_collection(
        env,
        poller,
        source,
        label_controller,
        enable_terminal=enable_terminal,
        skip_initial_reset=skip_initial_reset,
        initial_servo_on=initial_servo_on,
        control_source=FLAGS.control_source,
    )
    if vr_buttons is not None:
        vr_buttons.drain()
    writer.begin_trial()
    success_needed = FLAGS.successes_needed
    pbar = tqdm(total=success_needed, initial=min(writer.success_count, success_needed))
    failure_step = 0

    try:
        while writer.success_count < success_needed:
            keys = poller.poll()
            events = []
            if success_key:
                events.append("success")
                success_key = False
            if cancel_key:
                events.append("cancel")
                cancel_key = False
            if vr_buttons is not None:
                events.extend(vr_buttons.poll())
            label_events = label_controller.apply_events(events)
            if label_events.started:
                if manual_reset_after_label and FLAGS.control_source == "vr":
                    obs, _, _, _, _ = observe_without_recording(env)
                writer.begin_trial()
                failure_step = 0
                tqdm.write("[record_success_fail] started trajectory by right-controller A")
            if label_events.cancel:
                removed = writer.cancel_trial(reason="operator_cancel")
                tqdm.write(f"[record_success_fail] cancelled current trial; removed {len(removed)} samples")
                if manual_reset_after_label:
                    writer.complete_trial()
                    tqdm.write("[record_success_fail] recording ended; manually reset/home/place object, "
                               "then press right A to start the next trajectory.")
                else:
                    obs, _ = reset_for_collection(
                        env,
                        poller,
                        source,
                        label_controller,
                        enable_terminal=enable_terminal,
                    )
                    if vr_buttons is not None:
                        vr_buttons.drain()
                    writer.begin_trial()
                failure_step = 0
                continue
            if not label_controller.trial_active and not label_events.success:
                pbar.set_postfix(
                    failures=writer.failure_count,
                    status="wait_right_A",
                    events="".join(events[-4:]),
                )
                if manual_reset_after_label and FLAGS.control_source == "vr":
                    obs, _, _, _, _ = observe_without_recording(env)
                else:
                    time.sleep(1.0 / 30.0)
                continue
            raw_obs = get_raw_camera_images(env)
            actions = zero_action_for(env)
            next_obs, rew, done, truncated, info = env.step(actions)
            raw_next_obs = get_raw_camera_images(env)
            if "intervene_action" in info:
                actions = info["intervene_action"]

            transition = copy.deepcopy(
                dict(
                    observations=obs,
                    actions=actions,
                    next_observations=next_obs,
                    rewards=rew,
                    masks=1.0 - done,
                    dones=done,
                    infos={
                        "human_classifier_collection": True,
                        "intervened": "intervene_action" in info,
                    },
                )
            )
            attach_raw_observations(
                transition,
                env,
                raw_observations=raw_obs,
                raw_next_observations=raw_next_obs,
            )

            obs = next_obs
            human_success = bool(label_events.success)
            if human_success:
                transition["infos"]["human_classifier_label"] = "success"
                transition["rewards"] = 1.0
                transition["masks"] = 0.0
                transition["dones"] = True
                path = writer.save("success", transition)
                tqdm.write(f"[record_success_fail] saved success -> {path}")
                pbar.update(1)
                done = True
                writer.complete_trial()
            else:
                failure_step += 1
                keep_failure = failure_step % FLAGS.failure_stride == 0
                under_cap = FLAGS.max_failures <= 0 or writer.failure_count < FLAGS.max_failures
                if keep_failure and under_cap:
                    transition["infos"]["human_classifier_label"] = "failure"
                    transition["rewards"] = 0.0
                    transition["masks"] = 1.0
                    transition["dones"] = False
                    writer.save("failure", transition)
            pbar.set_postfix(
                failures=writer.failure_count,
                intervened=bool("intervene_action" in info),
                keys="".join(keys[-4:]),
                events="".join(events[-4:]),
            )

            reset_reason = episode_reset_reason(
                done,
                truncated,
                human_success,
                manual_reset_after_label=manual_reset_after_label,
                reset_on_env_done=FLAGS.reset_on_env_done,
                reset_on_truncation=FLAGS.reset_on_truncation,
            )
            if reset_reason is not None:
                tqdm.write(f"[record_success_fail] reset after {reset_reason}")
                obs, _ = reset_for_collection(
                    env,
                    poller,
                    source,
                    label_controller,
                    enable_terminal=enable_terminal,
                )
                if vr_buttons is not None:
                    vr_buttons.drain()
                writer.begin_trial()
                failure_step = 0
            elif human_success and manual_reset_after_label:
                tqdm.write("[record_success_fail] recording ended; manually reset/home/place object, "
                           "then press right A to start the next trajectory.")
                failure_step = 0
    except KeyboardInterrupt:
        print("\ninterrupted; reward samples were already saved")
        summary_path = writer.write_summary(complete=False, reason="interrupted")
        print_summary(writer, summary_path)
        return
    finally:
        collection_active = False
        poller.disable()
        pbar.close()

    summary_path = writer.write_summary(complete=True, reason="success_target_reached")
    print_summary(writer, summary_path)

if __name__ == "__main__":
    app.run(main)
