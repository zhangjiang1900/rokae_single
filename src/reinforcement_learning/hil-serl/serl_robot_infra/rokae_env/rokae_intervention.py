"""
Human-intervention wrapper for the Rokae RL env (HIL-SERL style).

Matches HIL-SERL's control-source convention while keeping replay labels causal:
  - the wrapper's step() runs the HUMAN action when the human is intervening, else the policy action;
  - info["intervention"] records physical human ownership independently;
  - info["intervene_action"] exists only when the actually applied human action has a valid
    normalized label that the learner may substitute into replay; info["left"]/["right"] are logged.

Three pluggable intervention SOURCES (because of the shmArmIn-ownership issue):
  * KeyboardInterventionSource  — ENV is the sole shmArmIn writer. Works TODAY, zero changes to the
    robot stack. Per-joint keys request small joint deltas; the source encodes them using the active
    env action convention.
  * VRInterventionSource        — reuse the existing VR teleop. The system node owns shmArmIn during
    classifier/demo recording, so Python always uses step_passive().
  * VRHILInterventionSource     — requires system_node_vr remote_plan_type:=rl_cart (RemoteHil=6).
    Python writes policy actions while LB is released and observes passively while LB is held.
"""

import time
import numpy as np
import gymnasium as gym

from rokae_env.rokae_operator_log import operator_log

ARM_DOF = 7


class PolicyResampleRequired(RuntimeError):
    """Signal that a Policy proposal was rejected before environment dispatch."""

    def __init__(self, reason):
        self.reason = str(reason)
        super().__init__(f"Policy proposal must be resampled: {self.reason}")


class HumanInterventionWrapper(gym.Wrapper):
    """Inject human corrections. `source.get_action(env) -> (action_or_None, intervene_bool)`;
    `source.env_is_writer` tells whether the env writes shmArmIn (keyboard) or an external teleop
    does (VR)."""

    def __init__(self, env, source):
        super().__init__(env)
        self.source = source
        self._has_completed_reset = False
        self._manual_reset_authorized = False
        self._policy_ready_event = None
        self._policy_proposal_generation = None
        self._policy_proposal_validator = None
        self._policy_pending_checker = None
        self._bootstrap_wait_announced = False
        reset_ready_waiter = getattr(source, "wait_for_episode_ready", None)
        set_reset_ready_waiter = getattr(
            env, "set_human_reset_ready_waiter", None
        )
        if reset_ready_waiter is not None and set_reset_ready_waiter is not None:
            set_reset_ready_waiter(reset_ready_waiter)
        writer_release_waiter = getattr(source, "wait_until_released", None)
        set_writer_release_waiter = getattr(
            env, "set_episode_stop_writer_release_waiter", None
        )
        if (
            writer_release_waiter is not None
            and set_writer_release_waiter is not None
        ):
            set_writer_release_waiter(writer_release_waiter)

    def set_policy_ready_event(self, event):
        """Gate fresh policy ownership while preserving held-LB VR takeover."""
        self._policy_ready_event = event

    def set_policy_proposal_validator(
        self, validator, *, pending_checker=None
    ):
        self._policy_proposal_validator = validator
        self._policy_pending_checker = pending_checker

    def set_policy_proposal_generation(self, generation):
        self._policy_proposal_generation = generation

    @staticmethod
    def _enforce_policy_freshness(
        *,
        intervention,
        boundary_request,
        proposal_generation,
        validator,
    ):
        if intervention or boundary_request is not None or validator is None:
            return
        status = validator(proposal_generation)
        if status != "current":
            raise PolicyResampleRequired(status)

    @staticmethod
    def _annotate_intervention(info, *, intervention, action):
        """Keep human-source fact separate from an optional replay label."""
        info["intervention"] = bool(intervention)
        info.pop("intervene_action", None)
        if not intervention or action is None:
            return info
        if info.get("action_label_valid", True) is not True:
            return info
        if bool(info.get("intervention_action_out_of_contract", False)):
            return info
        candidate = np.asarray(action, dtype=np.float32)
        if (
            candidate.ndim != 1
            or candidate.size == 0
            or not np.all(np.isfinite(candidate))
            or np.any(np.abs(candidate) > 1.0)
        ):
            return info
        info["intervene_action"] = candidate.copy()
        return info

    def _get_gated_action(self):
        human_a, intervene = self.source.get_action(self.env)
        gate_required = bool(
            getattr(self.source, "requires_policy_ready_gate", False)
        )
        while (
            gate_required
            and self._policy_ready_event is not None
            and not self._policy_ready_event.is_set()
            and not intervene
            and not bool(
                getattr(self.source, "operator_request_pending", lambda: False)()
            )
            and not bool(
                self._policy_pending_checker is not None
                and self._policy_pending_checker()
            )
        ):
            if not self._bootstrap_wait_announced:
                operator_log(
                    "ACTOR",
                    "VRHIL",
                    "fresh policy is not trained yet: LB released is read-only; "
                    "hold LB and demonstrate the first online steps",
                )
                self._bootstrap_wait_announced = True
            time.sleep(0.02)
            human_a, intervene = self.source.get_action(self.env)
        if self._policy_ready_event is not None and self._policy_ready_event.is_set():
            self._bootstrap_wait_announced = False
        return human_a, intervene

    def step(self, action):
        human_a, intervene = self._get_gated_action()
        consume_cancel_request = getattr(
            self.source, "consume_episode_cancel_request", None
        )
        cancel_requested = bool(
            consume_cancel_request is not None and consume_cancel_request()
        )
        consume_success_request = getattr(
            self.source, "consume_manual_success_request", None
        )
        manual_success_requested = bool(
            consume_success_request is not None and consume_success_request()
        )
        consume_reset_request = getattr(
            self.source, "consume_reset_request", None
        )
        reset_requested = bool(
            consume_reset_request is not None and consume_reset_request()
        )
        if cancel_requested:
            observe_boundary = getattr(
                self.env, "observe_episode_boundary", None
            )
            if observe_boundary is None:
                raise RuntimeError(
                    "VR episode cancellation requires "
                    "env.observe_episode_boundary()"
                )
            # Match RemoteHil's LB-release ownership boundary: preserve the
            # last accepted armIn target and become read-only.  In particular,
            # do not copy lagging armOut back into armIn for one ServoL cycle;
            # train_rlpd immediately disables ServoL after this terminal step.
            obs, info = observe_boundary()
            info["manual_failure_requested"] = True
            info["skip_replay_transition"] = True
            info["policy_proposal_accepted"] = False
            info["left"] = bool(intervene)
            info["right"] = True
            self._annotate_intervention(
                info, intervention=intervene, action=None
            )
            operator_log(
                "ACTOR",
                "EPISODE",
                "right B accepted: episode marked as reward-0 manual failure; "
                "staged real transitions will enter replay; "
                "armIn preserved read-only until immediate ServoL-off; "
                "press X when ready to run exact-joint Home",
            )
            return obs, 0.0, False, True, info

        if manual_success_requested:
            observe_boundary = getattr(
                self.env, "observe_episode_boundary", None
            )
            if observe_boundary is None:
                raise RuntimeError(
                    "VR manual success requires "
                    "env.observe_episode_boundary()"
                )
            obs, info = observe_boundary()
            hold_action = getattr(self.env, "hold_action", None)
            if hold_action is not None:
                boundary_action = np.asarray(
                    hold_action(), dtype=np.float32
                )
                info["executed_action"] = boundary_action
            info["manual_success_requested"] = True
            info["succeed"] = True
            info["policy_proposal_accepted"] = False
            info["left"] = bool(intervene)
            info["right"] = True
            self._annotate_intervention(
                info,
                intervention=intervene,
                action=info.get("executed_action"),
            )
            operator_log(
                "ACTOR",
                "EPISODE",
                "right A accepted: episode marked as manual_success; "
                "armIn preserved read-only until immediate ServoL-off",
            )
            return obs, 1.0, True, False, info

        if reset_requested:
            self._manual_reset_authorized = True
            observe_boundary = getattr(
                self.env, "observe_episode_boundary", None
            )
            if observe_boundary is None:
                raise RuntimeError(
                    "manual HIL reset requires "
                    "env.observe_episode_boundary()"
                )
            # X now follows the same command-continuity boundary as right A/B:
            # do not execute another Policy action, do not recover one final VR
            # action, and never copy lagging armOut into armIn while ServoL is
            # still active. train_rlpd immediately enters the ServoL-off stop
            # barrier after this read-only terminal observation.
            obs, info = observe_boundary()
            info["manual_reset_requested"] = True
            info["skip_replay_transition"] = True
            info["policy_proposal_accepted"] = False
            info["left"] = bool(intervene)
            info["right"] = False
            self._annotate_intervention(
                info, intervention=intervene, action=None
            )
            operator_log(
                "ACTOR",
                "EPISODE",
                "X accepted: read-only reset boundary; armIn preserved until "
                "immediate ServoL-off, then armOut settle -> SetJoint Home -> "
                "ServoL-on",
            )
            return obs, 0.0, False, True, info

        if getattr(self.source, "always_passive", False):
            obs, rew, done, trunc, info = self.env.step_passive()
            intervention_action = info.get("recovered_action")
            policy_proposal_accepted = False
        elif intervene and getattr(self.source, "env_is_writer", True):
            obs, rew, done, trunc, info = self.env.step(human_a)        # env writes the human action
            intervention_action = info.get("executed_action", human_a)
            policy_proposal_accepted = False
        elif intervene:
            obs, rew, done, trunc, info = self.env.step_passive()        # external (VR) owns shmArmIn
            intervention_action = info.get("recovered_action")
            policy_proposal_accepted = False
        else:
            self._enforce_policy_freshness(
                intervention=False,
                boundary_request=None,
                proposal_generation=self._policy_proposal_generation,
                validator=self._policy_proposal_validator,
            )
            obs, rew, done, trunc, info = self.env.step(action)          # policy drives
            intervention_action = None
            policy_proposal_accepted = True
        info["policy_proposal_accepted"] = policy_proposal_accepted
        self._annotate_intervention(
            info,
            intervention=intervene,
            action=intervention_action,
        )
        info["left"] = bool(intervene)
        info["right"] = False
        return obs, rew, done, trunc, info

    def reset(self, **kwargs):
        wait_until_released = getattr(self.source, "wait_until_released", None)
        if wait_until_released is not None:
            wait_until_released()
        wait_for_reset_request = getattr(
            self.source, "wait_for_reset_request", None
        )
        if (
            self._has_completed_reset
            and not self._manual_reset_authorized
            and wait_for_reset_request is not None
        ):
            wait_for_reset_request()

        begin_reset = getattr(self.source, "begin_reset", None)
        end_reset = getattr(self.source, "end_reset", None)
        if begin_reset is not None:
            begin_reset()
        try:
            result = self.env.reset(**kwargs)
        finally:
            if end_reset is not None:
                end_reset()
            self._manual_reset_authorized = False

        if not self._has_completed_reset:
            # An X edge during initial startup must not silently authorize the
            # next episode reset.
            clear_reset_request = getattr(
                self.source, "clear_reset_request", None
            )
            if clear_reset_request is not None:
                clear_reset_request()
        self._has_completed_reset = True
        if getattr(self.source, "requires_policy_ready_gate", False):
            if (
                self._policy_ready_event is not None
                and self._policy_ready_event.is_set()
            ):
                operator_log(
                    "ACTOR",
                    "VRHIL",
                    "episode ready: LB released = policy inference; "
                    "LB held = human intervention",
                )
            else:
                operator_log(
                    "ACTOR",
                    "VRHIL",
                    "bootstrap episode ready: hold LB to collect human transitions; "
                    "LB released remains read-only",
                )
        return result


class KeyboardInterventionSource:
    """Per-joint keyboard teleop for intervention (ENV is the shmArmIn writer).

    In joint modes, hold a key to move that joint each step (one key step requests JOINT_SCALE radians):
        j1: q/a (+/-)   j2: w/s   j3: e/d   j4: r/f   j5: t/g   j6: y/h   j7: u/j
    In cartesian_delta mode:
        x: q/a (+/-)    y: w/s     z: e/d
        gripper:  o = open,  p = close   (latched)
    'intervene' = any control key pressed within HOLD_SEC. Needs window/terminal focus (pynput)."""

    env_is_writer = True
    POS = "qwertyu"   # j1..j7  +
    NEG = "asdfghj"   # j1..j7  -
    HOLD_SEC = 0.4

    def __init__(self):
        from pynput import keyboard  # HIL-SERL already depends on pynput
        self._pressed = {}     # char -> last-press monotonic time
        self._grip = 1.0       # latched gripper: +1 open / -1 close

        def on_press(key):
            try:
                c = key.char.lower()
            except AttributeError:
                return
            self._pressed[c] = time.time()
            if c == "o":
                self._grip = 1.0
            elif c == "p":
                self._grip = -1.0

        self._listener = keyboard.Listener(on_press=on_press)
        self._listener.daemon = True
        self._listener.start()

    def feed_key(self, char: str):
        """Feed one terminal keypress. Used as an SSH/TTY fallback when pynput is unreliable."""
        if not char:
            return
        c = char.lower()[0]
        self._pressed[c] = time.time()
        if c == "o":
            self._grip = 1.0
        elif c == "p":
            self._grip = -1.0

    def clear(self):
        """Drop stale keypresses, for example after a blocking reset prompt."""
        self._pressed.clear()

    def get_action(self, env):
        now = time.time()
        action_mode = str(getattr(getattr(env, "config", None), "ACTION_MODE", "delta")).lower()
        if action_mode == "cartesian_delta" and hasattr(env, "ee_delta_to_action"):
            delta = np.zeros(3, dtype=np.float64)
            active = False
            parameter_getter = getattr(
                env, "_translation_action_parameter", None
            )
            parameter = (
                parameter_getter()
                if parameter_getter is not None
                else getattr(env, "ee_delta_scale_m", [0.02, 0.02, 0.02])
            )
            scale = np.asarray(parameter, dtype=np.float64)
            scalar_ball = scale.ndim == 0
            if scalar_ball:
                scale = float(scale)
            for j, (pos_key, neg_key) in enumerate(zip(self.POS[:3], self.NEG[:3])):
                if now - self._pressed.get(pos_key, 0.0) < self.HOLD_SEC:
                    delta[j] = 1.0 if scalar_ball else scale[j]
                    active = True
                elif now - self._pressed.get(neg_key, 0.0) < self.HOLD_SEC:
                    delta[j] = -1.0 if scalar_ball else -scale[j]
                    active = True
            if scalar_ball and np.any(delta):
                delta *= np.nextafter(scale, 0.0) / np.linalg.norm(delta)
            if (now - self._pressed.get("o", 0.0) < self.HOLD_SEC or
                    now - self._pressed.get("p", 0.0) < self.HOLD_SEC):
                active = True
            return env.ee_delta_to_action(delta, gripper_action=self._grip), active

        delta = np.zeros(ARM_DOF, dtype=np.float64)
        active = False
        for j in range(ARM_DOF):
            if hasattr(env, "_delta_action_scale"):
                step = float(env._delta_action_scale()[j])
            else:
                step = float(getattr(env.config, "JOINT_SCALE", 0.04))
            if now - self._pressed.get(self.POS[j], 0.0) < self.HOLD_SEC:
                delta[j] = step; active = True
            elif now - self._pressed.get(self.NEG[j], 0.0) < self.HOLD_SEC:
                delta[j] = -step; active = True
        if (now - self._pressed.get("o", 0.0) < self.HOLD_SEC or
                now - self._pressed.get("p", 0.0) < self.HOLD_SEC):
            active = True
        if hasattr(env, "joint_delta_to_action"):
            a = env.joint_delta_to_action(delta, gripper_action=self._grip)
        else:
            a = np.zeros(ARM_DOF + 1, dtype=np.float32)
            scale = float(getattr(getattr(env, "config", None), "JOINT_SCALE", 0.04))
            a[:ARM_DOF] = np.clip(delta / max(scale, 1e-6), -1.0, 1.0)
            a[ARM_DOF] = self._grip
        return a, active


class VRInterventionSource:
    """Reuse the existing VR teleop for human intervention. The system VR node owns shmArmIn during
    teleop, so env_is_writer=False and the wrapper uses env.step_passive() (recovers the human
    action from shmArmIn using the active env action convention — no double-write).

    CONTRACT:
      1. system_node_vr publishes std_msgs/Bool on `/vr/teleop_active`;
      2. this source always keeps Python passive, so the existing VR/system path is the only
         shmArmIn writer during VR classifier collection."""

    env_is_writer = False
    always_passive = True

    def __init__(self, env):
        self._active = False
        if getattr(env, "node", None) is not None:
            try:
                from std_msgs.msg import Bool
                env.node.create_subscription(
                    Bool, "/vr/teleop_active",
                    lambda m: setattr(self, "_active", bool(m.data)), 10)
            except Exception:  # noqa: BLE001
                pass

    def get_action(self, env):
        # action is recovered inside env.step_passive(); here we only report whether VR is driving.
        return None, self._active


class VRHILInterventionSource:
    """Conditional VR ownership for the isolated RemoteHil FSM plan.

    CONTRACT:
      1. system_node_vr runs with ``remote_plan_type:=rl_cart`` / ``ctrl_mode=6``;
      2. LB released: RemoteHil is read-only and RokaeEnv writes the policy action;
      3. LB held: RemoteHil owns arm+gripper and RokaeEnv uses ``step_passive``;
      4. initial reset is automatic; later resets require an X rising edge;
      5. episode stop runs ServoL-off before waiting for LB release, then
         verifies armOut is stationary before SetJoint -> ServoL-on.

    This is intentionally separate from ``VRInterventionSource`` so the existing
    always-passive Cartesian VR recording path remains unchanged.
    """

    env_is_writer = False
    requires_policy_ready_gate = True
    REQUIRED_CTRL_MODE = 6

    def __init__(self, env, *, status_timeout_sec=5.0, release_timeout_sec=10.0):
        self._active = False
        self._teleop_status_received = False
        self._ctrl_mode = None
        self._system_status_received = False
        self._x_pressed = False
        self._a_pressed = False
        self._b_pressed = False
        self._reset_requested = False
        self._manual_success_requested = False
        self._episode_cancel_requested = False
        self._episode_ready_requested = False
        self._waiting_for_episode_ready = False
        self._reset_in_progress = False
        self._status_timeout_sec = float(status_timeout_sec)
        self._release_timeout_sec = float(release_timeout_sec)
        self._subscriptions = []

        node = getattr(env, "node", None)
        if node is None:
            raise RuntimeError("VR HIL intervention requires a live Rokae ROS node")

        try:
            from std_msgs.msg import Bool
            from system_common.msg import SystemInfo
            from remote_common.msg import VpControl

            self._subscriptions.append(node.create_subscription(
                Bool,
                "/vr/teleop_active",
                self._on_teleop_active,
                10,
            ))
            self._subscriptions.append(node.create_subscription(
                SystemInfo,
                "/system_vr/get_info",
                self._on_system_info,
                10,
            ))
            self._subscriptions.append(node.create_subscription(
                VpControl,
                "/system_vr/vr_state",
                self._on_vr_state,
                10,
            ))
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(f"failed to subscribe to the VR HIL ownership topics: {exc}") from exc

    def _on_teleop_active(self, msg):
        self._active = bool(msg.data)
        self._teleop_status_received = True

    def _on_system_info(self, msg):
        self._ctrl_mode = int(msg.ctrl_mode)
        self._system_status_received = True

    def _on_vr_state(self, msg):
        online = bool(getattr(msg, "online", False))
        x_pressed = online and bool(getattr(msg, "button_x", False))
        a_pressed = online and bool(getattr(msg, "button_a", False))
        b_pressed = online and bool(getattr(msg, "button_b", False))
        if getattr(self, "_reset_in_progress", False):
            # Track physical levels so held buttons cannot become stale active-
            # episode edges.  Only a fresh A edge while the placement waiter is
            # active is meaningful during reset.
            if (
                getattr(self, "_waiting_for_episode_ready", False)
                and a_pressed
                and not getattr(self, "_a_pressed", False)
            ):
                self._episode_ready_requested = True
            self._x_pressed = x_pressed
            self._a_pressed = a_pressed
            self._b_pressed = b_pressed
            self._reset_requested = False
            self._manual_success_requested = False
            self._episode_cancel_requested = False
            return
        if x_pressed and not getattr(self, "_x_pressed", False):
            self._reset_requested = True
            operator_log(
                "ACTOR", "VRHIL", "X rising edge: exact-joint reset requested"
            )
        if a_pressed and not getattr(self, "_a_pressed", False):
            self._manual_success_requested = True
            operator_log(
                "ACTOR", "VRHIL", "right A rising edge: manual success requested"
            )
        if b_pressed and not getattr(self, "_b_pressed", False):
            self._episode_cancel_requested = True
            operator_log(
                "ACTOR", "VRHIL", "right B rising edge: manual failure requested"
            )
        self._x_pressed = x_pressed
        self._a_pressed = a_pressed
        self._b_pressed = b_pressed

    def begin_reset(self):
        """Suppress active-episode events through Home and placement."""
        self._reset_requested = False
        self._manual_success_requested = False
        self._episode_cancel_requested = False
        self._episode_ready_requested = False
        self._waiting_for_episode_ready = False
        self._reset_in_progress = True

    def end_reset(self):
        self._reset_requested = False
        self._manual_success_requested = False
        self._episode_cancel_requested = False
        self._episode_ready_requested = False
        self._waiting_for_episode_ready = False
        self._reset_in_progress = False

    def _status_ready(self):
        return self._teleop_status_received and self._system_status_received

    def _require_hil_mode(self):
        if not self._status_ready():
            raise RuntimeError(
                "VR HIL ownership status is not ready; start system_node_vr with "
                "--ros-args -p remote_plan_type:=rl_cart before the actor"
            )
        if self._ctrl_mode != self.REQUIRED_CTRL_MODE:
            raise RuntimeError(
                f"VR HIL requires System ctrl_mode={self.REQUIRED_CTRL_MODE}, "
                f"but received ctrl_mode={self._ctrl_mode}; refusing concurrent writers"
            )

    def wait_until_released(self):
        deadline = time.monotonic() + self._release_timeout_sec
        status_deadline = time.monotonic() + self._status_timeout_sec
        while not self._status_ready():
            if time.monotonic() >= status_deadline:
                self._require_hil_mode()
            time.sleep(0.02)

        self._require_hil_mode()
        while self._active:
            if time.monotonic() >= deadline:
                raise RuntimeError(
                    "LB remained active during reset; refusing SetJoint until VR releases control"
                )
            time.sleep(0.02)

    def consume_reset_request(self):
        requested = bool(self._reset_requested)
        self._reset_requested = False
        if requested:
            # Latch the boundary immediately when Actor consumes X. Subsequent
            # VR button edges cannot become active-episode commands while the
            # ServoL-off/reset sequence is in flight.
            self._reset_in_progress = True
            self._manual_success_requested = False
            self._episode_cancel_requested = False
        return requested

    def consume_manual_success_request(self):
        requested = bool(self._manual_success_requested)
        self._manual_success_requested = False
        return requested

    def consume_episode_cancel_request(self):
        requested = bool(self._episode_cancel_requested)
        self._episode_cancel_requested = False
        return requested

    def operator_request_pending(self):
        return bool(
            self._reset_requested
            or self._manual_success_requested
            or self._episode_cancel_requested
        )

    def clear_reset_request(self):
        self._reset_requested = False

    def wait_for_episode_ready(self):
        """Replace RokaeEnv's blocking Enter prompt with a fresh right-A edge."""
        self._require_hil_mode()
        self._episode_ready_requested = False
        self._waiting_for_episode_ready = True
        operator_log(
            "ACTOR",
            "RESET",
            "place/reset the object, release LB, then press right A to start "
            "the next episode",
        )
        try:
            while True:
                self._require_hil_mode()
                if self._episode_ready_requested:
                    self._episode_ready_requested = False
                    if not self._active:
                        operator_log(
                            "ACTOR", "RESET", "right A accepted: episode ready"
                        )
                        return
                    operator_log(
                        "ACTOR",
                        "RESET",
                        "right A ignored while LB is held; release LB and press A again",
                    )
                time.sleep(0.02)
        finally:
            self._waiting_for_episode_ready = False
            self._episode_ready_requested = False

    def wait_for_reset_request(self):
        self._require_hil_mode()
        operator_log(
            "ACTOR",
            "RESET",
            "episode ended and RL ServoL is off; "
            "press X to run SetJoint Home -> ServoL-on",
        )
        while not self.consume_reset_request():
            self._require_hil_mode()
            time.sleep(0.02)
        operator_log("ACTOR", "RESET", "X reset accepted")

    def get_action(self, env):
        self._require_hil_mode()
        return None, self._active
