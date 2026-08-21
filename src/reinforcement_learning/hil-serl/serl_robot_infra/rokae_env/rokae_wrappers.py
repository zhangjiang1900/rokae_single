"""Generic gym wrappers for the Rokae RL env.

MultiCameraBinaryRewardClassifierWrapper is copied verbatim from franka_env.envs.wrappers so the
Rokae side does NOT depend on the Franka package (which isn't even importable here — it has no
__init__.py — and drags Franka-only hardware deps). It's a tiny, hardware-agnostic gym.Wrapper.
"""

import time
import gymnasium as gym


class MultiCameraBinaryRewardClassifierWrapper(gym.Wrapper):
    """Compute the reward from an image classifier function instead of the env's own reward.
    reward_classifier_func(obs) -> 0/1. Sets info['succeed'] and ends the episode on success."""

    def __init__(self, env, reward_classifier_func, target_hz=None):
        super().__init__(env)
        self.reward_classifier_func = reward_classifier_func
        self.target_hz = target_hz

    def compute_reward(self, obs):
        if self.reward_classifier_func is not None:
            return self.reward_classifier_func(obs)
        return 0

    def step(self, action):
        start_time = time.time()
        obs, rew, done, truncated, info = self.env.step(action)
        if bool(info.get("camera_stale", False)):
            # A timed-out observation cannot be assigned either a success or a
            # failure label.  Keep the environment's fail-closed terminal flags
            # and, critically, do not invoke the image classifier on the last
            # cached frame.
            rew = 0.0
            done = False
            truncated = True
            info["succeed"] = False
            info["skip_replay_transition"] = True
            info["discard_episode"] = True
        elif bool(info.get("manual_failure_requested", False)):
            rew = 0.0
            done = False
            truncated = True
            info["succeed"] = False
        elif bool(info.get("manual_success_requested", False)):
            # A right-controller manual success is an explicit operator label,
            # not a classifier result.  Preserve it through this outer wrapper.
            rew = 1.0
            done = True
            truncated = False
            info["succeed"] = True
        else:
            rew = self.compute_reward(obs)
            done = done or bool(rew)
            info["succeed"] = bool(rew)
        if self.target_hz is not None:
            time.sleep(max(0, 1 / self.target_hz - (time.time() - start_time)))
        return obs, rew, done, truncated, info

    def reset(self, **kwargs):
        obs, info = self.env.reset(**kwargs)
        info["succeed"] = False
        return obs, info
