#!/usr/bin/env python3

import jax
import jax.numpy as jnp
import numpy as np

from serve_openpi_rtc import _guided_velocity, _guidance_weight


def test_zero_prefix_weights_leave_velocity_unchanged():
    latent = jnp.ones((1, 4, 2))
    previous = jnp.zeros_like(latent)
    weights = jnp.zeros(4)

    result = _guided_velocity(
        lambda value: value * 0.25,
        latent,
        previous,
        weights,
        jnp.asarray(0.8),
        jnp.asarray(10.0),
    )

    np.testing.assert_allclose(result, latent * 0.25, rtol=1e-6)


def test_rtc_guidance_moves_openpi_update_toward_previous_prefix():
    latent = jnp.ones((1, 3, 1))
    previous = jnp.zeros_like(latent)
    weights = jnp.ones(3)
    time_value = jnp.asarray(0.5)

    velocity = _guided_velocity(
        lambda value: jnp.zeros_like(value),
        latent,
        previous,
        weights,
        time_value,
        jnp.asarray(10.0),
    )
    next_latent = latent - 0.1 * velocity

    assert np.all(np.asarray(next_latent) < np.asarray(latent))


def test_guidance_weight_is_finite_and_clamped_at_flow_endpoints():
    compiled = jax.jit(_guidance_weight)
    values = [float(compiled(jnp.asarray(t), jnp.asarray(10.0))) for t in (0.0, 0.5, 1.0)]
    assert all(np.isfinite(values))
    assert all(0.0 <= value <= 10.0 for value in values)

