"""Repeat the seeded equation and exhaustive allocation checks in the paper."""

from itertools import product
import math
import random

from . import optics, paper_dimensioning as paper


def verify_hop(rng, parameters, aperture):
    for _ in range(100):
        d, y, z = rng.uniform(5, 40), rng.uniform(0, 3), rng.uniform(0, 2.7)
        rotation = rng.uniform(0, .2)
        length = math.sqrt(d * d + y * y + z * z)
        exponent = (1 + rotation) / parameters.rho
        literal = (.5 * (aperture / parameters.divergence_rad)**2
                   * d**exponent / length**(2 + exponent)
                   * math.exp(-z / (2 * parameters.rho * length)))
        assert math.isclose(paper.hop(d, y, z, aperture, parameters, rotation), literal, rel_tol=3e-13)


def verify_uniform_limit(rng, parameters):
    config = paper.cfg(parameters, 256, 4)
    for _ in range(100):
        inc1, inc2, out = (10**rng.uniform(-6, -3) for _ in range(3))
        count, gain = rng.randint(1, 200), rng.randint(1, 10)
        link = paper.coefficients(inc1 + inc2, out, parameters)
        amplitude = sum(gain * inc * out for inc in (inc1, inc2) for _ in range(count))
        noise = sum((gain * out)**2 * parameters.active_noise for _ in range(count))
        literal = parameters.electrical_scale * amplitude**2 / (noise + parameters.receiver_noise)
        assert math.isclose(optics.snr(link, count, gain), literal, rel_tol=2e-13)
        capacity = config.bandwidth_mhz / (2 * math.log(2)) * math.log1p(math.e / (2 * math.pi) * literal)
        explicit = paper.explicit_rate([(inc1 + inc2, out)] * count, gain, parameters, config)
        assert math.isclose(explicit, capacity, rel_tol=2e-13)


def branch_options(link, target, config):
    return [(count, gain) for gain in range(1, config.max_gain + 1)
            for count in range(1, config.max_elements)
            if optics.rate_mbps(link, count, gain, config) >= target]


def verify_allocator(rng, parameters):
    feasible = 0
    for _ in range(120):
        b, d, a = 10**rng.uniform(-4, -2), rng.uniform(.8, 1.2), 10**rng.uniform(-4, -1)
        pair = optics.LinkPair(optics.Link(a, b, d), optics.Link(a * rng.uniform(.2, 3), b * rng.uniform(.7, 1.5), d))
        config = paper.cfg(parameters, rng.randint(3, 18), rng.uniform(1, 4), rng.uniform(1, 4))
        reflection = branch_options(pair.r, config.target_r_mbps, config)
        transmission = branch_options(pair.t, config.target_t_mbps, config)
        oracle = min((optics.action_cost(optics.Action(mr, mt, gr, gt), config)
                      for (mr, gr), (mt, gt) in product(reflection, transmission)
                      if mr + mt <= config.max_elements), default=None)
        exact = optics.optimize(pair, config)
        assert (exact is None) == (oracle is None)
        if exact is not None:
            assert math.isclose(optics.action_cost(exact, config), oracle, rel_tol=1e-13)
            feasible += 1
    return feasible


def check(counts):
    rng = random.Random(590)
    parameters = paper.Reconstruction()
    verify_hop(rng, parameters, parameters.aperture_element_m)
    verify_hop(rng, parameters, parameters.aperture_pd_m)
    verify_uniform_limit(rng, parameters)
    feasible = verify_allocator(rng, parameters)
    assert all(row['closed_form_count'] == row['numerical_count'] for row in counts)
    return {
        'eq9_10_tx_to_tile_cases': 100,
        'eq9_10_tile_to_rx_cases': 100,
        'eq20_eq21_uniform_limit_cases': 100,
        'eq39_exhaustive_integer_action_cases': 120,
        'eq39_exhaustive_feasible_cases': feasible,
        'eq30_reference_count_matches': len(counts),
        'scope': 'Numerical consistency with the supplied equations under their modeling assumptions.',
    }
