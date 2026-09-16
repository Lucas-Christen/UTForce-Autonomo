import random


def test_gauss_noise_statistics():
    rng = random.Random(42)
    s = 0.05
    xs = [rng.gauss(0.0, s) for _ in range(20000)]
    mean = sum(xs) / len(xs)
    std = (sum((x - mean) ** 2 for x in xs) / len(xs)) ** 0.5
    assert abs(mean) < 0.002 and abs(std - s) < 0.003
