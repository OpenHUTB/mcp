"""Offline tests for the CARLA weather preset library."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from src import weather


class _FakeWeatherParameters:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


def test_presets_build_and_clamp():
    assert len(weather.PRESETS) >= 21
    key, params = weather.build("heavy_rain", intensity=1.2)
    assert key == "heavy_rain"
    assert 0.0 <= params["precipitation"] <= 100.0
    assert 0.0 <= params["fog_density"] <= 100.0


def test_random_extreme_is_reproducible():
    key1, _ = weather.random_extreme(seed=7)
    key2, _ = weather.random_extreme(seed=7)
    assert key1 == key2
    assert key1 in weather.EXTREME_PRESETS


def test_invalid_preset_raises_weather_error():
    try:
        weather.build("not_a_real_preset")
    except weather.WeatherError:
        return
    raise AssertionError("invalid preset must raise WeatherError")


def test_carla_parameter_roundtrip():
    _, params = weather.build("dense_fog", intensity=1.1)
    carla_weather = weather.to_carla(params, type("FakeCarla", (), {
        "WeatherParameters": _FakeWeatherParameters
    }))
    read_back = weather.from_carla(carla_weather)
    assert abs(read_back["fog_density"] - params["fog_density"]) < 1e-6
    assert abs(read_back["precipitation"] - params["precipitation"]) < 1e-6


if __name__ == "__main__":
    test_presets_build_and_clamp()
    test_random_extreme_is_reproducible()
    test_invalid_preset_raises_weather_error()
    test_carla_parameter_roundtrip()
    print("weather tests passed")
