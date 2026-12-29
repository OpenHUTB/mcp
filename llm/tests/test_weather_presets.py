"""Offline tests for the CARLA weather preset library and MCP wiring."""
import ast
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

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


def test_invalid_intensity_and_transition_are_weather_errors():
    for bad in ("abc", None, float("nan"), float("inf")):
        try:
            weather.normalize_intensity(bad)
        except weather.WeatherError:
            pass
        else:
            raise AssertionError(f"invalid intensity must raise WeatherError: {bad!r}")

    try:
        weather.clamp_transition("not-a-number")
    except weather.WeatherError:
        pass
    else:
        raise AssertionError("invalid transition must raise WeatherError")


def test_intensity_is_clamped_and_requested_value_is_kept():
    effective, requested = weather.normalize_intensity(5)
    assert requested == 5.0
    assert effective == 2.0

    _, params = weather.build("rain", intensity=5)
    assert params["precipitation"] == 100.0
    assert params["wind_intensity"] == 60.0
    assert params["wetness"] == 100.0


def test_carla_parameter_roundtrip():
    _, params = weather.build("dense_fog", intensity=1.1)
    carla_weather = weather.to_carla(params, type("FakeCarla", (), {
        "WeatherParameters": _FakeWeatherParameters
    }))
    read_back = weather.from_carla(carla_weather)
    assert abs(read_back["fog_density"] - params["fog_density"]) < 1e-6
    assert abs(read_back["precipitation"] - params["precipitation"]) < 1e-6


def test_clear_weather_does_not_report_zero_visibility():
    text = weather.visibility_text(weather.BASE_PARAMS, detailed=True)
    assert "0 m" not in text
    assert "无明显雾" in text

    _, clear_params = weather.build("clear")
    short = weather.describe("clear", clear_params)
    assert "雾效 良好" in short

    fog_params = weather.PRESETS["dense_fog"]["params"]
    fog_text = weather.visibility_text(fog_params, detailed=True)
    assert "雾效起始距离" in fog_text
    assert "非气象学能见度" in fog_text


def test_preset_override_still_resets_unspecified_fields():
    # 文档约定：非 patch 模式先应用完整预设，再覆盖显式字段。
    _, params = weather.build("clear", overrides={"fog_density": 80})
    assert params["fog_density"] == 80.0
    assert params["precipitation"] == 0.0
    assert params["wind_intensity"] == 10.0


def test_patch_params_preserves_current_weather():
    _, rainy = weather.build("rain", intensity=1.0)
    patched = weather.patch_params(rainy, {"fog_density": 80})

    assert patched["fog_density"] == 80.0
    assert patched["precipitation"] == rainy["precipitation"]
    assert patched["wind_intensity"] == rainy["wind_intensity"]
    assert patched["wetness"] == rainy["wetness"]


def test_legacy_common_preset_values_are_preserved():
    # 与官方 main 旧版快捷天气参数保持一致，避免无意改变既有按钮观感。
    cases = {
        "clear": {
            "cloudiness": 0.0, "wind_intensity": 10.0, "sun_altitude_angle": 75.0,
        },
        "rain": {
            "precipitation": 80.0, "sun_altitude_angle": 15.0, "fog_distance": 100.0,
        },
        "fog": {
            "cloudiness": 80.0, "wind_intensity": 5.0, "sun_altitude_angle": 30.0,
            "fog_density": 90.0, "fog_distance": 50.0,
        },
        "snow": {
            "precipitation": 60.0, "precipitation_deposits": 80.0,
            "wind_intensity": 20.0, "sun_altitude_angle": 10.0,
            "fog_density": 20.0, "fog_distance": 200.0, "wetness": 30.0,
        },
    }
    for preset, expected in cases.items():
        _, params = weather.build(preset)
        for field, value in expected.items():
            assert params[field] == value, (preset, field, params[field], value)


def test_set_weather_has_one_decorator_and_patch_wiring():
    main_file = ROOT / "main_ai.py"
    source = main_file.read_text(encoding="utf-8")
    tree = ast.parse(source)

    functions = [
        node for node in tree.body
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
        and node.name == "set_weather"
    ]
    assert len(functions) == 1

    tool_decorators = [
        decorator for decorator in functions[0].decorator_list
        if isinstance(decorator, ast.Call)
        and isinstance(decorator.func, ast.Attribute)
        and decorator.func.attr == "tool"
    ]
    assert len(tool_decorators) == 1

    args = {arg.arg for arg in functions[0].args.args}
    assert "patch_current" in args
    assert '"patch_current"' in source
    assert "patch_current=arguments.get(\"patch_current\", False)" in source


if __name__ == "__main__":
    test_presets_build_and_clamp()
    test_random_extreme_is_reproducible()
    test_invalid_preset_raises_weather_error()
    test_invalid_intensity_and_transition_are_weather_errors()
    test_intensity_is_clamped_and_requested_value_is_kept()
    test_carla_parameter_roundtrip()
    test_clear_weather_does_not_report_zero_visibility()
    test_preset_override_still_resets_unspecified_fields()
    test_patch_params_preserves_current_weather()
    test_legacy_common_preset_values_are_preserved()
    test_set_weather_has_one_decorator_and_patch_wiring()
    print("weather tests passed")
