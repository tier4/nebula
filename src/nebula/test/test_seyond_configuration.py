# Copyright 2026 TIER IV, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import importlib.util
from inspect import signature
import json
from pathlib import Path
from urllib.parse import unquote
from urllib.parse import urlparse

from jsonschema import Draft7Validator
import launch
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
MODELS = [
    ("seyond", "FalconK"),
    ("seyond", "RobinW"),
    ("seyond", "RobinE1X"),
    ("seyond", "HummingbirdD1"),
]
#: Frame rates each model's documentation publishes, and rates just outside them.
PUBLISHED_FRAME_RATES = {
    "FalconK": ([0, 10], [-1, 5, 9.99, 10.01, 15, 20]),
    "RobinW": ([0, 10, 15, 20], [-1, 9.99, 20.01]),
    "RobinE1X": ([0, 10], [-1, 5, 9.99, 10.01, 15, 20]),
    "HummingbirdD1": ([0, 10], [-1, 5, 9.99, 10.01, 15, 20]),
}
_spec = importlib.util.spec_from_file_location(
    "nebula_launch", ROOT / "nebula" / "launch" / "nebula_launch.py"
)
launcher = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(launcher)


def schema_validator(path, schema):
    if "registry" not in signature(Draft7Validator).parameters:
        # ROS Humble's jsonschema 4.3 predates the registry API.
        from jsonschema import RefResolver

        return Draft7Validator(schema, resolver=RefResolver(path.as_uri(), schema))

    from referencing import Registry
    from referencing import Resource
    from referencing.jsonschema import DRAFT7

    def retrieve(uri):
        location = urlparse(uri)
        local = Path(unquote(location.path)).resolve()
        if location.scheme != "file" or location.netloc or not local.is_relative_to(ROOT):
            raise ValueError(f"Schema reference must be local to the source tree: {uri}")
        return Resource(json.loads(local.read_text()), DRAFT7)

    registry = Registry(retrieve=retrieve).with_resource(path.as_uri(), Resource(schema, DRAFT7))
    return Draft7Validator({"$ref": path.as_uri()}, registry=registry)


@pytest.fixture(params=MODELS, ids=[model for _, model in MODELS])
def configuration(request):
    vendor, model = request.param
    package = ROOT / f"nebula_{vendor}" / f"nebula_{vendor}"
    path = package / "schema" / f"{model}.schema.json"
    schema = json.loads(path.read_text())
    Draft7Validator.check_schema(schema)
    validator = schema_validator(path, schema)
    data = yaml.safe_load((package / "config" / f"{model}.param.yaml").read_text())
    return vendor, model, validator, data


def test_shipped_parameters_validate(configuration):
    _, model, validator, data = configuration
    assert data["/**"]["ros__parameters"]["sensor_model"] == model
    assert not list(validator.iter_errors(data))


def test_invalid_parameter_types_are_rejected(configuration):
    _, _, validator, data = configuration
    parameters = data["/**"]["ros__parameters"]
    for name in ["sensor_model", "frame_id", "return_mode"]:
        original = parameters[name]
        parameters[name] = 42
        assert list(validator.iter_errors(data)), name
        parameters[name] = original


def test_runtime_parameters_are_shipped_and_validate(configuration):
    _, _, validator, data = configuration
    parameters = data["/**"]["ros__parameters"]
    values = {
        "multicast_ip": "",
        "launch_hw": False,
        "udp_source_port": 65535,
        "calibration_file": "/tmp/model-calibration.bin",
        "diag_span": 65535,
    }
    assert values.keys() <= parameters.keys()
    parameters.update(values)
    assert not list(validator.iter_errors(data))


@pytest.mark.parametrize(
    "name,value",
    [
        ("launch_hw", "false"),
        ("calibration_file", 42),
        ("udp_source_port", -1),
        ("udp_source_port", 65536),
        ("diag_span", 0),
        ("diag_span", 65536),
    ],
)
def test_invalid_runtime_parameters_are_rejected(configuration, name, value):
    _, _, validator, data = configuration
    data["/**"]["ros__parameters"][name] = value
    assert list(validator.iter_errors(data))


def test_model_schema_rejects_other_models(configuration):
    _, model, validator, data = configuration
    data["/**"]["ros__parameters"]["sensor_model"] = "FalconK" if model != "FalconK" else "RobinW"
    assert list(validator.iter_errors(data))


def test_control_rate_schema_matches_each_models_published_limits(configuration):
    """A rate one Seyond model publishes is not a rate they all accept.

    0 always means "leave the sensor's rate alone". The rest come from the
    vendor documentation: the SDK's lidar_util writes FalconK's galvo over
    5-20 Hz, the Robin-W datasheet gives 10 to 20 FPS, and the Robin E1X and
    Hummingbird D1 manuals each give a single rate.
    """
    _, model, validator, data = configuration
    parameters = data["/**"]["ros__parameters"]
    accepted, rejected = PUBLISHED_FRAME_RATES[model]
    for rate in accepted:
        parameters["frame_rate"] = rate
        assert not list(validator.iter_errors(data)), (model, rate)
    for rate in rejected:
        parameters["frame_rate"] = rate
        assert list(validator.iter_errors(data)), (model, rate)


def test_clock_and_echo_schemas_match_each_models_published_support(configuration):
    """Only FalconK documents NTP, and only HummingbirdD1 lacks a second return."""
    _, model, validator, data = configuration
    parameters = data["/**"]["ros__parameters"]
    for source in ["Host", "PTP"]:
        parameters["time_sync"] = source
        assert not list(validator.iter_errors(data)), (model, source)
    parameters["time_sync"] = "NTP"
    assert bool(list(validator.iter_errors(data))) is (model != "FalconK"), model
    # No model's documentation describes GPS or a time file.
    for source in ["GPS", "File"]:
        parameters["time_sync"] = source
        assert list(validator.iter_errors(data)), (model, source)
    parameters["time_sync"] = "Host"

    for mode in ["Dual", "StrongestFurthest"]:
        parameters["return_mode"] = mode
        assert bool(list(validator.iter_errors(data))) is (model == "HummingbirdD1"), (model, mode)


def test_only_falcon_publishes_roi_travel(configuration):
    """Falcon Kinetic manual 3.3.5 bounds the ROI centre; the rest publish none."""
    _, model, validator, data = configuration
    parameters = data["/**"]["ros__parameters"]
    for horizontal, vertical in [(0.0, 0.0), (20.0, 6.0), (-20.0, -6.0)]:
        parameters["horizontal_roi"] = horizontal
        parameters["vertical_roi"] = vertical
        assert not list(validator.iter_errors(data)), (model, horizontal, vertical)
    for horizontal, vertical in [(20.01, 0.0), (0.0, 6.01), (45.0, -30.0)]:
        parameters["horizontal_roi"] = horizontal
        parameters["vertical_roi"] = vertical
        assert bool(list(validator.iter_errors(data))) is (model == "FalconK"), (
            model,
            horizontal,
            vertical,
        )


def test_new_models_route_to_existing_vendor_launch_files(configuration, monkeypatch):
    vendor, model, _, _ = configuration
    context = launch.LaunchContext()
    context.launch_configurations["sensor_model"] = model
    package = ROOT / f"nebula_{vendor}" / f"nebula_{vendor}"
    monkeypatch.setattr(launcher, "get_package_share_directory", lambda name: str(package))
    actions = launcher.launch_setup(context)
    assert len(actions) == 1
    assert list(actions[0].launch_arguments) == [("sensor_model", model)]


def test_unknown_model_and_missing_launch_file_fail(monkeypatch):
    context = launch.LaunchContext()
    context.launch_configurations["sensor_model"] = "unsupported"
    with pytest.raises(KeyError):
        launcher.launch_setup(context)
    context.launch_configurations["sensor_model"] = "FalconK"
    monkeypatch.setattr(launcher, "get_package_share_directory", lambda _: "/no/such/package")
    with pytest.raises(FileNotFoundError):
        launcher.launch_setup(context)
    assert launcher.generate_launch_description() is not None
