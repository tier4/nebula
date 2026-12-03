# Copyright 2026 TIER IV, Inc.
# SPDX-License-Identifier: Apache-2.0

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
    ("robosense", "E1"),
    ("robosense", "EM4"),
    ("robosense", "EMX"),
    ("seyond", "FalconK"),
    ("seyond", "RobinW"),
    ("seyond", "RobinE1X"),
    ("seyond", "HummingbirdD1"),
]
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
    context.launch_configurations["sensor_model"] = "EMX"
    monkeypatch.setattr(launcher, "get_package_share_directory", lambda _: "/no/such/package")
    with pytest.raises(FileNotFoundError):
        launcher.launch_setup(context)
    assert launcher.generate_launch_description() is not None
