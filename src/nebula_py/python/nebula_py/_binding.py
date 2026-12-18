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

"""What the decoders of all vendors have in common in how they take their inputs."""

from typing import Any
from typing import Callable
from typing import Dict
from typing import Iterable
from typing import Mapping
from typing import Optional
from typing import Tuple
from typing import Union

from rclpy.serialization import serialize_message

DecodeFunction = Callable[[Any, bytes], Any]
"""A function of a binding that decodes one serialized message with a decoder."""


def parameter(parameters: Dict[str, Any], key: str) -> Any:
    """Return a parameter, or raise ``ValueError`` if it is missing."""
    try:
        return parameters[key]
    except KeyError:
        raise ValueError(f"Missing parameter: {key}") from None


def apply_parameters(config: Any, parameters: Dict[str, Any], keys: Iterable[str]) -> None:
    """Set the attributes ``keys`` of a binding's configuration to the parameters of those names.

    Raises:
        ValueError: If a parameter is missing, or the configuration does not accept its type.
    """
    for key in keys:
        value = parameter(parameters, key)
        try:
            setattr(config, key, value)
        except TypeError as e:
            raise ValueError(f"Invalid value for parameter {key}: {value!r}") from e


class MessageTypes:
    """The message types that a decoder accepts, and the functions that decode them."""

    def __init__(self, decode_functions: Mapping[str, Tuple[type, DecodeFunction]]) -> None:
        """Create the set of message types.

        Args:
            decode_functions: For each type name, as rosbags store it, the message class and the
                function that decodes a serialized message of that type.
        """
        self._classes = {name: cls for name, (cls, _) in decode_functions.items()}
        self._decode_functions = dict(decode_functions.values())

    def resolve(
        self, message: Any, message_type: Optional[Union[str, type]]
    ) -> Tuple[DecodeFunction, bytes]:
        """Return the function that decodes a message, and the message in serialized form.

        Args:
            message: A serialized message, or a message object, which is serialized here.
            message_type: The type of a serialized message, as its name or its class. ``None`` for
                a message object.

        Raises:
            TypeError: If the message is not of an accepted type, or ``message_type`` is missing
                for a serialized message (or given for a message object).
        """
        if isinstance(message, bytes):
            if message_type is None:
                raise TypeError("message_type is required for a serialized message")
            try:
                cls = self._classes.get(message_type, message_type)
                return self._decode_functions[cls], message
            except (KeyError, TypeError):
                raise TypeError(
                    "message_type has to be one of "
                    f"{', '.join(self._classes)} or their classes, got {message_type!r}"
                ) from None

        if type(message) in self._decode_functions:
            if message_type is not None:
                raise TypeError("message_type is only for serialized messages")
            return self._decode_functions[type(message)], serialize_message(message)

        accepted = ", ".join(cls.__name__ for cls in self._classes.values())
        raise TypeError(
            f"expected a serialized message (bytes), or an object of one of {accepted}, "
            f"got {type(message).__name__}"
        )
