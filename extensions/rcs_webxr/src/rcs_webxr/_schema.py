"""Type schemas of the wire data and the strict converter built on them.

Every typed dataclass that crosses the wire is described by a *type spec*: a small JSON-serialisable dict that
is derived from the dataclass's type hints plus the constraints in its field metadata (see :func:`wire`). The
same specs drive

* validation in ``__post_init__`` of the dataclasses in :mod:`rcs_webxr.types` (:func:`validate_fields`),
* the strict JSON decoder in :mod:`rcs_webxr.protocol` (:func:`from_json`), and
* the TypeScript types and the runtime schema that ``protocol/generate.py`` writes for the browser.

So Python and TypeScript validate against one definition. Spec kinds::

    {"kind": "bool"}
    {"kind": "int", "min": int, "max": int}
    {"kind": "float", "min"?: float, "max"?: float, "gt"?: float}          # always finite
    {"kind": "str", "min_len": int, "max_len": int, "pattern"?: str}        # lengths in code points
    {"kind": "literal", "values": [str, ...]}
    {"kind": "tuple", "items": [spec, ...], "unit"?: true}                  # fixed length; unit quaternion
    {"kind": "array", "item": spec, "max_items": int}                       # variable length
    {"kind": "optional", "inner": spec}                                     # null allowed
    {"kind": "ref", "name": str}                                            # another dataclass
    {"kind": "union", "options": [spec, ...]}                               # binary payloads only
    {"kind": "ndarray", "dtype": str, "shape": [int | null, ...]}           # binary payloads only
    {"kind": "bytes"}                                                       # binary payloads only
"""

import dataclasses
import math
import re
import types
import typing
from collections.abc import Callable
from decimal import Decimal
from numbers import Real
from typing import Any, ClassVar, Literal

import numpy as np
from rcs.operator.controller_data import Buttons, ControllerData, HandState, PoseData

ErrorCode = Literal[
    "malformed",
    "too_large",
    "unknown_type",
    "missing_field",
    "unknown_field",
    "wrong_type",
    "invalid_value",
    "version_mismatch",
    "wrong_direction",
    "bad_binary",
]

#: All error codes, in the order of the documentation.
ERROR_CODES: tuple[ErrorCode, ...] = typing.get_args(ErrorCode)


class ProtocolError(ValueError):
    """Raised for every malformed, invalid or unexpected message and for invalid typed data.

    ``code`` is one of :data:`ERROR_CODES`; the TypeScript codec raises the same codes for the same inputs.
    """

    def __init__(self, code: ErrorCode, message: str) -> None:
        super().__init__(f"{code}: {message}")
        self.code: ErrorCode = code
        self.detail = message


#: Largest integer that a JavaScript number represents exactly (``Number.MAX_SAFE_INTEGER``).
MAX_SAFE_INTEGER = 2**53 - 1
UINT32_MAX = 2**32 - 1
DEFAULT_MAX_STR = 256
DEFAULT_MAX_ITEMS = 100_000
#: Allowed deviation of a quaternion's norm from 1 where unit quaternions are required.
UNIT_QUAT_TOLERANCE = 1e-3

_LEAF_KEYS = {"min", "max", "gt", "min_len", "max_len", "pattern"}
_META_KEY = "wire"

#: Constraints of the rcs-core controller types, which carry no field metadata themselves.
EXTERNAL_CONSTRAINTS: dict[tuple[type, str], dict[str, Any]] = {
    (PoseData, "pos"): {"doc": "position, m"},
    (PoseData, "rot"): {"doc": "orientation, xyzw", "unit": True},
    (HandState, "pos"): {"doc": "grip position in the aligned robot frame, m"},
    (HandState, "rot"): {"doc": "grip orientation in the aligned robot frame, xyzw", "unit": True},
    (HandState, "vel"): {"doc": "linear velocity in the robot frame, m/s; zero if the browser gives none"},
    (HandState, "ang_vel"): {"doc": "angular velocity in the robot frame, rad/s; zero if the browser gives none"},
    (HandState, "index_trigger"): {"doc": "index trigger, gamepad buttons[0].value, 0..1", "min": 0.0, "max": 1.0},
    (HandState, "hand_trigger"): {"doc": "grip trigger, gamepad buttons[1].value, 0..1", "min": 0.0, "max": 1.0},
    (HandState, "tracked"): {
        "doc": "false while the controller is not tracked; Python then treats triggers as released"
    },
    (HandState, "thumbstick"): {
        "doc": "gamepad axes[2], axes[3] (x right, y down as WebXR reports), -1..1",
        "min": -1.0,
        "max": 1.0,
    },
    (Buttons, "A"): {"doc": "right controller buttons[4]"},
    (Buttons, "B"): {"doc": "right controller buttons[5]"},
    (Buttons, "X"): {"doc": "left controller buttons[4]"},
    (Buttons, "Y"): {"doc": "left controller buttons[5]"},
    (ControllerData, "timestamp"): {"doc": "headset clock, s"},
    (ControllerData, "seq"): {"doc": "sequence number", "min": 0},
}

#: Dataclasses from outside this package that may appear in wire types.
EXTERNAL_TYPES: tuple[type, ...] = (PoseData, HandState, Buttons, ControllerData)

TypeSpec = dict[str, Any]


def wire(**constraints: Any) -> dict[str, Any]:
    """Field metadata with wire constraints: ``x: float = field(metadata=wire(min=0.0, max=1.0))``.

    Keys: ``min``, ``max``, ``gt`` (numbers, element-wise for tuples), ``min_len``, ``max_len``, ``pattern``
    (strings), ``max_items`` (variable-length tuples), ``unit`` (unit quaternion), ``dtype`` and ``shape``
    (numpy arrays).
    """
    return {_META_KEY: constraints}


def _field_constraints(cls: type, field: dataclasses.Field) -> dict[str, Any]:
    meta = dict(field.metadata.get(_META_KEY, {}))
    meta.update(EXTERNAL_CONSTRAINTS.get((cls, field.name), {}))
    return meta


def field_doc(cls: type, name: str) -> str:
    """The documentation of a field (the ``doc`` key of its wire metadata)."""
    field = next(f for f in dataclasses.fields(cls) if f.name == name)
    return str(_field_constraints(cls, field).get("doc", ""))


def _leaf_constraints(meta: dict[str, Any]) -> dict[str, Any]:
    return {k: v for k, v in meta.items() if k in _LEAF_KEYS}


def type_spec(tp: Any, meta: dict[str, Any] | None = None) -> TypeSpec:
    """Builds the type spec of the annotation ``tp`` with the field constraints ``meta``."""
    meta = meta or {}
    origin = typing.get_origin(tp)
    args = typing.get_args(tp)
    if tp is bool:
        return {"kind": "bool"}
    if tp is int:
        return {"kind": "int", "min": meta.get("min", -MAX_SAFE_INTEGER), "max": meta.get("max", MAX_SAFE_INTEGER)}
    if tp is float:
        return {"kind": "float", **{k: float(v) for k, v in meta.items() if k in {"min", "max", "gt"}}}
    if tp is str:
        spec: TypeSpec = {
            "kind": "str",
            "min_len": meta.get("min_len", 0),
            "max_len": meta.get("max_len", DEFAULT_MAX_STR),
        }
        if "pattern" in meta:
            spec["pattern"] = meta["pattern"]
        return spec
    if tp is bytes:
        return {"kind": "bytes"}
    if tp is np.ndarray:
        return {"kind": "ndarray", "dtype": meta["dtype"], "shape": list(meta["shape"])}
    if origin is Literal:
        return {"kind": "literal", "values": list(args)}
    if origin in (types.UnionType, typing.Union):
        options = [a for a in args if a is not type(None)]
        if len(options) < len(args):
            inner = options[0] if len(options) == 1 else typing.Union[tuple(options)]
            return {"kind": "optional", "inner": type_spec(inner, meta)}
        return {"kind": "union", "options": [type_spec(a, meta) for a in options]}
    if origin is tuple:
        if len(args) == 2 and args[1] is Ellipsis:
            return {
                "kind": "array",
                "item": type_spec(args[0], _leaf_constraints(meta)),
                "max_items": meta.get("max_items", DEFAULT_MAX_ITEMS),
            }
        spec = {"kind": "tuple", "items": [type_spec(a, _leaf_constraints(meta)) for a in args]}
        if meta.get("unit"):
            spec["unit"] = True
        return spec
    if dataclasses.is_dataclass(tp) and isinstance(tp, type):
        return {"kind": "ref", "name": tp.__name__}
    msg = f"unsupported wire type {tp!r}"
    raise TypeError(msg)


_SPEC_CACHE: dict[type, list[tuple[str, TypeSpec, bool]]] = {}
_REGISTRY: dict[str, type] = {cls.__name__: cls for cls in EXTERNAL_TYPES}


def register(cls: type) -> type:
    """Registers a wire dataclass so that ``ref`` specs can be resolved by name."""
    _REGISTRY[cls.__name__] = cls
    return cls


def registered(name: str) -> type:
    return _REGISTRY[name]


def field_specs(cls: type) -> list[tuple[str, TypeSpec, bool]]:
    """``(name, spec, init)`` for every field of the dataclass ``cls``, in declaration order."""
    cached = _SPEC_CACHE.get(cls)
    if cached is not None:
        return cached
    hints = typing.get_type_hints(cls)
    specs = [
        (f.name, type_spec(hints[f.name], _field_constraints(cls, f)), f.init)
        for f in dataclasses.fields(cls)
        if typing.get_origin(hints[f.name]) is not ClassVar
    ]
    _SPEC_CACHE[cls] = specs
    return specs


# ---------------------------------------------------------------------------------------------------------------
# conversion and validation
# ---------------------------------------------------------------------------------------------------------------


def _type_name(value: Any) -> str:
    if value is None:
        return "null"
    if isinstance(value, bool | np.bool_):
        return "bool"
    if isinstance(value, dict):
        return "object"
    if isinstance(value, list | tuple):
        return "array"
    return type(value).__name__


def _wrong(path: str, expected: str, value: Any) -> ProtocolError:
    return ProtocolError(code="wrong_type", message=f"{path}: expected {expected}, got {_type_name(value)}")


def _invalid(path: str, message: str) -> ProtocolError:
    return ProtocolError(code="invalid_value", message=f"{path}: {message}")


def _check_number(spec: TypeSpec, value: float | int, path: str) -> None:
    if "min" in spec and value < spec["min"]:
        raise _invalid(path, f"must be >= {spec['min']}, got {value}")
    if "max" in spec and value > spec["max"]:
        raise _invalid(path, f"must be <= {spec['max']}, got {value}")
    if "gt" in spec and value <= spec["gt"]:
        raise _invalid(path, f"must be > {spec['gt']}, got {value}")


def _convert_str(spec: TypeSpec, value: Any, path: str) -> str:
    if not isinstance(value, str):
        raise _wrong(path, "string", value)
    try:
        value.encode("utf-8")
    except UnicodeEncodeError:
        raise _invalid(path, "contains an unpaired surrogate") from None
    if not spec["min_len"] <= len(value) <= spec["max_len"]:
        raise _invalid(path, f"length must be within [{spec['min_len']}, {spec['max_len']}], got {len(value)}")
    if "pattern" in spec and re.fullmatch(spec["pattern"], value) is None:
        raise _invalid(path, f"must match {spec['pattern']}, got {value!r}")
    return value


def _convert_float(spec: TypeSpec, value: Any, path: str) -> float:
    if isinstance(value, bool | np.bool_) or not isinstance(value, Real):
        raise _wrong(path, "number", value)
    try:
        result = float(value)
    except OverflowError:
        raise _invalid(path, "must be finite") from None
    if not math.isfinite(result):
        raise _invalid(path, f"must be finite, got {result}")
    _check_number(spec, result, path)
    return result


def _convert_int(spec: TypeSpec, value: Any, path: str) -> int:
    if isinstance(value, bool | np.bool_) or not isinstance(value, int | np.integer | float):
        raise _wrong(path, "integer", value)
    if isinstance(value, float):
        # JSON has a single number type, so 3.0 is the integer 3 (as in JavaScript)
        if not math.isfinite(value):
            raise _invalid(path, f"must be finite, got {value}")
        if not value.is_integer():
            raise _wrong(path, "integer", value)
    result = int(value)
    _check_number(spec, result, path)
    return result


def _sequence(value: Any, path: str, json_mode: bool) -> list[Any]:
    if isinstance(value, list) or (not json_mode and isinstance(value, tuple)):
        return list(value)
    if not json_mode and isinstance(value, np.ndarray) and value.ndim == 1:
        return value.tolist()
    raise _wrong(path, "array", value)


def _convert_tuple(spec: TypeSpec, value: Any, path: str, json_mode: bool) -> tuple[Any, ...]:
    items = _sequence(value, path, json_mode)
    if len(items) != len(spec["items"]):
        raise _invalid(path, f"must have {len(spec['items'])} elements, got {len(items)}")
    result = tuple(
        convert(s, v, f"{path}[{i}]", json_mode) for i, (s, v) in enumerate(zip(spec["items"], items, strict=False))
    )
    if spec.get("unit"):
        norm = math.sqrt(sum(x * x for x in result))
        if abs(norm - 1.0) > UNIT_QUAT_TOLERANCE:
            raise _invalid(path, f"must be a unit quaternion, norm is {norm}")
    return result


def _convert_ndarray(spec: TypeSpec, value: Any, path: str) -> np.ndarray:
    if not isinstance(value, np.ndarray):
        raise _wrong(path, f"numpy array of {spec['dtype']}", value)
    if value.dtype != np.dtype(spec["dtype"]):
        raise _wrong(path, f"numpy array of {spec['dtype']}", f"array of {value.dtype}")
    shape = spec["shape"]
    if value.ndim != len(shape) or any(s is not None and s != n for s, n in zip(shape, value.shape, strict=False)):
        expected = "(" + ", ".join("n" if s is None else str(s) for s in shape) + ")"
        raise _invalid(path, f"must have shape {expected}, got {value.shape}")
    if value.dtype.kind == "f" and not np.isfinite(value).all():
        raise _invalid(path, "must contain only finite values")
    return value


def convert(spec: TypeSpec, value: Any, path: str, json_mode: bool) -> Any:
    """Validates ``value`` against ``spec`` and returns it in canonical Python form.

    In JSON mode the value comes from ``json.loads`` (objects are dicts, arrays are lists); otherwise it is a
    Python value, and tuples, numpy scalars, 1-D numpy arrays and instances of nested dataclasses are accepted.
    Raises :class:`ProtocolError`.
    """
    kind = spec["kind"]
    if kind == "bool":
        if isinstance(value, bool) or (not json_mode and isinstance(value, np.bool_)):
            return bool(value)
        raise _wrong(path, "boolean", value)
    if kind == "int":
        return _convert_int(spec, value, path)
    if kind == "float":
        return _convert_float(spec, value, path)
    if kind == "str":
        return _convert_str(spec, value, path)
    if kind == "literal":
        if not isinstance(value, str):
            raise _wrong(path, "string", value)
        if value not in spec["values"]:
            raise _invalid(path, f"must be one of {', '.join(spec['values'])}, got {value!r}")
        return value
    if kind == "optional":
        return None if value is None else convert(spec["inner"], value, path, json_mode)
    if kind == "tuple":
        return _convert_tuple(spec, value, path, json_mode)
    if kind == "array":
        items = _sequence(value, path, json_mode)
        if len(items) > spec["max_items"]:
            raise _invalid(path, f"must have at most {spec['max_items']} elements, got {len(items)}")
        return tuple(convert(spec["item"], v, f"{path}[{i}]", json_mode) for i, v in enumerate(items))
    if kind == "ref":
        cls = _REGISTRY[spec["name"]]
        if isinstance(value, cls):
            if cls in EXTERNAL_TYPES:
                # rcs-core types do not know the wire constraints (e.g. unit quaternions), check them here
                check_instance(value, path)
            return value
        if json_mode and isinstance(value, dict):
            return from_json(cls, value, path)
        raise _wrong(path, spec["name"] if not json_mode else "object", value)
    if kind == "union":
        for option in spec["options"]:
            cls = _REGISTRY[option["name"]]
            if isinstance(value, cls):
                return value
        raise _wrong(path, " or ".join(o["name"] for o in spec["options"]), value)
    if kind == "ndarray":
        return _convert_ndarray(spec, value, path)
    if kind == "bytes":
        if isinstance(value, bytes | bytearray | memoryview):
            return bytes(value)
        raise _wrong(path, "bytes", value)
    msg = f"unknown spec kind {kind}"  # pragma: no cover - guarded by type_spec
    raise AssertionError(msg)  # pragma: no cover


def validate_fields(obj: Any, path: str | None = None) -> None:
    """Validates and normalises every init field of the frozen dataclass instance ``obj`` in place."""
    name = path or type(obj).__name__
    for field_name, spec, init in field_specs(type(obj)):
        if init:
            value = convert(spec, getattr(obj, field_name), f"{name}.{field_name}", json_mode=False)
            object.__setattr__(obj, field_name, value)


def check_instance(obj: Any, path: str) -> None:
    """Validates every init field of the dataclass instance ``obj`` without changing it."""
    for field_name, spec, init in field_specs(type(obj)):
        if init:
            convert(spec, getattr(obj, field_name), f"{path}.{field_name}", json_mode=False)


def from_json(cls: type, obj: dict[str, Any], path: str, skip: frozenset[str] = frozenset()) -> Any:
    """Builds the dataclass ``cls`` from the JSON object ``obj``; keys in ``skip`` are ignored."""
    specs = [(n, s) for n, s, init in field_specs(cls) if init]
    names = {n for n, _ in specs}
    unknown = [k for k in obj if k not in names and k not in skip]
    if unknown:
        raise ProtocolError(code="unknown_field", message=f"{path}: unknown field(s) {', '.join(map(repr, unknown))}")
    missing = [n for n, _ in specs if n not in obj]
    if missing:
        raise ProtocolError(code="missing_field", message=f"{path}: missing field(s) {', '.join(map(repr, missing))}")
    kwargs = {n: convert(s, obj[n], f"{path}.{n}", json_mode=True) for n, s in specs}
    try:
        return cls(**kwargs)
    except ProtocolError:
        raise
    except TypeError as e:  # pragma: no cover - the converter checks types first
        raise ProtocolError(code="wrong_type", message=f"{path}: {e}") from None
    except ValueError as e:
        raise ProtocolError(code="invalid_value", message=f"{path}: {e}") from None


def to_json(spec: TypeSpec, value: Any) -> Any:
    """Converts a validated value to plain JSON data (dicts in field order, lists, numbers, strings)."""
    kind = spec["kind"]
    if kind == "optional":
        return None if value is None else to_json(spec["inner"], value)
    if kind in ("tuple", "array"):
        item_specs = spec["items"] if kind == "tuple" else [spec["item"]] * len(value)
        return [to_json(s, v) for s, v in zip(item_specs, value, strict=False)]
    if kind == "ref":
        return dataclass_to_json(value)
    if kind == "float":
        return float(value)
    return value


def dataclass_to_json(obj: Any) -> dict[str, Any]:
    return {name: to_json(spec, getattr(obj, name)) for name, spec, init in field_specs(type(obj)) if init}


# ---------------------------------------------------------------------------------------------------------------
# canonical JSON text, byte-identical to JavaScript's JSON.stringify
# ---------------------------------------------------------------------------------------------------------------


def js_number(value: float) -> str:
    """Formats a finite float exactly like JavaScript's ``Number.prototype.toString``."""
    if not math.isfinite(value):
        msg = f"cannot encode non-finite number {value}"
        raise ValueError(msg)
    if value == 0.0:
        return "0"
    sign = "-" if value < 0 else ""
    # repr gives the shortest digit string that round-trips, as ECMAScript requires
    _, digit_tuple, exponent = Decimal(repr(abs(value))).as_tuple()
    assert isinstance(exponent, int)
    digits = "".join(map(str, digit_tuple)).lstrip("0")
    stripped = digits.rstrip("0")
    exponent += len(digits) - len(stripped)
    digits = stripped
    k = len(digits)
    # value = 0.<digits> * 10**n
    n = k + exponent
    if k <= n <= 21:
        return sign + digits + "0" * (n - k)
    if 0 < n <= 21:
        return sign + digits[:n] + "." + digits[n:]
    if -6 < n <= 0:
        return sign + "0." + "0" * (-n) + digits
    e = n - 1
    exp = f"e{'+' if e >= 0 else '-'}{abs(e)}"
    if k == 1:
        return sign + digits + exp
    return sign + digits[0] + "." + digits[1:] + exp


def _json_string(value: str) -> str:
    out = ['"']
    for ch in value:
        code = ord(ch)
        if ch == '"':
            out.append('\\"')
        elif ch == "\\":
            out.append("\\\\")
        elif code < 0x20:
            out.append(_CONTROL_ESCAPES.get(ch, f"\\u{code:04x}"))
        else:
            out.append(ch)
    out.append('"')
    return "".join(out)


_CONTROL_ESCAPES = {"\b": "\\b", "\f": "\\f", "\n": "\\n", "\r": "\\r", "\t": "\\t"}


def dump_json(value: Any) -> str:
    """Compact JSON text, byte-identical to ``JSON.stringify`` of the same data in JavaScript."""
    if value is None:
        return "null"
    if value is True:
        return "true"
    if value is False:
        return "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        return js_number(value)
    if isinstance(value, str):
        return _json_string(value)
    if isinstance(value, dict):
        return "{" + ",".join(_json_string(k) + ":" + dump_json(v) for k, v in value.items()) + "}"
    if isinstance(value, list | tuple):
        return "[" + ",".join(dump_json(v) for v in value) + "]"
    msg = f"cannot encode {type(value).__name__} as JSON"
    raise TypeError(msg)


def _reject_constant(name: str) -> Any:
    raise ProtocolError(code="malformed", message=f"JSON contains {name}, which is not valid JSON")


def json_loader() -> Callable[[str], Any]:
    import json

    decoder = json.JSONDecoder(parse_constant=_reject_constant)
    return decoder.decode
