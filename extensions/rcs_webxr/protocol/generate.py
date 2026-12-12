"""Generates the shared protocol files of rcs_webxr from the Python definitions.

Run from anywhere::

    python extensions/rcs_webxr/protocol/generate.py           # rewrite the generated files
    python extensions/rcs_webxr/protocol/generate.py --check   # exit 1 if a file is missing or out of date

Generated files (all checked into git, never edited by hand):

* ``protocol/fixtures/conventions.json``: reference vectors of the frame conventions
* ``protocol/fixtures/messages/<name>.json``: golden text frames, byte-exact canonical encodings
* ``protocol/fixtures/messages/<name>.bin`` and ``<name>.expected.json``: golden binary frames and their
  decoded content
* ``protocol/fixtures/index.json``: list of all golden messages
* ``protocol/fixtures/invalid.json``: malformed frames and the error code both codecs must raise
* ``web/src/protocol/generated.ts``: TypeScript types, constants and the runtime schema
* the field tables in ``protocol/README.md`` between the ``GENERATED`` markers

Everything under ``protocol/fixtures`` is owned by this script; files there that it does not generate are
reported by ``--check`` and deleted by a normal run.
"""

import argparse
import base64
import inspect
import json
import re
import sys
from pathlib import Path
from typing import Any

import numpy as np
from rcs_webxr import _examples, _schema, conventions, protocol
from rcs_webxr.types import MeshAsset, StateFrame, TextureAsset

EXTENSION_DIR = Path(__file__).resolve().parents[1]
PROTOCOL_DIR = EXTENSION_DIR / "protocol"
FIXTURES_DIR = PROTOCOL_DIR / "fixtures"
MESSAGES_DIR = FIXTURES_DIR / "messages"
README = PROTOCOL_DIR / "README.md"
GENERATED_TS = EXTENSION_DIR / "web" / "src" / "protocol" / "generated.ts"

README_BEGIN = "<!-- BEGIN GENERATED: field tables (protocol/generate.py) -->"
README_END = "<!-- END GENERATED: field tables -->"


# ---------------------------------------------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------------------------------------------


def _pretty_json(data: Any) -> str:
    """Indented JSON whose innermost objects and lists stay on one line, so diffs stay readable."""

    def render(value: Any, indent: int) -> str:
        pad = "  " * (indent + 1)
        if isinstance(value, dict) and any(isinstance(v, dict | list) and _nested(v) for v in value.values()):
            items = [f"{pad}{json.dumps(k, ensure_ascii=False)}: {render(v, indent + 1)}" for k, v in value.items()]
            return "{\n" + ",\n".join(items) + "\n" + "  " * indent + "}"
        if isinstance(value, list) and any(isinstance(v, dict | list) for v in value):
            items = [f"{pad}{render(v, indent + 1)}" for v in value]
            return "[\n" + ",\n".join(items) + "\n" + "  " * indent + "]"
        return json.dumps(value, allow_nan=False, ensure_ascii=False)

    return render(data, 0) + "\n"


def _nested(value: Any) -> bool:
    if isinstance(value, dict):
        return True
    return isinstance(value, list) and any(isinstance(v, dict | list) for v in value)


def _wire_classes() -> list[type]:
    """All dataclasses reachable from the messages, in order of first use."""
    seen: list[type] = []

    def visit_spec(spec: _schema.TypeSpec) -> None:
        kind = spec["kind"]
        if kind == "ref":
            visit(_schema.registered(spec["name"]))
        elif kind == "optional":
            visit_spec(spec["inner"])
        elif kind == "array":
            visit_spec(spec["item"])
        elif kind == "union":
            for option in spec["options"]:
                visit_spec(option)

    def visit(cls: type) -> None:
        if cls in seen:
            return
        seen.append(cls)
        for _, spec, _ in _schema.field_specs(cls):
            visit_spec(spec)

    for cls in protocol.MESSAGE_TYPES.values():
        visit(cls)
    return seen


def _class_doc(cls: type, full: bool = False) -> str:
    """The class docstring with reflowed paragraphs; only the first paragraph unless ``full``."""
    doc = (inspect.getdoc(cls) or "").replace("``", "`")
    paragraphs = [" ".join(p.split()) for p in doc.split("\n\n") if p.strip()]
    return "\n\n".join(paragraphs if full else paragraphs[:1])


# ---------------------------------------------------------------------------------------------------------------
# fixtures
# ---------------------------------------------------------------------------------------------------------------


def _array(arr: np.ndarray | None) -> Any:
    if arr is None:
        return None
    convert = int if arr.dtype.kind in "iu" else float
    return {"dtype": str(arr.dtype), "shape": list(arr.shape), "data": [convert(x) for x in arr.ravel()]}


def describe_binary(msg: protocol.Message) -> dict[str, Any]:
    """Language-neutral description of a decoded binary message (the ``.expected.json`` files).

    Arrays are ``{"dtype", "shape", "data"}`` with the elements in row-major order, bytes are ``{"base64"}``.
    """
    if isinstance(msg, protocol.State):
        frame: StateFrame = msg.frame
        return {
            "type": "state",
            "frame": {
                "scene_id": frame.scene_id,
                "seq": frame.seq,
                "sim_time": frame.sim_time,
                "poses": _array(frame.poses),
            },
        }
    assert isinstance(msg, protocol.Asset)
    asset = msg.asset
    if isinstance(asset, MeshAsset):
        return {
            "type": "asset",
            "asset": {
                "kind": "mesh",
                "vertices": _array(asset.vertices),
                "faces": _array(asset.faces),
                "normals": _array(asset.normals),
                "uvs": _array(asset.uvs),
                "id": asset.id,
            },
        }
    assert isinstance(asset, TextureAsset)
    return {
        "type": "asset",
        "asset": {
            "kind": "texture",
            "format": asset.format,
            "width": asset.width,
            "height": asset.height,
            "data": {"base64": base64.b64encode(asset.data).decode()},
            "id": asset.id,
        },
    }


def fixture_files() -> dict[Path, bytes]:
    files: dict[Path, bytes] = {}
    index = []
    for name, msg in _examples.example_messages().items():
        data = protocol.encode(msg)
        entry: dict[str, Any] = {"name": name, "type": msg.TYPE}
        if isinstance(data, str):
            files[MESSAGES_DIR / f"{name}.json"] = data.encode("utf-8")
            entry["file"] = f"messages/{name}.json"
        else:
            files[MESSAGES_DIR / f"{name}.bin"] = data
            files[MESSAGES_DIR / f"{name}.expected.json"] = _pretty_json(describe_binary(msg)).encode("utf-8")
            entry["file"] = f"messages/{name}.bin"
            entry["expected"] = f"messages/{name}.expected.json"
        index.append(entry)
    files[FIXTURES_DIR / "index.json"] = _pretty_json(
        {
            "description": (
                "Golden messages of the rcs_webxr protocol, generated by protocol/generate.py; do not edit. Text "
                "frames (.json, no trailing newline) are canonical encodings: decoding and re-encoding must give "
                "identical bytes. Binary frames (.bin) come with their decoded content (.expected.json)."
            ),
            "protocol_version": protocol.PROTOCOL_VERSION,
            "messages": index,
        }
    ).encode("utf-8")

    invalid = []
    for case in _examples.invalid_examples():
        entry = {"name": case["name"], "code": case["code"], "direction": case.get("direction")}
        if "text" in case:
            entry["text"] = case["text"]
        else:
            entry["binary_base64"] = base64.b64encode(case["binary"]).decode()
        invalid.append(entry)
    files[FIXTURES_DIR / "invalid.json"] = _pretty_json(
        {
            "description": (
                "Malformed frames that every decoder must reject with ProtocolError of the given code. Generated "
                "by protocol/generate.py; do not edit. 'direction' is the direction the decoder expects (null: "
                "any). A frame is 'text' (a text frame) or 'binary_base64' (a binary frame)."
            ),
            "cases": invalid,
        }
    ).encode("utf-8")
    files[FIXTURES_DIR / "conventions.json"] = _pretty_json(conventions.reference_vectors()).encode("utf-8")
    return files


# ---------------------------------------------------------------------------------------------------------------
# TypeScript
# ---------------------------------------------------------------------------------------------------------------

_TS_ARRAYS = {"float32": "Float32Array", "uint32": "Uint32Array"}


def ts_type(spec: _schema.TypeSpec) -> str:
    kind = spec["kind"]
    simple = {"bool": "boolean", "int": "number", "float": "number", "str": "string", "bytes": "Uint8Array"}
    if kind in simple:
        return simple[kind]
    if kind == "literal":
        return " | ".join(json.dumps(v) for v in spec["values"])
    if kind == "tuple":
        return "readonly [" + ", ".join(ts_type(s) for s in spec["items"]) + "]"
    if kind == "array":
        inner = ts_type(spec["item"])
        return f"readonly {inner}[]" if " " not in inner else f"readonly ({inner})[]"
    if kind == "optional":
        return f"{ts_type(spec['inner'])} | null"
    if kind == "ref":
        return str(spec["name"])
    if kind == "union":
        return " | ".join(ts_type(s) for s in spec["options"])
    assert kind == "ndarray", spec
    return _TS_ARRAYS[spec["dtype"]]


def _ts_doc(text: str, indent: str) -> str:
    text = text.replace("*/", "* /")
    return f"{indent}/** {text} */\n" if text else ""


def _ts_interface(cls: type, extra: tuple[str, str] | None = None) -> str:
    out = _ts_doc(_class_doc(cls), "")
    out += f"export interface {cls.__name__} {{\n"
    if extra:
        out += f"  readonly {extra[0]}: {extra[1]};\n"
    for field_name, spec, _ in _schema.field_specs(cls):
        out += _ts_doc(_schema.field_doc(cls, field_name), "  ")
        out += f"  readonly {field_name}: {ts_type(spec)};\n"
    return out + "}\n"


def _ts_const(value: Any) -> str:
    return json.dumps(value, indent=2, ensure_ascii=False)


_TS_SCHEMA_TYPES = """
// runtime schema: the specs the Python decoder validates against (see rcs_webxr/_schema.py)

export type TypeSpec =
  | { readonly kind: "bool" }
  | { readonly kind: "int"; readonly min: number; readonly max: number }
  | { readonly kind: "float"; readonly min?: number; readonly max?: number; readonly gt?: number }
  | { readonly kind: "str"; readonly min_len: number; readonly max_len: number; readonly pattern?: string }
  | { readonly kind: "literal"; readonly values: readonly string[] }
  | { readonly kind: "tuple"; readonly items: readonly TypeSpec[]; readonly unit?: boolean }
  | { readonly kind: "array"; readonly item: TypeSpec; readonly max_items: number }
  | { readonly kind: "optional"; readonly inner: TypeSpec }
  | { readonly kind: "ref"; readonly name: string }
  | { readonly kind: "union"; readonly options: readonly TypeSpec[] }
  | { readonly kind: "ndarray"; readonly dtype: string; readonly shape: readonly (number | null)[] }
  | { readonly kind: "bytes" };

export interface FieldSpec {
  readonly name: string;
  readonly spec: TypeSpec;
  /** false for fields computed from the others (asset ids) */
  readonly init: boolean;
}

export interface MessageSpec {
  readonly type: MessageType;
  readonly name: string;
  readonly direction: Direction;
  readonly binary: boolean;
  readonly fields: readonly FieldSpec[];
}

"""


def generated_ts() -> str:
    classes = _wire_classes()
    messages = list(protocol.MESSAGE_TYPES.values())
    payload_types = [c for c in classes if c not in messages]
    texture_codes = {v: k for k, v in protocol.TEXTURE_FORMATS.items()}
    parts = [
        "// Generated by extensions/rcs_webxr/protocol/generate.py from the Python dataclasses; do not edit.\n"
        "// Run `python extensions/rcs_webxr/protocol/generate.py` after changing rcs_webxr.protocol or types.\n"
        "// Field names are the wire names (snake_case). protocol/README.md specifies the semantics.\n\n",
        f"export const PROTOCOL_VERSION = {protocol.PROTOCOL_VERSION};\n",
        '/** First two bytes of every binary frame: "RX". */\n'
        f"export const BINARY_MAGIC = [{', '.join(hex(b) for b in protocol.BINARY_MAGIC)}] as const;\n",
        f"export const KIND_STATE = {protocol.KIND_STATE};\n",
        f"export const KIND_MESH = {protocol.KIND_MESH};\n",
        f"export const KIND_TEXTURE = {protocol.KIND_TEXTURE};\n",
        f"export const STATE_HEADER_SIZE = {protocol.STATE_HEADER.size};\n",
        f"export const MESH_HEADER_SIZE = {protocol.MESH_HEADER.size};\n",
        f"export const TEXTURE_HEADER_SIZE = {protocol.TEXTURE_HEADER.size};\n",
        f"export const MESH_FLAG_NORMALS = {protocol.MESH_FLAG_NORMALS};\n",
        f"export const MESH_FLAG_UVS = {protocol.MESH_FLAG_UVS};\n",
        "/** Texture format codes of the binary texture header. */\n"
        f"export const TEXTURE_FORMAT_CODES = {_ts_const(texture_codes)} as const;\n",
        f"export const MAX_TO_SERVER_FRAME_BYTES = {protocol.MAX_TO_SERVER_FRAME_BYTES};\n",
        f"export const MAX_TEXT_FRAME_BYTES = {protocol.MAX_TEXT_FRAME_BYTES};\n",
        f"export const MAX_BINARY_FRAME_BYTES = {protocol.MAX_BINARY_FRAME_BYTES};\n",
        f"export const CLOSE_PROTOCOL_ERROR = {protocol.CLOSE_PROTOCOL_ERROR};\n",
        f"export const CLOSE_VERSION_MISMATCH = {protocol.CLOSE_VERSION_MISMATCH};\n",
        f"export const CLOSE_REPLACED = {protocol.CLOSE_REPLACED};\n",
        f"export const UNIT_QUAT_TOLERANCE = {_schema.UNIT_QUAT_TOLERANCE};\n",
        f"export const ERROR_CODES = {_ts_const(list(_schema.ERROR_CODES))} as const;\n",
        "export type ErrorCode = (typeof ERROR_CODES)[number];\n",
        'export type Direction = "to_server" | "to_browser" | "both";\n',
        "\n// payload types\n\n",
    ]
    for cls in payload_types:
        kind = getattr(cls, "KIND", None)
        parts.append(_ts_interface(cls, ("kind", json.dumps(kind)) if kind else None) + "\n")
    parts.append("// messages\n\n")
    for cls in messages:
        parts.append(_ts_interface(cls, ("type", json.dumps(cls.TYPE))) + "\n")
    names = [c.__name__ for c in messages]
    to_server = [c.__name__ for c in messages if c.DIRECTION in ("to_server", "both")]
    to_browser = [c.__name__ for c in messages if c.DIRECTION in ("to_browser", "both")]
    parts.append(f"export type Message = {' | '.join(names)};\n")
    parts.append('export type MessageType = Message["type"];\n')
    parts.append(f"/** Messages a browser may send. */\nexport type ToServerMessage = {' | '.join(to_server)};\n")
    parts.append(f"/** Messages a browser may receive. */\nexport type ToBrowserMessage = {' | '.join(to_browser)};\n")
    parts.append(_TS_SCHEMA_TYPES)
    types_obj = {
        c.__name__: [{"name": n, "spec": s, "init": i} for n, s, i in _schema.field_specs(c)] for c in payload_types
    }
    messages_obj = {
        c.TYPE: {
            "type": c.TYPE,
            "name": c.__name__,
            "direction": c.DIRECTION,
            "binary": c.BINARY,
            "fields": [{"name": n, "spec": s, "init": i} for n, s, i in _schema.field_specs(c)],
        }
        for c in messages
    }
    parts.append(
        "/** Field specs of every payload type, by type name. */\n"
        f"export const TYPES: Readonly<Record<string, readonly FieldSpec[]>> = {_ts_const(types_obj)};\n\n"
    )
    parts.append(
        "/** Every message type with its direction and field specs, in the order of the protocol table. */\n"
        f"export const MESSAGES: Readonly<Record<MessageType, MessageSpec>> = {_ts_const(messages_obj)};\n"
    )
    return "".join(parts)


# ---------------------------------------------------------------------------------------------------------------
# README field tables
# ---------------------------------------------------------------------------------------------------------------


def _fmt_num(value: float) -> str:
    if value == _schema.MAX_SAFE_INTEGER:
        return "2^53-1"
    if value == -_schema.MAX_SAFE_INTEGER:
        return "-(2^53-1)"
    if value == _schema.UINT32_MAX:
        return "2^32-1"
    return _schema.js_number(float(value))


def md_type(spec: _schema.TypeSpec) -> str:
    kind = spec["kind"]
    simple = {"bool": "bool", "int": "int", "float": "number", "str": "string", "bytes": "bytes"}
    if kind in simple:
        return simple[kind]
    if kind == "literal":
        return " \\| ".join(f'"{v}"' for v in spec["values"])
    if kind == "tuple":
        return "[" + ", ".join(md_type(s) for s in spec["items"]) + "]"
    if kind == "array":
        return f"{md_type(spec['item'])}[]"
    if kind == "optional":
        return f"{md_type(spec['inner'])} \\| null"
    if kind == "ref":
        return f"[{spec['name']}](#{spec['name'].lower()})"
    if kind == "union":
        return " \\| ".join(md_type(s) for s in spec["options"])
    shape = ", ".join("n" if s is None else str(s) for s in spec["shape"])
    return f"{spec['dtype']} ({shape})"


def md_constraints(spec: _schema.TypeSpec) -> str:
    kind = spec["kind"]
    parts = []
    if kind == "int":
        parts.append(f"{_fmt_num(spec['min'])} .. {_fmt_num(spec['max'])}")
    elif kind == "float":
        parts += [f"{op} {_fmt_num(spec[k])}" for k, op in (("min", ">="), ("gt", ">"), ("max", "<=")) if k in spec]
        parts.append("finite")
    elif kind == "str":
        parts.append(f"length {spec['min_len']} .. {spec['max_len']}")
        if "pattern" in spec:
            parts.append(f"matches `{spec['pattern']}`")
    elif kind == "tuple":
        if spec.get("unit"):
            parts.append(f"unit quaternion (norm within {_schema.UNIT_QUAT_TOLERANCE} of 1)")
        inner = md_constraints(spec["items"][0])
        parts.append("each " + inner if inner != "finite" else "finite")
    elif kind == "array":
        parts.append(f"at most {spec['max_items']} items")
        inner = md_constraints(spec["item"])
        if inner:
            parts.append(f"each {inner}")
    elif kind == "optional":
        return md_constraints(spec["inner"])
    elif kind == "ndarray":
        parts.append("finite" if spec["dtype"].startswith("float") else "")
    return "; ".join(p for p in parts if p)


def _md_table(cls: type) -> str:
    rows = ["| Field | Type | Constraints | Description |", "| --- | --- | --- | --- |"]
    for name, spec, init in _schema.field_specs(cls):
        doc = _schema.field_doc(cls, name).replace("|", "\\|")
        if not init:
            doc = "(computed, carried in the binary header) " + doc
        rows.append(f"| `{name}` | {md_type(spec)} | {md_constraints(spec)} | {doc} |")
    return "\n".join(rows) + "\n"


def readme_tables() -> str:
    direction = {"to_server": "browser to server", "to_browser": "server to browser", "both": "both ways"}
    out = ["", "### Messages", ""]
    for cls in protocol.MESSAGE_TYPES.values():
        frame = "binary" if cls.BINARY else "JSON text"
        out += [
            f"#### `{cls.TYPE}`",
            "",
            f"{direction[cls.DIRECTION]}, {frame} frame. {_class_doc(cls, full=True)}",
            "",
        ]
        out.append(_md_table(cls))
    out += ["### Payload types", ""]
    for cls in _wire_classes():
        if cls not in protocol.MESSAGE_TYPES.values():
            out += [f"#### {cls.__name__}", "", _class_doc(cls, full=True), "", _md_table(cls)]
    return "\n".join(out)


def readme_content() -> bytes | None:
    if not README.is_file():
        return None
    text = README.read_text(encoding="utf-8")
    pattern = re.compile(re.escape(README_BEGIN) + r".*?" + re.escape(README_END), re.DOTALL)
    if not pattern.search(text):
        msg = f"{README} lacks the generated section markers"
        raise ValueError(msg)
    replacement = README_BEGIN + "\n" + readme_tables() + "\n" + README_END
    return pattern.sub(lambda _: replacement, text).encode("utf-8")


# ---------------------------------------------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------------------------------------------


def outputs() -> dict[Path, bytes]:
    """All generated files with their content."""
    files = fixture_files()
    files[GENERATED_TS] = generated_ts().encode("utf-8")
    readme = readme_content()
    if readme is not None:
        files[README] = readme
    return files


def extra_files(files: dict[Path, bytes]) -> list[Path]:
    """Files in the fixtures directory that the generator does not produce."""
    if not FIXTURES_DIR.is_dir():
        return []
    return sorted(p for p in FIXTURES_DIR.rglob("*") if p.is_file() and p not in files)


def check(files: dict[Path, bytes]) -> list[str]:
    """Returns the generated files that are missing, differ from their expected content or are left over."""
    stale = []
    for path, content in sorted(files.items()):
        if not path.is_file() or path.read_bytes() != content:
            stale.append(str(path.relative_to(EXTENSION_DIR)))
    stale += [f"{p.relative_to(EXTENSION_DIR)} (not generated)" for p in extra_files(files)]
    return stale


def write(files: dict[Path, bytes]) -> None:
    for path in extra_files(files):
        path.unlink()
    for path, content in files.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        if not path.is_file() or path.read_bytes() != content:
            path.write_bytes(content)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true", help="only check that the generated files are up to date")
    args = parser.parse_args(argv)
    files = outputs()
    if args.check:
        stale = check(files)
        if stale:
            message = "\n  ".join(["out of date, run `python extensions/rcs_webxr/protocol/generate.py`:", *stale])
            sys.stderr.write(message + "\n")
            return 1
        return 0
    write(files)
    return 0


if __name__ == "__main__":
    sys.exit(main())
