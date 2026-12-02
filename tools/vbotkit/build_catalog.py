#!/usr/bin/env python3
"""Generate the VBOT machine-readable interface catalog from the pinned upstream schema.

The catalog is a *derivative* work: every machine fact (routes, messages, fields,
enums, QoS, bridge limits) is parsed from the read-only upstream checkout
``.reference/vbot-lab`` (branch ``release/V1.6.0``). The generator never writes to
that checkout and never contacts a robot.

Inputs (read-only)
    schemas/ros2/routes.json                  authoritative route -> message map
    schemas/ros2/<pkg>/{msg,srv,action}/*     generated ROS 2 definitions
    schemas/aorta/schemas/**/*.fbs            pinned Aorta FlatBuffers schema
    schemas/MANIFEST.json, catalog/release.json, catalog/capabilities.json
    docs/interfaces/*.zh-CN.md, docs/guides/*.zh-CN.md, docs/compatibility.zh-CN.md
    recipes/*/main.py, blueprints/**, tools/**  capability -> route usage evidence

Outputs (the only paths this tool writes)
    packages/vbotkit/src/vbotkit/data/interface_catalog.json
    docs/reference/device-interfaces.md

Determinism
    Everything except ``meta.generated_at`` is a pure function of the inputs.
    ``generated_at`` is taken from ``$SOURCE_DATE_EPOCH`` when set, otherwise from
    the reference checkout's HEAD commit date, so re-running on the same pin is
    byte-identical and ``--check`` is meaningful.

Usage
    python3 tools/vbotkit/build_catalog.py            # (re)generate both outputs
    python3 tools/vbotkit/build_catalog.py --check    # exit 1 if outputs drift
    python3 tools/vbotkit/build_catalog.py --reference .reference/vbot-lab
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
from pathlib import Path

# --------------------------------------------------------------------------- #
# Paths
# --------------------------------------------------------------------------- #

SCRIPT_PATH = Path(__file__).resolve()
WORKSPACE_ROOT = SCRIPT_PATH.parents[2]

DEFAULT_REFERENCE = WORKSPACE_ROOT / ".reference" / "vbot-lab"
DEFAULT_JSON = (
    WORKSPACE_ROOT
    / "packages"
    / "vbotkit"
    / "src"
    / "vbotkit"
    / "data"
    / "interface_catalog.json"
)
DEFAULT_MD = WORKSPACE_ROOT / "docs" / "reference" / "device-interfaces.md"

CATALOG_VERSION = "1.0.0"
GENERATOR = "tools/vbotkit/build_catalog.py"

# Workspace policy sources (relative to the workspace root, i.e. the parent of
# .reference/vbot-lab). Used for access level semantics only.
WORKSPACE_POLICY_SOURCES = {
    "access_level": "AGENTS.md#L35-L39",
    "no_guessing": "AGENTS.md#L19-L22",
}

FBS_METADATA_PREFIXES = {
    "fbs_type": "fbs type:",
    "fbs_path": "fbs path:",
    "fbs_sha256": "sha256:",
    "root_type": "root type:",
}

ROS_PRIMITIVES = {
    "bool",
    "int8",
    "uint8",
    "int16",
    "uint16",
    "int32",
    "uint32",
    "int64",
    "uint64",
    "float32",
    "float64",
    "char",
    "byte",
    "string",
    "wstring",
    "time",
    "duration",
}

ROS_SECTION_ROLES = {
    "msg": ["message"],
    "srv": ["request", "response"],
    "action": ["goal", "result", "feedback"],
}

FBS_PRIMITIVES = {
    "bool",
    "byte",
    "ubyte",
    "short",
    "ushort",
    "int",
    "uint",
    "long",
    "ulong",
    "float",
    "double",
    "string",
}

SECTION_SEPARATOR = re.compile(r"^[-=]{3,}\s*$")
ROS_TYPE_PATTERN = r"[A-Za-z_][\w/]*(?:\[[<=\d]*\])?"
CONSTANT_LINE = re.compile(
    r"^(?P<type>" + ROS_TYPE_PATTERN + r")\s+(?P<name>[\w]+)\s*=\s*(?P<value>.+?)\s*$"
)
FIELD_LINE = re.compile(
    r"^(?P<type>" + ROS_TYPE_PATTERN + r")\s+(?P<name>[A-Za-z_]\w*)"
    r"(?:\s+(?P<default>\S+))?\s*$"
)
ENUM_FIELD_COMMENT = re.compile(
    r"#\s*enum\s+(?P<domain>[^;]+);\s*constants in\s+(?P<path>\S+)"
)
CONSTANT_PREFIX_HINT = re.compile(r"\b(?P<prefix>[A-Z][A-Z0-9_]*)\*")


class CatalogError(RuntimeError):
    """Raised when an input file cannot be interpreted without guessing."""


# --------------------------------------------------------------------------- #
# Generic helpers
# --------------------------------------------------------------------------- #


def read_text(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8")
    except OSError as exc:  # pragma: no cover - environmental failure
        raise CatalogError(f"cannot read {path}: {exc}") from exc


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def rel_to(path: Path, root: Path) -> str:
    return path.relative_to(root).as_posix()


def iso_utc(epoch_seconds: int) -> str:
    import datetime as _dt

    stamp = _dt.datetime.fromtimestamp(int(epoch_seconds), tz=_dt.timezone.utc)
    return stamp.strftime("%Y-%m-%dT%H:%M:%SZ")


def resolve_generated_at(reference: Path) -> tuple[str | None, str]:
    """Return (timestamp, provenance) without touching the wall clock."""
    source_date_epoch = os.environ.get("SOURCE_DATE_EPOCH")
    if source_date_epoch:
        try:
            return iso_utc(int(source_date_epoch)), "SOURCE_DATE_EPOCH"
        except ValueError:
            pass
    head = git_output(reference, "log", "-1", "--format=%ct")
    if head and head.isdigit():
        return iso_utc(int(head)), "reference_head_commit"
    return None, "unavailable"


def git_output(reference: Path, *args: str) -> str | None:
    try:
        completed = subprocess.run(
            ["git", "-C", str(reference), *args],
            capture_output=True,
            text=True,
            check=False,
            timeout=20,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    if completed.returncode != 0:
        return None
    return completed.stdout.strip()


# --------------------------------------------------------------------------- #
# Source file object + line references
# --------------------------------------------------------------------------- #


class SourceFile:
    """A read-only source file with line-stable references."""

    def __init__(self, root: Path, path: Path):
        self.path = path
        self.rel = rel_to(path, root)
        self.text = read_text(path)
        self.lines = self.text.splitlines()
        self.sha256 = sha256_file(path)

    @property
    def line_count(self) -> int:
        return len(self.lines)

    def ref(self, lineno: int) -> str:
        return f"{self.rel}#L{lineno}"

    def ref_range(self, start: int, end: int) -> str:
        if end <= start:
            return self.ref(start)
        return f"{self.rel}#L{start}-L{end}"


def strip_comment(line: str, marker: str) -> tuple[str, str | None]:
    """Split a line into code and trailing comment (comments outside strings)."""
    in_string = False
    quote = ""
    for index, char in enumerate(line):
        if in_string:
            if char == quote and (index == 0 or line[index - 1] != "\\"):
                in_string = False
            continue
        if char in ("'", '"'):
            in_string = True
            quote = char
            continue
        if line.startswith(marker, index):
            return line[:index], line[index + len(marker) :].strip()
    return line, None


def parse_int(text: str) -> int | None:
    cleaned = text.strip().rstrip(",")
    cleaned = cleaned.replace("_", "")
    if re.fullmatch(r"[-+]?0[xX][0-9a-fA-F]+", cleaned):
        return int(cleaned, 16)
    if re.fullmatch(r"[-+]?\d+", cleaned):
        return int(cleaned, 10)
    return None


# --------------------------------------------------------------------------- #
# FlatBuffers schema parser
# --------------------------------------------------------------------------- #


class FbsIndex:
    """All tables/enums/unions declared by the pinned Aorta schema pack."""

    def __init__(self) -> None:
        self.files: dict[str, dict] = {}
        self.namespaces: dict[str, str] = {}
        self.tables: dict[str, dict] = {}  # fullname -> table
        self.enums: dict[str, dict] = {}  # fullname -> enum
        self.unions: dict[str, dict] = {}  # fullname -> union
        self.by_short: dict[str, list[str]] = {}
        self.collisions: list[str] = []

    # -- registration ---------------------------------------------------- #

    def add_file(self, parsed: dict) -> None:
        self.files[parsed["rel"]] = parsed
        namespace = parsed["namespace"]
        if namespace:
            self.namespaces[parsed["rel"]] = namespace
        for table in parsed["tables"].values():
            self._register(self.tables, table)
        for enum in parsed["enums"].values():
            self._register(self.enums, enum)
        for union in parsed["unions"].values():
            self._register(self.unions, union)

    def _register(self, bucket: dict[str, dict], item: dict) -> None:
        fullname = item["fullname"]
        bucket[fullname] = item
        short = item["name"]
        names = self.by_short.setdefault(short, [])
        if fullname not in names:
            names.append(fullname)
        if len(names) > 1 and short not in self.collisions:
            self.collisions.append(short)

    # -- resolution ------------------------------------------------------- #

    def resolve(self, namespace: str | None, type_name: str) -> str | None:
        """Resolve an fbs type reference to a fullname in this pack."""
        name = type_name.strip()
        if not name:
            return None
        candidates: list[str] = []
        if "." in name:
            candidates.append(name)
        else:
            if namespace:
                candidates.append(f"{namespace}.{name}")
            candidates.append(name)
        for candidate in candidates:
            if (
                candidate in self.tables
                or candidate in self.enums
                or candidate in self.unions
            ):
                return candidate
        # Fall back to a unique short-name match (some files rely on includes).
        matches = self.by_short.get(name)
        if matches and len(matches) == 1:
            return matches[0]
        return None

    def kind_of(self, fullname: str) -> str | None:
        if fullname in self.tables:
            return "table"
        if fullname in self.enums:
            return "enum"
        if fullname in self.unions:
            return "union"
        return None


def split_fbs_type(type_text: str) -> tuple[str, bool]:
    text = type_text.strip()
    is_array = False
    while text.startswith("[") and text.endswith("]"):
        is_array = True
        text = text[1:-1].strip()
    return text, is_array


def collect_doc_comments(lines: list[str], index: int) -> list[str]:
    """Contiguous ``//`` comment block immediately above ``index``."""
    block: list[str] = []
    cursor = index - 1
    while cursor >= 0:
        stripped = lines[cursor].strip()
        if stripped.startswith("//"):
            block.append(stripped.lstrip("/ ").strip())
            cursor -= 1
            continue
        break
    block.reverse()
    return block


def parse_fbs(source: SourceFile) -> dict:
    lines = source.lines
    namespace: str | None = None
    includes: list[str] = []
    root_type: str | None = None
    tables: dict[str, dict] = {}
    enums: dict[str, dict] = {}
    unions: dict[str, dict] = {}
    index = 0
    while index < len(lines):
        stripped = lines[index].strip()
        if stripped.startswith("include "):
            includes.append(stripped[len("include ") :].strip().strip(";").strip('"'))
            index += 1
            continue
        if stripped.startswith("namespace "):
            namespace = stripped[len("namespace ") :].rstrip(";").strip()
            index += 1
            continue
        if stripped.startswith("root_type "):
            root_type = stripped[len("root_type ") :].rstrip(";").strip()
            index += 1
            continue
        match = re.match(r"^(enum|table|struct|union)\s+(\w+)\s*[:{]?", stripped)
        if not match:
            index += 1
            continue
        keyword, name = match.group(1), match.group(2)
        start = index
        end = _find_block_end(lines, start)
        doc = collect_doc_comments(lines, start)
        fullname = f"{namespace}.{name}" if namespace else name
        body = lines[start + 1 : end]
        if keyword == "enum":
            inline = None
            if "{" in stripped and "}" in stripped:
                inline = stripped.split("{", 1)[1].rsplit("}", 1)[0]
            enums[fullname] = {
                "name": name,
                "fullname": fullname,
                "namespace": namespace,
                "kind": "enum",
                "line": start + 1,
                "end_line": end + 1,
                "doc": doc,
                "source": source.ref(start + 1),
                "underlying": _enum_underlying(stripped),
                "values": _parse_enum_values(lines, start, end, inline),
            }
        elif keyword in ("table", "struct"):
            tables[fullname] = {
                "name": name,
                "fullname": fullname,
                "namespace": namespace,
                "kind": keyword,
                "line": start + 1,
                "end_line": end + 1,
                "doc": doc,
                "source": source.ref(start + 1),
                "fields": _parse_table_fields(lines, start, end),
            }
        else:
            unions[fullname] = {
                "name": name,
                "fullname": fullname,
                "namespace": namespace,
                "kind": "union",
                "line": start + 1,
                "end_line": end + 1,
                "doc": doc,
                "source": source.ref(start + 1),
                "arms": _parse_union_arms(lines, start, end),
            }
        index = end + 1
    return {
        "rel": source.rel,
        "sha256": source.sha256,
        "namespace": namespace,
        "includes": includes,
        "root_type": root_type,
        "tables": tables,
        "enums": enums,
        "unions": unions,
    }


def _find_block_end(lines: list[str], start: int) -> int:
    depth = 0
    saw_open = False
    for cursor in range(start, len(lines)):
        code, _ = strip_comment(lines[cursor], "//")
        for char in code:
            if char == "{":
                depth += 1
                saw_open = True
            elif char == "}":
                depth -= 1
        if saw_open and depth <= 0:
            return cursor
    raise CatalogError(f"unterminated block at line {start + 1}")


def _enum_underlying(header: str) -> str | None:
    match = re.search(r":\s*(\w+)", header)
    return match.group(1) if match else None


def _parse_enum_values(
    lines: list[str],
    start: int,
    end: int,
    inline: str | None = None,
) -> list[dict]:
    """Parse enum members, including the single-line `enum X: t { A, B }` form."""
    values: list[dict] = []
    pending: list[str] = []
    next_value = 0
    body: list[tuple[str, int]] = []
    if inline is not None:
        body.append((inline, start + 1))
    else:
        body.extend((lines[cursor], cursor + 1) for cursor in range(start + 1, end))
    for raw, lineno in body:
        code, comment = strip_comment(raw, "//")
        stripped = code.strip()
        if not stripped:
            if comment:
                pending.append(comment)
            continue
        for piece in stripped.split(","):
            piece = piece.strip()
            if not piece:
                continue
            # FlatBuffers allows implicit enumeration: NAME takes the previous
            # value + 1. Both forms appear in the pack (e.g. WakeUpSource).
            match = re.match(r"^(\w+)\s*(?:=\s*(.+))?$", piece)
            if not match:
                raise CatalogError(
                    f"unparsed enum member {piece!r} at {lineno}"
                )
            name, value_text = match.group(1), (match.group(2) or "").strip()
            if value_text:
                value = parse_int(value_text)
                if isinstance(value, int):
                    next_value = value + 1
            else:
                value = next_value
                next_value += 1
            values.append(
                {
                    "name": name,
                    "value": value,
                    "value_raw": value_text or None,
                    "line": lineno,
                    "doc": pending + ([comment] if comment else []),
                }
            )
        pending = []
    return values


def _parse_union_arms(lines: list[str], start: int, end: int) -> list[dict]:
    arms: list[dict] = []
    for cursor in range(start + 1, end):
        code, comment = strip_comment(lines[cursor], "//")
        for piece in code.replace(",", " ").split():
            piece = piece.strip()
            if piece:
                # FlatBuffers unions list bare type names; the arm name is the
                # type name and is resolved against the union namespace later.
                arms.append({"name": piece, "type": piece, "line": cursor + 1})
    return arms


def _parse_table_fields(lines: list[str], start: int, end: int) -> list[dict]:
    fields: list[dict] = []
    for cursor in range(start + 1, end):
        raw = lines[cursor]
        code, comment = strip_comment(raw, "//")
        stripped = code.strip()
        if not stripped or stripped.startswith("//"):
            continue
        if not stripped.endswith(";"):
            # Continuation inside a multi-line declaration: not used by this pack.
            continue
        declaration = stripped[:-1].strip()
        attrs: dict[str, object] = {}
        attr_match = re.search(r"\(\s*([^)]*)\)\s*$", declaration)
        if attr_match:
            declaration = declaration[: attr_match.start()].strip()
            for part in attr_match.group(1).split(","):
                key, _, value = part.partition(":")
                attrs[key.strip()] = value.strip() if value else True
        name, separator, remainder = declaration.partition(":")
        if not separator:
            raise CatalogError(f"unparsed fbs field at {cursor + 1}: {raw!r}")
        remainder = remainder.strip()
        type_text, default = remainder, None
        if "=" in remainder:
            left, _, right = remainder.partition("=")
            type_text, default = left.strip(), right.strip()
        base_type, is_array = split_fbs_type(type_text)
        fields.append(
            {
                "name": name.strip(),
                "type": base_type,
                "type_raw": type_text.strip(),
                "is_array": is_array,
                "default": default,
                "required": bool(attrs.get("required")),
                "field_id": attrs.get("id"),
                "line": cursor + 1,
                "doc": collect_doc_comments(lines, cursor)
                + ([comment] if comment else []),
            }
        )
    return fields


# --------------------------------------------------------------------------- #
# ROS 2 interface parser (.msg / .srv / .action)
# --------------------------------------------------------------------------- #


def parse_ros_file(source: SourceFile, kind: str) -> dict:
    sections: list[dict] = []
    metadata: dict[str, object] = {
        "fbs_type": [],
        "fbs_path": [],
        "fbs_sha256": [],
        "root_type": [],
        "doc": [],
    }
    current: dict = {"fields": [], "constants": [], "comments": [], "line": 1}
    pending_comments: list[str] = []
    for cursor, raw in enumerate(source.lines, start=1):
        stripped = raw.strip()
        if SECTION_SEPARATOR.match(stripped):
            current["end_line"] = cursor - 1
            sections.append(current)
            current = {"fields": [], "constants": [], "comments": [], "line": cursor + 1}
            pending_comments = []
            continue
        if not stripped:
            pending_comments = []
            continue
        if stripped.startswith("#"):
            comment = stripped[1:].strip()
            matched_metadata = False
            for meta_key, meta_prefix in FBS_METADATA_PREFIXES.items():
                if comment.startswith(meta_prefix):
                    value = comment[len(meta_prefix) :].strip()
                    metadata.setdefault(meta_key, [])  # type: ignore[arg-type]
                    metadata[meta_key].append(value)  # type: ignore[union-attr]
                    matched_metadata = True
                    break
            if matched_metadata:
                continue
            pending_comments.append(comment)
            if not sections and not current["fields"]:
                metadata["doc"].append(comment)  # type: ignore[union-attr]
            continue
        code, trailing = strip_comment(raw, "#")
        code = code.strip()
        if not code:
            if trailing:
                pending_comments.append(trailing)
            continue
        # ROS grammar: constants are `<type> <NAME>=<value>`, fields never carry
        # "=". The "=" therefore decides the line kind unambiguously.
        constant_match = CONSTANT_LINE.match(code)
        is_constant = "=" in code and constant_match is not None
        if is_constant:
            value_text = constant_match.group("value").strip()
            current["constants"].append(
                {
                    "name": constant_match.group("name"),
                    "type": constant_match.group("type"),
                    "value_raw": value_text,
                    "value": _ros_constant_value(value_text),
                    "line": cursor,
                    "doc": pending_comments + ([trailing] if trailing else []),
                }
            )
            pending_comments = []
            continue
        field_match = FIELD_LINE.match(code)
        if field_match is None:
            raise CatalogError(f"unparsed ROS line at {source.ref(cursor)}: {raw!r}")
        current["fields"].append(
            {
                "name": field_match.group("name"),
                "type": field_match.group("type"),
                "default": field_match.group("default"),
                "line": cursor,
                "doc": pending_comments + ([trailing] if trailing else []),
            }
        )
        pending_comments = []
    current["end_line"] = len(source.lines)
    sections.append(current)
    roles = ROS_SECTION_ROLES[kind]
    if len(sections) != len(roles):
        raise CatalogError(
            f"{source.rel}: expected {len(roles)} section(s) for {kind}, found {len(sections)}"
        )
    for role, section in zip(roles, sections):
        section["role"] = role
    return {
        "rel": source.rel,
        "sha256": source.sha256,
        "kind": kind,
        "metadata": metadata,
        "sections": sections,
    }


def _ros_constant_value(text: str) -> object:
    literal = text.strip()
    if literal.startswith('"') and literal.endswith('"'):
        return literal[1:-1]
    if literal in ("true", "false"):
        return literal == "true"
    number = parse_int(literal)
    if number is not None:
        return number
    try:
        return float(literal)
    except ValueError:
        return None


def snake_case(name: str) -> str:
    """``VlnTaskResult`` -> ``vln_task_result`` (fbs2ros arm field naming)."""
    intermediate = re.sub(r"(.)([A-Z][a-z]+)", r"\1_\2", name)
    return re.sub(r"([a-z0-9])([A-Z])", r"\1_\2", intermediate).lower()


def base_type_name(type_string: str | None) -> str | None:
    """Strip a ROS array suffix: ``bool[]`` -> ``bool``."""
    if not type_string:
        return None
    base = type_string.strip()
    if base.endswith("]") and "[" in base:
        base = base[: base.index("[")]
    return base


def is_ros_primitive(type_string: str | None) -> bool:
    """True for ROS built-in field types (arrays included), False for messages."""
    if not type_string:
        return True
    base = type_string.strip()
    if base.endswith("]") and "[" in base:
        base = base[: base.index("[")]
    return base in ROS_PRIMITIVES


def ros_type_parts(type_string: str) -> tuple[str, str, str]:
    """``aorta_msgs/msg/X`` -> (``aorta_msgs``, ``msg``, ``X``).

    Two-part spellings such as ``builtin_interfaces/Time`` are ROS messages;
    fixed-size suffixes (``float64[8]``) never reach this helper with a slash.
    """
    base = type_string.strip()
    if base.endswith("]") and "[" in base:
        base = base[: base.index("[")]
    parts = base.split("/")
    if len(parts) == 3:
        return parts[0], parts[1], parts[2]
    if len(parts) == 2:
        return parts[0], "msg", parts[1]
    raise CatalogError(f"unexpected ROS type string {type_string!r}")


# --------------------------------------------------------------------------- #
# Curated layer (units, enum domain notes, access levels, capability mapping)
# --------------------------------------------------------------------------- #
# Everything below is *evidence-backed curation* applied on top of the parsed
# schema. No field, route, enum or numeric value is invented here: each curated
# entry carries the documentation line(s) it was taken from. Fields whose unit,
# enum domain or required-ness cannot be established stay null and are reported
# as unresolved with the paths that were checked.

ACCESS_LEVEL_POLICY = {
    "L1": "设备只读：订阅状态/遥测、查询类 service（不改变设备行为或状态）",
    "L2": "设备交互或配置：拍照、播报、显示、灯效、音量、模式切换等需要具体授权的操作",
    "L3": "运动或可能影响运动：速度/摇杆输入、低层动作、站趴、跟随/导航、RCP 任务",
    "L0": "本地离线：本目录不覆盖；见工作区 AGENTS.md",
}

UNIT_BY_FIELD_NAME: dict[str, tuple[str, str]] = {
    # name -> (unit, basis). basis "schema_name" = unit is encoded in the field name.
    "voltage_mv": ("mV", "schema_name"),
    "current_ma": ("mA", "schema_name"),
    "soc_percent": ("%", "schema_name"),
    "cell_voltage_mv": ("mV", "schema_name"),
    "stamp_ns": ("ns", "schema_name"),
    "timestamp_ns": ("ns", "schema_name"),
    "sensor_timestamp_ns": ("ns", "schema_name"),
    "publish_timestamp_ns": ("ns", "schema_name"),
    "source_timestamp_ns": ("ns", "schema_name"),
    "absolute_source_timestamp_ns": ("ns", "schema_name"),
    "heartbeat_seq": ("计数", "schema_name"),
    "duration_ms": ("ms", "schema_name"),
    "progress_pct": ("%", "schema_name"),
    "angle_rad": ("rad", "schema_name"),
    "yaw_deg": ("deg", "schema_name"),
    "speed_mps": ("m/s", "schema_name"),
    "distance_m": ("m", "schema_name"),
    "height_m": ("m", "schema_name"),
    "length_m": ("m", "schema_name"),
    "width_m": ("m", "schema_name"),
    "accuracy_m": ("m", "schema_name"),
    "yaw_baseline_m": ("m", "schema_name"),
    "yaw_robust_rms_m": ("m", "schema_name"),
    "rms_m": ("m", "schema_name"),
    "map_to_enu_yaw_rad": ("rad", "schema_name"),
    "yaw_stddev_deg": ("deg", "schema_name"),
    "yaw_long_baseline_p90_deg": ("deg", "schema_name"),
    "yaw_fit_pair_delta_deg": ("deg", "schema_name"),
    "yaw_block_dispersion_deg": ("deg", "schema_name"),
    "yaw_candidate_rad": ("rad", "schema_name"),
    "yaw_pair_consensus_rad": ("rad", "schema_name"),
    "source_age_ms": ("ms", "schema_name"),
    "duration_s": ("s", "schema_name"),
    "ramp_angle_deg": ("deg", "schema_name"),
    "payload_min_kg": ("kg", "schema_name"),
    "payload_max_kg": ("kg", "schema_name"),
    "estimator_timeout_s": ("s", "schema_name"),
}

# type id (aorta fullname or ros type) + field -> (unit, source)
UNIT_OVERRIDES: dict[tuple[str, str], tuple[str, str]] = {
    ("uwb_location/msg/UWB", "distance"): (
        "m",
        "docs/interfaces/sensors.zh-CN.md#L23",
    ),
    ("uwb_location/msg/UWB", "distance_filtered"): (
        "m",
        "docs/interfaces/sensors.zh-CN.md#L23",
    ),
    ("uwb_location/msg/UWB", "angle"): ("deg", "docs/interfaces/sensors.zh-CN.md#L23"),
    ("uwb_location/msg/UWB", "pitch"): ("deg", "docs/interfaces/sensors.zh-CN.md#L23"),
    ("uwb_location/msg/UWB", "angle_filtered"): (
        "deg",
        "docs/interfaces/sensors.zh-CN.md#L23",
    ),
    ("uwb_location/msg/UWB", "pos_confidence"): (
        "0-100（分值）",
        "docs/interfaces/sensors.zh-CN.md#L24",
    ),
    ("function_msgs/srv/ControlFollowing", "x"): (
        "m",
        "docs/interfaces/locomotion.zh-CN.md#L104",
    ),
    ("function_msgs/srv/ControlFollowing", "y"): (
        "m",
        "docs/interfaces/locomotion.zh-CN.md#L104",
    ),
    ("function_msgs/srv/ControlFollowing", "yaw"): (
        "rad",
        "docs/interfaces/locomotion.zh-CN.md#L104",
    ),
    ("function_msgs/srv/ControlFollowing", "stop_distance"): (
        "m",
        "docs/interfaces/locomotion.zh-CN.md#L104",
    ),
    ("function_msgs/srv/ControlFollowing", "max_xvel"): (
        "m/s",
        "docs/interfaces/locomotion.zh-CN.md#L104",
    ),
    ("aorta.services.vln.ControlFollowingRequest", "x"): (
        "m",
        "docs/interfaces/locomotion.zh-CN.md#L104",
    ),
    ("aorta.services.vln.ControlFollowingRequest", "y"): (
        "m",
        "docs/interfaces/locomotion.zh-CN.md#L104",
    ),
    ("aorta.services.vln.ControlFollowingRequest", "yaw"): (
        "rad",
        "docs/interfaces/locomotion.zh-CN.md#L104",
    ),
    ("aorta.services.vln.ControlFollowingRequest", "stop_distance"): (
        "m",
        "docs/interfaces/locomotion.zh-CN.md#L104",
    ),
    ("aorta.services.vln.ControlFollowingRequest", "max_xvel"): (
        "m/s",
        "docs/interfaces/locomotion.zh-CN.md#L104",
    ),
    ("aorta_msgs/msg/PcmPlayback", "sample_rate"): (
        "Hz",
        "docs/interfaces/audio.zh-CN.md#L89",
    ),
    ("aorta_msgs/msg/PcmPlayback", "bit_depth"): (
        "bit",
        "docs/interfaces/audio.zh-CN.md#L90",
    ),
    ("aorta_msgs/msg/PcmPlayback", "num_samples"): (
        "sample",
        "docs/interfaces/audio.zh-CN.md#L91",
    ),
    ("foxglove_msgs/msg/RawAudio", "sample_rate"): (
        "Hz",
        "docs/interfaces/audio.zh-CN.md#L196",
    ),
}

# Fields that are documented as mandatory / constrained regardless of schema
# defaults: (type id, field) -> (required, note)
FIELD_CONSTRAINTS: dict[tuple[str, str], dict[str, object]] = {
    ("aorta.topic.audio.PcmPlayback", "sample_rate"): {
        "required": True,
        "required_basis": "bridge_validation",
        "note": "必须为 16000（docs/interfaces/audio.zh-CN.md#L89）；bridge 丢弃不匹配的帧",
    },
    ("aorta.topic.audio.PcmPlayback", "bit_depth"): {
        "required": True,
        "required_basis": "bridge_validation",
        "note": "必须为 16（docs/interfaces/audio.zh-CN.md#L90）",
    },
    ("aorta.topic.audio.PcmPlayback", "num_channels"): {
        "required": True,
        "required_basis": "bridge_validation",
        "note": "必须为 1（单声道，docs/interfaces/audio.zh-CN.md#L90-L91）",
    },
    ("aorta.topic.audio.PcmPlayback", "num_samples"): {
        "required": True,
        "required_basis": "bridge_validation",
        "note": "必须等于 audio_data 的采样数（docs/interfaces/audio.zh-CN.md#L91）",
    },
    ("aorta.topic.audio.PcmPlayback", "audio_data"): {
        "required": True,
        "required_basis": "bridge_validation",
        "note": "非空、有符号 16 位 PCM 采样（-32768..32767），非编码文件（docs/interfaces/audio.zh-CN.md#L92）",
    },
}


# --------------------------------------------------------------------------- #
# Builder: reference tree -> catalog structures
# --------------------------------------------------------------------------- #

ROLE_LABELS = {
    "message": "消息",
    "request": "请求",
    "response": "响应",
    "goal": "目标",
    "result": "结果",
    "feedback": "反馈",
}

ROLE_CASE_LABELS = {
    "message": "消息",
    "request": "请求",
    "response": "响应",
    "goal": "Action 目标",
    "result": "Action 结果",
    "feedback": "Action 反馈",
}

# Field-name suffixes that encode a unit unambiguously (used only when the
# documentation does not give an explicit unit for that field).
SUFFIX_UNITS: dict[str, str] = {
    "_mv": "mV",
    "_ma": "mA",
    "_ns": "ns",
    "_us": "µs",
    "_ms": "ms",
    "_rad": "rad",
    "_deg": "deg",
    "_mm": "mm",
    "_m": "m",
    "_kg": "kg",
    "_hz": "Hz",
    "_mps": "m/s",
    "_fps": "fps",
    "_percent": "%",
    "_pct": "%",
    "_mah": "mAh",
    "_celsius": "°C",
    "_deg_c": "°C",
}

# ROS packages that re-publish standard message types; their field catalogs are
# owned upstream, so the catalog only records the reference.
EXTERNAL_ROS_PACKAGES = {
    "action_msgs",
    "builtin_interfaces",
    "diagnostic_msgs",
    "geometry_msgs",
    "nav_msgs",
    "sensor_msgs",
    "std_msgs",
    "std_srvs",
    "tf2_msgs",
    "unique_identifier_msgs",
}


DECORATIVE_COMMENT = re.compile(r"^(?:[-=*_~]{3,})(?:\s.*)?$")


def doc_text(doc: list[str] | None) -> str | None:
    """Join schema doc comment lines into one string (or None).

    Section banners such as ``--- New unified fields ---`` are layout, not
    documentation, so they are filtered out together with duplicate lines.
    """
    if not doc:
        return None
    parts: list[str] = []
    for raw in doc:
        line = " ".join(raw.split())
        if not line or DECORATIVE_COMMENT.match(line):
            continue
        if line not in parts:
            parts.append(line)
    text = " ".join(parts)
    return text or None


NOTE_FINGERPRINT_STRIP = re.compile(r"[\s、，,。.;:：=]+")


def _note_fingerprint(note: str) -> str:
    """Normalise a note so `0=OFF、1=ON` and `0=OFF 1=ON` compare equal."""
    return NOTE_FINGERPRINT_STRIP.sub("", note.casefold())


def merge_notes(*groups: object) -> list[str]:
    """De-duplicate notes while keeping order."""
    notes: list[str] = []
    for group in groups:
        if group is None:
            continue
        if isinstance(group, str):
            group = [group]
        for note in group:  # type: ignore[union-attr]
            if not note:
                continue
            cleaned = " ".join(note.split())
            if not cleaned or DECORATIVE_COMMENT.match(cleaned):
                continue
            folded = _note_fingerprint(cleaned)
            if any(
                folded == _note_fingerprint(existing)
                or (len(folded) > 8 and folded in _note_fingerprint(existing))
                for existing in notes
            ):
                continue
            notes.append(cleaned)
    return notes


class Builder:
    """Parses the pinned read-only reference and assembles the catalog."""

    def __init__(self, reference: Path) -> None:
        self.reference = reference
        self.sources: dict[str, SourceFile] = {}
        self.fbs = FbsIndex()
        self.ros: dict[str, dict] = {}
        self.ros_paths: dict[str, str] = {}
        self.routes_json: dict = {}
        self.manifest: dict = {}
        self.release: dict = {}
        self.capabilities_json: dict = {}
        self.enums: dict[str, dict] = {}
        self.enum_msg_links: dict[str, str] = {}  # ros enum msg type id -> domain
        self.fbs_enum_ros_msg: dict[str, str] = {}  # domain -> ros msg type id
        self.nested: dict[str, dict] = {}
        self.routes: list[dict] = []
        self.cross_checks: list[dict] = []
        self.unresolved: list[dict] = []

    # -- loading ---------------------------------------------------------- #

    def source(self, path: Path) -> SourceFile:
        rel = rel_to(path, self.reference)
        if rel not in self.sources:
            self.sources[rel] = SourceFile(self.reference, path)
        return self.sources[rel]

    def load(self) -> None:
        json_path = self.reference / "schemas" / "ros2" / "routes.json"
        self.routes_json = json.loads(read_text(json_path))
        self.source(json_path)
        manifest_path = self.reference / "schemas" / "MANIFEST.json"
        self.manifest = json.loads(read_text(manifest_path))
        self.source(manifest_path)
        release_path = self.reference / "catalog" / "release.json"
        self.release = json.loads(read_text(release_path))
        self.source(release_path)
        capabilities_path = self.reference / "catalog" / "capabilities.json"
        self.capabilities_json = json.loads(read_text(capabilities_path))
        self.source(capabilities_path)
        self._load_fbs()
        self._load_ros()
        self._load_enums()

    def _load_fbs(self) -> None:
        base = self.reference / "schemas" / "aorta" / "schemas"
        for path in sorted(base.rglob("*.fbs")):
            parsed = parse_fbs(self.source(path))
            self.fbs.add_file(parsed)

    def _load_ros(self) -> None:
        root = self.reference / "schemas" / "ros2"
        for package_dir in sorted(path for path in root.iterdir() if path.is_dir()):
            for kind in ("msg", "srv", "action"):
                kind_dir = package_dir / kind
                if not kind_dir.is_dir():
                    continue
                for path in sorted(kind_dir.glob(f"*.{kind}")):
                    type_id = f"{package_dir.name}/{kind}/{path.stem}"
                    self.ros[type_id] = parse_ros_file(self.source(path), kind)
                    self.ros_paths[type_id] = rel_to(path, self.reference)

    # -- ROS helpers ------------------------------------------------------ #

    def ros_section(self, type_id: str | None, role: str) -> dict | None:
        if not type_id:
            return None
        parsed = self.ros.get(type_id)
        if not parsed:
            return None
        for section in parsed["sections"]:
            if section["role"] == role:
                return section
        return None

    def ros_doc(self, type_id: str | None) -> str | None:
        if not type_id:
            return None
        parsed = self.ros.get(type_id)
        if not parsed:
            return None
        return doc_text(parsed["metadata"].get("doc"))  # type: ignore[arg-type]

    def ros_fields(self, type_id: str | None, role: str) -> list[dict]:
        section = self.ros_section(type_id, role)
        return list(section["fields"]) if section else []

    # -- enum registry ---------------------------------------------------- #

    def _load_enums(self) -> None:
        for fullname in sorted(self.fbs.enums):
            enum = self.fbs.enums[fullname]
            values = {value["name"]: value["value"] for value in enum["values"]}
            value_docs = {
                value["name"]: doc_text(value.get("doc"))
                for value in enum["values"]
                if doc_text(value.get("doc"))
            }
            self.enums[fullname] = {
                "domain": fullname,
                "name": enum["name"],
                "kind": "fbs_enum",
                "underlying": enum.get("underlying"),
                "values": values,
                "value_docs": value_docs,
                "doc": doc_text(enum.get("doc")),
                "source": enum["source"],
                "ros": None,
                "used_by": {"routes": [], "fields": [], "nested_types": []},
                "notes": [],
            }
        # Link generated aorta_msgs enum messages (fbs2ros preserves values).
        for type_id in sorted(self.ros):
            parsed = self.ros[type_id]
            if not type_id.endswith(".msg") and "/msg/" not in type_id:
                continue
            fbs_types = parsed["metadata"].get("fbs_type") or []  # type: ignore[union-attr]
            if not fbs_types:
                continue
            header = fbs_types[0]
            if "[enum]" not in header:
                continue
            domain = header.replace("[enum]", "").strip()
            entry = self.enums.get(domain)
            if entry is None:
                continue
            section = parsed["sections"][0]
            ros_values = {c["name"]: c["value"] for c in section["constants"]}
            entry["ros"] = {
                "type": type_id,
                "source": self.ros_paths[type_id],
                "values": ros_values,
                "differences": [],
            }
            self.enum_msg_links[type_id] = domain
            self.fbs_enum_ros_msg[domain] = type_id
            for name in sorted(set(entry["values"]) | set(ros_values)):
                fbs_value = entry["values"].get(name, "<missing>")
                ros_value = ros_values.get(name, "<missing>")
                if fbs_value != ros_value:
                    entry["ros"]["differences"].append(
                        {"name": name, "fbs": fbs_value, "ros": ros_value}
                    )
            if entry["ros"]["differences"]:
                self.cross_checks.append(
                    {
                        "check": "enum_values_fbs_vs_ros",
                        "status": "warn",
                        "subject": domain,
                        "detail": entry["ros"]["differences"],
                        "sources": [entry["source"], self.ros_paths[type_id]],
                    }
                )

    # -- field enrichment ------------------------------------------------- #

    def _roster(self, section: dict) -> dict:
        """Group a ROS section's constants into per-field enum candidate pools."""
        cached = section.get("_roster")
        if cached is not None:
            return cached
        constants = list(section["constants"])
        families: dict[str, list[dict]] = {}
        claimed: set[str] = set()
        for field in section["fields"]:
            for candidate in _name_candidates(field["name"]):
                matched = [
                    constant
                    for constant in constants
                    if constant["name"] not in claimed
                    and (
                        constant["name"] == candidate
                        or constant["name"].startswith(candidate + "_")
                    )
                ]
                same_type = [c for c in matched if c["type"] == field["type"]]
                pool = same_type if len(same_type) >= 2 else matched
                if len(pool) >= 2:
                    families[field["name"]] = pool
                    claimed.update(constant["name"] for constant in pool)
                    break
        unclaimed = [c for c in constants if c["name"] not in claimed]
        # Leftover constants are recorded as unassigned instead of being
        # guessed onto the first field of a matching type.
        roster = {
            "families": families,
            "unassigned": [c["name"] for c in unclaimed],
        }
        section["_roster"] = roster
        return roster

    def _ros_constant_pool(self, section: dict | None, field_name: str) -> list[dict]:
        if section is None:
            return []
        return list(self._roster(section)["families"].get(field_name) or [])

    def _fbs_enum_payload(self, domain: str) -> dict:
        entry = self.enums[domain]
        return {
            "domain": domain,
            "kind": "fbs_enum",
            "underlying": entry["underlying"],
            "values": dict(entry["values"]),
            "source": entry["source"],
        }

    def _ros_constants_payload(
        self,
        section: dict,
        section_type_id: str,
        field_name: str,
        pool: list[dict],
    ) -> dict:
        domain = f"{section_type_id}#{section['role']}:{field_name}"
        values = {constant["name"]: constant["value"] for constant in pool}
        sources = [self.ros_paths[section_type_id]]
        if domain not in self.enums:
            self.enums[domain] = {
                "domain": domain,
                "name": f"{section_type_id.split('/')[-1]}.{field_name}",
                "kind": "ros_constants",
                "underlying": None,
                "values": values,
                "value_docs": {
                    constant["name"]: doc_text(constant.get("doc"))
                    for constant in pool
                    if doc_text(constant.get("doc"))
                },
                "doc": f"ROS 常量分组：{section_type_id} {section['role']}.{field_name}",
                "source": sources[0],
                "ros": None,
                "used_by": {"routes": [], "fields": [], "nested_types": []},
                "notes": [
                    "枚举域来自 ROS 常量；Aorta fbs 未声明该枚举类型（字段为整数），"
                    "数值与语义以 ROS 消息常量为准。"
                ],
            }
        return {
            "domain": domain,
            "kind": "ros_constants",
            "underlying": None,
            "values": values,
            "source": sources[0],
        }

    def field_enum(
        self,
        *,
        aorta_field: dict | None,
        ros_field: dict | None,
        section: dict | None,
        aorta_namespace: str | None,
        ros_type_id: str | None,
        route_key: str,
    ) -> dict | None:
        enum: dict | None = None
        if aorta_field is not None:
            resolved = self.fbs.resolve(aorta_namespace, aorta_field["type"])
            if resolved and resolved in self.enums:
                enum = self._fbs_enum_payload(resolved)
                if section is not None and ros_field is not None:
                    pool = self._ros_constant_pool(section, ros_field["name"])
                    if pool:
                        ros_values = {c["name"]: c["value"] for c in pool}
                        if ros_values != enum["values"]:
                            enum["ros_constants"] = ros_values
        if enum is None and ros_field is not None and section is not None:
            for comment in ros_field["doc"]:
                matched = COMMENT_ENUM.search(comment)
                if not matched:
                    continue
                domain = matched.group("domain").strip()
                if domain in self.enums:
                    enum = self._fbs_enum_payload(domain)
                    ros_msg = matched.group("path").strip()
                    if ros_msg != self.fbs_enum_ros_msg.get(domain):
                        enum["ros_msg"] = ros_msg
                    break
        if enum is None and ros_field is not None and section is not None and ros_type_id:
            pool = self._ros_constant_pool(section, ros_field["name"])
            if len(pool) >= 2:
                enum = self._ros_constants_payload(
                    section, ros_type_id, ros_field["name"], pool
                )
        if enum is not None:
            enum["used_by_route"] = route_key
        return enum

    def _ros_type_ref(self, type_string: str | None) -> dict | None:
        if not type_string or "/" not in type_string:
            return None
        package, kind, name = ros_type_parts(type_string)
        type_id = f"{package}/{kind}/{name}"
        if type_id in self.ros:
            return {
                "type": type_string,
                "in_schema_pack": True,
                "source": self.ros_paths[type_id],
            }
        return {
            "type": type_string,
            "in_schema_pack": False,
            "package": package,
            "notes": [
                "该 ROS 消息类型来自标准/外部包，字段定义不在本 schema pack 内。"
            ],
        }

    def _unit_for_field(
        self,
        *,
        name: str,
        ros_type_id: str | None,
        aorta_type_id: str | None,
        ros_type: str | None,
        aorta_type: str | None,
        aorta_namespace: str | None,
        is_array: bool,
        enum: dict | None,
    ) -> dict:
        """Classify a field unit and record *why* the unit is null when unknown."""
        if enum is not None:
            return {
                "unit": None,
                "basis": "not_applicable",
                "source": None,
                "note": "枚举字段，取值是枚举名/常量数值，没有物理单位。",
            }
        composite = bool(ros_type) and not is_ros_primitive(ros_type)
        if not composite and aorta_type and aorta_namespace:
            resolved = self.fbs.resolve(aorta_namespace, aorta_type)
            if resolved and self.fbs.kind_of(resolved) in ("table", "struct", "union"):
                composite = True
        if composite:
            return {
                "unit": None,
                "basis": "not_applicable",
                "source": None,
                "note": "复合类型（表/结构体/联合），整体没有单一物理单位；单位见内部字段。",
            }
        if base_type_name(ros_type) == "string" or aorta_type == "string":
            return {
                "unit": None,
                "basis": "not_applicable",
                "source": None,
                "note": "字符串字段，无物理单位。",
            }
        if base_type_name(ros_type) == "bool" or aorta_type == "bool":
            return {
                "unit": None,
                "basis": "not_applicable",
                "source": None,
                "note": "布尔标志，无物理单位。",
            }
        if is_array and name in NOT_APPLICABLE_FIELD_NAMES:
            return {
                "unit": None,
                "basis": "not_applicable",
                "source": None,
                "note": "字节/二进制载荷，无物理单位。",
            }
        resolved_unit = unit_for(ros_type_id, aorta_type_id, name, is_array)
        if resolved_unit["unit"] is not None:
            return resolved_unit
        documented = DOCUMENTED_FIELD_UNITS.get(name)
        if documented is not None:
            unit, source = documented
            return {
                "unit": unit,
                "basis": "documented",
                "source": source,
                "note": "单位取自接口文档，schema 字段名本身未声明单位。",
            }
        if name.endswith(DEPENDS_ON_QUANTITY_SUFFIXES):
            return {
                "unit": None,
                "basis": "depends_on_quantity",
                "source": None,
                "note": "该值是被测物理量的统计量（如协方差），单位取决于对应物理量，"
                "不单独定义；读取时结合该量的单位。",
            }
        if name in CALIBRATION_MATRIX_NAMES:
            return {
                "unit": None,
                "basis": "calibration_matrix",
                "source": None,
                "note": "标定矩阵/畸变系数，元素没有独立物理单位；应用标定时按相机文档处理。",
            }
        if name in CHANNEL_VALUE_NAMES:
            return {
                "unit": None,
                "basis": "channel_value",
                "source": None,
                "note": "通道值/比例因子（例如 0～255 色值、0～1 强度或倍率），不是物理量单位；"
                "取值范围见对应接口文档。",
            }
        if (
            name in DIMENSIONLESS_FIELD_NAMES
            or name.endswith(DIMENSIONLESS_FIELD_SUFFIXES)
            or name.startswith("count_")
            or name.startswith("num_")
        ):
            return {
                "unit": None,
                "basis": "dimensionless",
                "source": "字段名（计数/标识/枚举代码）",
                "note": "字段名表明是计数、标识、状态码或枚举代码，按无量纲处理"
                "（基于命名的判断，schema 未声明单位）。",
            }
        return {
            "unit": None,
            "basis": "unresolved",
            "source": None,
            "note": "单位未在 schema/文档中确认（unresolved）；字段名与类型保留，"
            "使用前需按设备样本核对。",
        }

    def build_field(
        self,
        *,
        route_key: str,
        role: str,
        aorta_field: dict | None,
        ros_field: dict | None,
        aorta_namespace: str | None,
        aorta_type_id: str | None,
        ros_type_id: str | None,
        section: dict | None,
        aorta_record_source: str | None,
    ) -> dict:
        name = (aorta_field or ros_field)["name"]  # type: ignore[index]
        ros_type = ros_field["type"] if ros_field else None
        aorta_type = aorta_field["type_raw"] if aorta_field else None
        is_array = bool(
            (ros_type or "").endswith("[]") or (aorta_field or {}).get("is_array")
        )
        enum = self.field_enum(
            aorta_field=aorta_field,
            ros_field=ros_field,
            section=section,
            aorta_namespace=aorta_namespace,
            ros_type_id=ros_type_id,
            route_key=route_key,
        )
        unit = self._unit_for_field(
            name=name,
            ros_type_id=ros_type_id,
            aorta_type_id=aorta_type_id,
            ros_type=ros_type,
            aorta_type=aorta_type,
            aorta_namespace=aorta_namespace,
            is_array=is_array,
            enum=enum,
        )

        required: bool | None = None
        required_basis: str | None = None
        if aorta_field is not None and aorta_field.get("required"):
            required, required_basis = True, "fbs_required"
        if ros_field is not None and section is not None:
            guard = f"has_{name}"
            if any(field["name"] == guard for field in section["fields"]):
                required, required_basis = False, "ros_optional_guard"
        constraint = FIELD_CONSTRAINTS.get(
            (aorta_type_id or "", name)
        ) or FIELD_CONSTRAINTS.get((ros_type_id or "", name))
        extra_notes: list[str] = []
        if constraint:
            required = constraint.get("required", required)  # type: ignore[assignment]
            required_basis = constraint.get("required_basis", required_basis)  # type: ignore[assignment]
            extra_notes.append(str(constraint.get("note") or ""))
        if required_basis is None:
            if aorta_field is not None and ros_field is None:
                required_basis = "aorta_only_field"
            elif ros_field is not None and aorta_field is None:
                required_basis = "ros_only_field"
            else:
                required_basis = "schema_no_required_declaration"

        sources: list[str] = []
        if aorta_field is not None and aorta_record_source:
            sources.append(
                f"{aorta_record_source.split('#')[0]}#L{aorta_field['line']}"
            )
        if ros_field is not None and ros_type_id:
            sources.append(f"{self.ros_paths[ros_type_id]}#L{ros_field['line']}")

        notes = merge_notes(
            doc_text((aorta_field or {}).get("doc")),
            doc_text((ros_field or {}).get("doc")),
            extra_notes,
        )
        if aorta_field is not None and ros_field is None:
            notes.append(
                "仅 Aorta schema 有该字段；ROS 侧表示由 bridge 生成规则决定（见 "
                "docs/interfaces/aorta-ros2.zh-CN.md）。"
            )
        elif ros_field is not None and aorta_field is None:
            notes.append(
                "仅 ROS 消息有该字段：Aorta schema 无同名字段（fbs2ros 生成器附加字段或 ROS 侧独立实现）。"
            )
        if enum is not None and enum.get("ros_constants"):
            notes.append(
                "ROS 常量名与该枚举的 fbs 名称不同，数值一致；两者按数值对应。"
            )
        if unit.get("note") and unit.get("basis") != "unresolved":
            notes.append(unit["note"])

        entry: dict = {
            "name": name,
            "type": ros_type or aorta_type,
            "ros_type": ros_type,
            "aorta_type": aorta_type,
            "is_array": is_array,
            "unit": unit["unit"],
            "unit_basis": unit["basis"],
            "unit_source": unit["source"],
            "enum": enum,
            "required": required,
            "required_basis": required_basis,
            "ros_default": (ros_field or {}).get("default"),
            "aorta_default": (aorta_field or {}).get("default"),
            "ros_source": (
                f"{self.ros_paths[ros_type_id]}#L{ros_field['line']}"
                if ros_field is not None
                and ros_type_id is not None
                and ros_type_id in self.ros_paths
                else None
            ),
            "aorta_source": (
                f"{aorta_record_source.split('#')[0]}#L{aorta_field['line']}"
                if aorta_field is not None and aorta_record_source
                else None
            ),
            "sources": sources,
            "notes": notes,
        }
        if ros_field is not None:
            ref = self._ros_type_ref(ros_type)
            if ref:
                entry["ros_type_ref"] = ref
        if aorta_field is not None:
            resolved = self.fbs.resolve(aorta_namespace, aorta_field["type"])
            if resolved:
                entry["aorta_type_ref"] = {
                    "type": resolved,
                    "kind": self.fbs.kind_of(resolved),
                }
        if unit.get("basis") == "unresolved":
            entry["unit_unresolved"] = True
        if not notes:
            entry.pop("notes")
        return entry

    # -- fbs <-> ROS type links ------------------------------------------- #

    def index_type_links(self) -> None:
        """Map every fbs type name to its generated ROS message/srv/action role."""
        self.fbs_type_links: dict[str, dict] = {}
        for type_id in sorted(self.ros):
            parsed = self.ros[type_id]
            headers = parsed["metadata"].get("fbs_type") or []  # type: ignore[union-attr]
            if not headers:
                continue
            kind = parsed["kind"]
            roles = [section["role"] for section in parsed["sections"]]
            for index, header in enumerate(headers):
                matched = FBS_TYPE_HEADER.match(header)
                if not matched:
                    continue
                domain = matched.group("domain")
                tag = matched.group("tag") or ""
                role_hint = matched.group("role")
                if role_hint in roles:
                    role = role_hint
                elif index < len(roles):
                    role = roles[index]
                else:
                    role = roles[-1]
                self.fbs_type_links[domain] = {
                    "ros_type": type_id,
                    "role": role,
                    "fbs_kind": tag,
                    "source": self.ros_paths[type_id],
                    "kind": kind,
                }

    # -- payloads --------------------------------------------------------- #

    def build_payload(
        self,
        *,
        route_key: str,
        role: str,
        aorta_fullname: str | None,
        ros_type: str | None,
        aorta_schema_rel: str | None,
    ) -> dict:
        table = self.fbs.tables.get(aorta_fullname) if aorta_fullname else None
        union = self.fbs.unions.get(aorta_fullname) if aorta_fullname else None
        record = table or union
        section = self.ros_section(ros_type, role)
        ros_parsed = self.ros.get(ros_type) if ros_type else None
        aorto_fields = list(record["fields"]) if table else []
        ros_fields = list(section["fields"]) if section else []
        namespace = record["namespace"] if record else None
        record_source = record["source"] if record else None

        slots: dict[str, dict] = {}
        order: list[str] = []
        for field in aorto_fields:
            slots[field["name"]] = {"aorta": field}
            order.append(field["name"])
        for field in ros_fields:
            existing = slots.get(field["name"])
            if existing is not None and "ros" not in existing:
                existing["ros"] = field
            else:
                slots[field["name"]] = {"ros": field}
                order.append(field["name"])

        # FlatBuffers unions are materialised by fbs2ros as one arm field per
        # member plus a `<field>_type` selector; fold the arm fields back into
        # the union field so the two schemas pair up.
        for field in aorto_fields:
            resolved = self.fbs.resolve(namespace, field["type"])
            if not resolved or resolved not in self.fbs.unions:
                continue
            union_record = self.fbs.unions[resolved]
            arms: list[dict] = []
            for arm in union_record.get("arms") or []:
                arm_snake = snake_case(arm["name"])
                candidates = [
                    f"{field['name']}_{arm_snake}",
                    f"{field['name']}_{arm['name']}",
                    arm_snake,
                    arm["name"],
                ]
                arm_slot_name = None
                arm_slot = None
                for candidate in candidates:
                    slot = slots.get(candidate)
                    if slot and "ros" in slot and "aorta" not in slot:
                        arm_slot_name, arm_slot = candidate, slot
                        break
                if arm_slot is None:
                    continue
                arm_field = {
                    "name": arm["name"],
                    "type": arm["type"],
                    "type_raw": arm["type"],
                    "is_array": False,
                    "default": None,
                    "required": False,
                    "line": arm.get("line"),
                    "doc": arm.get("doc") or [],
                }
                arms.append(
                    self.build_field(
                        route_key=route_key,
                        role=role,
                        aorta_field=arm_field,
                        ros_field=arm_slot["ros"],
                        aorta_namespace=namespace,
                        aorta_type_id=f"{resolved}.{arm['name']}",
                        ros_type_id=ros_type,
                        section=section,
                        aorta_record_source=union_record["source"],
                    )
                )
                order.remove(arm_slot_name)
                slots.pop(arm_slot_name)
            if arms:
                slots[field["name"]]["arms"] = arms
                slots[field["name"]]["union"] = True

        fields = []
        for name in order:
            slot = slots[name]
            entry = self.build_field(
                route_key=route_key,
                role=role,
                aorta_field=slot.get("aorta"),
                ros_field=slot.get("ros"),
                aorta_namespace=namespace,
                aorta_type_id=aorta_fullname,
                ros_type_id=ros_type,
                section=section,
                aorta_record_source=record_source,
            )
            if slot.get("union"):
                entry["union"] = True
                entry["union_arms"] = slot["arms"]
            fields.append(entry)

        notes: list[str] = []
        if section is not None:
            unassigned = self._roster(section).get("unassigned") or []
            if unassigned:
                listed = ", ".join(unassigned[:12])
                more = "…" if len(unassigned) > 12 else ""
                notes.append(
                    f"{section['role']} 段有 {len(unassigned)} 个 ROS 常量未在 schema 中绑定到具体字段："
                    f"{listed}{more}；字段归属需按接口文档核对（本目录不猜测绑定）。"
                )
        if table and ros_fields:
            aorto_names = {field["name"] for field in aorto_fields}
            ros_names = {field["name"] for field in ros_fields}
            missing = sorted(
                name
                for name in aorto_names - ros_names
                if not any(
                    name == f"{union_field['name']}"
                    for union_field in aorto_fields
                )
            )
            if missing:
                notes.append(
                    "Aorta 字段未在 ROS 消息中直接体现: " + ", ".join(missing)
                )
            extra = sorted(ros_names - aorto_names)
            if extra:
                notes.append(
                    "ROS 消息中的附加/生成字段: " + ", ".join(extra)
                )
        if record is None:
            notes.append(
                "未在 Aorta schema pack 中找到该 payload 根类型；仅记录 ROS 消息字段。"
            )
        if ros_parsed is None and ros_type:
            notes.append(
                f"ROS 类型 {ros_type} 不在本 schema pack 内，字段定义以对应 ROS 包为准。"
            )

        payload = {
            "role": role,
            "role_label": ROLE_CASE_LABELS.get(role, role),
            "aorta_root": aorta_fullname,
            "aorta_kind": self.fbs.kind_of(aorta_fullname) if aorta_fullname else None,
            "aorta_doc": doc_text(record.get("doc")) if record else None,
            "aorta_schema": aorta_schema_rel,
            "aorta_source": record_source,
            "ros_type": ros_type,
            "ros_in_schema_pack": bool(ros_parsed),
            "ros_doc": self.ros_doc(ros_type),
            "ros_source": self.ros_paths.get(ros_type) if ros_parsed else None,
            "field_count": len(fields),
            "fields": fields,
        }
        if notes:
            payload["notes"] = notes
        return payload

    # -- nested types ------------------------------------------------------ #

    def build_nested_types(self, roots: dict[str, set[str]]) -> None:
        """Record every Aorta table/union reachable from a route payload root."""
        queue: list[tuple[str, set[str]]] = [
            (fullname, set(keys)) for fullname, keys in sorted(roots.items())
        ]
        while queue:
            fullname, route_keys = queue.pop(0)
            record = self.fbs.tables.get(fullname) or self.fbs.unions.get(fullname)
            if record is None:
                continue
            entry = self.nested.get(fullname)
            if entry is not None:
                entry["referenced_by"] = sorted(
                    set(entry["referenced_by"]) | route_keys
                )
                continue
            entry = self._nested_entry(fullname, record)
            entry["referenced_by"] = sorted(route_keys)
            self.nested[fullname] = entry
            children: list[str] = []
            if record["kind"] == "union":
                for arm in record.get("arms") or []:
                    resolved = self.fbs.resolve(record["namespace"], arm["type"])
                    if resolved and resolved in (
                        set(self.fbs.tables) | set(self.fbs.unions)
                    ):
                        children.append(resolved)
            else:
                for field in record["fields"]:
                    resolved = self.fbs.resolve(record["namespace"], field["type"])
                    if resolved and resolved in (
                        set(self.fbs.tables) | set(self.fbs.unions)
                    ):
                        children.append(resolved)
            for child in children:
                queue.append((child, set(route_keys)))

    def _nested_entry(self, fullname: str, record: dict) -> dict:
        link = getattr(self, "fbs_type_links", {}).get(fullname)
        entry: dict = {
            "type": fullname,
            "name": record["name"],
            "kind": record["kind"],
            "doc": doc_text(record.get("doc")),
            "source": record["source"],
            "referenced_by": [],
        }
        if record["kind"] == "union":
            entry["arms"] = [
                {"name": arm["name"], "type": arm["type"], "doc": doc_text(arm.get("doc"))}
                for arm in record.get("arms") or []
            ]
            return entry
        role = link["role"] if link else "message"
        ros_type = link["ros_type"] if link else None
        payload = self.build_payload(
            route_key=f"nested:{fullname}",
            role=role,
            aorta_fullname=fullname,
            ros_type=ros_type,
            aorta_schema_rel=None,
        )
        entry["ros_type"] = ros_type
        entry["ros_role"] = role if ros_type else None
        entry["ros_source"] = payload["ros_source"]
        entry["fields"] = payload["fields"]
        if payload.get("notes"):
            entry["notes"] = payload["notes"]
        return entry


# --------------------------------------------------------------------------- #
# Curation helpers: ROS constant families, units, enum-domain notes
# --------------------------------------------------------------------------- #

# `# enum aorta.topic.speech.AsrProvider; constants in aorta_msgs/msg/AsrProvider`
COMMENT_ENUM = re.compile(
    r"enum\s+(?P<domain>[\w.]+)\s*;\s*constants\s+in\s+(?P<path>[\w/]+)"
)

# `# fbs type: aorta.topic.speech.AsrResult [table] (goal)`
FBS_TYPE_HEADER = re.compile(
    r"^(?P<domain>[\w.]+)"
    r"(?:\s*\[(?P<tag>[\w-]+)\])?"
    r"(?:\s*\((?P<role>\w+)\))?$"
)


def _name_candidates(field_name: str) -> list[str]:
    """Candidate constant prefixes for a field name, longest match first.

    A ROS constant family for field ``charge_state`` is ``CHARGE_STATE_*``;
    for ``error_code`` it is ``ERROR_*``/``*_ERROR_*``.  Both prefix and
    suffix slices are offered so the roster is not order dependent.
    """
    tokens = [token for token in field_name.upper().split("_") if token]
    candidates: list[str] = []
    for size in range(len(tokens), 0, -1):
        candidates.append("_".join(tokens[:size]))
    for offset in range(1, len(tokens)):
        candidates.append("_".join(tokens[offset:]))
    ordered: list[str] = []
    seen: set[str] = set()
    for candidate in candidates:
        if len(candidate) < 3 or candidate in seen:
            continue
        seen.add(candidate)
        ordered.append(candidate)
    return ordered


def unit_for(
    ros_type_id: str | None,
    aorta_type_id: str | None,
    field_name: str,
    is_array: bool,
) -> dict:
    """Resolve a field unit (documented override > known field name > suffix)."""
    for type_id in (ros_type_id, aorta_type_id):
        if not type_id:
            continue
        override = UNIT_OVERRIDES.get((type_id, field_name))
        if override:
            unit, source = override
            return {"unit": unit, "basis": "documented", "source": source}
    known = UNIT_BY_FIELD_NAME.get(field_name)
    if known:
        unit, basis = known
        return {
            "unit": unit,
            "basis": basis,
            "source": "字段名（schema 定义）" if basis == "schema_name" else None,
        }
    for suffix in sorted(SUFFIX_UNITS, key=len, reverse=True):
        if field_name.endswith(suffix) and len(field_name) > len(suffix):
            return {
                "unit": SUFFIX_UNITS[suffix],
                "basis": "name_suffix",
                "source": "字段名后缀（未在文档中找到显式单位）",
            }
    return {"unit": None, "basis": None, "source": None}


# Units stated by docs/interfaces docs but not by the schema field name map.
DOCUMENTED_FIELD_UNITS = {
    "latitude": ("deg", "docs/interfaces/sensors.zh-CN.md#L16-L27"),
    "longitude": ("deg", "docs/interfaces/sensors.zh-CN.md#L16-L27"),
    "altitude": ("m", "docs/interfaces/sensors.zh-CN.md#L16-L27"),
    "temperature_deg_c": ("°C", "docs/interfaces/sensors.zh-CN.md#L16-L27"),
    "width": ("px", "docs/interfaces/cameras.zh-CN.md#L16-L21"),
    "height": ("px", "docs/interfaces/cameras.zh-CN.md#L16-L21"),
    "center_x": ("px", "docs/interfaces/perception.zh-CN.md#L65-L76"),
    "center_y": ("px", "docs/interfaces/perception.zh-CN.md#L65-L76"),
    "frame_width": ("px", "docs/interfaces/perception.zh-CN.md#L65-L76"),
    "frame_height": ("px", "docs/interfaces/perception.zh-CN.md#L65-L76"),
    "bbox_min": ("px", "docs/interfaces/perception.zh-CN.md#L80-L92"),
    "bbox_max": ("px", "docs/interfaces/perception.zh-CN.md#L80-L92"),
    "target_angles": ("rad", "docs/interfaces/rcp-commands.zh-CN.md#L51-L59"),
}
# Values whose unit depends on the quantity they describe, or that are 0–255
# channel codes / normalised factors: null unit with an explicit basis.
DEPENDS_ON_QUANTITY_SUFFIXES = ("_covariance",)
CALIBRATION_MATRIX_NAMES = {"d", "k", "r", "p", "distortion", "intrinsics"}
CHANNEL_VALUE_NAMES = {
    "red", "green", "blue", "brightness", "current_red", "current_green",
    "current_blue", "current_brightness", "speed", "current_speed",
    "playback_rate", "value", "binning_x", "binning_y", "axes", "buttons",
    "transition_time", "supported_emotions", "colors", "frames",
}

# Field names that are counters, identifiers, status codes or enum codes: they
# carry no physical unit.  This is name-based inference, so the catalog records
# the basis explicitly instead of claiming the schema declared it.
DIMENSIONLESS_FIELD_NAMES = {
    "id", "ids", "index", "idx", "count", "num", "number", "sequence",
    "seq", "flags", "flag", "mask", "state", "status", "mode", "type",
    "code", "level", "severity", "score", "confidence", "progress",
    "version", "source", "provider", "category", "event_type", "opcode",
    "checksum", "size", "length", "capacity", "channel", "channels",
}
DIMENSIONLESS_FIELD_SUFFIXES = (
    "_id", "_count", "_num", "_number", "_index", "_idx", "_seq",
    "_sequence", "_flags", "_mask", "_state", "_status", "_mode", "_type",
    "_code", "_level", "_severity", "_score", "_confidence", "_progress",
    "_version", "_source", "_provider", "_category", "_opcode", "_size",
    "_length", "_capacity", "_channel", "_channels", "_nodes",
)
# Raw binary payload fields: bytes of an encoded stream, not a measured quantity.
NOT_APPLICABLE_FIELD_NAMES = {
    "data", "audio_data", "image_data", "jpeg", "images", "packets",
    "grid_map", "payload", "blob",
}


# Enum domains that are easy to mix up. The numeric values live in the parsed
# schema; this only records the documented interpretation and the source lines.
ENUM_NOTES: dict[str, dict] = {
    "aorta.services.locomotion.LowlevelActionMode": {
        "note": (
            "底层运控枚举域：RL_ACTION_POLICY1=100（policy2-4=101-103）；"
            "RCP BodyMethod 的同名值=10（11-13），100 与 10 属不同域，不能直接互发，"
            "也不能把 BodyMethod 数字发给 /locomotion/lowlevel_action。"
        ),
        "sources": [
            "docs/guides/control-paths.zh-CN.md#L28-L34",
            "docs/interfaces/locomotion.zh-CN.md#L136-L137",
        ],
    },
    "aorta.services.locomotion.RunMode": {
        "note": "运行模式枚举：MANUAL=0 等；站起/趴下需要 MANUAL 且显式低层动作，不能只靠切模式。",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L51-L58"],
    },
    "aorta.services.locomotion.HeadActionMode": {
        "note": "头部动作枚举域：ANGLE_CONTROL / STREAM；与身体 LowlevelActionMode 不是同一枚举。",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L17-L25"],
    },
    "aorta.follow.common.FollowMode": {
        "note": (
            "跟随/导航模式：STOP=0…ACCOMPANY=8；Aorta fbs 另含 CIVIC_NAV=9，"
            "ROS ControlFollowing 服务没有对应具名常量（bridge 只接受 0-9）。"
        ),
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L92-L127"],
    },
    "aorta.services.vln.ControlSource": {
        "note": "仅 Aorta schema 有（UNKNOWN=0,RCP=1,FSM=2,BASE_ACTION=3,ODOM_QR=4）；ROS 请求无 source 字段。",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L111-L117"],
    },
    "aorta.services.rcp.BodyMethod": {
        "note": (
            "RCP 身体动作域：PASSIVE=0…RL_WHEEL=13；RL_ACTION_POLICY1=10（≠底层 100）。"
            "PASSIVE 不是无害空操作，FIXED_LAYDOWN 不是协调趴下，RL_WHEEL 不代表四足支持。"
        ),
        "sources": [
            "docs/interfaces/rcp-commands.zh-CN.md#L37-L41",
            "docs/guides/control-paths.zh-CN.md#L25-L40",
        ],
    },
    "aorta.services.rcp.EmotionMethod": {
        "note": (
            "RCP 表情枚举：HAPPY=19、SAY_HI=48 等为别名；直接服务 /display_node/play_emotion 的 "
            "mode 是显示资源 ID（048_say_hi=48），不是本枚举值（本枚举 SAY_HI=48 只是别名）。"
        ),
        "sources": [
            "docs/interfaces/rcp-commands.zh-CN.md#L85-L91",
            "docs/guides/control-paths.zh-CN.md#L53-L79",
        ],
    },
    "aorta.services.rcp.LightMethod": {
        "note": "RCP 灯效枚举（FIXED_COLOR 等）；ROS LightControl.srv 常量名为非蛇形 FIXEDCOLOR/GRADIENT/…，数值一致。",
        "sources": ["docs/interfaces/rcp-commands.zh-CN.md#L67-L77"],
    },
    "aorta.services.rcp.DisplayLayer": {
        "note": "显示层：UNSPECIFIED 表示使用任务默认层（通常 INTERACTION）；AMBIENT/MISSION/ANIMATION/WARNING/SAFETY 为显式层。",
        "sources": ["docs/interfaces/rcp-commands.zh-CN.md#L74"],
    },
    "aorta.services.rcp.SpeakMethod": {
        "note": "SpeakCommand 方法：MACHINE_LANGUAGE（机器语言音）/ HUMAN_VOICE（真人语音）；human_language_text 优先。",
        "sources": ["docs/interfaces/rcp-commands.zh-CN.md#L99-L104"],
    },
    "aorta.services.speech.SpeakMode": {
        "note": "语音播放模式枚举；具体请求语义以 /speech/set_speak 契约与 heartbeat 为准。",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L156-L157"],
    },
    "aorta.action.rcp.ExecuteTaskErrorCategory": {
        "note": "RCP 结果错误分类；error_category 只是分类，具体失败原因看 message/trace，不要据此推断设备可动。",
        "sources": ["docs/interfaces/rcp.zh-CN.md#L39-L46"],
    },
    "aorta.services.common.ServiceStatus": {
        "note": "服务状态码：SUCCESS=0；ROS bridge 把 SUCCESS 映射为 success=true，其余状态保留 message/error_code。",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L137-L161"],
    },
    "aorta.services.rcp.ResourceId": {
        "note": "RCP 资源 ID 枚举（显示/动作资源）；直接 play_emotion 的 mode 用资源 ID，不是 EmotionMethod。",
        "sources": ["docs/guides/control-paths.zh-CN.md#L53-L79"],
    },
    "aorta.services.system.DeviceType": {
        "note": "固件版本查询的设备类型：MOTOR=0,SERVO=1,LIDAR=2,UWB=3（BMS/OTHER 见枚举）。",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L163"],
    },
    "aorta.services.slam.QueryMapMode": {
        "note": "地图查询模式：FOV / PIXEL；ROS bridge 忽略 radius、按 PIXEL/XYZI 语义返回（见 aros2 caveats）。",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L208-L213"],
    },
    "aorta.topic.speech.AsrProvider": {
        "note": "ASR 输入来源：BODY=1（机身麦克风）TAG=2（UWB 遥控器语音）UNKNOWN=0；不是厂商/说话人/权限。",
        "sources": ["docs/interfaces/audio.zh-CN.md#L155-L172"],
    },
    "sm.SmCategory": {
        "note": "系统状态机类别枚举（ROS 侧常量 CATEGORY_*）；状态机状态不是运动控制指令。",
        "sources": ["docs/interfaces/system-peripherals.zh-CN.md#L15-L20"],
    },
    "sm.SmFlowStatus": {
        "note": "系统状态机流程状态枚举；heartbeat 缺失需要按状态流新鲜度单独判断。",
        "sources": ["docs/interfaces/system-peripherals.zh-CN.md#L15-L20"],
    },
    "sm.SmSeverity": {
        "note": "系统状态机严重度枚举（OK/WARN/ERROR 等）；仅表示上报严重度，不改变 ACL。",
        "sources": ["docs/interfaces/system-peripherals.zh-CN.md#L15-L20"],
    },
    "locomotion.Posture": {
        "note": "姿态枚举：UNKNOWN=0,STANDING=1,LYING=2,TRANSITIONING=3；站起成功以 report/终态与现场为准。",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L17-L25"],
    },
    "locomotion.Motion": {
        "note": "运动枚举：IDLE=0,RECOVERING=1,EMERGENCY=2；与 BodyActionStatus.mode 不同域。",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L136-L137"],
    },
    "bms.ChargeState": {
        "note": "电池充电状态枚举；电量 0% 是合法值，缺失/NaN/超范围才是失败。",
        "sources": ["docs/interfaces/sensors.zh-CN.md#L16-L20"],
    },
}

# Cross-cutting field notes keyed by (Aorta root type or ROS type, field).
FIELD_NOTES: dict[tuple[str, str], dict] = {
    ("locomotion.LocomotionStatus", "stamp_ns"): {
        "note": "状态快照时间（纳秒）；ROS LocomotionStatus 无 heartbeat_seq，勿据缺失心跳判定传感器故障。",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L17-L25"],
    },
    ("locomotion.LocomotionStatus", "heartbeat_seq"): {
        "note": "仅 Aorta schema 有该字段；ROS 侧实现不存在，判断新鲜度用 header.stamp/时间戳推进。",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L17-L25"],
    },
    ("aorta.topic.slam.SlamStatus", "context"): {
        "note": "诊断文本，不是稳定枚举；不要解析成状态。",
        "sources": ["docs/guides/mapping-localization.zh-CN.md#L160-L169"],
    },
    ("aorta.topic.slam.SlamStatus", "operation_mode"): {
        "note": "ODOMETRY=1/MAPPING=2/LOCALIZATION=3；切换请求被受理后模式可能仍显示旧值，需等新鲜样本。",
        "sources": ["docs/guides/mapping-localization.zh-CN.md#L57-L74"],
    },
    ("aorta.topic.perception.Detection2DArray", "detections"): {
        "note": "空数组是合法结果，不要当成无消息；class_id 为字符串（人体为 person）。",
        "sources": ["docs/interfaces/perception.zh-CN.md#L65-L76"],
    },
    ("std_msgs/msg/String", "data"): {
        "note": "ROS String 承载 Aorta 单字符串字段（如 /ota_version 的 version）；比较应用标识需去掉 ~ 后的构建后缀。",
        "sources": [
            "docs/interfaces/system-peripherals.zh-CN.md#L48-L59",
            "docs/compatibility.zh-CN.md#L103",
        ],
    },
    ("aorta_msgs/msg/ExecuteTaskGoal", "input_type"): {
        "note": "0=NONE、1=DAG_SPEC、2=DAG_PRESET_REF；两个 input 分支最多一个有效，不能同时填。",
        "sources": ["docs/interfaces/rcp.zh-CN.md#L32-L46"],
    },
}


# --------------------------------------------------------------------------- #
# Per-route curation. One entry per (kind, Aorta key) group in routes.json.
# "purpose" describes what the route is for, "access" is the workspace access
# level (AGENTS.md section 2.1), "sources" are the documentation lines the
# statement is based on, "fields" adds notes to same-named payload fields.
# --------------------------------------------------------------------------- #

ROUTE_ANNOTATIONS: dict[str, dict] = {
    # -- topics: control inputs ------------------------------------------
    "/audio/play_pcm": {
        "purpose": "向设备扬声器推送 16 kHz / 16 bit / 单声道 PCM 音频帧（语音播放控制输入）",
        "access": "L2",
        "sources": ["docs/interfaces/audio.zh-CN.md#L83-L112", "docs/interfaces/aorta-ros2.zh-CN.md#L111-L127"],
        "notes": [
            "首帧非空即开始播放，可能打断闲聊 TTS；单写者 + 100 ms 输入 deadman，仲裁/会话结束由 bridge 处理。",
            "bridge 丢弃非法帧（采样率/位深/声道/长度不匹配、序列化超 4096 字节），不会自动修正。",
            "播放受理不代表播完；需要播放完成语义时另行核对语音事件。",
        ],
        "fields": {
            "audio_data": "非空的有符号 16 位 PCM 采样（-32768..32767），不是编码文件/不是 WAV 字符串",
            "frame_sequence": "同一播放流内递增的帧序号",
            "num_samples": "必须等于 audio_data 的采样个数",
            "sample_rate": "必须为 16000 Hz（不是任意采样率）",
        },
    },
    "/light/ear_modulation": {
        "purpose": "耳灯亮度调制输入：有限 value∈[0,1] 乘以当前耳灯亮度",
        "access": "L2",
        "sources": ["docs/interfaces/system-peripherals.zh-CN.md#L87-L93", "docs/interfaces/aorta-ros2.zh-CN.md#L111-L127"],
        "notes": [
            "这是亮度乘子，不是颜色/灯效选择器；先通过 /light_node/* 选择灯效，再调制亮度。",
            "bridge 拒绝非有限或越界值；活动会话结束时恢复 1.0（中性乘子，不是关灯）。",
        ],
        "fields": {"value": "有限浮点，0.0-1.0 亮度乘子"},
    },
    "/locomotion/joy": {
        "purpose": "摇杆控制输入（sensor_msgs/Joy），可能驱动机器人运动",
        "access": "L3",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L111-L127", "docs/interfaces/locomotion.zh-CN.md#L17-L25"],
        "notes": [
            "axes 必须是有限值且 ∈[-1,1]；bridge 未定义轴到轮速/转向的映射，不能凭 Joy 消息推断动作语义。",
            "运动需要明确授权、现场监护、状态订阅和停止手段；会话结束时 bridge 发送终止零指令。",
        ],
    },
    "/locomotion/velocity_command": {
        "purpose": "速度指令输入（geometry_msgs/Twist → ROS /vel_cmd），可能驱动机器人运动",
        "access": "L3",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L99-L127"],
        "notes": [
            "Twist 可能触发真实运动；bridge 强制单写者、deadman 与会话结束零速，不改写客户端语义。",
            "轴映射、单位与限幅必须按 bridge 与现场配置核对，不能只复制示例中的 Twist 值。",
        ],
    },
    "/stereo_left/camera_info": {
        "purpose": "左相机内参/畸变/ROI（CameraInfo），用于把像素换算到相机坐标",
        "access": "L1",
        "sources": ["docs/interfaces/cameras.zh-CN.md#L16-L21"],
        "notes": ["k/r 为行优先 3×3，p 为 3×4；缩放/裁剪/像素合并后不得直接套用标定。"],
    },
    "/stereo_right/camera_info": {
        "purpose": "右相机内参/畸变/ROI（CameraInfo）",
        "access": "L1",
        "sources": ["docs/interfaces/cameras.zh-CN.md#L16-L21"],
        "notes": ["k/r 为行优先 3×3，p 为 3×4；缩放/裁剪/像素合并后不得直接套用标定。"],
    },
    # -- topics: read-only streams ---------------------------------------
    "/raw_audio_dump": {
        "purpose": "机身麦克风原始音频帧（foxglove.RawAudio，未编码文本）",
        "access": "L2",
        "sources": ["docs/interfaces/audio.zh-CN.md#L22-L40"],
        "notes": [
            "含语音与环境音，属隐私数据：仅在明确需要时订阅，保存/上传前取得同意。",
            "按 format/sample_rate/number_of_channels 解释 data，帧格式不保证固定。",
        ],
    },
    "/audio/uwb_adpcm_segment": {
        "purpose": "UWB 遥控器语音 ADPCM 段（8 kHz 单声道压缩载荷）",
        "access": "L2",
        "sources": ["docs/interfaces/audio.zh-CN.md#L185-L201"],
        "notes": [
            "format=adpcm、sample_rate=8000；bridge 不解码，需自行解码并重采样成 16 kHz PCM。",
            "只表示 UWB 语音输入链路；识别文本从 /speech/asr_result 取。",
        ],
    },
    "/bms_state": {
        "purpose": "电池状态（电压 mV/电流 mA/SOC/告警/充电器状态/温度与单体电压数组）",
        "access": "L1",
        "sources": ["docs/interfaces/sensors.zh-CN.md#L16-L20"],
        "notes": [
            "电压/电流以 mV/mA 存储，需显式换算；数组按有效元素数量读取，忽略填充尾部。",
            "电量 0% 是合法值；缺失、非数值、NaN/Inf、超范围才是失败。",
        ],
    },
    "/display_node/status": {
        "purpose": "显示节点状态（data 字符串）",
        "access": "L1",
        "sources": ["docs/interfaces/system-peripherals.zh-CN.md#L15-L20"],
        "notes": ["data 不是图片、也不是保证稳定的 JSON；显示内容以表情/图片服务成功受理为准。"],
    },
    "/gnss/fix": {
        "purpose": "GNSS 原始定位（sensor_msgs/NavSatFix）",
        "access": "L1",
        "sources": ["docs/interfaces/sensors.zh-CN.md#L16-L23"],
        "notes": ["纬度/经度单位为度、海拔为米；有效性看 status/valid 位，不能把无效样本当坐标。"],
    },
    "/gnss/fusion": {
        "purpose": "GNSS 融合定位：ROS /gnss/fusion（NavSatFix）+ /gnss/fusion_extra（Aorta 扩展）两路",
        "access": "L1",
        "sources": ["docs/interfaces/sensors.zh-CN.md#L16-L27", "docs/interfaces/aorta-ros2.zh-CN.md#L208-L213"],
        "notes": [
            "融合结果与 /gnss/fix 原始定位语义不同，不能互相替代；扩展路携带 source/valid/缓存/偏航对齐等字段。",
            "ROS 侧 UWB/GNSS 的部分字段会被省略或填默认值，不要从缺失字段推断定位失效。",
        ],
    },
    "/imu_raw": {
        "purpose": "机体 IMU 数据（orientation、角速度、线加速度、协方差）",
        "access": "L1",
        "sources": ["docs/interfaces/sensors.zh-CN.md#L16-L20"],
        "notes": ["单位与坐标系以固件契约为准（不能默认 rad/s 或 m/s²）；/lidar_imu 不等同于机体 IMU。"],
    },
    "/lidar_imu": {
        "purpose": "雷达内置 IMU（独立时间戳与坐标系，不是机体 IMU）",
        "access": "L1",
        "sources": ["docs/interfaces/sensors.zh-CN.md#L16-L20"],
    },
    "/lidar_points": {
        "purpose": "雷达点云（sensor_msgs/PointCloud2）",
        "access": "L1",
        "sources": ["docs/interfaces/sensors.zh-CN.md#L16-L20"],
        "notes": ["按 fields/offset/type/stride 解码，不能假定固定 XYZ 布局；订阅前评估带宽。"],
    },
    "/lidar_packets": {
        "purpose": "雷达原始协议包字节（协议层数据，不是点云）",
        "access": "L1",
        "sources": ["docs/interfaces/sensors.zh-CN.md#L16-L20"],
    },
    "/lidar_diagnostic_status": {
        "purpose": "雷达诊断状态数组（named items、OK/WARN/ERROR/STALE、kv 细节）",
        "access": "L1",
        "sources": ["docs/interfaces/sensors.zh-CN.md#L16-L20"],
    },
    "/lowlevel/servo_status": {
        "purpose": "舵机状态（按 ID/名称的 statuses：角度 deg、角速度 deg/s、温度、电气量、有效位）",
        "access": "L1",
        "sources": ["docs/interfaces/sensors.zh-CN.md#L16-L25"],
        "notes": ["按有效位判断单个舵机状态是否可用；无效条目不能当作 0 值。"],
    },
    "/locomotion/status": {
        "purpose": "运动状态（姿态、运动状态、当前动作、来源、心跳序号、状态快照时间）",
        "access": "L1",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L17-L25"],
        "notes": [
            "判断数据新鲜度看 header.stamp/时间戳推进；ROS 消息没有 Aorta 的 heartbeat_seq。",
            "只有现场姿态为 STANDING 且显式 ARM 后才应考虑接受移动指令。",
        ],
        "fields": {
            "posture": "Posture 枚举；STANDING=1 等，站趴过程中可能是 TRANSITIONING",
            "stamp_ns": "状态快照时间（纳秒）",
            "heartbeat_seq": "仅 Aorta fbs 有；ROS LocomotionStatus.msg 无该字段",
        },
    },
    "/locomotion/body_action_status": {
        "purpose": "身体动作状态（status/mode/mode_str/modify_source）",
        "access": "L1",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L17-L25"],
        "notes": ["mode 是动作模式快照，不是完成信号；完成以 task_report/action_report 终态为准。"],
    },
    "/locomotion/body/task_report": {
        "purpose": "身体任务报告（按 req_id 关联请求与终态，含原因与可选结果）",
        "access": "L1",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L17-L25"],
    },
    "/locomotion/head/task_report": {
        "purpose": "头部任务报告（按 req_id 关联请求与终态）",
        "access": "L1",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L17-L25"],
    },
    "/locomotion/head_status": {
        "purpose": "头部动作状态（state/current_action/pending_action/fault_reason）",
        "access": "L1",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L17-L25"],
    },
    "/locomotion/action_report": {
        "purpose": "动作终态报告（action_family/action_name/terminal_status/req_id/error_code/reason）",
        "access": "L1",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L17-L25"],
    },
    "/locomotion/event": {
        "purpose": "运动事件流（req_id/event_name/action/success/params）",
        "access": "L1",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L17-L25"],
        "notes": ["事件用于关联过程，不能替代 task_report 的终态结论。"],
    },
    "/perception/detections2d": {
        "purpose": "2D 人体/目标检测数组（像素 bbox、class_id、score、源图像尺寸）",
        "access": "L1",
        "sources": ["docs/interfaces/perception.zh-CN.md#L65-L76"],
        "notes": [
            "坐标是像素，不是机器人/地图坐标；空 detections 是合法结果。",
            "ROS 映射：detections[].results[].hypothesis.class_id/.score、bbox.center.position.x/y、bbox.size_x/size_y。",
        ],
        "fields": {"detections": "空数组表示本帧无目标，不是无消息"},
    },
    "/perception/poses": {
        "purpose": "人体关键点（一人一条消息，bbox 角点 + 17 个 COCO 关键点）",
        "access": "L1",
        "sources": ["docs/interfaces/perception.zh-CN.md#L80-L92"],
        "notes": [
            "无人时可能完全不发布消息；class_id 为数值（人体 0），bbox_min/max 的 z=0 不是深度。",
            "关键点 confidence 是 logit，需 sigmoid 才是概率；数值在 ROS bridge 后保持不变。",
        ],
        "fields": {"confidence": "logit，不是 0-1 概率", "bbox_min": "像素角点，z=0 非深度"},
    },
    "/rcp/trace": {
        "purpose": "RCP 事件追踪（request_id/trace_id/event_type/timestamp/payload_json）",
        "access": "L1",
        "sources": ["docs/interfaces/rcp.zh-CN.md#L68-L78"],
        "notes": ["只用于追踪任务事件；完成判定以 /rcp/execute_task 的 result 终态为准。"],
    },
    "/slam/status": {
        "purpose": "SLAM 状态（运行模式、里程计/定位/地图状态、地图名、关键帧、诊断文本）",
        "access": "L1",
        "sources": ["docs/guides/mapping-localization.zh-CN.md#L65-L74"],
        "notes": [
            "切换模式后状态可能仍显示旧模式，需等新鲜样本与里程计推进；未知枚举值不能解释成成功。",
        ],
        "fields": {
            "operation_mode": "ODOMETRY=1/MAPPING=2/LOCALIZATION=3",
            "context": "诊断文本，不是稳定枚举",
        },
    },
    "/odometry": {
        "purpose": "里程计（位姿/速度/协方差，另派生 /tf 变换）",
        "access": "L1",
        "sources": ["docs/guides/mapping-localization.zh-CN.md#L31-L35", "docs/interfaces/aorta-ros2.zh-CN.md#L208-L213"],
        "notes": [
            "ROS /tf 由里程计派生，不是独立真值；frame_id=map 不代表持久地图标识。",
            "机身位姿用成对 body_position_in_map + body_orientation_in_map，头部用 head_position_in_body + head_orientation_in_body；平移为米、四元数 x/y/z/w。",
        ],
    },
    "/slam/grid_map/compressed": {
        "purpose": "建图界面用压缩栅格地图（foxglove CompressedImage）",
        "access": "L1",
        "sources": ["docs/guides/mapping-localization.zh-CN.md#L31-L35"],
    },
    "/slam/static_transforms": {
        "purpose": "静态坐标系与传感器外参（ROS /tf_static，reliable + transient_local）",
        "access": "L1",
        "sources": ["docs/guides/mapping-localization.zh-CN.md#L31-L35", "docs/interfaces/aorta-ros2.zh-CN.md#L186-L189"],
        "notes": ["/tf_static 需要与发布端一致的 QoS（reliable + transient_local），否则收不到已有静态变换。"],
    },
    "/speech/asr_result": {
        "purpose": "ASR 识别结果（text + provider 输入来源）",
        "access": "L1",
        "sources": ["docs/interfaces/audio.zh-CN.md#L22-L40", "docs/interfaces/audio.zh-CN.md#L155-L172"],
        "notes": ["text 为空表示本次没有新的终稿，不是“空结果”；provider 是输入来源，不是权限。"],
    },
    "/voice/event": {
        "purpose": "语音事件流（唤醒/ASR/TTS/模式门等，payload_type 分支 + 可选交互上下文）",
        "access": "L1",
        "sources": ["docs/interfaces/audio.zh-CN.md#L71-L81", "docs/interfaces/audio.zh-CN.md#L155-L172"],
        "notes": [
            "先看 payload_type 再解析对应 payload；未知事件类型应忽略而不是猜字段。",
            "输入结束、ASR 终稿、播放结束是不同事件，不能互相替代。",
        ],
    },
    "/stereo_apriltag/detection": {
        "purpose": "双目 AprilTag 检测结果（左右有效位、tag ID、决策边距、角点、相机参数）",
        "access": "L1",
        "sources": ["docs/interfaces/cameras.zh-CN.md#L16-L33"],
        "notes": ["只有对应 side 的 valid 为真时才读取 ID/角点；该消息不提供机器人到标签的度量位姿。"],
    },
    "/ota_version": {
        "purpose": "已提交的应用 OTA 版本字符串（ROS std_msgs/String.data）",
        "access": "L1",
        "sources": ["docs/interfaces/system-peripherals.zh-CN.md#L48-L59"],
        "notes": ["比较应用版本时先去掉 ~ 之后的构建后缀；该版本不等于系统镜像/CLI/Router 版本。"],
    },
    "/system/sm_status": {
        "purpose": "系统状态机摘要（类别、流程状态、活动状态/路径、严重度、心跳、描述）",
        "access": "L1",
        "sources": ["docs/interfaces/system-peripherals.zh-CN.md#L15-L20"],
        "notes": ["状态机状态不是运动控制指令；心跳缺失需按状态流新鲜度单独判断。"],
    },
    # -- camera video streams --------------------------------------------
    "/image_left_raw/h265": {
        "purpose": "左目 H.265 码流（foxglove CompressedVideo，Annex B NAL）",
        "access": "L2",
        "sources": ["docs/interfaces/cameras.zh-CN.md#L25-L33"],
        "notes": [
            "需要 VPS/SPS/PPS 与关键帧、按流各自维护解码器；图像尺寸以解码结果为准。",
            "相机流占用带宽与相机单写者会话，订阅前确认资源与授权。",
        ],
    },
    "/image_left_raw/h265_half": {
        "purpose": "左目 H.265 半分辨率码流",
        "access": "L2",
        "sources": ["docs/interfaces/cameras.zh-CN.md#L25-L33"],
    },
    "/image_left_raw/h265_quarter": {
        "purpose": "左目 H.265 四分之一分辨率码流",
        "access": "L2",
        "sources": ["docs/interfaces/cameras.zh-CN.md#L25-L33"],
    },
    "/image_left_raw/h265_undistort": {
        "purpose": "左目 H.265 去畸变码流（仅左目有该变体）",
        "access": "L2",
        "sources": ["docs/interfaces/cameras.zh-CN.md#L16-L33"],
    },
    "/image_right_raw/h265": {
        "purpose": "右目 H.265 码流（foxglove CompressedVideo，Annex B NAL）",
        "access": "L2",
        "sources": ["docs/interfaces/cameras.zh-CN.md#L25-L33"],
    },
    "/image_right_raw/h265_half": {
        "purpose": "右目 H.265 半分辨率码流",
        "access": "L2",
        "sources": ["docs/interfaces/cameras.zh-CN.md#L25-L33"],
    },
    "/image_right_raw/h265_quarter": {
        "purpose": "右目 H.265 四分之一分辨率码流",
        "access": "L2",
        "sources": ["docs/interfaces/cameras.zh-CN.md#L25-L33"],
    },
    # -- services ---------------------------------------------------------
    "/display_node/display_imgs": {
        "purpose": "在设备屏幕显示图片（显示内容写入）",
        "access": "L2",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L142-L147"],
        "notes": ["服务成功表示受理并开始显示，不代表现场可见；显示内容需先核对表情/图片资源。"],
    },
    "/display_node/get_supported_emotions": {
        "purpose": "查询设备当前安装的可用表情/显示资源",
        "access": "L1",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L142-L147"],
    },
    "/display_node/play_emotion": {
        "purpose": "播放表情（直接服务：mode 是显示资源 ID，duration_ms=-1 恢复默认显示）",
        "access": "L2",
        "sources": ["docs/guides/control-paths.zh-CN.md#L53-L79", "docs/interfaces/aorta-ros2.zh-CN.md#L142-L147"],
        "notes": [
            "mode 是显示资源 ID（例如 048_say_hi → 48、000_blink_once → 0），不是 EmotionMethod 数值；SAY_HI 枚举值 32 但资源 48。",
            "只对已安装资源有效；成功只表示开始播放，结束/恢复默认显示需看状态。",
            "直接服务 duration_ms 是显示端参数，不是 RCP 节点持有时长；OFF 会停止播放并恢复轮播。",
        ],
        "fields": {
            "mode": "显示资源 ID（uint8 0-255，仅已安装资源有效），不是 EmotionMethod",
            "duration_ms": "int32；-1 表示恢复默认显示",
        },
    },
    "/light_node/control": {
        "purpose": "设置耳灯灯效（颜色/亮度/模式）",
        "access": "L2",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L142-L147", "docs/interfaces/system-peripherals.zh-CN.md#L87-L93"],
        "notes": ["灯效选择与亮度调制是两件事：先用本服务选效果，再用 /light/ear_modulation 调制亮度。"],
    },
    "/light_node/status": {
        "purpose": "查询耳灯当前状态（只读）",
        "access": "L1",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L142-L152"],
    },
    "/light_node/gradient": {
        "purpose": "设置耳灯渐变效果",
        "access": "L2",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L142-L147"],
    },
    "/function/following": {
        "purpose": "跟随/导航控制（目标状态/模式/目标位姿/语义指令，ROS ControlFollowing）",
        "access": "L3",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L92-L127", "docs/interfaces/aorta-ros2.zh-CN.md#L137-L161"],
        "notes": [
            "请求成功只表示受理；跟随/导航是否到位要看状态样本、任务终态与现场确认。",
            "target_state 0=OFF/1=ON；mode 桥接域 0-9（Aorta 的 CIVIC_NAV=9 无 ROS 具名常量）。",
            "x/y/yaw 单位为米/弧度，仅 NAV_TO_POINT 使用；goal_frame=global 表示世界系，其余默认局部系。",
            "ROS 请求没有 source/waypoints；Aorta 侧 source 仅原生调用使用。",
        ],
        "fields": {
            "target_state": "0=OFF、1=ON；bridge 只接受这两个值",
            "mode": "跟随/导航模式，bridge 域 0-9（见 FollowMode 枚举）",
            "yaw": "目标朝向（弧度），仅 NAV_TO_POINT 使用",
            "max_xvel": "最大线速度；<=0 时用配置默认值",
            "prompt": "语义导航指令文本（SYNC/ASYNC_SEMANTIC_NAV）",
        },
    },
    "/locomotion/control_enable": {
        "purpose": "暂停/恢复控制循环与电机通信（ROS std_srvs/SetBool）",
        "access": "L2",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L72-L88"],
        "notes": [
            "25000 ms 服务超时、单写者、无 deadman：超时不会自动恢复，恢复控制必须显式再调用。",
            "data=false 会暂停电机通信，属影响运动的操作；恢复前先确认姿态与状态流。",
        ],
        "fields": {"data": "true=恢复控制循环/电机通信，false=暂停"},
    },
    "/locomotion/head_action": {
        "purpose": "头部动作（角度控制或流式播放）",
        "access": "L3",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L17-L25"],
        "notes": ["头部运动可能影响平衡与观感，按运动级授权与现场安全要求处理。"],
    },
    "/locomotion/lowlevel_action": {
        "purpose": "底层身体动作（站起/趴下/安全停止/阻尼/RL 策略等）",
        "access": "L3",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L51-L58", "docs/guides/control-paths.zh-CN.md#L25-L40"],
        "notes": [
            "站起需要 MANUAL 运行模式与显式低层动作；趴下用 target_state=1 + SAFE_LAYDOWN_SEQUENCE=4，FIXED_STAND/FIXED_LAYDOWN 不能替代。",
            "低功耗下站起可能返回 SAFETY_REJECTED：先只读确认状态、再按授权退出低功耗。",
            "success 只表示受理/控制器启动，不等于物理动作完成；动作结束后现场确认姿态与稳定。",
            "mode 的 RL_ACTION_POLICY1=100 属底层域，与 RCP BodyMethod 的 10 不同域。",
        ],
        "fields": {
            "mode": "LowlevelActionMode（PASSIVE=0…QUIET_PASSIVE=12、RL_ACTION_POLICY1=100…103）；与 RCP BodyMethod 数值不同域",
            "target_state": "0=OFF、1=ON",
            "action_params_json": "仅 action_params 对象的 JSON 字符串（标量键值），不含 mode/action_path",
            "req_id": "请求标识，用于与 body/task_report 关联",
        },
    },
    "/locomotion/runtime_control": {
        "purpose": "运行时控制命令（控制器运行态参数/命令，见 RuntimeControlCommand）",
        "access": "L2",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L137-L161"],
        "notes": ["改变控制器运行态会影响运动行为；按需确认请求/响应语义后再调用。"],
    },
    "/locomotion/set_run_mode": {
        "purpose": "设置运行模式（MANUAL 等 7 种，ROS SetRunMode）",
        "access": "L3",
        "sources": ["docs/interfaces/locomotion.zh-CN.md#L51-L58"],
        "notes": [
            "模式切换本身可能是运动前置条件：MANUAL 配合低层动作才会站起，不能只靠切模式。",
            "请求成功只表示受理；模式生效以状态样本为准。",
        ],
        "fields": {"mode": "RunMode 枚举（MANUAL=0 等）"},
    },
    "/rcp/function_input": {
        "purpose": "RCP 单次功能输入（request_id/source/输入表示，受理即返回）",
        "access": "L3",
        "sources": ["docs/interfaces/rcp.zh-CN.md#L50-L61"],
        "notes": [
            "accepted=true 仅表示受理等待处理，不是执行成功；本接口没有 feedback/终态/取消句柄。",
            "输入只支持一种表示（DAG spec 或 preset 引用），两者不可混用。",
        ],
        "fields": {"accepted": "受理语义，不是执行结果", "request_id": "用于与 /rcp/trace 关联"},
    },
    "/rcp/execute_task": {
        "purpose": "RCP 任务执行（action；DAG spec 或 preset 引用作为 goal 输入）",
        "access": "L3",
        "sources": ["docs/interfaces/rcp.zh-CN.md#L16-L46", "docs/guides/rcp-dag.zh-CN.md"],
        "notes": [
            "ROS bridge 同时只允许一个 goal，第二个返回 GOAL_BUSY；客户端超时不等于取消。",
            "取消是请求：要等取消终态或拒绝/已完成；任务完成以 result 终态为准。",
            "goal 内 input_type 0=NONE/1=DAG_SPEC/2=DAG_PRESET_REF，两个输入分支最多一个有效。",
        ],
        "fields": {
            "input_type": "0=NONE、1=DAG_SPEC、2=DAG_PRESET_REF",
            "progress_pct": "百分比进度，不是完成保证",
        },
    },
    "/slam/get_path_to_target": {
        "purpose": "查询到目标的路径（只读计算，不改变 SLAM 模式）",
        "access": "L1",
        "sources": ["docs/guides/mapping-localization.zh-CN.md#L31-L63"],
    },
    "/slam/query_map": {
        "purpose": "查询地图（栅格/像素语义，只读）",
        "access": "L1",
        "sources": ["docs/guides/mapping-localization.zh-CN.md#L31-L74", "docs/interfaces/aorta-ros2.zh-CN.md#L208-L213"],
        "notes": ["ROS bridge 忽略 radius 参数、按 PIXEL/XYZI 语义查询；结果坐标系需按响应字段确认。"],
    },
    "/slam/set_slam_mode": {
        "purpose": "切换 SLAM 模式：里程计 / 建图 / 定位 / 保存地图 / 重定位",
        "access": "L2",
        "sources": ["docs/guides/mapping-localization.zh-CN.md#L76-L169"],
        "notes": [
            "请求被受理（accepted）不等于建图/定位完成；必须等新鲜 /slam/status 与里程计样本。",
            "切换到里程计/建图可能放弃未保存的建图会话；同一时间只保留一个未完成的模式/保存请求。",
            "mode=2 + map_name 表示保存地图并自动转入定位验证，不要立即再发请求；mode=3 + request_reloc 进入重定位。",
        ],
        "fields": {
            "mode": "1=里程计、2=建图/保存地图、3=定位/重定位",
            "request_reloc": "仅 mode=3 时请求重定位",
        },
    },
    "/speech/set_speak": {
        "purpose": "语音播放/控制（机器语言或 TTS 播报）",
        "access": "L2",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L156-L157"],
        "notes": ["服务受理不代表扬声器播完；需要结束语义时配合语音事件判断。"],
    },
    "/speech_control": {
        "purpose": "语音策略控制（命令识别/闲聊/连续识别/模式门状态，request_type 1-17）",
        "access": "L2",
        "sources": ["docs/interfaces/audio.zh-CN.md#L114-L152"],
        "notes": [
            "request_type 3 的 mode 0=关闭/1=本地/2=云端；非零 mode 优先于 enable。",
            "类型 7-17 只改变语音策略状态；低功耗语音抑制可能拒绝变更，需看响应 status/message。",
            "动作/avatar/领航模式下不能闲聊；请求是策略状态变更，不是单次播报。",
        ],
        "fields": {
            "request_type": "1/2/5=查询；3=设置模式；4/6=开关；7-17=模式门/会话",
            "mode": "0=关闭、1=本地语音服务、2=云端 ASR",
        },
    },
    "/volume_control": {
        "purpose": "查询/调整设备音量",
        "access": "L2",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L156-L157"],
        "notes": ["只做查询时可视为只读；调整音量会改变设备行为，需按交互级授权。"],
    },
    "/get_jpeg_images": {
        "purpose": "获取 JPEG 图像（请求 width/height 仅用于选择通道）",
        "access": "L2",
        "sources": ["docs/interfaces/cameras.zh-CN.md#L35-L52"],
        "notes": [
            "width/height 不保证返回该尺寸：通道由 (dw, dh) 的绝对值之和选择，响应实际宽高必须与解码后 JPEG 一致。",
            "single-writer 会占用相机会话；与 H.265 图传同时开启时复用图传会话，不要并行抢占。",
            "先校验响应 status，再解码 data；照片属隐私数据，保存与上传需同意。",
        ],
        "fields": {
            "width": "仅通道选择参考，不保证响应尺寸",
            "height": "仅通道选择参考，不保证响应尺寸",
        },
    },
    "/firmware_version/motor": {
        "purpose": "查询电机固件版本（target_device_type=MOTOR=0）",
        "access": "L1",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L163"],
    },
    "/firmware_version/servo": {
        "purpose": "查询舵机固件版本（target_device_type=SERVO=1）",
        "access": "L1",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L163"],
    },
    "/firmware_version/lidar": {
        "purpose": "查询雷达固件版本（target_device_type=LIDAR=2）",
        "access": "L1",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L163"],
    },
    "/firmware_version/uwb": {
        "purpose": "查询 UWB 固件版本（target_device_type=UWB=3）",
        "access": "L1",
        "sources": ["docs/interfaces/aorta-ros2.zh-CN.md#L163"],
    },
    "/uwb/state": {
        "purpose": "订阅 UWB 标签连接/测距状态（state、mode、远端电量、充电状态）",
        "access": "L1",
        "sources": [
            "docs/interfaces/sensors.zh-CN.md#L16-L27",
            "docs/interfaces/aorta-ros2.zh-CN.md#L46-L91",
        ],
        "notes": [
            "只读状态流；state/mode 是状态枚举，远端电量是标签上报值，不能当作本机电池。",
            "没有样本时报告“观察窗口内未收到”，不要推断未连接或损坏。",
        ],
    },
    "/uwb/ranging": {
        "purpose": "订阅 UWB 测距数据（distance/distance_filtered、angle/pitch、RSSI、pos_confidence）",
        "access": "L1",
        "sources": [
            "docs/interfaces/sensors.zh-CN.md#L16-L27",
            "docs/interfaces/aorta-ros2.zh-CN.md#L46-L91",
        ],
        "notes": [
            "距离单位为米、角度为度、pos_confidence 为 0～100 的置信度；这是相对标签测距，不是地图坐标。",
            "distance 与 distance_filtered、angle 与 angle_filtered 语义不同，不要混用。",
        ],
        "fields": {
            "distance": "米（m）",
            "distance_filtered": "米（m），滤波后",
            "angle": "度（deg）",
            "pitch": "度（deg）",
            "pos_confidence": "0～100",
        },
    },
    "/uwb/head_touch": {
        "purpose": "订阅头部触摸事件计数（total_count 累计、since_boot_count 本次启动以来）",
        "access": "L1",
        "sources": [
            "docs/interfaces/sensors.zh-CN.md#L16-L27",
            "docs/interfaces/aorta-ros2.zh-CN.md#L46-L91",
        ],
        "notes": [
            "计数包含当前事件；用计数增量判断新触摸，不要只看是否收到消息。",
        ],
    },
    "/uwb/audio_done": {
        "purpose": "订阅 UWB 遥控器语音输入结束事件（传输结束，不表示 ASR 完成或播放完成）",
        "access": "L1",
        "sources": [
            "docs/interfaces/audio.zh-CN.md#L198-L201",
            "docs/interfaces/aorta-ros2.zh-CN.md#L46-L91",
        ],
        "notes": [
            "事件只表示 UWB 输入传输结束；转写文本看 /speech/asr_result，播放结束看 /voice/event。",
            "timestamp_ns 是事件时间（纳秒）；可选 user_interaction_context 需先检查 has_ 守卫字段。",
        ],
    },
    "/system/power_saving/enable": {
        "purpose": "进入/退出低功耗（SetBool data=true 进入，false 退出）",
        "access": "L2",
        "sources": ["docs/interfaces/system-peripherals.zh-CN.md#L65-L83"],
        "notes": [
            "退出低功耗会恢复控制循环，按工作区 AGENTS.md 属 L3 操作，需要单独的运动授权与现场安全条件。",
            "进入/退出是否成功以响应 status 与随后的状态样本为准；拒绝时不要反复重试。",
        ],
        "fields": {"data": "true=进入低功耗、false=退出低功耗"},
    },
}

# Capability (catalog/capabilities.json) -> interfaces that implement it.
# The mapping is curated from the recipe/blueprint sources that use the route;
# the capability catalog itself only provides the documentation reference.
CAPABILITY_ROUTE_MAP: dict[str, dict] = {
    "robot.sensors": {
        "routes": [
            "/bms_state", "/imu_raw", "/lidar_imu", "/lidar_points",
            "/lidar_packets", "/lidar_diagnostic_status", "/lowlevel/servo_status",
            "/gnss/fix", "/gnss/fusion", "/uwb/state", "/uwb/ranging",
        ],
        "sources": ["recipes/sensors/main.py#L7-L10"],
    },
    "robot.cameras": {
        "routes": [
            "/stereo_left/camera_info", "/stereo_right/camera_info",
            "/image_left_raw/h265", "/image_left_raw/h265_half",
            "/image_left_raw/h265_quarter", "/image_left_raw/h265_undistort",
            "/image_right_raw/h265", "/image_right_raw/h265_half",
            "/image_right_raw/h265_quarter", "/get_jpeg_images",
            "/stereo_apriltag/detection",
        ],
        "sources": ["recipes/camera/main.py#L7"],
    },
    "robot.perception": {
        "routes": ["/perception/detections2d", "/perception/poses"],
        "sources": ["recipes/perception/main.py#L8"],
    },
    "robot.audio": {
        "routes": [
            "/raw_audio_dump", "/audio/uwb_adpcm_segment", "/speech/asr_result",
            "/voice/event", "/uwb/audio_done", "/audio/play_pcm",
            "/speech/set_speak", "/speech_control", "/volume_control",
        ],
        "sources": ["recipes/audio/main.py#L7-L8"],
    },
    "robot.locomotion": {
        "routes": [
            "/locomotion/status", "/locomotion/body_action_status",
            "/locomotion/head_status", "/locomotion/body/task_report",
            "/locomotion/head/task_report", "/locomotion/action_report",
            "/locomotion/event", "/locomotion/lowlevel_action",
            "/locomotion/head_action", "/locomotion/set_run_mode",
            "/locomotion/runtime_control", "/locomotion/control_enable",
            "/locomotion/joy", "/locomotion/velocity_command", "/function/following",
        ],
        "sources": ["recipes/locomotion/main.py#L7-L11"],
    },
    "robot.system-peripherals": {
        "routes": [
            "/system/sm_status", "/display_node/status", "/ota_version",
            "/display_node/display_imgs", "/display_node/get_supported_emotions",
            "/display_node/play_emotion", "/light_node/control",
            "/light_node/status", "/light_node/gradient", "/light/ear_modulation",
            "/system/power_saving/enable",
        ],
        "sources": ["recipes/system-peripherals/main.py#L6-L8"],
    },
    "robot.rcp": {
        "routes": ["/rcp/execute_task", "/rcp/function_input", "/rcp/trace"],
        "sources": ["recipes/rcp-task/main.py#L7"],
    },
    "robot.slam.mapping-localization": {
        "routes": [
            "/slam/status", "/odometry", "/slam/static_transforms",
            "/slam/grid_map/compressed", "/slam/set_slam_mode",
            "/slam/query_map", "/slam/get_path_to_target",
        ],
        "sources": ["recipes/slam/main.py#L6-L8"],
    },
    "robot.device-info": {
        "routes": [
            "/ota_version", "/firmware_version/motor", "/firmware_version/servo",
            "/firmware_version/lidar", "/firmware_version/uwb",
        ],
        "sources": ["recipes/device-info/main.py#L21"],
    },
    "robot.state.subscribe": {
        "routes": ["/locomotion/status", "/bms_state", "/imu_raw"],
        "sources": ["recipes/subscribe-state/main.py#L6"],
    },
    "robot.service.call": {
        "routes": [
            "/light_node/status", "/display_node/get_supported_emotions",
            "/slam/query_map", "/firmware_version/motor",
            "/firmware_version/servo", "/firmware_version/lidar",
            "/firmware_version/uwb",
        ],
        "sources": ["recipes/service-call/main.py#L5"],
    },
    "robot.health.monitor": {
        "routes": ["/bms_state", "/imu_raw", "/locomotion/status", "/slam/status"],
        "sources": ["blueprints/health-monitor/README.zh-CN.md"],
    },
}


# --------------------------------------------------------------------------- #
# Assembly: reference tree -> catalog document
# --------------------------------------------------------------------------- #

KIND_ORDER = {"topic": 0, "service": 1, "action": 2}
ROLE_BY_KIND = {
    "topic": ["message"],
    "service": ["request", "response"],
    "action": ["goal", "result", "feedback"],
}
READ_ONLY_SERVICE_PREFIXES = ("/display_node/get_", "/light_node/status", "/slam/query_map",
                              "/slam/get_path_to_target", "/firmware_version/")


def group_route_rows(routes_json: dict) -> list[tuple[str, str, list[dict]]]:
    """Group routes.json rows by (kind, Aorta key), preserving schema order."""
    groups: list[tuple[str, str, list[dict]]] = []
    index: dict[tuple[str, str], int] = {}
    for row in routes_json["routes"]:
        key = (row["kind"], row["aorta"]["key"])
        if key not in index:
            index[key] = len(groups)
            groups.append((row["kind"], row["aorta"]["key"], []))
        groups[index[key]][2].append(row)
    return groups


def access_level_for(kind: str, key: str, annotation: dict | None) -> tuple[str, str]:
    if annotation and annotation.get("access"):
        return annotation["access"], "curated"
    if kind == "action":
        return "L3", "policy_default"
    if kind == "service":
        if key.startswith(READ_ONLY_SERVICE_PREFIXES):
            return "L1", "policy_default"
        return "L2", "policy_default"
    if kind == "topic" and "topic:" not in key:
        return "L2", "policy_default"
    return "L1", "policy_default"


def route_limits(row: dict) -> dict:
    command = row.get("command") or {}
    service = row.get("service") or {}
    return {
        "single_writer": command.get("single_writer"),
        "deadman_ms": command.get("deadman_ms"),
        "zero_on_deadman": command.get("zero_on_deadman"),
        "rate_per_second": command.get("rate_per_second"),
        "burst": command.get("burst"),
        "max_request_bytes": command.get("max_request_bytes"),
        "service_timeout_ms": service.get("timeout_ms"),
        "max_in_flight": service.get("max_in_flight"),
        "bounds": command.get("bounds"),
        "finite_fields": command.get("finite_fields"),
        "exact_zero_fields": command.get("exact_zero_fields"),
        "enum_domains": command.get("enum_domains"),
    }


def _apply_field_notes(
    payload: dict,
    route_key: str,
    annotation: dict | None,
    unresolved: list[dict],
) -> None:
    annotation_fields = (annotation or {}).get("fields") or {}
    roots = {payload.get("aorta_root"), payload.get("ros_type")}
    checked_paths = [path for path in (payload.get("aorta_source"), payload.get("ros_source")) if path]
    for field in payload["fields"]:
        name = field["name"]
        notes: list[str] = []
        for root in roots:
            if not root:
                continue
            note = FIELD_NOTES.get((root, name))
            if note:
                notes.extend([note["note"]])
        if annotation_fields.get(name):
            notes.append(annotation_fields[name])
        if field.get("unit_unresolved"):
            notes.append(
                "单位未在 schema/文档中确认（unresolved）；字段名与类型保留，使用前需按设备样本核对。"
            )
            unresolved.append(
                {
                    "scope": "field",
                    "route": route_key,
                    "payload": payload.get("aorta_root") or payload.get("ros_type"),
                    "field": name,
                    "type": field.get("type"),
                    "reason": "unit_unresolved",
                    "checked": checked_paths + ["docs/interfaces/", "docs/guides/"],
                }
            )
        if notes:
            field["notes"] = merge_notes(field.get("notes") or [], notes)
    if payload.get("notes"):
        payload["notes"] = merge_notes(payload["notes"])


def routes_row_lines(builder: Builder) -> dict[str, int]:
    """Map each routes.json row id to the 1-based line of its ``"id"`` key."""
    routes_path = builder.reference / "schemas" / "ros2" / "routes.json"
    lines = builder.source(routes_path).text.splitlines()
    mapping: dict[str, int] = {}
    cursor = 0
    for entry in builder.routes_json["routes"]:
        row_id = str(entry.get("id", ""))
        needle = '"id": "%s"' % row_id
        for index in range(cursor, len(lines)):
            if needle in lines[index]:
                mapping[row_id] = index + 1
                cursor = index + 1
                break
    return mapping


def build_routes(builder: Builder) -> list[dict]:
    """Assemble the per-route catalog entries."""
    unresolved: list[dict] = []
    routes: list[dict] = []
    enum_usage: dict[str, list[str]] = {}
    nested_roots: dict[str, set[str]] = {}
    row_lines = routes_row_lines(builder)
    for kind, key, rows in group_route_rows(builder.routes_json):
        annotation = ROUTE_ANNOTATIONS.get(key)
        if annotation is None:
            builder.unresolved.append(
                {
                    "scope": "route",
                    "route": key,
                    "reason": "no_curated_annotation",
                    "checked": ["schemas/ros2/routes.json", "docs/interfaces/", "docs/guides/"],
                }
            )
        access, access_basis = access_level_for(kind, key, annotation)
        first = rows[0]
        directions = sorted({row["direction"] for row in rows})
        bindings = []
        for row in rows:
            row_id = str(row.get("id", ""))
            binding_sources = []
            if row_id in row_lines:
                binding_sources.append(
                    "schemas/ros2/routes.json#L%d" % row_lines[row_id]
                )
            bindings.append(
                {
                    "id": row.get("id"),
                    "row": row.get("row"),
                    "direction": row["direction"],
                    "ros": row["ros"],
                    "qos": row.get("qos"),
                    "limits": route_limits(row),
                    "aorta_types": row["aorta"].get("types"),
                    "sources": binding_sources,
                }
            )
        payloads: list[dict] = []
        for role in ROLE_BY_KIND[kind]:
            arota_type = (first["aorta"].get("types") or {}).get(role)
            ros_type = first["ros"].get("type")
            payload = builder.build_payload(
                route_key=key,
                role=role,
                aorta_fullname=arota_type,
                ros_type=ros_type,
                aorta_schema_rel=first["aorta"].get("schema"),
            )
            _apply_field_notes(payload, key, annotation, unresolved)
            for field in payload["fields"]:
                enum = field.get("enum")
                if enum:
                    enum_usage.setdefault(enum["domain"], [])
                    if key not in enum_usage[enum["domain"]]:
                        enum_usage[enum["domain"]].append(key)
            if payload.get("aorta_root"):
                nested_roots.setdefault(payload["aorta_root"], set()).add(key)
            payloads.append(payload)
        notes = list((annotation or {}).get("notes") or [])
        sources = list((annotation or {}).get("sources") or [])
        for payload in payloads:
            if payload.get("aorta_source"):
                sources.append(payload["aorta_source"])
            if payload.get("ros_source"):
                sources.append(payload["ros_source"])
        routes.append(
            {
                "kind": kind,
                "name": key,
                "transport": {
                    "topic": "ros2_bridge_topic",
                    "service": "ros2_bridge_service",
                    "action": "ros2_action",
                }[kind],
                "type": first["ros"].get("type"),
                "direction": "read"
                if first["direction"] == "aorta_to_ros"
                else "write",
                "constraints": route_limits(first),
                "aorta_key": key,
                "aorta_schema": first["aorta"].get("schema"),
                "directions": directions,
                "access_level": access,
                "access_level_basis": access_basis,
                "access_level_note": ACCESS_LEVEL_POLICY.get(access),
                "purpose": (annotation or {}).get("purpose"),
                "ros_bindings": bindings,
                "limits": route_limits(first),
                "payloads": payloads,
                "items": len(rows),
                "notes": notes,
                "sources": [source for source in merge_notes(sources)] if sources else [],
            }
        )
    builder.build_nested_types(nested_roots)
    for enum_domain, used in enum_usage.items():
        entry = builder.enums.get(enum_domain)
        if entry is None:
            continue
        entry["used_by"] = {
            "routes": sorted(used),
            "fields": [],
            "nested_types": [],
        }
        note = ENUM_NOTES.get(enum_domain)
        if note:
            entry["notes"] = merge_notes(entry.get("notes") or [], [note["note"]])
            entry["sources"] = merge_notes(entry.get("sources") or [], note["sources"])
    builder.unresolved.extend(unresolved)
    return routes


def build_enums(builder: Builder) -> list[dict]:
    entries: list[dict] = []
    for domain in sorted(builder.enums):
        entry = builder.enums[domain]
        record = {
            "domain": domain,
            "name": entry["name"],
            "kind": entry["kind"],
            "underlying": entry.get("underlying"),
            "values": entry["values"],
            "doc": entry.get("doc"),
            "source": entry.get("source"),
            "used_by": entry.get("used_by") or {"routes": [], "fields": [], "nested_types": []},
        }
        if entry.get("ros"):
            record["ros"] = entry["ros"]
        if entry.get("value_docs"):
            record["value_docs"] = entry["value_docs"]
        if entry.get("notes"):
            record["notes"] = entry["notes"]
        if entry.get("sources"):
            record["sources"] = entry["sources"]
        entries.append(record)
    return entries


def build_nested(builder: Builder) -> list[dict]:
    entries: list[dict] = []
    for fullname in sorted(builder.nested):
        record = dict(builder.nested[fullname])
        entries.append(record)
    return entries


def build_capabilities(builder: Builder) -> list[dict]:
    capabilities: list[dict] = []
    route_keys = {route["aorta_key"] for route in builder.routes}
    for capability in builder.capabilities_json.get("capabilities", []):
        identifier = capability.get("id")
        mapping = CAPABILITY_ROUTE_MAP.get(identifier) or {}
        mapped = [key for key in mapping.get("routes", []) if key in route_keys]
        entry = {
            "id": identifier,
            "availability": capability.get("availability"),
            "robot_types": capability.get("robot_types"),
            "execution_location": capability.get("execution_location"),
            "interface_kind": capability.get("interface_kind"),
            "effect": capability.get("effect"),
            "requires_sdk": capability.get("requires_sdk"),
            "minimum_firmware": capability.get("minimum_firmware"),
            "verification": capability.get("verification"),
            "reference": capability.get("reference"),
            "routes": mapped,
            "sources": merge_notes(
                [capability.get("reference")] if capability.get("reference") else [],
                mapping.get("sources") or [],
            ),
        }
        for key in ("skill", "tool", "recipe", "blueprint", "implementations"):
            if capability.get(key):
                entry[key] = capability[key]
        capabilities.append(entry)
    return capabilities


def build_cross_checks(builder: Builder) -> list[dict]:
    routes = builder.routes_json["routes"]
    topic_keys = {row["aorta"]["key"] for row in routes if row["kind"] == "topic"}
    service_keys = {row["aorta"]["key"] for row in routes if row["kind"] == "service"}
    action_keys = {row["aorta"]["key"] for row in routes if row["kind"] == "action"}
    topic_rows = [row for row in routes if row["kind"] == "topic"]
    read_rows = [row for row in topic_rows if row["direction"] == "aorta_to_ros"]
    control_rows = [row for row in topic_rows if row["direction"] == "ros_to_aorta"]
    read_keys = {row["aorta"]["key"] for row in read_rows}
    control_keys = {row["aorta"]["key"] for row in control_rows}
    checks: list[dict] = []

    def add(name: str, ok: bool, detail: dict, sources: list[str]) -> None:
        checks.append(
            {
                "check": name,
                "status": "ok" if ok else "warn",
                "detail": detail,
                "sources": sources,
            }
        )

    add(
        "topic_route_count",
        len(topic_keys) == 48 and len(read_keys) == 44 and len(control_keys) == 4,
        {
            "unique_topic_routes": len(topic_keys),
            "read_topic_routes": len(read_keys),
            "read_topic_rows": len(read_rows),
            "derived_read_rows": len(read_rows) - len(read_keys),
            "control_topic_routes": len(control_keys),
            "documented": "48 个不同 Aorta topic（44 订阅输出 + 4 控制输入）",
        },
        ["docs/interfaces/aorta-ros2.zh-CN.md#L15-L16", "schemas/ros2/routes.json"],
    )
    add(
        "service_route_count",
        len(service_keys) == 25,
        {"services": len(service_keys), "documented": 25},
        ["docs/interfaces/aorta-ros2.zh-CN.md#L137-L161"],
    )
    add(
        "action_route_count",
        len(action_keys) == 1 and "/rcp/execute_task" in action_keys,
        {"actions": sorted(action_keys)},
        ["docs/interfaces/rcp.zh-CN.md#L16-L21"],
    )
    manifest_counts = (builder.manifest.get("file_counts") or {})
    add(
        "routes_rows_match_manifest",
        len(routes) == manifest_counts.get("routes"),
        {"routes_json_rows": len(routes), "manifest": manifest_counts.get("routes")},
        ["schemas/MANIFEST.json", "schemas/ros2/routes.json"],
    )
    add(
        "fbs_file_count_match_manifest",
        len(builder.fbs.files) == manifest_counts.get("aorta_fbs"),
        {"parsed_fbs": len(builder.fbs.files), "manifest": manifest_counts.get("aorta_fbs")},
        ["schemas/MANIFEST.json"],
    )
    duplicates: dict[str, list[str]] = {}
    for row in routes:
        if row["kind"] != "topic":
            continue
        duplicates.setdefault(row["aorta"]["key"], [])
        duplicates[row["aorta"]["key"]].append(f'{row["ros"]["name"]}|{row["ros"]["type"]}')
    multi = {key: value for key, value in duplicates.items() if len(value) > 1}
    add(
        "derived_topic_bindings",
        bool(multi),
        {
            "aorta_keys_with_multiple_ros_bindings": multi,
            "note": "同一 Aorta topic 可派生多个 ROS topic（如 /odometry→/odometry+/tf、/gnss/fusion→/gnss/fusion+/gnss/fusion_extra）",
        },
        ["schemas/ros2/routes.json"],
    )
    schema_pack = ((builder.release.get("sdk") or {}).get("cpp") or {}).get("schema_pack")
    manifest_pack = (builder.manifest.get("schema_pack") or {}).get("version")
    if manifest_pack and schema_pack and str(schema_pack) != str(manifest_pack):
        add(
            "schema_pack_version_mismatch",
            False,
            {"release_json": schema_pack, "manifest": manifest_pack},
            ["catalog/release.json", "schemas/MANIFEST.json"],
        )
    for route in builder.routes:
        # routes.json spells this as [{"field": "mode", "allowed": [0..9]}, ...]
        domains = route["limits"].get("enum_domains") or []
        if not domains:
            continue
        for domain_entry in domains:
            field_name = domain_entry.get("field")
            allowed = domain_entry.get("allowed") or []
            target = None
            for payload in route["payloads"]:
                for field in payload["fields"]:
                    if field["name"] == field_name and field.get("enum"):
                        target = field["enum"]
                        break
                if target:
                    break
            if target is None:
                continue
            values = set(target.get("values", {}).values())
            subset = set(allowed) <= values
            add(
                f"enum_domain_bounds:{route['aorta_key']}:{field_name}",
                subset,
                {
                    "field": field_name,
                    "allowed": allowed,
                    "enum_domain": target["domain"],
                    "enum_values": sorted(values),
                },
                [f"schemas/ros2/routes.json", target.get("source") or ""],
            )
    return checks


def build_unresolved(builder: Builder) -> list[dict]:
    entries = list(builder.unresolved)
    seen: set[tuple] = set()
    deduped: list[dict] = []
    for entry in entries:
        key = (
            entry.get("scope"),
            entry.get("route"),
            entry.get("payload"),
            entry.get("field"),
            entry.get("reason"),
        )
        if key in seen:
            continue
        seen.add(key)
        deduped.append(entry)
    return deduped


def build_meta(builder: Builder, generated_at: str | None, generated_at_source: str) -> dict:
    release = builder.release
    workspace = release.get("workspace") or {}
    robot = ((release.get("robots") or {}).get("foot_quadruped") or {})
    sdk = release.get("sdk") or {}
    routes = builder.routes_json["routes"]
    capabilities = builder.capabilities_json.get("capabilities") or []
    limitations = (builder.manifest.get("file_counts") or {})
    return {
        "catalog_version": CATALOG_VERSION,
        "generated_at": generated_at,
        "generated_at_source": generated_at_source,
        "generator": GENERATOR,
        "reference": {
            "branch": workspace.get("branch") or "release/V1.6.0",
            "tag": workspace.get("tag"),
            "commit": git_output(builder.reference, "rev-parse", "HEAD"),
            "ros_distro": builder.routes_json.get("ros_distro"),
        },
        "target_robot": {
            "robot_type": "foot_quadruped",
            "application_version": robot.get("application_version"),
            "supported_application_versions": robot.get("supported_application_versions"),
        },
        "versions": {
            "schema_pack": (builder.manifest.get("schema_pack") or {}).get("version"),
            "schema_pack_asset": (builder.manifest.get("schema_pack") or {}).get("asset"),
            "schema_pack_sha256": (builder.manifest.get("schema_pack") or {}).get("sha256"),
            "ros2_bridge_version": builder.manifest.get("ros2_bridge_version"),
            "sdk_release": sdk.get("release_tag"),
            "aorta_version": sdk.get("aorta_version"),
            "edu_messages_version": sdk.get("edu_messages_version"),
            "cpp_abi": (sdk.get("cpp") or {}).get("abi"),
            "python_minimum": (sdk.get("python") or {}).get("minimum_version"),
        },
        "counts": {
            "routes": len(builder.routes),
            "topic_routes": sum(1 for route in builder.routes if route["kind"] == "topic"),
            "service_routes": sum(1 for route in builder.routes if route["kind"] == "service"),
            "action_routes": sum(1 for route in builder.routes if route["kind"] == "action"),
            "routes_json_rows": len(routes),
            "topic_rows": sum(1 for row in routes if row["kind"] == "topic"),
            "service_rows": sum(1 for row in routes if row["kind"] == "service"),
            "action_rows": sum(1 for row in routes if row["kind"] == "action"),
            "ros2_files": len(builder.ros),
            "aorta_fbs_files": len(builder.fbs.files),
            "enum_domains": len(builder.enums),
            "capabilities": len(capabilities),
            "nested_types": len(builder.nested),
        },
        "limits": builder.routes_json.get("limits"),
        "external_ros_packages": builder.routes_json.get("external_packages"),
        "manifest_file_counts": limitations,
        "policy": {
            "access_levels": ACCESS_LEVEL_POLICY,
            "access_level_sources": WORKSPACE_POLICY_SOURCES,
        },
        "conventions": {
            "grouping": "同一 (kind, Aorta key) 的路由行合并为一条记录；ros_bindings 保留每行 ROS topic/service 与 QoS。",
            "source_format": "仓库相对路径#L行号；Aorta 字段用 schema 行号，ROS 字段用消息定义行号，行为与限制用文档行号。",
            "unit_null": "unit=null 表示未在匹配版本的 schema/文档中找到显式单位；字段带 unit_unresolved 与 notes，已列入 unresolved。",
            "required": "true=文档/schema 要求必填或存在 bridge 校验；false=ROS 侧有 has_<field> 可选守卫；null=无法确认，使用前按设备样本核对。",
            "enum": "枚举包含完整名称与数值；fbs_enum 来自 Aorta schema，ros_constants 来自 ROS 常量组（Aorta 未声明枚举类型）。",
            "enum_domains": "同名数值可能属于不同枚举域（例如 LowlevelActionMode.RL_ACTION_POLICY1=100 与 BodyMethod.RL_ACTION_POLICY1=10），以 domain 字段区分。",
            "access_levels_note": "L0 本地离线不在本目录范围；L1 只读、L2 交互/配置、L3 运动或可能影响运动（见工作区 AGENTS.md 第 2 节）。",
            "limits": "QoS/单写者/deadman/限流/超时来自 schemas/ros2/routes.json；服务请求为 JSON，属性名与类型见 aros2 文档。",
        },
        "key_domains": {
            "lowlevel_action_mode": "aorta.services.locomotion.LowlevelActionMode",
            "rcp_body_method": "aorta.services.rcp.BodyMethod",
            "follow_mode": "aorta.follow.common.FollowMode",
            "asr_provider": "aorta.topic.speech.AsrProvider",
            "device_type": "aorta.services.system.DeviceType",
            "execute_task_error_category": "aorta.action.rcp.ExecuteTaskErrorCategory",
        },
        "sources": {
            "routes": "schemas/ros2/routes.json",
            "manifest": "schemas/MANIFEST.json",
            "release": "catalog/release.json",
            "capabilities": "catalog/capabilities.json",
            "aorta_schemas": "schemas/aorta/schemas/",
            "ros2_schemas": "schemas/ros2/",
        },
    }


def build_catalog(
    reference: Path,
    generated_at: str | None = None,
    generated_at_source: str | None = None,
) -> dict:
    builder = Builder(reference)
    builder.load()
    builder.index_type_links()
    builder.routes = build_routes(builder)
    catalog = {
        "meta": build_meta(
            builder,
            generated_at,
            generated_at_source or "reference_commit",
        ),
        "routes": builder.routes,
        "enums": build_enums(builder),
        "nested_types": build_nested(builder),
        "capabilities": build_capabilities(builder),
        "cross_checks": build_cross_checks(builder),
        "unresolved": build_unresolved(builder),
        "sources": {
            "reference": "schemas/ros2/routes.json",
            "documentation": [
                "docs/interfaces/aorta-ros2.zh-CN.md",
                "docs/interfaces/sensors.zh-CN.md",
                "docs/interfaces/cameras.zh-CN.md",
                "docs/interfaces/perception.zh-CN.md",
                "docs/interfaces/audio.zh-CN.md",
                "docs/interfaces/locomotion.zh-CN.md",
                "docs/interfaces/rcp.zh-CN.md",
                "docs/interfaces/system-peripherals.zh-CN.md",
                "docs/interfaces/motion-parameters.zh-CN.md",
                "docs/interfaces/rcp-commands.zh-CN.md",
                "docs/guides/control-paths.zh-CN.md",
                "docs/guides/mapping-localization.zh-CN.md",
                "docs/compatibility.zh-CN.md",
            ],
        },
    }
    catalog["enums_index"] = {
        entry["domain"]: {
            "values": {
                name: {
                    "value": value,
                    "desc": (entry.get("value_docs") or {}).get(name),
                }
                for name, value in entry["values"].items()
            },
            "source": entry.get("source"),
        }
        for entry in catalog["enums"]
    }
    return catalog


# --------------------------------------------------------------------------- #
# Output: JSON + Markdown
# --------------------------------------------------------------------------- #

def render_json(catalog: dict) -> str:
    return json.dumps(catalog, ensure_ascii=False, indent=2) + "\n"


def _md_cell(text: object) -> str:
    if text is None:
        return "—"
    value = str(text).replace("|", "\\|").replace("\n", " ")
    return value if value else "—"


def _md_route_purpose(route: dict) -> str:
    purpose = route.get("purpose")
    if purpose:
        return purpose
    return "（未解析用途）"


def render_markdown(catalog: dict) -> str:
    meta = catalog["meta"]
    lines: list[str] = []
    add = lines.append
    add("# 设备接口速查表（V1.6.0 / foot_quadruped）")
    add("")
    add("> 本文件由 `tools/vbotkit/build_catalog.py` 生成，机器可读版本见")
    add("> `packages/vbotkit/src/vbotkit/data/interface_catalog.json`。请勿手工编辑。")
    add("")
    add("## 版本与来源")
    add("")
    add("| 项 | 值 |")
    add("| --- | --- |")
    reference = meta.get("reference") or {}
    versions = meta.get("versions") or {}
    target = meta.get("target_robot") or {}
    counts = meta.get("counts") or {}
    add(f"| 上游分支 | `{_md_cell(reference.get('branch'))}` |")
    add(f"| 上游 commit | `{_md_cell(reference.get('commit'))}` |")
    add(f"| 应用版本（默认） | `{_md_cell(target.get('application_version'))}` |")
    add(f"| 支持的应用版本 | {_md_cell(target.get('supported_application_versions'))} |")
    add(f"| Schema pack | `{_md_cell(versions.get('schema_pack'))}`（asset {_md_cell(versions.get('schema_pack_asset'))}） |")
    add(f"| ROS 2 bridge 版本 | `{_md_cell(versions.get('ros2_bridge_version'))}` |")
    add(f"| SDK release | `{_md_cell(versions.get('sdk_release'))}`（Aorta {_md_cell(versions.get('aorta_version'))}） |")
    add(
        f"| 路由统计 | {counts.get('topic_routes')} 个 topic"
        f"（{counts.get('topic_rows')} 行）、{counts.get('service_routes')} 个 service、"
        f"{counts.get('action_routes')} 个 action；routes.json 共 "
        f"{counts.get('routes_json_rows')} 行 |"
    )
    add(f"| 枚举域 / 类型 | {counts.get('enum_domains')} 个枚举域、{counts.get('nested_types')} 个嵌套类型 |")
    add("")
    add("## 访问级别")
    add("")
    add("| 级别 | 含义 |")
    add("| --- | --- |")
    policy = (meta.get("policy") or {}).get("access_levels") or {}
    for level in ("L1", "L2", "L3"):
        add(f"| {level} | {_md_cell(policy.get(level))} |")
    add("")
    add("范围：本表覆盖 `schemas/ros2/routes.json` 中全部公开路由（含 ROS bridge 派生/别名）。")
    add("发现链路不等于实机可用；字段、单位、QoS、限流与完成条件以本表 + schema 行号为准。")
    add("")
    add("## Topic：只读输出（aorta_to_ros）")
    add("")
    add("| Aorta topic | ROS topic | ROS 类型 | 访问 | 用途 |")
    add("| --- | --- | --- | --- | --- |")
    for route in catalog["routes"]:
        if route["kind"] != "topic" or "aorta_to_ros" not in route["directions"]:
            continue
        for binding in route["ros_bindings"]:
            if binding["direction"] != "aorta_to_ros":
                continue
            add(
                "| `{aorta}` | `{ros}` | `{rtype}` | {access} | {purpose} |".format(
                    aorta=route["aorta_key"],
                    ros=binding["ros"]["name"],
                    rtype=binding["ros"]["type"],
                    access=route["access_level"],
                    purpose=_md_route_purpose(route),
                )
            )
    add("")
    add("## Topic：控制输入（ros_to_aorta）")
    add("")
    add("| Aorta topic | ROS topic | ROS 类型 | 访问 | 限流/保护 | 用途 |")
    add("| --- | --- | --- | --- | --- | --- |")
    for route in catalog["routes"]:
        if route["kind"] != "topic" or "ros_to_aorta" not in route["directions"]:
            continue
        limits = route.get("limits") or {}
        guard = (
            f"single_writer={_md_cell(limits.get('single_writer'))}, "
            f"deadman={_md_cell(limits.get('deadman_ms'))} ms, "
            f"rate={_md_cell(limits.get('rate_per_second'))}/s, "
            f"max={_md_cell(limits.get('max_request_bytes'))} B"
        )
        for binding in route["ros_bindings"]:
            if binding["direction"] != "ros_to_aorta":
                continue
            add(
                "| `{aorta}` | `{ros}` | `{rtype}` | {access} | {guard} | {purpose} |".format(
                    aorta=route["aorta_key"],
                    ros=binding["ros"]["name"],
                    rtype=binding["ros"]["type"],
                    access=route["access_level"],
                    guard=guard,
                    purpose=_md_route_purpose(route),
                )
            )
    add("")
    add("## Service")
    add("")
    add("| Aorta service | ROS service | ROS 类型 | 访问 | 超时/限流 | 用途 |")
    add("| --- | --- | --- | --- | --- | --- |")
    for route in catalog["routes"]:
        if route["kind"] != "service":
            continue
        limits = route.get("limits") or {}
        guard = (
            f"{_md_cell(limits.get('service_timeout_ms'))} ms, "
            f"in_flight={_md_cell(limits.get('max_in_flight'))}, "
            f"rate={_md_cell(limits.get('rate_per_second'))}/s, "
            f"max={_md_cell(limits.get('max_request_bytes'))} B"
        )
        for binding in route["ros_bindings"]:
            add(
                "| `{aorta}` | `{ros}` | `{rtype}` | {access} | {guard} | {purpose} |".format(
                    aorta=route["aorta_key"],
                    ros=binding["ros"]["name"],
                    rtype=binding["ros"]["type"],
                    access=route["access_level"],
                    guard=guard,
                    purpose=_md_route_purpose(route),
                )
            )
    add("")
    add("## Action")
    add("")
    add("| Aorta action | ROS action | ROS 类型 | 访问 | 用途 |")
    add("| --- | --- | --- | --- | --- |")
    for route in catalog["routes"]:
        if route["kind"] != "action":
            continue
        for binding in route["ros_bindings"]:
            add(
                "| `{aorta}` | `{ros}` | `{rtype}` | {access} | {purpose} |".format(
                    aorta=route["aorta_key"],
                    ros=binding["ros"]["name"],
                    rtype=binding["ros"]["type"],
                    access=route["access_level"],
                    purpose=_md_route_purpose(route),
                )
            )
    add("")
    add("## 枚举域速查")
    add("")
    add("同名数值可能属于不同枚举域；使用前先看 domain。完整值表（含 ROS 常量对照）在 JSON `enums`。")
    add("")
    add("| 枚举域 | 取值 |")
    add("| --- | --- |")
    for enum in catalog["enums"]:
        values = ", ".join(f"{name}={value}" for name, value in enum["values"].items())
        if len(values) > 400:
            values = values[:397] + "…"
        add(f"| `{_md_cell(enum['domain'])}` | {_md_cell(values)} |")
    add("")
    add("## 关键注意事项")
    add("")
    notes = [
        "请求被受理不等于动作完成：服务 success 只表示受理，运动/任务需按 req_id、终态报告与现场确认。",
        "同一 Aorta topic 可能派生多个 ROS topic（`/odometry`→`/odometry`+`/tf`；`/gnss/fusion`→`/gnss/fusion`+`/gnss/fusion_extra`）。",
        "ROS bridge 的字段/属性与原生 Aorta 不完全相同：`/rcp/execute_task` 的 goal 用 `input_type` 选择 DAG 表示；`Ros msg` 的 `has_*` 字段是可选表字段守卫。",
        "枚举域不可混用：`LowlevelActionMode.RL_ACTION_POLICY1=100` 与 `BodyMethod.RL_ACTION_POLICY1=10` 不同域。",
        "单位：字段 `unit=null` 且标记 `unit_unresolved` 的项未在匹配版本文档中得到确认，先核对设备样本再换算。",
        "权限：表中访问级别是工作区默认；L2/L3 仍需具体操作授权，运动需现场监护与停止手段。",
    ]
    for note in notes:
        add(f"- {note}")
    add("")
    add("## 未解析项")
    add("")
    unresolved = catalog.get("unresolved") or []
    add(f"共 {len(unresolved)} 条（机器可读明细见 JSON `unresolved`）。")
    add("")
    if unresolved:
        add("| 范围 | 路由 | 对象 | 原因 |")
        add("| --- | --- | --- | --- |")
        for entry in unresolved[:40]:
            target = entry.get("field") or entry.get("payload") or entry.get("route")
            add(
                f"| {_md_cell(entry.get('scope'))} | `{_md_cell(entry.get('route'))}` | "
                f"`{_md_cell(target)}` | {_md_cell(entry.get('reason'))} |"
            )
        if len(unresolved) > 40:
            add("")
            add(f"（其余 {len(unresolved) - 40} 条见 JSON）")
    add("")
    return "\n".join(lines) + "\n"


def emit_outputs(reference: Path, json_path: Path, md_path: Path) -> tuple[str, str]:
    generated_at, generated_at_source = resolve_generated_at(reference)
    catalog = build_catalog(reference, generated_at, generated_at_source)
    return render_json(catalog), render_markdown(catalog)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Generate the VBOT interface catalog from a pinned vbot-lab reference."
    )
    parser.add_argument("--reference", type=Path, default=DEFAULT_REFERENCE)
    parser.add_argument("--json", type=Path, default=DEFAULT_JSON)
    parser.add_argument("--md", type=Path, default=DEFAULT_MD)
    parser.add_argument(
        "--check",
        action="store_true",
        help="verify the checked-in files are up to date (non-zero exit on drift)",
    )
    parser.add_argument("--quiet", action="store_true")
    args = parser.parse_args(argv)

    reference = args.reference
    if not reference.is_dir():
        raise CatalogError(f"reference directory not found: {reference}")
    json_text, md_text = emit_outputs(reference, args.json, args.md)

    if args.check:
        problems: list[str] = []
        for path, expected in ((args.json, json_text), (args.md, md_text)):
            if not path.exists():
                problems.append(f"missing: {path}")
                continue
            actual = read_text(path)
            if actual != expected:
                problems.append(f"out of date: {path}")
        if problems:
            for problem in problems:
                print(problem, file=sys.stderr)
            print(
                "catalog is stale; run `python3 tools/vbotkit/build_catalog.py`",
                file=sys.stderr,
            )
            return 1
        if not args.quiet:
            print("catalog is up to date")
        return 0

    for path, text in ((args.json, json_text), (args.md, md_text)):
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.exists() and read_text(path) == text:
            continue
        path.write_text(text, encoding="utf-8")
    if not args.quiet:
        catalog = json.loads(json_text)
        counts = catalog["meta"]["counts"]
        print(
            "wrote {json} and {md} ({routes} routes, {enums} enums, {caps} capabilities)".format(
                json=args.json,
                md=args.md,
                routes=counts["routes"],
                enums=counts["enum_domains"],
                caps=counts["capabilities"],
            )
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
