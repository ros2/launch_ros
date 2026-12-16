# Copyright 2026 Open Source Robotics Foundation, Inc.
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

"""Utilities for ``ros2 launch --dump-params`` dry-run parameter collection."""

import array
import re
from typing import Any
from typing import Dict
from typing import Iterable
from typing import List
from typing import Mapping
from typing import Optional
from typing import Tuple

from launch.launch_context import LaunchContext

import yaml

from .namespace_utils import make_namespace_absolute
from .namespace_utils import prefix_namespace
from .to_parameters_list import is_node_name_matched

DUMP_PARAMS_CONTEXT_KEY = 'dump_params_collector'


class DumpParamsError(RuntimeError):
    """Raised when parameter dumping cannot produce a reliable result."""


class DumpParamsCollector:
    """Collects resolved per-node parameter dicts during a dry-run launch."""

    def __init__(self) -> None:
        # fqn -> params dict (insertion order preserved for stable YAML)
        self._nodes: Dict[str, Dict[str, Any]] = {}
        self._warnings: List[str] = []

    @property
    def warnings(self) -> List[str]:
        return list(self._warnings)

    def warn(self, message: str) -> None:
        self._warnings.append(message)

    def add_node(self, fqn: str, params: Mapping[str, Any]) -> None:
        """
        Record parameters for a fully qualified node name.

        Identical param sets for the same FQN are coalesced. Divergent sets raise.
        """
        normalized_fqn = _normalize_fqn(fqn)
        param_dict = {
            name: _normalize_yaml_value(value) for name, value in params.items()
        }
        if normalized_fqn in self._nodes:
            if self._nodes[normalized_fqn] == param_dict:
                return
            raise DumpParamsError(
                "duplicate node '{}' with divergent parameter sets".format(normalized_fqn)
            )
        self._nodes[normalized_fqn] = param_dict

    def to_yaml_dict(self) -> Dict[str, Any]:
        """Return the standard params-file mapping."""
        return {
            fqn: {'ros__parameters': params}
            for fqn, params in self._nodes.items()
        }

    def dumps(self) -> str:
        """Serialize collected parameters as a params-file YAML document."""
        return yaml.safe_dump(
            self.to_yaml_dict(),
            default_flow_style=False,
            sort_keys=False,
            allow_unicode=True,
        )


def is_dump_params_mode(context: LaunchContext) -> bool:
    """Return True when the launch context is collecting dump-params output."""
    try:
        return getattr(context.locals, DUMP_PARAMS_CONTEXT_KEY) is not None
    except AttributeError:
        return False


def get_dump_params_collector(context: LaunchContext) -> Optional[DumpParamsCollector]:
    """Return the collector attached to the context, if any."""
    try:
        return getattr(context.locals, DUMP_PARAMS_CONTEXT_KEY)
    except AttributeError:
        return None


def attach_dump_params_collector(
    context: LaunchContext,
    collector: Optional[DumpParamsCollector] = None,
) -> DumpParamsCollector:
    """Attach a collector to the launch context and return it."""
    if collector is None:
        collector = DumpParamsCollector()
    context.extend_globals({DUMP_PARAMS_CONTEXT_KEY: collector})
    return collector


# ROS arguments that take a value, as rcl parses them (rcl/src/rcl/arguments.c).
# Long forms are folded into one spelling so callers only check one.
_ROS_ARGS_WITH_VALUE = {
    '-r': '-r',
    '--remap': '-r',
    '-p': '-p',
    '--param': '-p',
    '--params-file': '--params-file',
    '-e': '-e',
    '--enclave': '-e',
    '--log-level': '--log-level',
    '--log-config-file': '--log-config-file',
    '--log-file-name': '--log-file-name',
}

# __node / __name / __ns remap sources, optionally prefixed with a node name.
_NAME_REMAP_PATTERN = re.compile(r'(?:(?P<node>[^:/]+):)?(?P<kind>__node|__name|__ns)')


def extract_ros_args(argv: Iterable[str]) -> List[Tuple[str, str]]:
    """
    Return the ROS arguments in ``argv`` as ``(flag, value)`` pairs, in argv order.

    Follows rcl: only tokens between ``--ros-args`` and ``--`` (or the end of argv)
    are ROS arguments, and argv may hold several such sections.
    """
    tokens = list(argv)
    result: List[Tuple[str, str]] = []
    in_ros_args = False
    i = 0
    while i < len(tokens):
        token = tokens[i]
        if token == '--ros-args':
            in_ros_args = True
        elif not in_ros_args:
            pass
        elif token == '--':
            in_ros_args = False
        elif token in _ROS_ARGS_WITH_VALUE and i + 1 < len(tokens):
            result.append((_ROS_ARGS_WITH_VALUE[token], tokens[i + 1]))
            i += 1
        i += 1
    return result


def resolve_node_fqn(ros_args: Iterable[Tuple[str, str]]) -> Optional[str]:
    """
    Return the node's fully qualified name after ``__node`` / ``__ns`` remapping.

    rcl applies the first matching rule (rcl_remap_first_match), so earlier rules win.
    The namespace defaults to ``/`` when no rule sets it. Returns None when no rule
    sets the node name, because the name is then hardcoded in the executable.
    """
    node_name: Optional[str] = None
    namespace: Optional[str] = None
    for flag, value in ros_args:
        if flag != '-r' or ':=' not in value:
            continue
        src, dst = value.split(':=', maxsplit=1)
        match = _NAME_REMAP_PATTERN.fullmatch(src)
        # rcl matches a node prefix against the name compiled into the executable,
        # which is not known here, so node-prefixed rules are not applied.
        if match is None or match.group('node') is not None:
            continue
        if match.group('kind') == '__ns':
            if namespace is None:
                namespace = dst
        elif node_name is None:
            node_name = dst
    if node_name is None:
        return None
    namespace = make_namespace_absolute(namespace) or '/'
    return _normalize_fqn(prefix_namespace(namespace, node_name) or node_name)


def resolve_parameter_overrides(
    ros_args: Iterable[Tuple[str, str]],
    fqn: str,
) -> Dict[str, Any]:
    """
    Return the parameters a node named ``fqn`` gets from ``ros_args``.

    Mirrors rcl and rclcpp:

    * rcl collects every ``-p`` and ``--params-file`` in argv order into one table
      keyed by node name: ``-p name:=v`` under ``/**``, ``-p node:name:=v`` under
      ``node``. A later value for the same key and name replaces an earlier one.
    * rclcpp (``parameter_map_from``) walks that table in the order each key was
      first added and applies every key that matches the node's remapped fully
      qualified name, with ``/*`` and ``/**`` wildcards.
    """
    table: Dict[str, Dict[str, Any]] = {}
    for flag, value in ros_args:
        if flag == '-p':
            key, name, param_value = _parse_param_rule(value)
            table.setdefault(key, {})[name] = param_value
        elif flag == '--params-file':
            for key, params in _load_params_file(value).items():
                table.setdefault(key, {}).update(params)

    result: Dict[str, Any] = {}
    for key, params in table.items():
        if is_node_name_matched(key, fqn):
            result.update(params)
    return result


def record_node_from_argv(
    collector: DumpParamsCollector,
    argv: Iterable[str],
    *,
    description: str,
) -> Optional[str]:
    """
    Record the parameters a node started with ``argv`` gets, and return its name.

    ``argv`` is the expanded command line after the executable. Returns None, with a
    warning, when the node name cannot be determined.
    """
    ros_args = extract_ros_args(argv)
    fqn = resolve_node_fqn(ros_args)
    if fqn is None:
        collector.warn('skipped node with unspecified name ({})'.format(description))
        return None
    collector.add_node(fqn, resolve_parameter_overrides(ros_args, fqn))
    return fqn


class _ParamsFileLoader(yaml.SafeLoader):
    """
    Safe loader that also reads ``!!python/tuple`` as a list.

    Node writes ``parameters=[{...}]`` dicts to a temporary file with ``yaml.dump``,
    which tags list values as ``!!python/tuple``. rcl ignores the tag.
    """


_ParamsFileLoader.add_constructor(
    'tag:yaml.org,2002:python/tuple',
    lambda loader, node: loader.construct_sequence(node))


def _load_params_file(path: str) -> Dict[str, Dict[str, Any]]:
    """Read a params file into ``{'/node/key': {param: value}}``, keeping key order."""
    try:
        with open(path, 'r') as f:
            content = yaml.load(f, Loader=_ParamsFileLoader)
    except OSError as exc:
        raise DumpParamsError("cannot read parameter file '{}': {}".format(path, exc))
    result: Dict[str, Dict[str, Any]] = {}

    def flatten(params: Mapping[Any, Any], prefix: str, out: Dict[str, Any]) -> None:
        # rcl joins nested parameter maps with '.'.
        for name, value in params.items():
            if isinstance(value, dict):
                flatten(value, '{}{}.'.format(prefix, name), out)
            else:
                out['{}{}'.format(prefix, name)] = _normalize_yaml_value(value)

    def walk(mapping: Mapping[Any, Any], keys: List[str]) -> None:
        for key, value in mapping.items():
            if key == 'ros__parameters':
                node_key = '/' + '/'.join(keys)
                flatten(value or {}, '', result.setdefault(node_key, {}))
            elif isinstance(value, dict):
                walk(value, keys + [str(key).strip('/')])

    if isinstance(content, dict):
        walk(content, [])
    return result


def _parse_param_rule(rule: str) -> Tuple[str, str, Any]:
    """Parse ``[node:]name:=value`` into ``(node key, name, value)`` as rcl does."""
    if ':=' not in rule:
        raise DumpParamsError("invalid -p override '{}', expected name:=value".format(rule))
    name, raw_value = rule.split(':=', maxsplit=1)
    key = '/**'
    if ':' in name:
        node, name = name.split(':', maxsplit=1)
        key = '/' + node
    try:
        value = yaml.safe_load(raw_value)
    except yaml.YAMLError:
        value = raw_value
    return key, name, _normalize_yaml_value(value)


def _normalize_fqn(fqn: str) -> str:
    if not fqn:
        return '/'
    if not fqn.startswith('/'):
        return '/' + fqn
    return fqn


def _normalize_yaml_value(value: Any) -> Any:
    """Return a value yaml.safe_dump can represent."""
    if isinstance(value, (list, tuple, array.array)):
        return [_normalize_yaml_value(item) for item in value]
    return value
