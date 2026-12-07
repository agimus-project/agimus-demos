"""rqt plugin editing the `weights.*` parameters of the deburring path planner
while it runs.

Weights are shown in a grid: one column per trajectory stage (e.g.
`follow_joint_trajectory`, `insert_retract_tool`, `deburring_motion`), one row
per weight. Other `weights.*` parameters (e.g. `schedule.interpolation_time`)
are shown above the grid. The planner applies new weights to every point not
yet sent to the MPC, blending over `weights.schedule.interpolation_time`.

Text fields accept comma or space separated numbers, optionally in brackets.
A single number entered in an array field is repeated to the current size of
the array. Press Enter in a field to apply it, or "Apply all" to apply every
edited field at once.
"""

import os
import re
from datetime import datetime

from python_qt_binding.QtCore import Qt, Signal
from python_qt_binding.QtWidgets import (
    QApplication,
    QComboBox,
    QFileDialog,
    QFormLayout,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)
from qt_gui.plugin import Plugin
from rcl_interfaces.msg import (
    Parameter,
    ParameterEvent,
    ParameterType,
    ParameterValue,
)
from rcl_interfaces.srv import GetParameters, ListParameters, SetParameters

DEFAULT_NODE = "/deburring_path_planner_node"
PREFIX = "weights"
SERVICE_TIMEOUT = 2.0

STYLE_EDITED = "QLineEdit { background-color: #fff3b0; color: black; }"
STYLE_ERROR = "QLineEdit { background-color: #ffb3b3; color: black; }"

NUMBER_SPLIT = re.compile(r"[,\s]+")


def format_value(value) -> str:
    if isinstance(value, (list, tuple)):
        return ", ".join(f"{v:g}" for v in value)
    return f"{value:g}"


def parse_value(text: str, is_array: bool, size: int):
    """Parses the text of a field.

    Raises:
        ValueError: If the text is not a number (or a list of numbers).
    """
    items = [t for t in NUMBER_SPLIT.split(text.strip().strip("[]")) if t]
    if not items:
        raise ValueError("empty value")
    values = [float(t) for t in items]
    if not is_array:
        if len(values) != 1:
            raise ValueError("expected a single number")
        return values[0]
    if len(values) == 1 and size > 1:
        values *= size
    return values


def from_parameter_value(value: ParameterValue):
    if value.type == ParameterType.PARAMETER_DOUBLE_ARRAY:
        return list(value.double_array_value)
    if value.type == ParameterType.PARAMETER_DOUBLE:
        return value.double_value
    if value.type == ParameterType.PARAMETER_INTEGER:
        return float(value.integer_value)
    if value.type == ParameterType.PARAMETER_INTEGER_ARRAY:
        return [float(v) for v in value.integer_array_value]
    return None


def to_parameter(name: str, value) -> Parameter:
    if isinstance(value, list):
        pv = ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=value
        )
    else:
        pv = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value)
    return Parameter(name=name, value=pv)


class WeightField(QLineEdit):
    """Text field of one parameter."""

    def __init__(self, name: str, value, parent=None):
        super().__init__(parent)
        self.name = name
        self.is_array = isinstance(value, list)
        self.size = len(value) if self.is_array else 1
        self.remote = value
        self.setText(format_value(value))
        self.setMinimumWidth(120 if not self.is_array else 60 + 40 * self.size)
        self.setToolTip(self._tooltip())
        self.textEdited.connect(self._on_edited)

    def _tooltip(self, error: str = "") -> str:
        kind = f"array of {self.size} numbers" if self.is_array else "number"
        tip = f"{PREFIX}.{self.name} ({kind})\nEnter to apply."
        if self.is_array:
            tip += "\nA single number is repeated to every element."
        return f"{tip}\n\n{error}" if error else tip

    @property
    def edited(self) -> bool:
        return self.text() != format_value(self.remote)

    def value(self):
        return parse_value(self.text(), self.is_array, self.size)

    def set_remote(self, value) -> None:
        """Updates the value of the node, kept as text unless the field is edited."""
        edited = self.edited
        self.remote = value
        if self.is_array:
            self.size = len(value)
        if not edited:
            self.setText(format_value(value))
        self._restyle()

    def set_error(self, error: str) -> None:
        self.setStyleSheet(STYLE_ERROR)
        self.setToolTip(self._tooltip(error))

    def _on_edited(self, _text: str) -> None:
        self._restyle()

    def _restyle(self) -> None:
        self.setStyleSheet(STYLE_EDITED if self.edited else "")
        self.setToolTip(self._tooltip())


class DeburringWeightsWidget(QWidget):
    # Results of service calls come from the executor thread.
    listed = Signal(str, object)
    received = Signal(str, object)
    set_done = Signal(str, object, object)
    event_received = Signal(object)

    def __init__(self, node, parent=None):
        super().__init__(parent)
        self.setObjectName("DeburringWeightsWidget")
        self.setWindowTitle("Deburring weights")
        self._node = node
        self._target = ""
        self._fields: dict[str, WeightField] = {}
        self._get_client = None
        self._set_client = None
        self._list_client = None

        layout = QVBoxLayout(self)

        top = QHBoxLayout()
        top.addWidget(QLabel("Node:"))
        self._node_box = QComboBox()
        self._node_box.setEditable(True)
        self._node_box.setMinimumWidth(260)
        self._node_box.setToolTip("Planner node whose weights are edited.")
        top.addWidget(self._node_box, 1)
        self._load_button = QPushButton("Load")
        self._load_button.setToolTip("Read the weights from the node, dropping edits.")
        top.addWidget(self._load_button)
        self._apply_button = QPushButton("Apply all")
        self._apply_button.setToolTip("Set every edited field at once.")
        top.addWidget(self._apply_button)
        self._copy_button = QPushButton("Copy YAML")
        self._copy_button.setToolTip(
            "Copy the weights to the clipboard in the format of the parameter file."
        )
        top.addWidget(self._copy_button)
        self._export_button = QPushButton("Export...")
        self._export_button.setToolTip(
            "Save the weights of the node as a ROS 2 parameter file."
        )
        top.addWidget(self._export_button)
        layout.addLayout(top)
        self._export_dir = os.getcwd()

        self._scroll = QScrollArea()
        self._scroll.setWidgetResizable(True)
        layout.addWidget(self._scroll, 1)

        self._status = QLabel()
        self._status.setWordWrap(True)
        self._status.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self._status)

        self._load_button.clicked.connect(self._load)
        self._apply_button.clicked.connect(self._apply_all)
        self._copy_button.clicked.connect(self._copy_yaml)
        self._export_button.clicked.connect(self._export)
        self._node_box.activated.connect(lambda _: self._load())
        self._node_box.lineEdit().returnPressed.connect(self._load)
        self.listed.connect(self._on_listed)
        self.received.connect(self._on_received)
        self.set_done.connect(self._on_set_done)
        self.event_received.connect(self._on_parameter_event)

        self._events_sub = self._node.create_subscription(
            ParameterEvent, "/parameter_events", self.event_received.emit, 10
        )

    def shutdown(self) -> None:
        self._node.destroy_subscription(self._events_sub)
        self._destroy_clients()

    def _destroy_clients(self) -> None:
        for client in (self._get_client, self._set_client, self._list_client):
            if client is not None:
                self._node.destroy_client(client)
        self._get_client = self._set_client = self._list_client = None

    def refresh_node_list(self) -> None:
        current = self._node_box.currentText() or DEFAULT_NODE
        names = {
            (ns.rstrip("/") + "/" + name)
            for name, ns in self._node.get_node_names_and_namespaces()
            if "deburring_path_planner" in name
        }
        names.add(current)
        self._node_box.clear()
        self._node_box.addItems(sorted(names))
        self._node_box.setCurrentText(current)

    def set_target(self, name: str) -> None:
        self._node_box.setCurrentText(name)

    def target(self) -> str:
        return self._node_box.currentText().strip()

    def _set_status(self, text: str, error: bool = False) -> None:
        self._status.setStyleSheet("color: #c00000;" if error else "")
        self._status.setText(text)

    # Loading.

    def _load(self) -> None:
        target = self.target()
        if not target.startswith("/"):
            target = "/" + target
            self.set_target(target)
        if target != self._target:
            self._destroy_clients()
            self._target = target
            self._get_client = self._node.create_client(
                GetParameters, f"{target}/get_parameters"
            )
            self._set_client = self._node.create_client(
                SetParameters, f"{target}/set_parameters"
            )
            self._list_client = self._node.create_client(
                ListParameters, f"{target}/list_parameters"
            )
        if not self._list_client.wait_for_service(timeout_sec=SERVICE_TIMEOUT):
            self._set_status(f"Node '{target}' is not available.", error=True)
            self.refresh_node_list()
            return
        request = ListParameters.Request(prefixes=[PREFIX], depth=0)
        future = self._list_client.call_async(request)
        future.add_done_callback(lambda f: self.listed.emit(target, f.result()))
        self._set_status(f"Loading the weights of '{target}'...")

    def _on_listed(self, target: str, result) -> None:
        if target != self._target or result is None:
            return
        names = sorted(n for n in result.result.names if n.startswith(PREFIX + "."))
        if not names:
            self._set_status(f"'{target}' has no '{PREFIX}.*' parameters.", error=True)
            return
        future = self._get_client.call_async(GetParameters.Request(names=names))
        future.add_done_callback(
            lambda f: self.received.emit(target, (names, f.result()))
        )

    def _on_received(self, target: str, data) -> None:
        names, result = data
        if target != self._target or result is None:
            return
        values = {}
        for name, value in zip(names, result.values):
            v = from_parameter_value(value)
            if v is not None:
                values[name[len(PREFIX) + 1 :]] = v
        self._build_fields(values)
        self._set_status(
            f"Loaded {len(values)} parameters of '{target}'. Yellow fields are "
            "edited, press Enter in a field or 'Apply all' to set them."
        )

    def _build_fields(self, values: dict) -> None:
        """Builds the grid of stages (columns) and weights (rows)."""
        self._fields = {}
        content = QWidget()
        layout = QVBoxLayout(content)

        # `group.weight` parameters where a group holds several weights form the
        # grid, the others (e.g. `schedule.interpolation_time`) the form above.
        groups: dict[str, dict[str, object]] = {}
        for name, value in values.items():
            group, _, weight = name.rpartition(".")
            groups.setdefault(group, {})[weight] = value
        grid_groups = [g for g, w in groups.items() if g and len(w) > 1]
        others = {
            n: v for n, v in values.items() if n.rpartition(".")[0] not in grid_groups
        }

        if others:
            form = QFormLayout()
            for name, value in sorted(others.items()):
                form.addRow(QLabel(name), self._make_field(name, value))
            layout.addLayout(form)

        grid = QGridLayout()
        weights = []
        for group in grid_groups:
            weights += [w for w in groups[group] if w not in weights]
        for col, group in enumerate(grid_groups, start=1):
            header = QLabel(f"<b>{group}</b>")
            header.setAlignment(Qt.AlignCenter)
            grid.addWidget(header, 0, col)
        for row, weight in enumerate(weights, start=1):
            grid.addWidget(QLabel(weight), row, 0)
            for col, group in enumerate(grid_groups, start=1):
                if weight in groups[group]:
                    name = f"{group}.{weight}"
                    grid.addWidget(
                        self._make_field(name, groups[group][weight]), row, col
                    )
        layout.addLayout(grid)
        layout.addStretch(1)
        self._scroll.setWidget(content)

    def _make_field(self, name: str, value) -> WeightField:
        field = WeightField(name, value)
        field.returnPressed.connect(lambda f=field: self._apply([f]))
        self._fields[name] = field
        return field

    # Setting.

    def _apply_all(self) -> None:
        edited = [f for f in self._fields.values() if f.edited]
        if not edited:
            self._set_status("Nothing to apply.")
            return
        self._apply(edited)

    def _apply(self, fields: list[WeightField]) -> None:
        if self._set_client is None:
            self._set_status("Load the weights of a node first.", error=True)
            return
        parameters, valid = [], []
        for field in fields:
            try:
                value = field.value()
            except ValueError as e:
                field.set_error(f"Invalid value: {e}")
                self._set_status(f"'{field.name}': invalid value ({e}).", error=True)
                return
            parameters.append(to_parameter(f"{PREFIX}.{field.name}", value))
            valid.append((field, value))
        # Not atomic: each parameter is accepted or rejected on its own.
        request = SetParameters.Request(parameters=parameters)
        future = self._set_client.call_async(request)
        future.add_done_callback(
            lambda f: self.set_done.emit(self._target, valid, f.result())
        )

    def _on_set_done(self, target: str, fields, result) -> None:
        if target != self._target:
            return
        if result is None:
            self._set_status("Set parameters call failed.", error=True)
            return
        errors, applied = [], []
        for (field, value), res in zip(fields, result.results):
            if res.successful:
                field.setText(format_value(value))
                field.set_remote(value)
                applied.append(field.name)
            else:
                field.set_error(res.reason)
                errors.append(f"'{field.name}': {res.reason}")
        if errors:
            self._set_status("Rejected: " + "; ".join(errors), error=True)
        else:
            self._set_status("Applied: " + ", ".join(applied))

    def _on_parameter_event(self, event: ParameterEvent) -> None:
        """Follows changes made by other tools (e.g. `ros2 param set`)."""
        if event.node != self._target:
            return
        for param in list(event.changed_parameters) + list(event.new_parameters):
            if not param.name.startswith(PREFIX + "."):
                continue
            field = self._fields.get(param.name[len(PREFIX) + 1 :])
            value = from_parameter_value(param.value)
            if field is not None and value is not None:
                field.set_remote(value)

    def _copy_yaml(self) -> None:
        if not self._fields:
            self._set_status("Load the weights of a node first.", error=True)
            return
        QApplication.clipboard().setText(self._weights_yaml(indent=0))
        self._set_status("Weights of the node copied to the clipboard as YAML.")

    def _export(self) -> None:
        """Saves the weights of the node as a ROS 2 parameter file."""
        if not self._fields:
            self._set_status("Load the weights of a node first.", error=True)
            return
        node_name = self._target.rsplit("/", 1)[-1]
        path, _ = QFileDialog.getSaveFileName(
            self,
            "Export tuned weights",
            os.path.join(self._export_dir, f"{node_name}_weights.yaml"),
            "YAML files (*.yaml *.yml);;All files (*)",
        )
        if not path:
            return
        self.export_to(path)

    def export_to(self, path: str) -> None:
        edited = [f.name for f in self._fields.values() if f.edited]
        header = (
            f"# Weights of {self._target} exported by the deburring weights rqt plugin\n"
            f"# on {datetime.now():%Y-%m-%d %H:%M:%S}. Load it at runtime with\n"
            f"# `ros2 param load {self._target} <file>`, or pass it after the planner\n"
            "# params file at startup to override `weights`.\n"
        )
        if edited:
            header += f"# Not applied edits are not included: {', '.join(edited)}\n"
        # Fully qualified name: required by `ros2 param load` on Humble.
        text = f"{header}{self._target}:\n  ros__parameters:\n" + self._weights_yaml(
            indent=2
        )
        try:
            with open(path, "w") as f:
                f.write(text)
        except OSError as e:
            self._set_status(f"Export failed: {e}", error=True)
            return
        self._export_dir = os.path.dirname(path)
        self._set_status(f"Weights exported to {path}")

    def _weights_yaml(self, indent: int) -> str:
        """Returns the values of the node (not the edits) as YAML."""
        tree: dict = {}
        for name, field in self._fields.items():
            node = tree
            *path, leaf = name.split(".")
            for key in path:
                node = node.setdefault(key, {})
            node[leaf] = field.remote

        def dump(d: dict, indent: int) -> list[str]:
            lines = []
            for key, value in d.items():
                pad = "  " * indent
                if isinstance(value, dict):
                    lines.append(f"{pad}{key}:")
                    lines += dump(value, indent + 1)
                elif isinstance(value, list):
                    lines.append(
                        f"{pad}{key}: [{', '.join(repr(float(v)) for v in value)}]"
                    )
                else:
                    lines.append(f"{pad}{key}: {float(value)!r}")
            return lines

        pad = "  " * indent
        return "\n".join([f"{pad}{PREFIX}:"] + dump(tree, indent + 1)) + "\n"


class DeburringWeightsPlugin(Plugin):
    def __init__(self, context):
        super().__init__(context)
        self.setObjectName("DeburringWeightsPlugin")
        self._widget = DeburringWeightsWidget(context.node)
        if context.serial_number() > 1:
            self._widget.setWindowTitle(
                f"{self._widget.windowTitle()} ({context.serial_number()})"
            )
        context.add_widget(self._widget)
        self._widget.set_target(DEFAULT_NODE)
        self._widget.refresh_node_list()
        self._widget._load()

    def shutdown_plugin(self):
        self._widget.shutdown()

    def save_settings(self, plugin_settings, instance_settings):
        instance_settings.set_value("node", self._widget.target())

    def restore_settings(self, plugin_settings, instance_settings):
        node = instance_settings.value("node")
        if node:
            self._widget.set_target(node)
            self._widget._load()
