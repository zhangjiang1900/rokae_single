# Copyright (c) WheelLoong - All Rights Reserved.
#
# Unauthorized copying of this file, via any medium is strictly prohibited
# Proprietary and confidential
# Author: Min.Wu <wumin@openloong.net>, 2026/03/19

from __future__ import annotations

import tkinter as tk
import tkinter.font as tkfont
from dataclasses import dataclass
from tkinter import messagebox, ttk
from typing import Any

from shm_py_tools.layouts import (
    SharedMemoryBinding,
    build_supported_specs,
    load_driver_config,
)


POLL_INTERVAL_MS = 400
CURRENT_CELL_WIDTH = 16
CURRENT_ROW_INDEX_WIDTH = 4
TARGET_NAMES = (
    "jntSens",
    "jntCtrl",
    "armSens",
    "armCtrl",
    "effectorSens",
    "effectorCtrl",
    "driverCtrl",
    "shmImu",
    "shmChassisInfo",
    "shmChassisCtrl",
    "shmIoCtrl",
    "shmIoSense",
    "shmManiInfo",
    "shmManiCtrl",
)

# 定义tab配置
TAB_CONFIGS = [
    ("Driver Control", ["driverCtrl"]),
    ("Joint Control", ["jntSens", "jntCtrl"]),
    ("Arm Control", ["armSens", "armCtrl"]),
    ("Effector Control", ["effectorSens", "effectorCtrl"]),
    ("Chassis Control", ["shmChassisInfo", "shmChassisCtrl"]),
    ("IO", ["shmIoSense", "shmIoCtrl"]),
    ("Manipulator Control", ["shmManiInfo", "shmManiCtrl"]),
    ("IMU", ["shmImu"]),
]

# 传感器到控制器的映射，用于同步功能
SENS_TO_CTRL = {
    "jntSens": "jntCtrl",
    "armSens": "armCtrl",
}


def _is_sequence(value: Any) -> bool:
    return isinstance(value, list)


def _infer_shape(value: Any) -> tuple[int, ...]:
    if not _is_sequence(value):
        return ()
    if not value:
        return (0,)
    return (len(value),) + _infer_shape(value[0])


def _format_value(value: Any) -> str:
    if isinstance(value, float):
        return f"{value:.6g}"
    return str(value)


def _format_current_cell(value: Any, width: int = CURRENT_CELL_WIDTH) -> str:
    return _format_value(value).ljust(width)


def _convert_scalar(text: str, template: Any) -> Any:
    if isinstance(template, bool):
        normalized = text.strip().lower()
        if normalized in ("1", "true", "yes", "on"):
            return True
        if normalized in ("0", "false", "no", "off"):
            return False
        raise ValueError(f"invalid bool value: {text}")
    if isinstance(template, int) and not isinstance(template, bool):
        return int(text)
    if isinstance(template, float):
        return float(text)
    return text


@dataclass
class FieldWidgets:
    name: str
    template: Any
    current_var: tk.StringVar
    write_vars: Any

    def set_current_value(self, value: Any) -> None:
        formatted = _format_nested_value(value)
        if self.current_var.get() != formatted:
            self.current_var.set(formatted)

    def set_write_value(self, value: Any) -> None:
        _set_nested_vars(self.write_vars, value)

    def get_write_value(self) -> Any:
        return _read_nested_vars(self.write_vars, self.template)


def _make_nested_vars(parent: tk.Misc, template: Any) -> Any:
    if _is_sequence(template):
        return [_make_nested_vars(parent, item) for item in template]
    return tk.StringVar(parent, value=_format_value(template))


def _set_nested_vars(target: Any, value: Any) -> None:
    if isinstance(target, list):
        for item_var, item_value in zip(target, value):
            _set_nested_vars(item_var, item_value)
        return
    target.set(_format_value(value))


def _read_nested_vars(target: Any, template: Any) -> Any:
    if isinstance(target, list):
        return [
            _read_nested_vars(item_var, item_template)
            for item_var, item_template in zip(target, template)
        ]
    return _convert_scalar(target.get(), template)


def _format_nested_value(value: Any) -> str:
    if isinstance(value, list):
        if value and isinstance(value[0], list):
            return "\n".join(
                f"[{index}]".ljust(CURRENT_ROW_INDEX_WIDTH)
                + " ".join(_format_current_cell(item) for item in row)
                for index, row in enumerate(value)
            )
        return " ".join(_format_current_cell(item) for item in value)
    return _format_current_cell(value)


class SharedMemoryUnitPanel(ttk.LabelFrame):
    def __init__(
        self,
        parent: tk.Misc,
        name: str,
        binding: SharedMemoryBinding,
    ) -> None:
        super().__init__(parent, text=name, padding=12)
        self._name = name
        self._binding = binding
        self._fields: list[FieldWidgets] = []
        self._fields_by_name: dict[str, FieldWidgets] = {}
        self._last_current_value: dict[str, Any] | None = None
        self._status_var = tk.StringVar(self, value="")
        self.sync_checkbox_var = tk.BooleanVar(self, value=False) if name in SENS_TO_CTRL else None

        current = self._read_value()
        self.columnconfigure(0, weight=1)
        self._build_sections(current)

    def refresh_current(self) -> None:
        result = self._binding.read(enforce=False)
        if result.value is None:
            return

        value = result.value
        self._last_current_value = value
        for field in self._fields:
            field.set_current_value(value[field.name])

    def _read_value(self, enforce: bool = True) -> dict[str, Any]:
        if not enforce and self._last_current_value is not None:
            return self._last_current_value

        result = self._binding.read(enforce=enforce)
        if result.value is None:
            self._last_current_value = self._binding.read_current()
        else:
            self._last_current_value = result.value
        return self._last_current_value

    def _build_sections(self, initial_value: dict[str, Any]) -> None:
        current_frame = ttk.LabelFrame(self, text="Current", padding=8)
        current_frame.grid(row=0, column=0, sticky="ew")
        current_frame.columnconfigure(1, weight=1)

        write_frame = ttk.LabelFrame(self, text="Write", padding=8)
        write_frame.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        write_frame.columnconfigure(1, weight=1)

        row = 0
        for name, value in initial_value.items():
            current_var = tk.StringVar(self, value=_format_nested_value(value))
            write_vars = _make_nested_vars(self, value)
            field = FieldWidgets(name, value, current_var, write_vars)
            field.set_current_value(value)
            field.set_write_value(value)
            self._fields.append(field)
            self._fields_by_name[name] = field

            ttk.Label(current_frame, text=name).grid(
                row=row, column=0, sticky="nw", padx=(0, 8), pady=4
            )
            self._create_value_view(current_frame, current_var, row)

            ttk.Label(write_frame, text=name).grid(
                row=row, column=0, sticky="nw", padx=(0, 8), pady=4
            )
            self._create_value_editor(write_frame, write_vars, value, row)
            row += 1

        action_frame = ttk.Frame(self)
        action_frame.grid(row=2, column=0, sticky="ew", pady=(8, 0))
        action_frame.columnconfigure(0, weight=1)

        if self._name in SENS_TO_CTRL:
            sync_frame = ttk.Frame(current_frame)
            sync_frame.grid(row=row + 1, column=0, columnspan=2, sticky="e", pady=(8, 0))
            ttk.Checkbutton(sync_frame,
                            text=f"sync {SENS_TO_CTRL[self._name]} Current value",
                            variable=self.sync_checkbox_var).pack(side="right")

        ttk.Label(action_frame, textvariable=self._status_var).grid(
            row=0, column=0, sticky="w"
        )
        ttk.Button(
            action_frame,
            text="Use Current",
            command=self._load_current_into_write_inputs,
        ).grid(row=0, column=1, sticky="e", padx=(0, 8))
        ttk.Button(
            action_frame,
            text=f"Write {self._name}",
            command=self._write_current_inputs,
        ).grid(row=0, column=2, sticky="e")

    def _create_value_view(
        self,
        parent: ttk.LabelFrame,
        current_var: tk.StringVar,
        row: int,
    ) -> None:
        container = ttk.Frame(parent)
        container.grid(row=row, column=1, sticky="ew")
        ttk.Label(
            container,
            textvariable=current_var,
            font=self.winfo_toplevel()._current_font,
            justify="left",
            anchor="w",
        ).grid(row=0, column=0, sticky="w")

    def _create_value_editor(
        self,
        parent: ttk.LabelFrame,
        vars_tree: Any,
        template: Any,
        row: int,
    ) -> None:
        container = ttk.Frame(parent)
        container.grid(row=row, column=1, sticky="ew")
        self._populate_entry_widgets(container, vars_tree, template)

    def _populate_entry_widgets(
        self,
        parent: ttk.Frame,
        vars_tree: Any,
        template: Any,
    ) -> None:
        shape = _infer_shape(template)
        if shape == ():
            ttk.Entry(parent, textvariable=vars_tree, width=12).grid(
                row=0, column=0, sticky="w"
            )
            return
        if len(shape) == 1:
            for column, item_var in enumerate(vars_tree):
                ttk.Entry(parent, textvariable=item_var, width=10).grid(
                    row=0, column=column, padx=2, pady=2, sticky="w"
                )
            return

        for item_row, item_var in enumerate(vars_tree):
            ttk.Label(parent, text=f"[{item_row}]").grid(
                row=item_row, column=0, padx=(0, 6), sticky="nw"
            )
            subframe = ttk.Frame(parent)
            subframe.grid(row=item_row, column=1, sticky="w")
            self._populate_entry_widgets(
                subframe,
                item_var,
                template[item_row],
            )

    def _write_current_inputs(self) -> None:
        try:
            payload = {
                field.name: field.get_write_value()
                for field in self._fields
            }
            self._binding.write(payload)
            self._status_var.set("write ok")
        except Exception as exc:
            self._status_var.set("write failed")
            messagebox.showerror(self._name, str(exc))

    def copy_current_to_write_inputs(self) -> None:
        value = self._read_value(enforce=False)
        for field in self._fields:
            field.set_write_value(value[field.name])
        self._status_var.set("loaded current")

    def _load_current_into_write_inputs(self) -> None:
        try:
            self.copy_current_to_write_inputs()
        except Exception as exc:
            self._status_var.set("load failed")
            messagebox.showerror(self._name, str(exc))

    def sync_from(self, source_current: dict[str, Any], fallback_current: dict[str, Any]) -> None:
        payload = {
            field.name: source_current.get(field.name, fallback_current[field.name])
            for field in self._fields
        }
        if payload == self._last_current_value:
            return
        self._binding.write(payload)
        self.refresh_current()


class SharedMemoryMonitorApp:
    def __init__(self) -> None:
        config = load_driver_config()
        all_specs = build_supported_specs(config)
        self._bindings: list[SharedMemoryBinding] = []
        self._panels: list[SharedMemoryUnitPanel] = []
        self._panel_by_name: dict[str, SharedMemoryUnitPanel] = {}
        self._closed = False

        self.root = tk.Tk()
        self.root.title("WheelLoong Share Memory Toolkit")
        self.root.geometry("1200x900")
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root._current_font = tkfont.nametofont("TkFixedFont").copy()

        outer = ttk.Frame(self.root, padding=8)
        outer.pack(fill="both", expand=True)

        self.notebook = ttk.Notebook(outer)
        self.notebook.pack(fill="both", expand=True)

        for tab_name, names in TAB_CONFIGS:
            tab_frame = ttk.Frame(self.notebook)
            scrollable_content = self._create_scrollable_frame(tab_frame)
            self.notebook.add(tab_frame, text=tab_name)

            for name in names:
                binding = SharedMemoryBinding(all_specs[name])
                panel = SharedMemoryUnitPanel(scrollable_content, name, binding)
                panel.pack(fill="x", pady=(0, 10))
                self._bindings.append(binding)
                self._panels.append(panel)
                self._panel_by_name[name] = panel

        self._schedule_refresh()

    def _create_scrollable_frame(self, parent) -> ttk.Frame:
        """创建可滚动的frame."""
        canvas = tk.Canvas(parent, highlightthickness=0)
        scrollbar = ttk.Scrollbar(parent, orient="vertical", command=canvas.yview)
        scrollable_frame = ttk.Frame(canvas)

        scrollable_frame.bind(
            "<Configure>",
            lambda event: canvas.configure(scrollregion=canvas.bbox("all")),
        )

        canvas.create_window((0, 0), window=scrollable_frame, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)
        canvas.bind(
            "<Configure>",
            lambda e: canvas.itemconfigure(canvas.find_all()[0], width=e.width),
        )

        canvas.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")

        return scrollable_frame

    def _schedule_refresh(self) -> None:
        if self._closed:
            return

        for panel in self._panels:
            panel.refresh_current()

        for sens_name, ctrl_name in SENS_TO_CTRL.items():
            sens_panel = self._panel_by_name.get(sens_name)
            ctrl_panel = self._panel_by_name.get(ctrl_name)
            if sens_panel and ctrl_panel and sens_panel.sync_checkbox_var.get():
                try:
                    ctrl_current = ctrl_panel._read_value(enforce=False)
                    sens_current = sens_panel._read_value(enforce=False)
                    sens_panel.sync_from(ctrl_current, sens_current)
                except Exception as e:
                    print(f"[SYNC] {sens_name} sync failed: {e}")

        self.root.after(POLL_INTERVAL_MS, self._schedule_refresh)

    def _on_close(self) -> None:
        if self._closed:
            return
        self._closed = True
        for binding in reversed(self._bindings):
            binding.destroy_like_dc()
        self.root.destroy()

    def run(self) -> None:
        try:
            self.root.mainloop()
        finally:
            self._on_close()
            print("app closed")


def main() -> None:
    SharedMemoryMonitorApp().run()


if __name__ == "__main__":
    main()
