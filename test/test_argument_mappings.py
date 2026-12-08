"""Regression tests for argument mappings in the public xacro API."""

from xml.dom.minidom import parseString

import xacro


def _write_xacro(path, default):
    path.write_text(
        '<root xmlns:xacro="http://www.ros.org/wiki/xacro">'
        f'<xacro:arg name="name" default="{default}"/>'
        '<result value="$(arg name)"/>'
        '</root>',
        encoding="utf-8",
    )
    return str(path)


def _result_value(output):
    return parseString(output).getElementsByTagName("result")[0].getAttribute("value")


def test_each_process_call_uses_its_own_file_defaults(tmp_path):
    first = _write_xacro(tmp_path / "first.xacro", "first")
    second = _write_xacro(tmp_path / "second.xacro", "second")

    assert _result_value(xacro.process(first)) == "first"
    assert _result_value(xacro.process(second)) == "second"


def test_process_preserves_the_callers_argument_mapping(tmp_path):
    filename = _write_xacro(tmp_path / "input.xacro", "file-default")
    mappings = {"unrelated": "keep"}

    assert _result_value(xacro.process(filename, mappings=mappings)) == "file-default"
    assert mappings == {"unrelated": "keep"}

    assert _result_value(xacro.process(filename, mappings={"name": "override"})) == "override"
