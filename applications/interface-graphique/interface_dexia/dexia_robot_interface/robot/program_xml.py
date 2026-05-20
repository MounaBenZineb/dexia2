"""Import / export XML simple pour programmes (JSON encapsulé — compatible sauvegarde « type Blockly »)."""

from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from typing import Any


def program_list_to_xml(program: list[dict[str, Any]]) -> str:
    root = ET.Element("dexia_blockly_program")
    root.set("version", "1")
    payload = json.dumps({"program": program}, ensure_ascii=False, indent=2)
    data_el = ET.SubElement(root, "program_json")
    data_el.text = payload
    return '<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(
        root, encoding="unicode"
    )


def program_list_from_xml(xml_text: str) -> list[dict[str, Any]]:
    root = ET.fromstring(xml_text.strip())
    if root.tag != "dexia_blockly_program":
        raise ValueError("Not a DeXia blockly XML file")
    data_el = root.find("program_json")
    if data_el is None or not (data_el.text or "").strip():
        raise ValueError("Missing program_json in XML")
    raw: Any = json.loads(data_el.text)
    if isinstance(raw, dict) and "program" in raw:
        prog = raw["program"]
    elif isinstance(raw, list):
        prog = raw
    else:
        raise ValueError("Invalid JSON payload in XML")
    if not isinstance(prog, list):
        raise ValueError("program must be a list")
    return [dict(b) for b in prog]
