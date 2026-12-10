"""Materialize chart-local input policies for native replay and previews."""
import os
import re
from pathlib import Path


GREEN_ARC_CHART = "yourbestnightmare:beyond"
_DESIGNANT_ARC = re.compile(r"\barc\([^;\n]*,\s*designant\s*\)")


def variant_header(chart_id, source):
    if chart_id == GREEN_ARC_CHART:
        return "GreenArcMode"
    if _DESIGNANT_ARC.search(source):
        return "DesignantMode"
    return None


def materialize_mode_aff(source_path: Path, target_path: Path, header: str, mode: str) -> str:
    source = source_path.read_text(encoding="utf-8")
    source = re.sub(rf"^{header}:.*\n", "", source, flags=re.M)
    text = f"{header}:{mode}\n{source}"
    target_path.parent.mkdir(parents=True, exist_ok=True)
    if not target_path.exists() or target_path.read_text(encoding="utf-8") != text:
        temporary = target_path.with_name(f"{target_path.name}.{os.getpid()}.tmp")
        temporary.write_text(text, encoding="utf-8")
        temporary.replace(target_path)
    return str(target_path.resolve())


def official_input(item, directory):
    if item["id"] != GREEN_ARC_CHART:
        return item
    source = Path(item["path"])
    return dict(item, path=materialize_mode_aff(
        source, directory / "yourbestnightmare--beyond--normal.aff", "GreenArcMode", "normal"))
