#!/usr/bin/env python3
"""Validate the transcribed community benchmark without OCR or model dependencies."""
import csv
import json
import struct
from collections import Counter
from decimal import Decimal
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
BINS = ["weight_delta_m05", "weight_delta_m04", "weight_delta_m03", "weight_delta_m02", "weight_delta_m01", "weight_delta_0", "weight_delta_p01", "weight_delta_p02", "weight_delta_p03", "weight_delta_p04", "weight_delta_p05"]


def load(name):
    with (HERE / name).open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def validate():
    rows = load("community-subjective.csv")
    distribution = load("community-visible-distribution.csv")
    counts = Counter(row["source_image"] for row in rows)
    assert counts == {"docs/10low.PNG": 57, "docs/10high.PNG": 61, "docs/11.PNG": 59}, counts
    assert len({row["benchmark_id"] for row in rows}) == len(rows)
    assert len({row["chart_id"] for row in rows}) == len(rows)
    by_id = {row["benchmark_id"]: row for row in rows}
    dimensions = {}
    for source in counts:
        with (ROOT / source).open("rb") as stream:
            head = stream.read(24)
        assert head[:8] == b"\x89PNG\r\n\x1a\n"
        dimensions[source] = struct.unpack(">II", head[16:24])
    for row in rows:
        key = row["benchmark_id"]
        assert row["chart_id"] == row["song_id"] + ":" + row["difficulty"], key
        assert row["difficulty"] in {"future", "beyond", "eternal"}, key
        assert row["mapping_status"] == "matched", key
        assert Decimal(row["subjective_constant"]) == Decimal(row["source_constant"]) + Decimal(row["reported_delta"]), key
        weights = [Decimal(row[column]) for column in BINS]
        assert all(weight.is_finite() and weight >= 0 for weight in weights), key
        assert sum(weights) == Decimal(row["visible_weight_sum"]), key
        assert Decimal(row["reported_total_weight"]) - sum(weights) == Decimal(row["total_minus_visible_weight"]), key
        assert int(row["reported_vote_count"]) > 0, key
        assert Decimal(0) <= Decimal(row["reported_missing_percent"]) <= Decimal(100), key
        x0, y0, x1, y1 = map(int, row["source_bbox"].split(","))
        width, height = dimensions[row["source_image"]]
        assert 0 <= x0 < x1 <= width and 0 <= y0 < y1 <= height, key
        assert row["catalog_constant_matches_source"] == str(Decimal(row["catalog_constant"]) == Decimal(row["source_constant"])).lower(), key
    seen = set()
    for cell in distribution:
        key, delta = cell["benchmark_id"], Decimal(cell["delta_bin"])
        assert key in by_id, key
        row = by_id[key]
        index = int(delta * 10) + 5
        assert 0 <= index < 11 and delta == Decimal(index - 5) / 10, (key, delta)
        assert (key, delta) not in seen, (key, delta)
        seen.add((key, delta))
        assert Decimal(cell["visible_weight"]) == Decimal(row[BINS[index]]), (key, delta)
        assert Decimal(cell["absolute_bin"]) == Decimal(row["source_constant"]) + delta, (key, delta)
        assert cell["chart_id"] == row["chart_id"] and cell["source_image"] == row["source_image"] and cell["source_row"] == row["source_row"], (key, delta)
    assert len(seen) == len(rows) * 11
    summary = load("community-image-summary.csv")
    assert len(summary) == 1 and summary[0]["source_label"] == "数据总览"
    print(json.dumps({"passed": True, "charts": len(rows), "distributionCells": len(distribution), "byImage": counts, "catalogBaselineDifferences": sum(row["catalog_constant_matches_source"] == "false" for row in rows), "visibleDistributionResidualOver055": sum(abs(Decimal(row["total_minus_visible_weight"])) > Decimal("0.55") for row in rows)}, ensure_ascii=False))


if __name__ == "__main__":
    validate()
