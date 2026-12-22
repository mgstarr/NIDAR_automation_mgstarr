"""Scoring of survivor tags against the true positions."""

import importlib.util
import sys
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
_spec = importlib.util.spec_from_file_location('mission_report', TOOLS / 'mission_report.py')
mission_report = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(mission_report)


def tag(k: int, x: float, y: float, cell: list[int]) -> dict:
    """One entry of survivors.json."""
    return {'id': f'S{k}', 'x': x, 'y': y, 'cell': cell, 'sightings': 9, 'cell_probability': 0.9}


def test_score_tags() -> None:
    """Right cell, next cell, missed and false tags are told apart; the grid starts at the corner."""
    survivors = [(1.0, 1.0), (4.42, 2.0), (8.0, 5.0)]
    tags = [tag(1, 1.05, 1.0, [1, 8]), tag(2, 4.38, 2.0, [4, 9]), tag(3, 12.0, -6.0, [12, 1])]
    report = mission_report.score_tags(tags, survivors, (-0.6, -7.2)).splitlines()
    assert report[0].startswith('TAGS 2/3 survivors tagged, 1 in the right cell, 1 false')
    assert 'right cell' in report[1] and 'NEXT CELL (2 cm from the border)' in report[2]
    assert 'MISSED' in report[3] and 'FALSE tag S3' in report[4]


def test_no_tags() -> None:
    """An empty list is a result, not an error."""
    assert mission_report.score_tags([], [(1.0, 1.0)], (0.0, 0.0)).startswith('TAGS 0/1 survivors tagged')
