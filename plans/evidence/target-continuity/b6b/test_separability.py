"""Unit tests for B6b P3 ROC-AUC and separability logic."""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from separability import roc_auc, separated


def test_roc_auc_exact_and_ties():
    assert roc_auc([0.9, 0.8], [0.2, 0.1]) == pytest.approx(1.0)
    assert roc_auc([0.1, 0.2], [0.8, 0.9]) == pytest.approx(0.0)
    assert roc_auc([0.5, 0.5], [0.5, 0.5]) == pytest.approx(0.5)
    assert roc_auc([0.9, 0.4], [0.6, 0.2]) == pytest.approx(0.75)


def test_separated_rejects_torso_overlap():
    a = [100, 100, 160, 260]
    far = [300, 100, 360, 260]
    overlapping = [110, 100, 170, 260]
    assert separated(a, [a, far]) is True
    assert separated(a, [a, overlapping]) is False
