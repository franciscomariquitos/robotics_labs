r"""
Compare exports from scripts/export_equivalence.py, including full dictionaries.

Notas de leitura (PT)
Compara todos os arrays e dicionários de dois exports offline. A igualdade dos máximos não
basta: verifica os elementos e os planos completos, rejeitando qualquer divergência.
"""
import argparse
import json
from pathlib import Path
import numpy as np


def main():
    r"""
    Notas de leitura (PT)
    Compara todos os arrays e dicionários de dois exports offline. A igualdade dos máximos não
    basta: verifica os elementos e os planos completos, rejeitando qualquer divergência.
    """
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("original", type=Path)
    p.add_argument("academic", type=Path)
    a = p.parse_args()
    differences = {}
    with np.load(a.original / "numerical.npz") as original, np.load(a.academic / "numerical.npz") as academic:
        assert set(original.files) == set(academic.files)
        for key in original.files:
            np.testing.assert_array_equal(original[key], academic[key], err_msg=key)
            differences[key] = float(abs(original[key] - academic[key]).max())
    original = json.loads((a.original / "results.json").read_text())
    academic = json.loads((a.academic / "results.json").read_text())
    assert original == academic, "Full result dictionaries differ"
    print(json.dumps(dict(passed=True, maximum_absolute_differences=differences,
                          full_result_dictionaries_equal=True), indent=2))


if __name__ == "__main__":
    main()
