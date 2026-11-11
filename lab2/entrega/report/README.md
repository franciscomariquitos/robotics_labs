# Current academic report

`main.tex` is the editable academic source. From this directory, use a local
LaTeX toolchain to compile it (`pdflatex main.tex`, twice for references).
No LaTeX compiler was installed on the preparation machine, so this source has
not been claimed as compiled.

`academic.pdf` is a six-page portable report generated using the already-pinned
PyMuPDF package by `scripts/build_academic_outputs.py`. It presents the same
four tasks, DH convention and current simulation results, with the generated
scientific figures. Its matrix page gives all six transforms numerically at
the selected address; `main.tex` also provides all six symbolic matrices.

All figures are produced from the preserved reference using NumPy/Matplotlib.
The final physical experiment and current-swing built-in IK are explicitly
pending in both report formats. The historical report is preserved unchanged
in the full-research branch; it is not presented as the current report.
