# Task 2 — final central-strike scene

The complete English Overleaf section is [task2.tex](task2.tex). Upload it with the `Images/` directory, keeping the file paths unchanged. The section requires `amsmath`, `graphicx`, `booktabs`, `hyperref` and `float` (for `[H]`).

The ball now starts at **(280.443, 130.295, 148.457) mm**, supported by a tee above a 60 mm base. The unchanged V3 motion produces a near-frontal contact about **0.28 mm below the ball equator**, followed by simulated ball release. The ball mass and contact parameters are assumptions, and joint motion is prescribed.

The physical trials contained no ball. Replaying the accepted actual joint measurements in this model also predicts contact, within about **0.14 mm of the equator**. This supports a conditional physical-contact prediction; it is not evidence of an observed physical impact or a measured strike force.

- [Model results](../results/analysis/20261112-central-strike/summary.json)
- [Reference-motion video](../results/analysis/20261112-central-strike/central-strike-reference.mp4)
- [Recorded-motion replay with simulated ball](../results/analysis/20261112-central-strike/central-strike-recorded-motion.mp4)
- [Contact sequence](Images/07-central-strike.png)
- [Predicted force and ball speed](Images/08-impact-model.pdf)

The previous non-contact and grazing-contact scenes remain in research/history; their ball positions and clearance numbers must not be mixed with this scene. `academic.pdf` predates these edits and has not been rebuilt locally; compile the updated source in Overleaf.
