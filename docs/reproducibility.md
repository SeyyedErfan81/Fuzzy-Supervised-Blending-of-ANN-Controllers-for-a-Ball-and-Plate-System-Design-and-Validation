# Reproducibility and provenance

The eight sketches, Python supervisor and three workbooks are exact extracted originals. The manuscript PDF and TeX sources are unchanged. The LaTeX graphics were reorganized into the relative paths expected by the editable source; the original wrapper references a PDF not present under that name, so the supplied manuscript was copied as manuscript_pages.pdf. Legacy Figure_01–Figure_17 files are also retained.

## What can be reproduced

- Read the original code and trained models, including all scaling and weight/bias arrays in Final_MLP.
- Audit the workbooks and their worksheet counts without changing original data.
- Evaluate the exact embedded MLP arrays offline using the original 4–16–16–2 feed-forward math. The tool evaluates filtered states, not full dynamics/sensor filtering.
- Run the original Mamdani inference, feature normalization and smoothing; weights remain nonnegative and normalized.
- Recreate the Table 1 summary chart from the transcribed reported numbers. Original figure visuals and all numerical tables are archived.
- Run an independently labeled example of training a new 4–16–16–2 ANN using Adam and a grouped worksheet split. Its learned parameters are not the authors' originals.
- Conduct new supervised hardware tests with a matching setup. These require physical hardware and calibration.

## Differences between the manuscript and archived implementation

The manuscript's stability analysis is for an idealized model with normalized command v = sin(u), a linear design plant, no servo dynamics/delay, and an unsaturated model-based blend under the proof's conditions. The supplied Final_MLP code combines learned angle-command offsets and clamps the servo angles. Its network inputs do not include an explicit integral state; Proposition B4 carefully constructs a distinct static reference and requires uniform approximation and disturbance bounds on a certified region. Those bounds were not supplied as numerical experimental guarantees.

The manuscript enumerates a 0.01 input grid for the reachable-weight hull. The uploaded Python code calculates Gaussian memberships from continuous clipped feature values (its *output* universe uses 0.01 spacing), and smooths weights from an ISMC-only initialization. Consequently its actual transient weight sequence is not asserted to lie inside the manuscript's quantized hull. The code was preserved rather than altered to force consistency. The paper's conditional certificate does not automatically certify this firmware.

Final_MLP uses separate position scaling/filtering for ISMC on Y, and retained weights if fresh host messages stop. These implementation details matter to exact replication. No additional timeout or controller logic has been silently inserted.

## Missing material

The exact data cleaning/training scripts, run identifiers/split lists, raw final blend logs and raw comparison trial logs were not uploaded. All supplied figures, reported statistics and firmware parameters are retained, but exact end-to-end retraining, historical trajectory regeneration and independent verification of the complete numerical hull cannot be claimed from these materials alone. No numerical data have been invented to fill the missing experimental records.
