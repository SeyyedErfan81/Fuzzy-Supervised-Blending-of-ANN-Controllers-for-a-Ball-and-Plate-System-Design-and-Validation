# Packaging validation

- All original individual code, workbook, manuscript and figure files were checked by SHA-256; see original-files.sha256. The original demonstration has its own checksum in the media README.
- All 43 Excel worksheets were audited: 35,284 numeric rows, zero invalid nonblank rows. No timestamps were changed.
- The four offline tests in tests/test_offline.py passed using the local Python runtime. These check input data, original embedded MLP inference, normalization of five-level fuzzy weights, and feature/weight smoothing. The original Python file and added scripts passed syntax compilation. The original supervisor's serial interface was not exercised; a local serial stub was used only to load its offline functions because pyserial was not locally installed.
- A one-epoch new SF example-training smoke test completed using a separated worksheet split (not a reported result).
- All 17 graphic inclusions in manuscript_CEP.tex resolve, plus the archival wrapper PDF. The installed local TeX distribution lacks its pdflatex format and elsarticle class, so a full LaTeX build was not verified. The authoritative supplied PDF is included.
- Arduino compilation and physical experiments require the actual board target and hardware, neither of which were available to this packaging environment.
