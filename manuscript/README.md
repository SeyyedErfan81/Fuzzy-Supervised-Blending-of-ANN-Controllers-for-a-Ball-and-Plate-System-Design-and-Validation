# Manuscript

- [manuscript.pdf](manuscript.pdf): supplied paper, unchanged.
- source/manuscript_CEP.tex: editable Elsevier-format source with figures placed under source/figs_pdf/ to satisfy its original paths. Bibliography is written in the TeX file.
- source/manuscript.tex: supplied archival PDF-wrapper source, with manuscript_pages.pdf populated using the supplied manuscript.
- source/legacy_figures/: all other supplied figure versions retained.

To compile the editable source, install TeX Live (including the Elsevier elsarticle class, fonts, graphicx and listed packages), then use:

~~~bash
cd manuscript/source
latexmk -pdf -interaction=nonstopmode manuscript_CEP.tex
~~~

Use latexmk -pdf manuscript.tex to compile the supplied PDF wrapper, which is not the editable manuscript. See [figure index](../docs/figure-index.md) for the source mappings. The supplied manuscript PDF is the authoritative appearance and result source; source compilation may differ by TeX configuration.
