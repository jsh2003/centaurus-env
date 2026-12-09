# CENTAURUS final report (LaTeX)

LaTeX version of the Google Doc `Draft_final_report` (state of 9 Dec 2026, D8). One file per chapter.

## Build

Needs XeLaTeX and `latexmk` (Ubuntu: `sudo apt install texlive-xetex texlive-latex-extra texlive-fonts-recommended latexmk fonts-dejavu`).

```bash
cd docs/final_report
latexmk -xelatex main.tex      # writes main.pdf (about 260 pages)
latexmk -C                     # clean build files
```

## Layout

| Path | Content |
|---|---|
| `main.tex`, `preamble.tex` | Title page, table of contents, order of chapters; packages and layout |
| `chapters/00-01_*` | Acknowledgements, glossary |
| `chapters/02-10_*` | Chapters 1 to 9 |
| `chapters/20_appendices.tex`, `21_appendix_k_user_guide.tex` | Appendices A to K (K = robot user guide) |
| `figures/` | 125 images exported from the Google Doc (`imageN.png`, in document order) |
| `extras/` | Comment archive and team working notes. **Not part of the build**; delete before submission |

## Notes

- Converted automatically with Pandoc, so the Google Doc stays the source until the team agrees to switch. Edit the Google Doc and re-export, or edit the `.tex` files and stop using the Doc, but not both.
- Headings carry their numbers as text (`secnumdepth` is off). Figure and table captions are plain paragraphs as in the Doc; there is no automatic list of figures or tables.
- The yellow review highlight, `[OPEN]` and `[UPDATED]` markers of the draft are in the text as they were; resolve them before submission.
- Two glyphs of the user guide (U+2334, U+2335, key-symbol decoration) are not in the font and are skipped.
