# ALAN Final Report (ECE 4710)

IEEE conference-format LaTeX source for the ALAN final report.

## Build

    latexmk -pdf main.tex

or upload the folder to Overleaf (main document: `main.tex`).

## Layout

| File | Contents |
|---|---|
| `main.tex` | Preamble, title, abstract, keywords, and the list of `\input` files |
| `sections/introduction.tex` | Introduction (from the 3992 proposal) |
| `sections/background.tex` | Terminology, physics of sailing, design options |
| `sections/relatedWork.tex` | Related work (from the 3992 proposal) |
| `sections/overview.tex` | Requirements, specifications, system architecture |
| `sections/tasks/mechanical.tex` | Hull, keel, rudder, wingsail, integration and balance |
| `sections/tasks/electrical.tex` | Power, sensors, radio link, FCC rules, packaging |
| `sections/tasks/software.tex` | Firmware architecture, control, navigation, ground station |
| `sections/testing.tex` | Unit tests, simulator, bench tests, field test |
| `sections/remaining.tex` | Remaining work |
| `sections/conclusion.tex` | Conclusion |
| `appendices/acknowledgements.tex` | Acknowledgment and AI-use statement |
| `references.bib` | Bibliography |
| `figures/` | Photos, CAD renders, and field-test plots |

## Placeholders

Text the team still has to supply is wrapped in `\tbd{...}` and prints in red.
Search for `\tbd` to find them. Set `\showtbdfalse` in `main.tex` to hide them
when checking layout; remove all of them before submission.

## Rubric checks

* Final report only: no proposal sections (safety/ethics, risks, project
  management, schedule, cost, BOM, demonstration plan).
* Affiliation is "Computer Engineering".
* Cites take a normal space (`word \cite{x}`), never `~\cite`.
* Equations are referenced as `Eqn.~\eqref{...}`; figures, tables, and
  sections with `Fig.~\ref`, `Table~\ref`, `Section~\ref`.
* Bib titles use double braces so capitalization matches the source:
  `title = {{Autonomous Sailboat Navigation}}`.
* Table captions go above the table, figure captions below the figure, and
  `\label` comes after `\caption`.

* Source files must be ASCII only. Check with
  `LC_ALL=C grep -nP '[^\x00-\x7F]' *.tex sections/*.tex sections/tasks/*.tex appendices/*.tex references.bib`
* Every figure and table needs a `\ref` in the text.
* Author names in `references.bib` must match the publication, with accents
  written as LaTeX escapes (for example `Pr{\"o}ll`).
