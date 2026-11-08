# Build the handout: make (latexmk -pdf). TikZ figures in figures/, no external graphics.
LATEXMK := latexmk

navigation.pdf: navigation.tex $(wildcard figures/*.tikz figures/*.txt)
	$(LATEXMK) -pdf -interaction=nonstopmode navigation.tex

.PHONY: log clean

log:
	@grep -nE "^!|Overfull \\\\hbox \(([1-9][0-9]|[0-9]+[0-9])pt|Undefined control|LaTeX Warning: (Reference|Citation)" navigation.log || echo "log clean"

clean:
	-$(LATEXMK) -c navigation.tex >/dev/null 2>&1
