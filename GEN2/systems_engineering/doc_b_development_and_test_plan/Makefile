MAIN = SUNSPOT_GEN2_Development_and_Test_Plan

.PHONY: all clean

all: $(MAIN).pdf

$(MAIN).pdf: $(MAIN).tex references.bib $(wildcard sections/*.tex)
	latexmk -pdf -interaction=nonstopmode -halt-on-error $(MAIN).tex

clean:
	latexmk -C $(MAIN).tex
	rm -f *.bbl *.run.xml *.bcf *.blg *.toc *.lot *.lof
