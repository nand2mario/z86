PYTHON ?= python3
OUT ?= .build/microcode-rtl

.PHONY: all build test fprom-test check clean

all: check

build:
	$(PYTHON) tools/build.py --output $(OUT)

test:
	$(PYTHON) -m unittest discover -s tests -p 'test_*.py' -v

fprom-test:
	$(PYTHON) tools/gen_fprom.py --verify

check: test fprom-test

clean:
	rm -rf .build tools/__pycache__ tests/__pycache__
