ROOTDIR := $(shell pwd)
SRCDIR := $(ROOTDIR)/source
PROJECTS := $(SRCDIR)/projects
PKG_NAME = mx-code
MAX_VERSIONS := 8 9
BUILD ?= build
PYTEST ?= $(shell command -v pytest >/dev/null 2>&1 && echo pytest || echo "uv run --with pytest pytest")

.PHONY: all build test grammar link setup update-submodules clean

all: build

build:
	@cmake -S . -B $(BUILD) -DCMAKE_BUILD_TYPE=Release && cmake --build $(BUILD) --config Release

test: build
	@cd $(BUILD) && ctest -C Release --output-on-failure
	@$(PYTEST) -q scripts/tests

# Regenerates the TsSyntax test grammar (needs the tree-sitter CLI).
grammar:
	@cd source/projects/mxcode/tests/grammar && tree-sitter generate --abi 15

link:
	@for MAX_VERSION in $(MAX_VERSIONS); do \
		MAX_DIR="Max $${MAX_VERSION}" ; \
		PACKAGES="$(HOME)/Documents/$${MAX_DIR}/Packages" ; \
		PACKAGE="$${PACKAGES}/$(PKG_NAME)" ; \
		if [ -d "$${PACKAGES}" ]; then \
			echo "symlinking to $${PACKAGE}" ; \
			if ! [ -L "$${PACKAGE}" ]; then \
				ln -s "$(ROOTDIR)" "$${PACKAGE}" ; \
				echo "... symlink created" ; \
			else \
				echo "... symlink already exists" ; \
			fi \
		fi \
	done

setup: update-submodules link

update-submodules:
	@git submodule init && \
		git submodule update

clean:
	@rm -rf $(BUILD)
