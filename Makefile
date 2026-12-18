.PHONY: all dep debug release clean plugin test example

all: release

dep:
	$(MAKE) -C deps

debug: dep
	$(CURDIR)/scripts/make_debug.sh
	$(MAKE) -C example/vis debug

release: dep
	$(CURDIR)/scripts/make_release.sh
	$(MAKE) -C example/vis release

clean:
	$(CURDIR)/scripts/make_clean.sh
	$(MAKE) -C example/vis clean

plugin:
	$(MAKE) -C plugin

test:
	ctest --test-dir .build --output-on-failure

example:
	$(MAKE) -C example/vis
