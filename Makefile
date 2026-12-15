.PHONY: all dep debug release clean plugin test example

all: release

dep:
	$(MAKE) -C deps

debug: dep
	$(CURDIR)/scripts/make_debug.sh
	$(MAKE) -C test debug
	$(MAKE) -C example debug

release: dep
	$(CURDIR)/scripts/make_release.sh
	$(MAKE) -C test release
	$(MAKE) -C example release

clean:
	$(CURDIR)/scripts/make_clean.sh
	$(MAKE) -C test clean
	$(MAKE) -C example clean

plugin:
	$(MAKE) -C plugin

test:
	$(MAKE) -C test

example:
	$(MAKE) -C example
