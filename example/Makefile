.PHONY: all debug release clean

DIRS := btreeconv decomp exact float mplanner vis

all: release

debug:
	@set -e; for dir in $(DIRS); do $(MAKE) debug -C $$dir; done

release:
	@set -e; for dir in $(DIRS); do $(MAKE) release -C $$dir; done

clean:
	@set -e; for dir in $(DIRS); do $(MAKE) clean -C $$dir; done
