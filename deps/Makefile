DIRS := cmocka qhull

all: build

build:
	@set -e; for dir in $(DIRS); do $(MAKE) -C $$dir; done

clean:
	@set -e; for dir in $(DIRS); do $(MAKE) clean -C $$dir; done
