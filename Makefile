# telescope3ds.3dsx (Homebrew Launcher) and telescope3ds.cia (HOME menu): the app, with the sysmodule inside
.PHONY: all clean

all:
	@$(MAKE) --no-print-directory -C app cia
	@cp app/telescope3ds.3dsx app/telescope3ds.cia .

clean:
	@$(MAKE) --no-print-directory -C app clean
	@$(MAKE) --no-print-directory -C module clean
	@rm -f telescope3ds.3dsx telescope3ds.cia
