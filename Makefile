# telescope3ds.3dsx: the app, with the sysmodule inside
.PHONY: all clean

all:
	@$(MAKE) --no-print-directory -C app
	@cp app/telescope3ds.3dsx .

clean:
	@$(MAKE) --no-print-directory -C app clean
	@$(MAKE) --no-print-directory -C module clean
	@rm -f telescope3ds.3dsx
