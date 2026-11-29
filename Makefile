# SPDX-License-Identifier: GPL-3.0-or-later
DEC := rs41mod m10m20mod dfm09mod imet54mod lms6Xmod meisei100mod mp3h1mod mts01mod cf06ht03mod
DECBIN := $(addprefix rs1729/,$(DEC)) rs1729/dft_detect
ECC := rs41mod lms6Xmod meisei100mod cf06ht03mod
OPTIM = -O3 -march=native -ffast-math

all: sondeshow $(DECBIN)

# -fno-finite-math-only: -ffast-math would otherwise remove the NaN checks (isfinite), and sondeshow needs them
# (a rotator answering "nan", input numbers from the web interface and from JSON)
SRC := sondeshow.c sonde.c upload.c scan.c json.c rot.c aprs.c
sondeshow: $(SRC) sonde.h upload.h scan.h json.h rot.h aprs.h version.h index.html
	gcc -O2 $(OPTIM) -fno-finite-math-only -Wall -o $@ $(SRC) -Wl,--format=binary -Wl,index.html -Wl,--format=default \
	    -Wl,-z,noexecstack -lrtlsdr -lpthread -lm

# the rs1729 decoders (see rs1729/README.md)
rs1729/demod_mod.o: rs1729/demod_mod.c rs1729/demod_mod.h
	gcc -Ofast $(OPTIM) -w -c -o $@ $<
rs1729/bch_ecc_mod.o: rs1729/bch_ecc_mod.c rs1729/bch_ecc_mod.h
	gcc -O3 $(OPTIM) -w -c -o $@ $<
rs1729/dft_detect: rs1729/dft_detect.c
	gcc -O3 $(OPTIM) -w -o $@ $< -lm
rs1729/%: rs1729/%.c rs1729/demod_mod.o rs1729/bch_ecc_mod.o
	gcc -O3 $(OPTIM) -w -o $@ $< rs1729/demod_mod.o $(if $(filter $*,$(ECC)),rs1729/bch_ecc_mod.o) -lm

clean:
	rm -f sondeshow $(DECBIN) rs1729/*.o

# systemd service: sondeshow runs from this folder (sondeshow.conf and rs1729/ are looked up next to the executable),
# starts at boot and is restarted if it crashes. Installed with: sudo make install
# (the user is the one who ran sudo; another one: sudo make install SDRUSER=name)
SDRUSER ?= $(or $(SUDO_USER),$(USER))
UNIT := $(DESTDIR)/etc/systemd/system/sondeshow.service
install: all
	sed -e 's|@DIR@|$(CURDIR)|g' -e 's|@USER@|$(SDRUSER)|g' sondeshow.service.in > sondeshow.service
	install -D -m 644 sondeshow.service $(UNIT)
	rm -f sondeshow.service
	@if [ -z "$(DESTDIR)" ]; then systemctl daemon-reload && systemctl enable sondeshow && systemctl restart sondeshow; \
	    echo "done; logs: journalctl -u sondeshow -f"; fi

uninstall:
	-@[ -n "$(DESTDIR)" ] || systemctl disable --now sondeshow
	rm -f $(UNIT)
	-@[ -n "$(DESTDIR)" ] || systemctl daemon-reload

.PHONY: all clean install uninstall
