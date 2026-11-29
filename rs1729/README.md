# Radiosonde decoders (rs1729)

A copy of `demod/mod/` from https://github.com/rs1729/RS,
commit `89b1ea7f3371d99c630f6734c42014d88e667853` (2026-07-31).

One change from the original, in `rs41mod.c` (search for "sondeshow:"): JSON is output also when
the GPS has no valid time/position (sonde indoors, before a fix), with an extra field
`"nofix": true`. The original outputs nothing in that case. Apply it again when updating.

License: GPL-3.0 (see `LICENSE`). sondeshow runs them as separate programs
and feeds them IQ through a pipe, so their code is not linked into `sondeshow`.

| Program        | Sondes                        |
|----------------|-------------------------------|
| `rs41mod`      | Vaisala RS41 (SG, SGP, SGM)   |
| `m10m20mod`    | Meteomodem M10, M20           |
| `dfm09mod`     | Graw DFM-06/09/17             |
| `imet54mod`    | Intermet iMet-54              |
| `lms6Xmod`     | Lockheed Martin LMS6-403      |
| `meisei100mod` | Meisei iMS-100, RS-11G        |
| `mp3h1mod`     | Meteo-Radiy MRZ-H1            |
| `mts01mod`     | Meteosis MTS01                |
| `cf06ht03mod`  | Changfeng CF-06, HT03G        |

`dft_detect.c` is from `scan/` in the same repository (same commit, unchanged): it detects the
sonde type from the frame header. sondeshow uses it in "auto" mode.

Updating: copy the same files from `demod/mod/` again, change the commit above
and apply the change in `rs41mod.c` again.
