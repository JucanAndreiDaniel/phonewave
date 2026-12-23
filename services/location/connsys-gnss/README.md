# connsys-gnss

The engine of the GNSS receiver in MediaTek's connectivity subsystem, where
the kernel gives it as a GNSS device of type `MTK`: the Redmi 9A (`dandelion`,
MT6765). The receiver only measures; stock Android's `mnld` finds the
position. This does it instead, with GPS alone.

`dmail` runs it while anyone wants location and gives its fixes to
`Location1` and GeoClue. It prints a line for each satellite it hears, then
one for the epoch, once a second:

    sat NUMBER CN0 ELEVATION AZIMUTH USED
    searching
    fix UNIX_MS LAT LON HEIGHT ERROR HEIGHT_ERROR SPEED SPEED_ERROR HEADING USED

## What it needs

- The receiver's firmware, which it cuts out of the phone's own
  `vendor/lib/libmnl.so` (`--library`; `/run/stock-firmware/vendor` by
  default). It knows one version, by its checksum.
- The orbits of the satellites: today's file of the IGS network, fetched with
  curl when online, or the satellites' own messages, which take a minute or two.

`--state DIR` keeps that file and what it learned about the crystal. It never
writes a position to the disk.

## Tests

`connsys-gnss --replay LOG --rinex FILE` runs over the messages of an earlier
session. On 2026-12-23, by a window: first fix 26 s after the start, 6 to 10
satellites, half of the fixes within 5 m of their middle and all within 13 m.
Without the file of orbits the same session gave its first fix after 92 s.

## Origin

The protocol and the method come from
[opengps-mtk](https://github.com/pminervini/opengps-mtk) for the MT6755
(GPL-2.0-or-later), rewritten in Rust for this chip. Hence its licence, and
hence a program of its own beside `dmail` (MIT).
