# bldc (the VESC firmware): the files the firmware compiles

Copied unmodified from https://github.com/vedderb/bldc at commit
`e9e46af990ff2809c862c56f9c226d2be9fb1fcb`, under the GNU General Public License v3 or later
(`../../LICENSE`):

| File | What it is |
|---|---|
| `imu/ahrs.c`, `imu/ahrs.h` | The attitude filter (Mahony / Madgwick, by SOH Madgwick, adapted by Benjamin Vedder) |
| `util/digital_filter.c`, `util/digital_filter.h` | The biquad filters |
| `util/ema.h`, `util/utils_math.h` | Helpers `ahrs.c` includes |

Only these six are needed, so they're here rather than the whole repository (about 100 MB). To
update them, copy the same files from a newer bldc commit and change the commit above.
