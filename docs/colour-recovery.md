# Colour recovery through fades

Set OPENVRX_COLOR_TRIAL before opening the decoder. Each mode includes
the changes in the preceding mode.

| Value | Behaviour |
| --- | --- |
| 0 | Original PLL, automatic gain and colour killer |
| 1 | Predict through isolated phase errors and reset on the fourth consecutive large error. |
| 2 | Use hysteresis during fades and decay after eight unusable active bursts. |
| 3 (default) | Limit chroma bandwidth to 550 kHz below 90% colour level. |
