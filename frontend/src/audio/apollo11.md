# Apollo 11 radio cuts

The countdown and liftoff are [Jack King](https://spaceflightnow.com/2015/06/11/jack-king-voice-of-nasa-dies-at-84/) on NASA’s Kennedy Space Center Public Affairs feed (PAO). The source is the [NASA Day 1 highlights reel](https://www.nasa.gov/wp-content/uploads/2015/03/Apollo-11_Day-01-Highlights.mp3), checked against the [mission commentary transcript](https://www.nasa.gov/wp-content/uploads/static/history/alsj/a11/a11transcript_pao.html). The two cuts share one continuous excerpt appended to the bundle. The countdown runs from 109.65 to 126.33 seconds in the reel (123.66 seconds in the bundle). The liftoff call runs from 126.33 to 134.57 seconds (140.34 in the bundle). It waits for hold-down release. Armstrong’s clock acknowledgement overlaps King in real life and plays after him here if the tower is still ahead.

The remaining NASA Mission Control audio comes from [Apollo 11 in Real Time](https://apolloinrealtime.org/11/), restored by Ben Feist and the Apollo in Real Time team with tape speed correction by Jeremy Cooper. The CAPCOM seats are channels 14 and 15. Channel 50 is the Flight Director loop (recorder bank HR2, local channel 20). Captions follow the primary speech, with some overlapping headset traffic omitted.

[Source tape ranges](https://apolloinrealtime.org/11/MOCRviz/data/tape_ranges.csv) and [mission transcript](https://apolloinrealtime.org/11/indexes/utteranceData.csv) were used to locate exchanges. The [NASA landing journal](https://www.nasa.gov/wp-content/uploads/static/history/alsj/a11/a11.landing.html) also documents the descent. These clocks can differ by several seconds.

For each cut the source is `https://media.apolloinrealtime.org/A11/MOCR_audio/{tape}_defluttered_mp3_16/{filename}`. Subtract the tape start from the indicated ground elapsed time to seek. Times are approximate. Each cut has a 20 ms edge fade and peak gain adjustment. The mono MP3 joins them with 250 ms of silence. The 1202 question and answer are two cuts played together. Only offsets **within** this file drive subtitle changes. See radioClips.ts for line timings.

| Cut           | File start (s) | Length (s) | Source filename                     | Source GET   |
| ------------- | -------------: | ---------: | ----------------------------------- | ------------ |
| clock         |              0 |       1.37 | defluttered_A11_T869_HR1U_CH14.mp3  | 000:00:02.05 |
| tower         |           1.62 |        5.5 | defluttered_A11_T869_HR1U_CH14.mp3  | 000:00:09.75 |
| inboard       |           7.37 |        4.8 | defluttered_A11_T869_HR1U_CH14.mp3  | 000:02:14.80 |
| staging       |          12.42 |        3.3 | defluttered_A11_T869_HR1U_CH14.mp3  | 000:02:42.80 |
| skirt         |          15.97 |       5.24 | defluttered_A11_T869_HR1U_CH14.mp3  | 000:03:11.16 |
| escapeTower   |          21.46 |       2.55 | defluttered_A11_T869_HR1U_CH14.mp3  | 000:03:17.15 |
| secondInboard |          24.26 |        5.5 | defluttered_A11_T869_HR1U_CH14.mp3  | 000:07:40.50 |
| orbit         |          30.01 |       4.91 | defluttered_A11_T869_HR1U_CH14.mp3  | 000:12:04.05 |
| tli           |          35.17 |      10.56 | defluttered_A11_T869_HR1U_CH14.mp3  | 002:26:36.34 |
| undock        |          45.98 |       7.05 | defluttered_A11_T884a_HR1U_CH15.mp3 | 100:18:00.55 |
| ignition      |          53.28 |       2.14 | defluttered_A11_T884b_HR1U_CH14.mp3 | 102:33:09.66 |
| radar         |          55.67 |        3.8 | defluttered_A11_T885_HR2U_CH20.mp3  | 102:38:00.78 |
| alarm1202     |          59.72 |        3.5 | defluttered_A11_T884b_HR1U_CH14.mp3 | 102:38:31.40 |
| answer1202    |          63.47 |       8.05 | defluttered_A11_T884b_HR1U_CH14.mp3 | 102:38:49.45 |
| approach      |          71.77 |        2.4 | defluttered_A11_T885_HR2U_CH20.mp3  | 102:41:37.86 |
| go            |          74.42 |        4.3 | defluttered_A11_T884b_HR1U_CH14.mp3 | 102:42:09.90 |
| alarm1201     |          78.97 |        7.2 | defluttered_A11_T884b_HR1U_CH14.mp3 | 102:42:23.70 |
| contact       |          86.42 |       1.45 | defluttered_A11_T884b_HR1U_CH14.mp3 | 102:45:41.00 |
| landed        |          88.12 |      16.34 | defluttered_A11_T884b_HR1U_CH14.mp3 | 102:45:58.46 |
| ascent        |         104.71 |        3.3 | defluttered_A11_T888_HR1U_CH14.mp3  | 124:22:08.50 |
| insertion     |         108.26 |        3.6 | defluttered_A11_T888_HR1U_CH14.mp3  | 124:29:34.25 |
| mains         |         112.11 |       2.55 | defluttered_A11_T651_HR2L_CH20.mp3  | 195:15:26.20 |
| splash        |         114.91 |        8.4 | defluttered_A11_T651_HR2L_CH20.mp3  | 195:18:30.55 |
