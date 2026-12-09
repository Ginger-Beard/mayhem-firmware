RFI HUNT - SD CARD FILES AND HOW THE APP WORKS
==============================================

RFI Hunt finds radio interference: a power-line spark, a bad LED driver, a
charger, a solar inverter. It measures the level of one target frequency,
tells you which way it gets stronger, and helps you name the type of source.

It needs a HackRF Pro. It runs on two baseband images of Signature Detect:
its fox hunt meter (Hunt, Characterise, Bearings) and its detection image's
sweep (Survey, Characterise's Comb and Verify sweeps); it switches between them by itself,
a fraction of a second each time, and keeps its tables across. On any
other board the app opens and shows "Requires HackRF Pro".

Opened from Signature Detect (build 23: a detection's "RFI Hunt" button, the
INTERFERENCE class's findings and any rule with open=rfihunt) it starts on
the detection's frequency, with the narrowest of its bandwidths that holds
the detection's width; it saves both (rx_frequency, bw) when it closes, as
when you tune it. Back from RFI Hunt returns to Signature Detect on that
detection, its list kept (/SIGDET/README.TXT, OPEN IN APP); Home goes home.
RFI Hunt's own AM hand-off to the Audio app works as before from there.

/RFIHUNT/HINTS.TXT        class hints: types of device and how to confirm them
/RFIHUNT/RFI_<date><time>.KML and .GPX
                          exports of the track, bearings, fix, estimate, marks
/LOGS/RFIHUNT_<date><time>.CSV
                          the log, a new file each time the app starts with
                          Log ticked
/SETTINGS/rx_rfi_hunt.ini the app's settings, including the stored reference
                          fold (Set A on the Characterise screen)
/SETTINGS/position.ini    the position shared by all apps; on Bearings it is
                          the origin when there is no GPS

Nothing is uploaded anywhere. Everything stays on the SD card. The app never
switches the antenna bias power; it is yours to switch.


ONE TARGET, FIVE SCREENS
------------------------
The target is one frequency plus one meter bandwidth (890, 220, 55 or 14 kHz).
All five screens share it, so what you pick on one is what the next one uses.

Hunt        the main screen: level bar, history graph, tone, gain, guidance.
Characterise  what is the target? Mains hum, fold scope, bursts, comb, Verify,
              hints.
Survey      a swept spectrum with a noise floor; pick an emission as target.
Bearings    save compass bearings, or turn on the spot; least squares fix.
Log         log state, marks, KML / GPX export, setup values.


HUNT
----
The level is gain-compensated: it is shown in dB relative to the gain at app
start (the "ref" on the status line). Because of that the history stays
continuous when the gain steps up or down while you walk toward the source.

RANGE digit  the gain removed so far, in steps of about 8 dB.
Gain field   man, down or auto. Man keeps your gains. Down only steps down.
             Auto also steps back up after 5 s of quiet. It never turns the
             RF amp on. The steps: RF amp off, then the LNA one real step at
             a time, then VGA by 6 dB.
LNA steps    the LNA field takes 0..40 in steps of 8 on every board. On the
             HackRF One each step is 8 dB. On the HackRF Pro the LNA has three
             settings: 0 and 8 give 0 dB, 16 and 24 about 17 dB, 32 and 40
             about 33 dB (build 26: the gain ladder, the level correction,
             the RANGE digit and Verify use those real gains; the ladder steps
             32 -> 16 -> 0 there). A fresh install starts at LNA 32 on the
             Pro, 24 on the One (amp off, VGA 20).
Tone         pitch (300 Hz at the base, 9 dB per octave, so equal dB steps are
             equal musical intervals) or Geiger clicks, or off.
Sq           squelch: the tone is silent below this level.
Det          detector: peak or mean.
History      tap the graph to switch between 20 s and 4 min.
Pk0          resets the peak hold.
AM           hands over to the stock Audio app at the target in AM, DSB 9k
             (always AM: interference is heard as its envelope, the buzz or
             the ticks, which SSB or FM would hide). RFI Hunt closes (STOP
             why=listen); Back from the Audio app opens it again on the
             target, Home goes home. The Audio app keeps its own settings
             (/SETTINGS/rx_audio.ini): the hand-off leaves its frequency,
             step (1 kHz), modulation (AM) and AM filter (DSB 9k) there, as
             the stock Looking Glass hand-off leaves the first three.
Band plan    below 30 MHz the status line starts with what the HF band plan
             has the target's segment for ("40m ham phone", "31m broadcast";
             the M4 load is left out then): a hint about the band, not about
             the source. The table is /FREQMAN/HF_SEGMENTS.TXT, shared with
             Sig Detect (format, sources and limits: /SIGDET/README.TXT, HF
             BAND PLAN); without it, no label.

Cue beeps:
  double high beep   the gain stepped down
  low beep           the gain stepped up
  triple beep        overload: add an attenuator ahead of the HackRF
  high-low           the tone re-ranged (the pitch window moved two octaves)


GPS AND COMPASS
---------------
Position and heading come from the ESP32 add-on module when it is fitted. The
app looks for it while running (nothing to switch on) and polls it once a
second. The Pos / Hdg line shows the state. Position: "GPS 7 sat" with a fix
(the age is added when the fix is 3 s old or more: "GPS 7 sat 5s"), "GPS no
fix" (the GPS talks but has no fix), "MDK, no GPS" (the module answers but
reports no GPS), "MDK error" (the module fails to answer) or "no GPS" (no
module). Heading: "cmp 123" (degrees), "cmp ?" (a compass but no reading) or
"no cmp". The module may only give a new fix every few seconds.

Without a GPS there is no guidance and no estimate. The Bearings screen then
uses metres east / north that you type.

"Go this way" needs your track to span the "Move before guide" distance
(default 15 m, Log > Setup) before it says anything. GPS wanders a few metres
even when you stand still, and this rejects that.

The estimate is a path-loss grid search (exponent n from Log > Setup, default
2.5). It shows a +- radius, the approximate 95 % region. " L?" at the end of
the second guidance line (after "n=2.5" and an "E" when the best cell is on
the grid edge) means the walk was along one line, so the mirror position on
the other side of the line is equally likely: walk across the line to settle
it.


CHARACTERISE
------------
Hum ladder   bars for harmonics 1 to 12 of the mains frequency of your region
             (bright) and of the other one (dim), in dB over their reference
             bins, over windows of about 1 s.
Verdict      the line under the ladder: none, line (at the mains frequency),
             or gate (bursts at twice the mains frequency, even harmonics).
Fold scope   one mains cycle in 64 phase bins, averaged over the windows. The
             number of peaks per cycle is shown with its contrast.
Set A        keeps the current fold as the reference signature (saved in the
             settings file). Clr A drops it. While A is stored the scope
             draws it over the live fold and shows the A/B match in %, the
             circular correlation at the best lag.
Mains        the mains frequency estimate, and the burst period, width and
             duty from the meter's pulse timing (one block is 0.256 ms),
             shown only for a regular, current train: the latest burst gap
             agreed with the median within 20 % for 4 new bursts in a row;
             cleared when no burst comes within 3 periods (0.25-5 s), on
             retune and bandwidth change. "No burst train (irregular)":
             bursts at random gaps (noise blips, arcing). Only a shown period
             counts for or against a hint.
Comb         press Comb to measure the comb of regularly spaced lines around
             the target (a switching supply, an inverter, a charger, a
             clocked network). A run takes about 9 s: 8 snapshots, each a
             fine sweep (400 kHz wide, points 1.25 kHz apart) and a coarse one
             (2 MHz, 6.27 kHz apart) centred on the target. The hum ladder and
             fold pause meanwhile. The button reads Stop during the run: press
             it to end the run early (a result needs 2 snapshots or more). The
             row says "Comb: press Comb to measure" before a run and "Comb:
             sweeping 3/8" during one ("Comb: no sweep, try again" when no
             sweep arrives). The result shows the spacing, the lines on the
             grid and the drift (the line's drift when it moved more than half
             a point, else the spacing's):
               Comb 61.03k 33ln stable     a steady comb (crystal clocked)
               Comb 40.04k 50ln drift 14.00k  the line nearest the target
                                              moved 14 kHz during the run
               No comb found (8 snapshots)
             Green: confidence 60 % or more, yellow 30 % or more (teeth, how
             well they fill the grid, their level, and the share of snapshots
             that found the comb; the number is in the log). The spacing it
             can see: about 10 to 400 kHz (6 teeth or more filling 70 % of
             their grid, at most a fifth of the sweep apart; under 10 kHz only
             the 40 strongest teeth count). "Stable" needs the line followed
             in 3 snapshots and within half a point (0.6 kHz fine, 3.1 kHz
             coarse) and the spacing within its precision. A dithered supply
             smears its lines into humps and may not measure as a comb. The
             comb search is Signature Detect's (its interference scan).
Verify       a short sequence that guards against false emitters: two narrow
             sweeps with the target at different places in the tuned slice
             (the LO shift), then one real LNA step on the meter (8 dB on the
             HackRF One, 16-17 dB between the Pro's settings; down, or up
             when the LNA gives 0 dB; restored afterwards; the row shows
             the LNA in force, "Verify: gain step 2 LNA 16"). A real signal keeps
             its frequency and level when the LO moves ("stays: real") and
             follows the LNA step one for one ("1.0x: follows gain: real").
             About 3x means intermodulation in the front end ("3x: front-end
             IM"), about 0x a spur made after the LNA (clock lines, the ADC;
             "no move: internal"). A signal that moves with the LO reads
             "LO: moves: receiver". Under 6 dB over the floor in either of
             the two sweeps there is no verdict ("too weak to judge"), for
             the LO shift and for the gain step (which takes its level over
             the floor from those sweeps; without them it gives none either).
             Clipping during the test makes it
             invalid ("clipped: invalid"): use less gain.
Hints        the best class from /RFIHUNT/HINTS.TXT for what has been
             measured so far ("Hint: <label>", "(legit)" added for a service
             that is probably legitimate), with its confirm step below. The
             runner-up is added as "or <label>" when the confirm step fits
             on one line. A class shows only
             once everything its line names has been measured and matches,
             and never outside its band. Classes with a comb spacing need a
             finished Comb run whose spacing falls in their range; a run that
             finds no comb, or one out of range, keeps them out; a comb
             found with under 30 % confidence (painted white) counts neither
             way. hum=none (no mains hum) is weak evidence: 1 point, never a
             class on its own. Ordinary Wi-Fi / Bluetooth traffic at 2400 to
             2483.5 MHz and Wi-Fi at 5150 to 5895 MHz (bursty, no hum) have
             their own lines, marked legit, before USB 3.0. On equal scores
             a comb range at most half as wide as the other shows first,
             else the earlier line. A hint is not a verdict: do the confirm
             step. Each change of the offer is a HINT row in the log.

The mains region (60 Hz or 50 Hz) is set on the Characterise screen and in
Log > Setup. It decides which harmonic ladder is bright, the fold period, and
which lines of HINTS.TXT apply.


SURVEY
------
Set the range (start and end). The app sweeps it and shows live, max-hold and
min-hold traces, the noise floor, and the emissions over it.

Floor        FCME at 1 % or 0.1 %, or the ITU 80 % method.
Emission     a run of points over the threshold in at least 1 sweep in 20,
             and at least twice. Judged on max-hold.
INT          marked when max - min is 10 dB or more: an intermittent source.
Occ          occupancy in %: how often the point was over the threshold.
Width        in kHz, or in MHz from 10 MHz up (18.2M).
Frequency    a row keeps the point it shows while that point is inside its
             emission; it moves only to a peak 3 dB stronger, or when the
             emission drifts away. Two emissions that merge keep both rows.
Grey row     an emission not found in the last sweep: its last values and how
             long ago (s, m, h). The age always shows; INT is left out when
             the line has no room for both.
Target       picks the selected emission as the target, with the narrowest
             meter bandwidth that still holds it. The Hunt view takes over.

Wheel to choose an emission, then press the wheel or tap it.


BEARINGS
--------
Point a directional antenna at the strongest level and press the wheel on Hdg
(or press Save) to save the bearing.

Heading      the module's compass plus the declination from Log > Setup when
             it has a compass and the wheel has not been touched; else the
             wheel.
Position     the GPS fix; without one, metres E / N typed with the wheel from
             the origin (position.ini if present, else the first bearing).
Turn         press Turn, turn once clockwise at an even pace, press Stop. The
             levels against heading are drawn on a polar plot and the
             estimated bearing goes into the heading field.
Fix          from 2 to 10 bearings: a least squares crossing with outlier
             rejection, drawn with the lines. The spread figure is the rms
             miss distance (m) of the bearings that were used.


LOG
---
The Log box on the main view starts a CSV log. Format 2, the same 14 columns
as Signature Detect:

  uptime_ms,time,event,src,id,label,kind,freq_khz,bw_khz,level,unit,lat,lon,
  detail

src is M (measurement), S (survey), G (GPS) or U (you). The detail column is
key=value pairs separated by ';'. Events:

  START     log opened: app, fw (version), build (the app's compile date and
            time: builds with one version string differ here), gain, ref
            gain, region, detector, addon (absent | present | failing: the
            ESP32 module), gps (fix | nofix | none), compass (ok | nohdg: a
            compass that gives no heading | none)
  STOP      the log closed: rows (this file's rows, the STOP row included,
            the header line not counted), lost, why (exit | log_off |
            listen: the AM hand-off to the Audio app)
  ADDON     the ESP32 add-on changed: addon, gps, compass as in START
  LVL       once a second: the strongest level, gain, range, trend, M4 load
  GAIN      the gain ladder stepped (amp, lna, vga, range) or saturated
  TUNE      the target changed
  EST       location estimate: x, y, r95 radius, sigma, samples, edge, line
  HUM       hum verdict: gate, line or none, harmonics, best dB, clip count
  FOLD_REF  a reference fold was stored: peaks and contrast
  VERIFY    gain-step and LO-shift verdicts, ratio, SNR (the weaker of the
            two LO sweeps; empty when they did not run), clip, d_gain_db
            (the LNA step's real gain change: -8 / +8 on the HackRF One,
            -16, -17 or +17 on the Pro; build 26)
  COMB      a finished (or stopped) Comb run: kind comb, pcomb (lines not on
            in every sweep) or none; level = mean tooth over the floor (dB);
            spacing_hz, lines, conf (0-100), drift (stable, drifts or
            unknown), drift_sp_hz and drift_line_hz (max - min during the
            run), tol_hz (spacing precision), res_hz (point spacing),
            tooth_khz (the line followed), snaps, found, secs
  EMIS      a Survey emission picked: freq_khz / bw_khz are the emission's
            own (its peak and width; the target moves there after the row);
            SNR, width, occupancy, swing
  HINT      the hint offered on the Characterise screen changed: label = the
            best class (empty: none any more), kind legit | fault | none;
            score, used (the class's features that matched: band, hum or
            no_hum, peaks, period, width, duty, comb, cdrift), or / or_score
            / or_used (the runner-up), and what was measured: hum, peaks,
            period_ms, width_ms, comb_hz, comb_conf
  BRG       a bearing saved: bearing, x, y, position and heading source
  FIX       the bearing fix: x, y, rms, bearings used
  POLAR     a Turn result: best, peak, width, front / back, peak over median
  MARK      a note, with the level at the time
  EXPORT    a KML or GPX file was written

Marks: on Log choose breaker off / on, device off / on or here, a number, and
press Mark; or Note to type your own (23 characters). Marks go into the log, a
tick in the history graph, and the export. Use them for the breaker test: mark
each breaker you switch and watch the level.

Exports: the Export KML and Export GPX buttons write
/RFIHUNT/RFI_<date><time>.KML or .GPX. They need a position origin (a GPS
fix, or position.ini).
  KML  bearings (a point with bearing and level, plus a 500 m line along the
       bearing), the bearing fix, the level estimate, the marks and the track.
       The track is a line of positions only: no levels.
  GPX  the same points as waypoints (no bearing lines), and the track as
       track points that each carry the level in dB.
Marks are exported only when they have a position.

Setup values: Move before guide (m), path-loss exponent, declination, mains
region, and the Trend beeps box.


LIMITS
------
The levels are uncalibrated (dBFS based): use them to compare, not as dBm or
field strength. The hint thresholds are untuned, from documents only. The GPS
module may only deliver a fix every few seconds, so a fast walk gives a thin
track. Nothing is uploaded anywhere. The app never switches antenna bias
power.
