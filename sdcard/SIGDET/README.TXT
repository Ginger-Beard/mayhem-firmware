SIGNATURE DETECT - SD CARD FILES
================================
(The app was called Drone Detect before 2026-11-12; its folder was /DRONEDET and
its logs DRONEDET_*.CSV. For one release it still READS classes and PATTERNS.TXT
from /DRONEDET when /SIGDET/SIGS is missing, and never writes there. Settings
are read from SETTINGS/rx_drone_detect.ini on the first start (when
rx_sig_detect.ini does not exist yet) and saved to rx_sig_detect.ini; the old
file is left as it is.
The Receive menu and the title bar show the short form "Sig Detect": the title
bar fits 14 characters at most.)

/SIGDET/PATTERNS.TXT   extra pattern scan entries for the built-in Drones class
/SIGDET/SIGS/*.TXT     signature classes, one file per class (the "Sig" wheel)
/SIGDET/PIVOT.INI      while an app a detection opened in is away: that app's
                         settings file as it was before (see OPEN IN APP);
                         put back and deleted at the next start
/LOGS/SIGDET_<date><time>.CSV   the log, a new file each time the app starts
                         with Log ticked (and a new part, _1, _2 ..., past 16 MB
                         or after a write error)
/SETTINGS/position.ini   the position shared by all apps (Setup Load / Save)
/FREQMAN/HF_SEGMENTS.TXT the HF band plan labels (see HF BAND PLAN), shared
                         with RFI Hunt


SIGNATURE CLASSES (/SIGDET/SIGS)
----------------------------------
The "Sig" field on the main view (turn the wheel) picks the class:
"Drones" is built in (every drone detector, as set in Setup > "Drones
class..."; works without an SD card), then one entry per .TXT file in
/SIGDET/SIGS, named after the file (up to 15 characters, of which the wheel
shows the first 12, cut without a mark: keep those unique; up to 32 files, in
the card's directory order, usually the order they were copied: files past
the 32nd are not listed and the status line says so, "SIGS +<N> unlisted"
(yellow), and the CLASS log row adds unlisted=<N>; DRONES.TXT only documents
the built-in class and is not listed). The choice is saved by name. The class changes once the wheel has rested for 1 s (each change
drops every entry of the old class and writes a CLASS row; see RX below for
the rows), so turning past classes changes nothing.

A class file decides which receivers run: BLE dwells when it has BLE rules,
pattern dwells with PAT rules, energy sweeps of the bands its BAND and NB rules
need, Wi-Fi Remote ID / DJI DroneID dwells only with an RX line. Setup's
"Drones class..." page (receivers, bands, EU 868) applies to the Drones class
only; its ESP32 feed lists drones in a class with RX,rid, its "2.4G hop" box
counts in a class with RX,rfcls. The rest of Setup (beeps, USB JSON, manual
position) applies to every class. Remote ID is still decoded in every BLE
dwell.

One rule per line: a type word, then comma separated key=value fields. '#'
starts a comment line. Lines up to 200 characters, 300 lines. A bad line is
skipped; the status line shows "SIG ln<N>?" (yellow) and the Debug view why
(the Debug view is in test builds only, cmake -DEXTAPP_DEBUG=ON).
Every rule may carry valid=real|standin|doc: how it was validated (real: seen
in our own recordings; standin: tested with a bench stand-in; doc: from
documents only). It is shown in the detail view and logged.
NB, BLE, FSK, ZW and SCAN lines may carry open=<app>: the app a detection of
the rule opens in from its Detection view (see OPEN IN APP). Firmware before
build 23 rejects a line with open= ("unknown key").

BLE  Bluetooth LE advert rule (up to 20 per class). The first matching rule wins.
     label=   name shown and logged, up to 19 characters (the list shows 16)
     kind=    tracker light beacon phone audio sensor home mesh meter radio
              noise drone sat other
     cid=     manufacturer data company ID, 4 hex digits (004C = Apple)
     uuid=    16 bit service UUID (in a UUID list or as service data), 4 hex
     sdata=   16 bit service data UUID, 4 hex
     mfr=     pattern on the manufacturer data after the company ID
     sd=      pattern on the service data after the UUID (with sdata=)
     name=    prefix of the advertised name, 1-8 characters
     not=     one or two patterns, '/' separated, that exclude the advert
              (same field as mfr= / sd=)
     minlen=  that field has at least this many bytes
     addr=    public | random
     beep=    1 = beep when found (with "Beep on detection" in Setup)
     open=    the app the detection opens in (see OPEN IN APP)
     Pattern: up to 8 bytes as hex, '?' = any nibble, optional &MASK
     (sd=40&FE matches 40 and 41). At least one of cid / uuid / sdata / name.
     Example: BLE,label=Samsung SmartTag,kind=tracker,sdata=FD5A,valid=real

NB   narrowband energy rule (up to 10 per class), from the energy sweep.
     Always LOW confidence (shown with '?'): "energy at this frequency with
     this timing", nothing about the protocol.
     label=   up to 19 characters (the list shows 15 plus the '?')
     f=       centre, MHz, up to 3 decimals, 0.1 MHz and up (required)
     bw=      expected width, kHz (required)
     db=      dB over the noise floor needed (default 8), in 2 looks at least
     duty=    lo-hi, % of the dwell's looks with energy
     burst=   lo-hi, ms of one whole burst inside the dwell
     period=  lo-hi, ms from one burst start to the next (2 starts in a dwell)
     min=     ms, 0-250 (default 0 = off): energy must hold in consecutive
              looks for at least this long within one dwell. k looks in a
              row count as k-1 look times (one look alone proves nothing;
              where one look takes longer than min=, two in a row do); a run
              over every look of the dwell always counts; a run cut by the
              dwell's start or end counts by its part inside (a later dwell
              catches the rest). Must be under the band's dwell, else the
              line is rejected ("min: over the dwell"). For signals that are
              long by nature (voice channels, APRS packets): the shipped
              voice / APRS / ACARS / DSC / satellite FM rules use min=50,
              which one-look blips never meet; WWV, FT8 and the sonde
              carrier min=200 (a carrier fills the dwell). Leave it off for
              short bursts (AIS ~27 ms, VDL2, meters, sensors, CW beacons)
     band=    band to measure in (default: the class's bands, then the first
              built-in band that holds f)
     dwells=  dwells with a hit (each within 60 s of the last) before it is
              listed, 1..9 (default 2: one dwell's Wi-Fi or BLE burst is not
              enough); once listed, every hit keeps it
     listen=  the Audio app mode Listen opens for this rule (see LISTEN):
              am (DSB 9k), am/6k, usb, lsb, cw, nfm (16k), nfm/8k5, nfm/11k,
              nfm/12k5, wfm (200k), wfm/180k, wfm/80k. Leave it off when the
              mode is not certain. The shipped files set it on airband voice
              and ACARS (am), NOAA weather and marine VHF (nfm), the 2 m /
              70 cm calling and APRS spots and the ISS (nfm), FRS/GMRS
              (nfm/12k5), WWV (am) and the FT8 spots (usb)
     open=    the app the detection opens in (see OPEN IN APP); with
              listen= and no open= the detection opens in the Audio app
     peak=    dB, 3..40 (default off): in each look the strongest point of
              the width must also be this much over both points at f - bw
              and f + bw (where the points are too coarse, the nearest
              point outside the width; a band's end point is not
              compared). A carrier or a station is a peak; a neighbour's
              skirt, a digital block or a rise of the noise is not
     step=, to=  a channel plan, the "raster rule": the rule holds at every
              channel f, f + step, f + 2 step ... up to to= (MHz, on the
              step), each channel tested on its own with the rule's keys
              (db, duty, min, peak, dwells) and listed as its own detection,
              the label followed by the channel ("FM 99.9?", "AM 1130?":
              kHz below 30 MHz, MHz above). step in kHz, 1..10000; up to
              256 channels in a rule and in a class; burst= and period= are
              not allowed with it. Set bw to about half the step, so peak=
              compares with the midpoints between channels. The whole plan
              must lie in one band (else "no band holds f-to"). A channel
              not yet listed joins only while fewer than 10 entries are
              listed (the strongest first) and never pushes another
              detection out; the detail view says how many channels of the
              rule were on in its last dwell ("ch on 23/50"). Memory: 8
              bytes a channel in the RAM a map uses: opening a map starts
              the channels' counts again (listed ones stay and refresh at
              their next hit)
     verify=  mod: check a listed row once (HackRF Pro). The app parks on the
              row for 300 ms (the Fox Hunt's image; at most one park every
              5 s and about 10 % of the time, the row heard most recently
              first, within 10 s of its hit) and tests whether the energy is
              modulated, or a bare line (a receiver spur, a comb tooth, an
              idle carrier), a line gated on a fixed period (a comb keyed by
              a Wi-Fi beacon), a line frequency-modulated by mains hum,
              several steady lines, or clicks. Rows from comb lines and
              spurs are what it removes; it says nothing about the protocol.
              A rule wider than 25 kHz is parked on its strongest point.
              The row shows: "LRPT 137.1?" not checked yet, or nothing was
              on during its park (checked again at its next hit after 30 s,
              then 2 min; after 3 such parks no more); "LRPT 137.1" checked,
              modulated; "LRPT 137.1~" checked, failed (vfail=mark). The
              detail view says what the park found ("Check failed: a bare
              line", "Checked: modulated, 12 dB", "bursts every 102 ms",
              "Check: not on during 2 parks"). A verdict holds 10 min, then
              the next hit checks it again; a gain change during a park
              voids it. Log: one VFY row per park (verdict, the features it
              decided on, park and total ms, the M4's load) and vfy= on the
              rule's SIG_NEW / SIG_DROP rows.
     vfail=   what a failed check does: mark (default) the row stays, shown
              "~"; drop the row goes (a grey row, DROP why=verify) and is not
              listed again for 10 min; keep logged only (the row keeps its
              "?"). AM voice and AM broadcast read as a bare carrier in most
              parks (their sidebands carry a few % of the power), so a rule
              with listen=am, am/6k, usb, lsb or cw never drops: drop is
              taken as mark. Do not put verify= on voice channels (an idle
              FM carrier between overs is a bare line), CW or FT8 (one tone
              at a time is a line), or pulse trains such as ADS-B.
              Example: NB,label=LRPT 137.1 Meteor,kind=sat,f=137.100,bw=130,db=6,duty=50-100,verify=mod,vfail=drop
     With a ZW line, an NB rule within 100 kHz (plus half its bw) of the ZW
     frequency is the Z-Wave energy fallback: it lists only while a Z-Wave
     network has been decoded in the last 10 min.
     Resolution: points are 81 kHz apart at 915 MHz, 276 kHz at 2.4 GHz,
     ~970 kHz at 5 GHz, (hi-lo)/(points-1) in a custom band; one look of the
     band takes a few ms (915: ~3-6 ms, 2.4 GHz: ~5-10 ms; a custom band
     under 14 MHz ~7-20 ms, see BAND), so burst and period are measured to
     about one look and only within one dwell (150-
     300 ms: 868 and 5.1 bands 150 ms, 915 250 ms, the others 300 ms, a
     custom band as set). Narrower than a point, or closer than two points,
     cannot be told apart.
     Example: NB,label=Mesh 925.375,kind=mesh,f=925.375,bw=250,db=10,valid=real
     Example: NB,label=FM,f=88.1,to=97.9,step=200,bw=100,db=10,peak=6,duty=80-100,listen=wfm

BAND sweep band. Built-in: BAND,name=915 (2.4 5.8 5.3 1.2 915 868 5.1).
     Custom (at most 2 per class): BAND,name=LMR,lo=450,hi=470,points=320,dwell=300
     name 1-3 characters, lo/hi MHz with up to 3 decimals (span 1-100; lo
     0.5 MHz and up, 1 MHz and up for a span of 14 MHz or more: the medium
     wave band is BAND,name=AM,lo=0.53,hi=1.71), points 64-320 (default
     320), dwell 50-500 ms (default 250). A span of 14 MHz or more sweeps at 20 Msps
     like the built-in bands; a narrower one at the lowest of 2.5 / 5 / 10 Msps
     that holds it in one tune (1 MHz: 2.5 Msps, 2 MHz: 5 Msps) with a finer
     FFT: 320 points over 1 MHz are 3.1 kHz apart (~5 kHz resolution), so NB
     rules 12-16 kHz wide 25 kHz apart are told apart (on the device: NOAA
     162.400 listed, 162.425 not; carriers within one point of a 20 Msps
     sweep of them). Such a band is swept at one or two looks per display
     frame (~7-20 ms a look; the M4 is ~80-90 % busy with the 1024 point
     FFTs). No drone classifiers run in custom bands.

SCAN general interference scan range (up to 2 per class); see INTERFERENCE
     SCAN below. A class with SCAN lines sweeps its scan ranges instead of
     bands (its BAND and NB lines are not swept).
     lo=, hi=  MHz, up to 3 decimals. The first window must be tunable: at
               20 Msps (res 50 kHz or more) lo >= 8; at 5 kHz points lo >= 1.5
     res=      point spacing, kHz (default 81.5); a window is 320 points
     looks=    looks per window, 1..8 (default 4)
     fft=      0 (auto) or 256 / 512 / 1024 / 2048 (finer bins than points)
     open=     the app an interference finding opens in (see OPEN IN APP;
               one for the class: the last SCAN line that gives it)
     Example: SCAN,lo=30,hi=6000,res=81.5,looks=4

PAT  pattern scan entry, the PATTERNS.TXT format after "PAT," (up to 16).

ZW   Z-Wave frame receiver (one per class): ZW,label=Z-Wave,kind=home,rate=9k6,f=908.42,valid=real
     (open= as on other rules)
     Listens on f (default 908.42 MHz, US) for checksum-valid R1 frames (9.6 kb/s
     FSK, Manchester). A network is listed as "ZW <home ID>" after 2 valid frames
     of it (a single corrupted frame can pass the 8 bit checksum). Alone in a
     class it listens all the time; with other receivers it gets a 1.5 s dwell per
     cycle. rate: 9k6 only. Header fields are logged, never the payload.
     It is the built-in FSK rule (see FSK RULES) with the Z-Wave header checks
     and network table, i.e. the same as
       FSK,label=Z-Wave,kind=home,valid=real,f=908.42,bw=200,dev=10-40,rate=9600,
       code=manchester,pre=55,pre_min=10,sync=F0,len=@7,lmin=10,lmax=64,
       check=xor8,seed=FF,post=zwave        (one line; counts as an FSK rule)

FSK  narrowband FSK / GFSK frame rule: see FSK RULES below.

GAIN the gains the class is used with (one line a class, build 26):
       GAIN,amp=0,lna=16,vga=20
     amp 0 or 1, lna 0..40 in steps of 8, vga 0..62 even: all three, as the
     main view's AMP / LNA / VGA fields take them. While the class is
     selected the app uses them and the fields show them; nothing else on
     the screen changes. A change by hand while the class is selected holds
     until the class changes (also across a hand-off to another app and
     back). Selecting a class without a GAIN line (or Drones) puts back the
     gains the user had before the first class with one; leaving the app
     saves the user's own gains, never a class's. Firmware before build 26
     rejects the line ("unknown rule type", the status line's SIG ln<N>?)
     and runs the rest of the class.
     Shipped (from the 2026-12-06 measurements here, indoors with a whip;
     each file's header says why): BCAST_AM amp 0 / LNA 0 / VGA 30, HF_TIME
     0 / 16 / 20, DECT, SAT_LBAND, SAT_IRIDIUM and GNSS_L1 1 / 32 / 30,
     HOME_IOT and TRACKERS 0 / 32 / 20. The others have none: they run at the
     user's gains (a fresh install: amp 0, LNA 32, VGA 20).
     On the HackRF Pro the LNA has three real settings (0 and 8: 0 dB, 16
     and 24: ~17 dB, 32 and 40: ~33 dB); use 0, 16 or 32 there.

PULSE a pulse park (up to 2 a class): PULSE,f=1090,ms=500,every=15
     f MHz (the signal is put at 0 Hz), ms 100..2000 (500), every 5..50 s
     (30). PSDM is loaded for the park as for a verification park. The M4
     counts and keeps nothing of a frame: Mode S preambles and 24-bit parity
     (DF17/18 and DF11 checkable; other formats overlay the address and are
     only counted), SSR P1-P3 pairs (8 / 21 us, P2), Mode S P1-P2-P6, DME
     pairs (3.5 us pulses 12 / 30 / 36 us apart), a width histogram and the
     three commonest repetition intervals. Named only from those counts at
     the service's frequency: ADS-B / Mode S at 1090, 1030 interrogator at
     1030, DME/TACAN in 960-1215; anywhere else the park only measures. One
     PULSE row a park (counts only). Three parks without a name drop the row.
LTE  LTE parks (HackRF Pro, up to 2 lines a class):
       LTE,lo=1930,hi=1995,every=8,ms=100
     lo..hi MHz (at most 200 MHz) must lie inside one of the class's BANDs,
     which should reach past it so the band's floor shows. After each sweep
     dwell of that band the carriers in lo..hi are estimated from the
     points' mean levels (runs 8 dB over the band's 10th percentile): a run
     of an LTE width (1.08, 2.7, 4.5, 9, 13.5, 18 MHz occupied) gives its
     middle; other runs give their middle and the centres a 5 / 10 / 15 /
     20 MHz carrier would have against either edge (at most 8 candidates a
     class). One park every `every` s (3..60, default 8) on one candidate in
     turn: PSDO is loaded, 1.92 Msps with the candidate at 0 Hz for ms
     (20..500, default 100), ~1 s in all with both image switches.
     scan=600 (100..3000 kHz, default none): every other turn parks the next
     point of a raster over lo..hi instead (one park covers +-300 kHz): a
     band filled edge to edge by carriers gives the sweep no centres near
     them. A point with both keys becomes a candidate at the PSS, parked
     again next. With several lines scanning, they scan in turn. Two keys,
     both structure, never power: (A) the cyclic prefix: y[n] y*[n-66.7 us]
     folded over the 0.5 ms slot must show the LTE slot's CP windows (7
     symbols, 138 / 137 samples apart) well above the fold's other
     alignments; (B) the primary sync: a Zadoff-Chu root 25 / 29 / 34 on the
     62 subcarriers around a centre within +-300 kHz of the candidate's,
     whose phase pattern must be there (and the other roots' not), with the
     energy spread over the 62, and again 5 ms later. Both keys on two parks
     (the same root) name "LTE" (class CELL) at the centre the PSS was found
     on; three parks without both drop it. Kept of the cell: the PSS root
     index (one of three) only; no SSS, MIB, timing or cell identity. One LTE
     row a park (measurements only).
     nr=15 (default off): every park of the line also looks for an NR SS
     block at 15 kHz SCS (bands below 3 GHz) when key A holds (~2 s more a
     park): (B') the NR PSS (a length-127 m-sequence, one of three) at a
     point 50 kHz off the park's 100 kHz raster within +-250 kHz, on the
     subcarriers inside the 1.92 Msps passband (~95 of 127), its phase pattern
     there and the other two's not, exactly on that point (not a subcarrier
     beside it, within 4 kHz), and the symbol two later an SSS (BPSK on the
     same subcarriers, spread over them, not the PSS again; never decoded).
     The SS_REF must lie on the sync raster (N x 1200 kHz + 50 / 150 / 250
     kHz) with the SS block inside lo..hi; no LTE PSS in the park, and no LTE
     carrier pending or named within 9 MHz (a DSS carrier is LTE: its entry
     then shows "+ NR SS block (DSS)"). Two parks with the same SS_REF and
     PSS index name "NR" (class CELL) at the SS_REF. An SS burst every 20 ms
     is in the 10.33 ms capture about half the time: a park without it is no
     evidence against (5 such parks drop a pending one, 6 a named one; a
     named one is parked again every 20 s). Not named: SS blocks off the
     sync raster (non-standalone / secondary cells may sit anywhere on the
     channel raster). Kept: the PSS index and that it is 15 kHz; no SSS
     sequence, PBCH, MIB or cell identity.
     nr=30: NR SS blocks at 30 kHz SCS (n41, n77 / n78), one sync raster
     point a park: put lo on a raster point and scan= at the raster's step
     (above 3 GHz 3000 MHz + N x 1.44 MHz: scan=1440; n41 N x 1200 + 150
     kHz: scan=1200); the park is centred on the point. (A') the 30 kHz
     slot's cyclic prefix (lag 33.3 us, 14 windows a 0.5 ms slot) on the
     stored capture; (B') the NR PSS on the ~49 of its 127 subcarriers inside
     the 1.92 Msps passband (a 30 kHz PSS is 3.8 MHz wide), exactly at the
     centre, and the SSS structure two symbols later. The other rules as at
     15 kHz (the SS block, 7.2 MHz, inside lo..hi; no LTE PSS; 2 parks). An SS
     block off the raster point by more than a few kHz is not looked for.
WLAN Wi-Fi OFDM parks (HackRF Pro, up to 3 lines a class):
       WLAN,f=2437,ms=200,every=15
     f the 20 MHz channel's centre (MHz), ms 50..1000 (200), every 5..50 s
     (15). PSDO is loaded, 20 Msps with the channel at 0 Hz. A gate on 0.8 us
     power blocks (10 dB over the floor after a quiet 3.2 us) catches bursts;
     each caught preamble is checked for two keys: (1) the short training
     field's 0.8 us periodicity (normalised lag-16 correlation >= 0.75 over
     5.6 us, the 0.4 us lag under half of it) and (2) a valid legacy SIGNAL
     field: channel from the long training field, BPSK, deinterleaved, K = 7
     Viterbi; a legal rate, reserved bit 0, even parity, tail 0, length >= 1,
     the re-encoded bits within 6 of 48. Named "Wi-Fi OFDM" (class WIFI) when
     two or more bursts pass and they are at least half of those decoded;
     three parks without drop it. Kept: rates and lengths as counts; nothing
     after the SIGNAL symbol (no MAC address, network name or frame). One WOFDM
     row a park.
RX   receivers and built-in drone detectors a class asks for:
       RX,ble,wifi,droneid,rid,dji,rfcls,dect
     ble     BLE dwells without BLE rules
     wifi    Wi-Fi Remote ID dwells (channel 6, 1 Mb/s)
     droneid DJI DroneID dwells (every ~40 s)
     rid     Remote ID (BLE, Wi-Fi and the ESP32 feed) as detections
     dji     DJI BLE adverts (presence) as detections
     rfcls   the sweep's drone classifiers (analog / digital video, ELRS,
             Crossfire, R9, FHSS, 2.4 GHz hoppers / toys) as detections
     dect    DECT 6.0: "DECT base" and "DECT handset" pattern entries on the
             five carriers (1.152 Mb/s at 4.608 Msps, 25 ms a carrier; two of
             the 16 PAT entries). Named only when the S-field matches, the
             A-field's R-CRC checks (on the M4: no A-field bits, so no base
             identity, ever reach the app) and two bursts of a dwell are whole
             DECT slots (416.7 us) apart. Counts: HB_RX rows (dect_*).
     Without rid / dji / rfcls those detectors list, log and beep nothing:
     Remote ID and DJI adverts then reach the survey as ordinary advertisers
     (BLE_SEEN with sd=FFFA for Remote ID). A class change drops every entry of
     the old class from the list: each gets its *_DROP row (SIG_DROP, RID_DROP,
     DJI_DROP, PAT_DROP, DID_DROP, SCN_DROP), Z-Wave and FSK entries a ZW_SUM /
     FSK_SUM row, and RF tracks (the sweep's drone classifiers) no row.

GAIN CHANGES
  The energy rules measure against each band's noise floor, which the app
  learns as it sweeps. It follows a rise of the noise slowly (a quarter of
  the rise a dwell, so a burst cannot lift it). Before build 26 a step up of
  LNA, VGA or AMP (by hand, or a class's GAIN line) therefore left the whole
  band over the floor for several dwells and listed false rows in bursts.
  Since build 26 a change of the gains makes every band's floor unknown:
  each band learns it again from its next sweep, as at the start, and its
  energy rules sit out that one dwell; a dwell during which the gains
  changed is dropped (HB2 gain_drops counts them). Turning the gain while
  hunting no longer lists anything by itself.

FSK RULES
  One line per rule, up to 4 FSK + ZW rules per class (all lines up to 200
  characters). A frame counts when its validity check passes; a rule is
  listed after min= such frames within 60 s (default 1 with crc16, 2 with an
  8 bit check). A rule without a check (check=none) counts sync + a
  plausible length only, needs 3 frames by default and is shown with '?'
  (low confidence).
  Receive only. Field names follow sigdb's [[framing.validity]] (DESIGN.md
  7.5); offsets count from the first byte after the sync word.

  FSK,label=..,f=..,rate=..,sync=..,len=..[,key=value ...]
  key      value                            sigdb field              default
  label=   up to 19 characters              detection label          (required)
  kind=    as BLE rules                     sig_kind                 other
  valid=   real | standin | doc             evidence level           doc
  f=       centre, MHz, up to 3 decimals    rf.channels_mhz          (required)
  bw=      channel width, kHz, 16..1000     detection bw_khz         200
           (the receiver's boxcar is 4 k samples of 4 Msps, k = 1000/bw
           rounded: 4 MS/s / 4k out, first nulls at +-that; 200 -> 200 kS/s,
           500 -> 500 kS/s, 100 -> 100 kS/s, 50 -> 50 kS/s)
  dev=     lo-hi, kHz, expected deviation   modulation.deviation_hz  (none)
           (checked against bw: hi must be under a quarter of the output
           rate; frames are not rejected on it, the measured value is logged)
  rate=    bits/s, 600..250000; 9600, 9k6,  validity symbol_rate_hz  (required)
           40k, 1k2 (the BIT rate: Manchester sends 2 chips a bit)
  code=    nrz | manchester (bit b -> chips b, not b; Z-Wave) |
           manchester_inverted (not b, b; IEEE 802.3) |
           differential_manchester (a transition mid-bit always; 0 = a
           transition at the bit start too, 1 = none)
                                            validity line_coding     nrz
  order=   msb_first | lsb_first            validity bit_order       msb_first
  pre=     preamble unit as sent, 2 or 4    validity preamble_hex    (none)
           hex digits (55, AAAA)
  pre_min= preamble bytes the sender sends  validity                 2
           (at least); the receiver matches preamble_min_bytes
           the last min(2, pre_min) bytes of
           it before the sync, less when the 64 chip search window is full
  sync=    sync word / start of frame as    validity sync_hex        (required)
           sent, 2..8 hex digits (8..32 bits, MSB = first bit on air)
  err=     chips of preamble + sync allowed -                        chips/12
           wrong, 0..16 (at most chips/4)
  len=     N (1..64: fixed bytes after the sync, check included) |
           @K (a length field at offset K) |
           carrier (until the level drops by 9 dB, at most lmax bytes)
                                            validity length_field.offset (required)
  lsize=   length field bytes, 1 | 2        length_field.size        1
  lcount=  whole_frame (the field counts every byte after the sync, itself
           and the check included) | after_field (the bytes after the field,
           check included) | payload (the bytes after the field, check not
           included)                        length_field.counts      whole_frame
  ladj=    added to the field, -64..64      length_field.adjust      0
  lend=    big | little (lsize=2)           length_field.endian      big
  lmin=    total bytes after the sync, at least (1..64)   -          1 (carrier 2)
  lmax=    ... at most (1..64)                            -          64
  check=   none | xor8 | sum8 | crc8 | crc16              check.type none
  seed=    hex (xor8 / sum8: the start value; crc: init)  check.seed 0
  poly=    hex, crc8 / crc16 (required for them; normal   check.poly -
           form, top bit implied: 1021 = CCITT, 8005, 07, 31)
  xorout=  hex                                            check.xor_out 0
  refin=   0 | 1                                          check.reflect_in 0
  refout=  0 | 1                                          check.reflect_out 0
  cfrom=   first covered byte, 0..63                      check.coverage_from 0
  cto=     before_check | K: the LAST covered byte K (inclusive)
                                                          check.coverage_to before_check
  cpos=    last | K: the first check byte                 check.position last
  cend=    big | little (crc16 byte order)                check.endian big
  min=     frames within 60 s before it is      -          crc16: 1, xor8 /
           listed, 1..10 (an 8 bit check passes             sum8 / crc8: 2,
           1 random frame in 256)                           none: 3
  post=    zwave: Z-Wave header checks + network table    -          (none)
           (what the ZW line uses; one per class)
  open=    the app the detection opens in (OPEN IN APP)   -          (none)
  8 bit checks take 2 hex digits at most; crc16 4. The check is over
  bytes cfrom..cto and compared with the bytes at cpos.
  Errors (shown on the Debug page of a test build as "SIG ln<n> <why>"): no label, no f, no
  rate, no sync, no len, rate too high (bw) (fewer than 4 samples a chip),
  dev too wide for bw, sync too long (over 64 chips), err over chips/4, crc:
  needs poly, 8 bit check: 2 hex, lmin over lmax, len field past lmax,
  lmin/lmax: len=N (a fixed length takes neither), over 4 FSK rules, one
  Z-Wave rule, and the per key messages.
  Dwells: rules with the same f, bw (boxcar) and chip rate share one dwell
  (up to 4 rules, every rule's pattern searched at once; with two identical
  patterns the first rule wins). Different frequencies or rates get their own
  dwell, one dwell per cycle in turn (1.5 s each; a class with only FSK
  rules: 5 s, or 2.5 s each when it has several dwells).
  Rates: the receiver needs 4 or more samples a chip and is tested from
  9.6 kb/s Manchester to 100 kb/s NRZ; practical range 1.2 kb/s (bw=50) to
  100 kb/s (bw=500). Above ~40 kb/s it integrates the middle half of each
  chip (GFSK smear); 100 kb/s needs ~12 dB SNR in the 500 kHz channel.
  Frame bytes: the first 16 go to the app; FSK_FRM logs the first 8 as hex.
  Those bytes usually hold the device's address / serial: they stay in your
  own log (as BLE addresses do); share logs only through sigdb's scrub.
  Example (Z-Wave R2, 40 kb/s NRZ, documents only):
    FSK,label=Z-Wave R2,kind=home,valid=doc,f=908.42,bw=200,dev=10-40,rate=40k,pre=55,pre_min=10,sync=F0,len=@7,lmin=10,lmax=64,check=xor8,seed=FF

WHAT EACH SHIPPED CLASS RUNS
  Drones (built in)  everything, as set in Setup: Remote ID (BLE, Wi-Fi), DJI
                     BLE presence, DroneID, pattern scan (+ PATTERNS.TXT),
                     sweeps with the drone classifiers
  TRACKERS           BLE dwells, the tracker BLE rules
  HOME_IOT           BLE dwells, the light / beacon BLE rules, 2.4 GHz and 915
                     MHz sweeps (NB rules: Zigbee, Z-Wave energy), Z-Wave frames
  ISM_900            915 MHz sweep (NB rules), Z-Wave frames
  ZWAVE              Z-Wave frames only (100 % on 908.42 MHz)
  ZWAVE_FSK          Z-Wave R1 as a generic FSK rule (no header checks; one
                     entry for the rule), R2 40 kb/s and R3 100 kb/s rules
                     (documents only): three dwells (R1 and R2 differ in
                     chip rate), 908.42 and 916.00 MHz
  LAND_MOBILE        two custom sweep bands, NB rules
  DECT               one custom sweep band, 1916-1930 MHz: DECT 6.0 base
                     beacons by energy (NB rules; not yet tested on the device)
  INTERFERENCE       interference scan: 30-6000 MHz at 81.5 kHz, HF 1.5-30 MHz
                     at 5 kHz (SCAN lines)
  SAT_VHF            one custom sweep band, 137-138 MHz: Orbcomm and Meteor-M
                     LRPT downlinks by energy, during passes (VHF antenna)
  SAT_LBAND          one custom sweep band: the Inmarsat-C carrier at
                     1537.70 MHz (L-band patch and an amplifier; Iridium
                     moved to SAT_IRIDIUM in build 22)
  SAT_IRIDIUM        one custom sweep band, 1616-1627 MHz, swept all the
                     time: Iridium by energy and timing, never decoded.
                     "Iridium ring?" (ring alert channel 1626.27 MHz),
                     "Iridium paging?" (primary / secondary messaging
                     1626.44 / 1626.40), "Iridium STL/msg?" (time and
                     location / tertiary messaging 1626.10 / 1626.15), "Iri
                     duplex <MHz>?" (energy in a 2 MHz piece of the duplex
                     channels 1618-1626 MHz: satellite traffic or broadcast,
                     or a terminal), "Iridium TX near?" (30 dB or more over
                     the noise there, a terminal close by). A look is a
                     ~0.2 ms snapshot every ~8 ms: a channel busy in every
                     90 ms frame is seen in every 500 ms dwell, one busy in
                     every fourth frame in about 40 % of them, a single
                     8 ms burst never listed. Sources, Doppler and what energy
                     cannot tell (uplink from downlink) are in its header
  SAT_SDARS          one custom sweep band, 2290-2390 MHz: SiriusXM satellite
                     and repeater segments by energy
  GNSS_L1            one custom sweep band, 1565.42-1585.42 MHz: "L1 energy
                     jam/RFI?", strong energy at the GPS L1 frequency
                     (20 dB over the floor in half the looks, two dwells):
                     a jammer or an interferer, NOT GPS (GPS is under the
                     noise); opens in the GPS app (build 23). Why those
                     thresholds, and what it cannot see, are in its header
  PAGERS             FSK sync rules for POCSAG 1200 / 2400 and FLEX (example
                     frequencies: set a local carrier), 929-932 MHz energy
  CAR_TPMS_FOB       FSK frame rules: Ford and Jeep / PSA tyre sensors, Honda
                     key fob (4 dwells)
  WX_915             FSK frame rules at 915 MHz: Ecowitt / Ambient, LaCrosse
                     IT+ and Davis weather sensors
  SONDES             400-406 MHz carrier energy, FSK sync rules for RS41 and
                     DFM-17 radiosondes (example frequency)
  METERS_900         915 MHz sweep (meter hopping energy), FSK sync rules for
                     Wi-SUN 50 kb/s and Silver Spring smart meters
  AVIATION           two custom sweep bands: ADS-B 1090 MHz, ACARS / VDL2 /
                     121.5 MHz by energy
  WX_MARINE          two custom sweep bands: the seven NOAA Weather Radio
                     channels, AIS 162.025, marine channel 16 and DSC
  TWO_WAY            two custom sweep bands: FRS / GMRS, MURS and itinerant
                     business channel groups by energy
  BCAST_FM           two custom sweep bands, 87.9-98.1 and 97.9-108.1 MHz:
                     FM broadcast stations by energy, two raster rules on the
                     US channels 88.1-107.9 MHz (47 CFR 73.201), Listen in WFM
  BCAST_AM           one custom sweep band, 0.53-1.71 MHz: AM broadcast
                     stations by energy, one raster rule on the US channels
                     540-1700 kHz (47 CFR 73.14), Listen in AM (wants a long
                     wire or loop; the headers say how to change the plans
                     for other regions)
  HAM_VHF_UHF        two custom sweep bands: 2 m and 70 cm spot frequencies
  HF_TIME            two custom sweep bands: WWV 5 / 15 MHz, CHU 14.670 MHz,
                     20 m FT8 (HF antenna)
  SUBGHZ             two custom sweep bands: 315 / 319.5 / 345 / 433.92 MHz
                     bursts by energy, the SimpliSafe Gen3 FSK frame rule
                     (all of the above and the four SAT classes: documents
                     only, not yet tested on the device; navigation
                     satellites are below the noise and cannot be found by
                     energy)
  HOME_IOT also holds the common phone / earbud / Apple adverts (Handoff,
  Nearby, AirPods, AirPlay, iBeacon, Fast Pair): a household's BLE crowd, so
  that the survey shows what is left.
  None of the file classes has rid, dji or rfcls: no drone detections there.

INTERFERENCE SCAN (SCAN lines)
  A sweep that knows no frequencies: window after window over the ranges,
  4 looks each, then feature tests. About 12.5 s a pass for the shipped
  INTERFERENCE class, measured on the device (2026-11-14): 10.7 s for the
  247 windows (230 of 26 MHz plus 18 of 1.6 MHz, ~43 ms each, of which ~16 ms
  are the looks: the rest is the window switch and the wait for the next
  display frame) plus a ~2 s hum check in nearly every pass. HB3 pass_ms has
  the last pass. Listed (kind NOIS, src R):
    Comb <spacing>   6 or more narrow lines on one exact grid in a window
                     (spacing 3 points to 1/5 window: 245 kHz-5.2 MHz wide,
                     15-320 kHz HF), seen in 2 passes. PComb: teeth on in
                     fewer than 3 of 4 looks (gated by a duty cycle), or seen
                     in fewer than half of its passes when listed (a comb
                     first seen pulsed stays PComb). Fox Hunt tunes to the tooth
                     nearest the centre of its extent (tooth_khz in the log),
                     55 kHz wide.
    Floor+<dB> <MHz> the noise floor of the quietest look 4 dB or more over
                     the session's baseline (the second lowest floor seen
                     since the start or a gain change), 2 passes in a row
                     for 2+ adjacent windows (conf M), 3 for one (conf L).
    Drift <MHz>      an always-on emission up to 1 MHz wide whose centre
                     moved at least 2 points and its own width, mostly one
                     way, in 6+ passes (81.5 kHz points: 163 kHz or more).
    Hum<50|60> <MHz> a steady emission whose power is modulated at
                     harmonics of the mains (the hum check, below).
  Survey rows only (SCN_SRV, Survey ticked): steady emissions (why=steady;
  a licensed carrier and a stable interferer look the same by energy),
  intermittent ones (burst), flat-topped blocks with steep edges (block:
  TV, LTE, Wi-Fi), other wide emissions (wide), combs on a round spacing,
  a multiple of 100 kHz (round_spacing: the receiver's own clock lines or
  the occupied channels of a raster such as FM broadcast: within 0.6 %, or
  within what one window's fit can tell, ~2 % for 6 teeth, when 5 of 6 teeth
  sit within 25 kHz of a 100 kHz multiple).
  Emitters (steady, burst, drift, hum candidates): 48 slots, a reserve of
  48 / (2 x groups) each for the groups the ranges reach among HF, 30-300 MHz,
  300-1000 MHz and above 1 GHz (6 each when all four are reached, 8 with
  three, 12 with two, 24 with one), the rest shared; a one-off goes before a
  recurring carrier, and a newcomer 3 dB stronger takes the weakest
  unreported slot of its
  group. Never emitters: FM broadcast (87.5-108 MHz: licensed carriers on a
  raster; they filled the table and every hum check) and lines within one
  point of a multiple of 10 MHz (the receiver's own clock: 30, 40, 80, 120
  MHz ...): an interferer there is not followed as an emitter (combs and
  floor rises are still seen). Duty in SCN rows: of an emitter, the share of
  looks it was on in its last window; of a comb, the share of passes it was
  seen in since first seen (presence, not an on/off duty cycle).
  Hum check: at most once a pass, and with at least 8 s of other dwells
  between two (at most ~22 % of the airtime), the strongest steady or
  drifting emission (10 dB or more over the floor) not checked in the last
  48 passes (~10 min) gets a ~2 s look: the meter at its centre, a 14 kHz channel,
  its power every 256 us searched for harmonics of 50 and 60 Hz (3 or more
  of harmonics 2-12, 300 and 600 Hz left out, 15 dB over the reference
  levels between them, the strongest 24 dB, at most one of the other
  family). A carrier swept by the mains is seen anywhere within its sweep.
  The status line shows HUM<MHz>w<window>. A strong emission checked first
  can delay a weaker one by a few minutes (one check every ~10 s). The
  check's memory is the Wi-Fi receiver's, so it never runs during a Wi-Fi
  dwell (it waits a few ms for a frame still being handled).
  If the ADC clipped during the check (raw samples at full scale, 1 in 1,000
  or more), the verdict is "Clip" (why=clipped, conf -) instead of NoHum: the
  envelope was flattened. From 1 in 100,000 the status line shows CLIP
  (yellow) for 10 s; the Fox Hunt meter's clipping does the same. Turn LNA / VGA
  / amp down by hand: the app never changes the gains.
  It cannot: see anything under the noise; see emissions shorter than a
  pass reliably (an emission is looked at ~16 ms every ~12.5 s); find combs
  closer than 3 points or with fewer than 6 teeth a window, or a comb whose
  spacing is a multiple of 100 kHz; tell a steady interferer from a
  transmitter; follow a drift faster than about one width a pass; notice a
  noise source that was on from the start (it is the baseline) or noise
  gated by the mains that leaves one look clean (the hum check looks at
  steady emissions only); label an emission within ~0.1 MHz of a strong
  mains-modulated one correctly (its pattern leaks into the channel: Hum);
  tell intermodulation in the
  receiver from real signals; give dBm, distance or the device. Opening a
  map restarts the scan (its tables live in the map's RAM); the Fox Hunt
  view does not (the scan goes on with its tables afterwards). Log rows: SCN_NEW
  / SCN_DROP / SCN_SRV (detail: type, conf, why, lo_khz, hi_khz and what was
  measured: spacing_hz + teeth + tooth_khz, rise_cdb + windows, range_hz +
  rate_hz_min, mains_hz + harmonics, ripple_cdb + fill_pct, passes, duty,
  width_pts, pt_hz; SCN_DROP also drop=gone|class|stop and the finding's
  last numbers), SCN_HUM (each hum check; with
  Log when mains was found or the ADC clipped, with Survey also when not): id SC<n>, label
  Hum60 / Hum50 / NoHum / Clip and the centre, kind noise, freq_khz, bw_khz 14,
  level = mean channel power, unit dBFS; detail class, type, conf, why
  (mains_modulation, no_mains_pattern, clipped, no_result: two looks in a row
  without a result), mains_hz, harmonics, other (the other family's over
  15 dB), best_db, h60 / h50 (harmonics 1-12 in dB over the references,
  '/' separated), blocks, clip, wait_buf (DMA buffers the look waited for
  the Wi-Fi memory). HB3 every 60 s (classes with SCAN lines): scan_win,
  scan_pass, hum_dwells, hum_checks, hum_found, hum_lost (looks without a
  result), hum_deferred (looks that waited for a Wi-Fi frame), hum_windows,
  hum_ms, pass_ms (the last complete pass, window 0 to window 0, hum dwell
  included), hum_clipped, floor_full (floor rises that found the 4 floor
  slots taken), emit_full (new emitters with no slot they could take). The
  HB cyc_ms of a scan class is the last pass time.
  HB_RX with each HB (classes with RX,dect, PULSE, LTE or WLAN lines): dect_rx (DECT
  hit messages), dect_crc / dect_inv / dect_bad (A-field R-CRC good, good
  only inverted, bad), dect_pairs (bursts whole slots apart), dect_dwok
  (dwells that passed both keys), pulse_parks, pulse_named. PULSE a pulse
  park: name=, f_khz, ms, samples, cyc, floor, peak, clip, pulses, pre,
  es_ok, acq_ok, unchk, ms_bad, ssr_a, ssr_c, ssr_p2, ssr_s, dme_x, dme_y,
  full, w (width histogram, 0.25 us bins), pri (us x count, three).
  HB_RX also: lte_parks, lte_a, lte_b (parks key A / key B held), lte_both,
  lte_named (names), lte_drops (parks with a lost DMA buffer: no verdict),
  lte_cands (the candidate table). LTE an LTE park: name= (LTE: named now;
  LTE (again) / LTE (kept): named before; pending: one park with both keys
  (or a second whose PSS was elsewhere: pending there once more);
  dup: a carrier already named under another candidate; - none), f_khz (the
  park's centre), ms, samples, drops, clip, lvl (cdBFS), a, cp (x1000), cp_pk
  (x10), cp_win, acf (|R(L)|/R(0) x1000 at 16.7 / 33.3 / 50 / 66.7 / 83.3
  us), b, root (0..2; 3: root 38, a root 25 seen through a mirrored spectrum,
  a receiver fault, never named; a mirrored spectrum shows roots 29 and 34
  swapped; -1 none), ras (x100 kHz from f_khz), cfo (Hz), pss
  (x1000, at the peak / 5 ms away), oth, flat, coh (x1000), pmr (x10), cands,
  cyc (M4 cycles of the analysis), table.
  HB_RX also: wl_parks, wl_named, wl_sig_ok (valid L-SIGs, all parks).
  WOFDM a Wi-Fi OFDM park: name=, f_khz, ms, samples, drops (DMA buffers the
  preamble analysis overran: expected, not an error), floor, bursts, busy
  (bursts skipped while one waited), stf (lag-16 correlation histogram <0.5 /
  0.5-0.75 / 0.75-0.9 / >=0.9), torn (snapshots lost to a dropped buffer),
  stf_fail (analysed, STF key failed; busy also counts bursts after 64
  analyses), stf_ok, sig (valid / decoded), bad, rates
  (6/9/12/18/24/36/48/54 Mb/s), dist (re-encoding distance 0..7), len_sum, cfo
  (Hz), cyc (M4 cycles of the analyses).

OPEN IN APP (PIVOT TO ANOTHER APP)
----------------------------------
Signature Detect is a front end: it finds what is on the air; another app
takes the closer look. The Detection view's open button (build 23) opens
the detection in that app and says which: "ADS-B", "POCSAG", "RFI Hunt",
"Audio" ... Cap (the capture view) stays on the Detection view for every
rule. The buttons, one row: Map, Fox Hunt, the open button, Cap, Back
(15 / 28 / 28 / 14 / 15 % of the width: 36 / 67 / 67 / 34 / 36 px, every
label fits); when there is no other app to open, the open button is left
out and the row is as before build 23: Map 20 %, Fox Hunt 30 %, Cap 25 %,
Back 25 %. A detection with nothing to aim Fox Hunt or Cap at (Remote ID
heard only by the ESP32 module, a drone maker's Wi-Fi network: no BLE
address or frequency of its own) has neither button (build 26): Map 50 %,
Back 50 %, or with an open button Map 30 %, the open button 40 %, Back
30 %. The Fox Hunt view keeps its Listen (Audio app) and Cap buttons;
the main list has no open button.

What the open button opens, in this order:
  1. the rule's open= app, when this firmware has it (below);
  2. the Audio app, when the rule has listen= (listen= alone means
     open=audio, so every shipped listen= rule opens in the Audio app);
  3. otherwise there is no open button: Capture, the generic fallback, is
     the Cap button next to it (this app's capture view, tuned to the
     detection, its sample rate from the detection's width).
A rule naming an app this firmware does not have falls through to 2 or 3:
the same class file works on every build.

open= values (any case; the stock "appstart" name works too, in brackets):
  audio            the Audio app in the rule's listen= mode (see LISTEN)
  capture          this app's capture view: the Cap button alone (no open
                   button; says that Capture is the right deep look)
  rfihunt          RFI Hunt on the frequency (rfi_hunt; firmware with RFI
                   Hunt built in only)
  gps              the GPS app (firmware with the GPS app built in only)
  adsb   (adsbrx)  ADS-B: 1090 MHz, its own
  ais    (aisrx)   AIS: its own channel (87B / 88B)
  aprs   (aprsrx)  APRS on the frequency (the app's region becomes MAN)
  acars  (acars_rx) ACARS (.ppma): its own frequency (no way to hand one)
  pocsag           POCSAG on the frequency
  tpms   (tpmsrx)  TPMS (.ppma): its own band (314.9 / 315 / 433.92)
  weather          Weather on the frequency
  sonde (radiosonde) Radiosonde on the frequency
  ert              ERT (.ppma) on the frequency
  subghzd          SubGhzD on the frequency
  blerx            BLE Rx: its own channel and list (it does not jump to
                   the detected device: find it there by its address)
  morse (morse_radio) Morse Radio (.ppma) on the frequency, in AM/USB with
                   the dial 700 Hz below it (see MORSE TEST AND MORSE VIEW:
                   its settings file is written first). No shipped rule
                   names it (no rule is CW only); the Morse view offers it
Receive apps only; nothing here opens a transmitter (BLE Rx has a "Switch"
button to BLE Tx, as from the menu: the user's choice). An app from the
card (.ppma: ACARS, TPMS, ERT) is offered only when /APPS/<name>.ppma is
there and was built with this firmware (the menu's own check).
"On the frequency" means the detection's channel: a detection wider than
500 kHz (an energy rule over a band, "Meter hop 910-920") is a band, not a
station, and opens the app on its own frequency. Apps without a way to
take a frequency at start get it as the shell's setfreq does (the app's
frequency field follows); RFI Hunt takes the frequency and the detection's
width.
A hand-off leaves the other app's settings as they were (build 26). Every
app saves its own settings file (/SETTINGS/rx_*.ini) when it closes, so a
visit that tuned it (rx_frequency; Audio its step, modulation and filter,
see LISTEN; APRS region MAN and aprs_rx_freq; RFI Hunt its bw; Morse Radio
rx_frequency and cwmode, written before it starts) would stay there. So
before the hand-off this app keeps a copy of that file in
/SIGDET/PIVOT.INI (its first line the file's name, "-name" when the app
had none yet), and puts it back when it starts again: Back from the app,
or the next start after Home from it or a power cycle. The app then opens
from its menu as the user last left it there; what was changed in it
during the visit (also by hand) is not kept. Opened from its menu before
this app starts again, it still shows the visit's settings. Capture is
this app's own view: no file. Before build 26 the visit's settings stayed.
Back from the other app returns to this app on the screen it left (here:
the same entry's Detection view), with the list as it was (see KEEPING THE
SESSION). Home from the other app goes home (the next start from the menu is
a fresh session). Every listed app closes with its title bar's Back; where
an app replaces itself with another (GPS Follow, BLE Rx Switch, RFI Hunt's
own Listen), Back from that one returns here.
Shipped classes with open=: TRACKERS and HOME_IOT (every BLE rule: blerx),
GNSS_L1 (gps), AVIATION (ADS-B 1090: adsb), PAGERS (the POCSAG rules:
pocsag), CAR_TPMS_FOB (the TPMS rules: tpms), WX_915 (every sensor:
weather), WX_MARINE (AIS 162.025: ais), SONDES (RS41, DFM-17: sonde),
METERS_900 and ISM_900 (the meter hop energy: ert), HAM_VHF_UHF (APRS
144.390: aprs), INTERFERENCE (SCAN: rfihunt), SAT_IRIDIUM (every rule:
capture). Left without: rules no app here decodes (FLEX, VDL2, Honda fobs,
Meteor LRPT, SUN / SilverSpring meters, CW (HAM_VHF_UHF's "Sat CW
435-438" is 2.8 MHz wide: it cannot say where the beacon is; the Morse
view's "Morse app" button opens Morse Radio from a Fox Hunt on it), the 400-406 MHz carrier, the paging
band energy) and ACARS (its app takes no frequency: their listen=am opens the
Audio app). GPS signals are under the noise floor, no energy rule sees
them: GNSS_L1's rule lists strong energy there (a jammer), and opens the GPS
app to see what it does to the fix. On a build without the GPS app it has
Cap only.
Log row PIVOT (any app but Audio and Capture): src M, id and freq_khz the
detection's frequency, label, kind = the app (open= form), bw_khz, detail
app, tuned_khz (the frequency handed over, 0: none).

LISTEN (AUDIO APP HAND-OFF)
---------------------------
The Fox Hunt view's Listen button (frequency targets: a detection's Fox Hunt,
or Target > Manual frequency), and the Detection view's "Audio" button (a
rule with listen= or open=audio), open the stock Audio app on the target.
This app hands over (a LISTEN row; see KEEPING THE SESSION); Back from the
Audio app returns to the screen it left, the list as it was. Home from the
Audio app goes home.
The mode, in this order:
  1. the detection's rule: its listen= key (an interference scan finding: AM),
     while the target is within 100 kHz of the rule's frequency (a raster
     rule: of the channel);
  2. the band plan segment's m= / bw= (see HF BAND PLAN; HF segments, and
     the FM broadcast band above 30 MHz: a manual target on an FM station
     opens in WFM);
  3. AM, DSB 9k: hears any signal's envelope (pulses, buzz, AM voice).
The Fox Hunt target line shows the mode (AM NFM WFM USB LSB CW) after the
label. The Audio app opens with the dial on the target (CW: 700 Hz below, so
a carrier on the target is a 700 Hz tone in its 600-800 Hz filter; USB / LSB:
on the target, as SSB frequencies are quoted: an energy detection's centre
may be 1-2 kHz off the suppressed carrier, tune with the wheel), the step
1 kHz (AM, NFM), 100 Hz (USB, LSB, CW) or 100 kHz (WFM), and the filter.
The Audio app keeps its own settings (/SETTINGS/rx_audio.ini) as when it is
started from the menu: a hand-off leaves its frequency, step, modulation and
that modulation's filter there (am_config_index / nbfm_config_index /
wfm_config_index, and previous_AM_mode_option for AM), as the stock Looking
Glass and Recon hand-offs leave the first three. Gains, volume and squelch in
the Audio app are its own; this app comes back with its own.
Log row LISTEN: src M, id and freq_khz the target, label, kind audio, detail
mode (the listen= form), dial_hz, from (rule | band_plan | default).
Tested on the device (build 20) for AM, CW, NFM and WFM: the Audio app opens
on the right dial, modulation, filter and step, and Back returns to the same
Fox Hunt target with the meter running.

KEEPING THE SESSION ACROSS A HAND-OFF (/SIGDET/RESUME.BIN)
---------------------------------------------------------
This app cannot stay open under another one (memory; both use the same
display and GPS messages) and the RAM its tables live in is overwritten by
the other app's baseband. So on every hand-off (open in app, Listen,
Capture) it writes /SIGDET/RESUME.BIN, and the instance that Back from the
other app opens reads it:
  - the detection list: live entries and grey (dropped) ones, their names,
    frequencies, levels, counts, first / last heard, Remote ID records;
  - the screen it left: the Detection view of the same entry, the Fox Hunt
    on the same target, or the list with its cursor;
  - the log: the same file goes on (no STOP when it leaves; a RESUME row
    when it is back, then a RESTORE row);
  - the survey tables (BLE and energy survey: no second BLE_SEEN / NRG_NEW
    for what was already reported; the Target view's unknowns), the NB
    rules' hit counts, Z-Wave networks and FSK rules seen.
Ages are real: an entry heard 15 s before the hand-off and away 5 minutes
shows 5m15s and is grey (stale) at once. The time away does not count
towards expiry: such an entry has the listening time it had left (here
45 s) to be heard again; heard, it is live again in the same row, no new
NEW row; not heard, it is dropped as any other (its DROP, then a grey row).
RF tracks (the Drones class's sweep classifiers) and interference scan
findings belong to their engine's session: on the hand-off they become
grey rows (scan findings with an SCN_DROP, drop=pivot) and come back grey;
the next scan finds them again as new entries. Not kept: the Tracker's
memory of recently evicted addresses, the raster channels' counts (as after
a map), the interference scan's tables (the scan starts again).
Fresh start or return: only the way back from the other app (Back, which
opens a short "Back to Sig Detect..." screen first) carries the number the
file was written with; any other start (the menu, autostart, the shell)
deletes the file on its first frame and starts clean. The file is also
deleted once read, used or not. It is not used, and the session starts
afresh (a new log file), when it is: from another firmware build; not the
file of this hand-off (its number); older than 2 hours, or from before a
reboot; for another class, or the class file changed meanwhile (then the
log still goes on, with an empty list); truncated, too large (16 KB at
most), not the size its header gives, or its CRC-32 does not match; or an
entry in it does not hold together. The RESTORE row says which (status=).
Without a card (or a write error) the hand-off works as before build 23:
Back opens a fresh session (on the Fox Hunt target it left from, if any).
Size: header ~0.2 KB, ~0.1 KB an entry (13 at most), 128 bytes a Remote ID
record (8 at most), the tables (~4 KB): under 8 KB.
Log rows: RESUME (as START, plus gap_ms: ms away, from: the app, open=
form); RESTORE: label = class, detail status (ok | no_file | size | magic |
version | layout | firmware | token | stale | class | counts | crc | entry |
io), and when ok live, ghosts, rid (records), skipped (entries heard again
in the second before the list came back: the new entry is kept), survey
(0/1), screen (list | detail | fox), gap_s.

HF BAND PLAN (/FREQMAN/HF_SEGMENTS.TXT)
---------------------------------------
The app shows what the band segment is normally used for: "Band plan: 40m
ham CW/data" on a detection's detail page (energy rules and interference
scan findings) and on the Fox Hunt view's status line. It is a
hint about the BAND, not an identification of the signal: anything can
transmit anywhere, and band plans differ by region. The file is in the stock
FREQMAN format (the Freqman and Recon apps read it too), one segment a line:
  a=<Hz>,b=<Hz>,m=<mode>,bw=<filter>,d=<label>   range, both ends included
  f=<Hz>,m=..,bw=..,d=<label>                     one frequency, +-5 kHz
d= is required (shown cut to 16 characters); m= / bw= are optional, with the
Audio app's names (m=AM bw=DSB 9k / DSB 6k / USB+3k / LSB-3k / CW, m=NFM
bw=8k5 / 11k / 12k5 / 16k, m=WFM bw=200k / 180k / 80k) and give Listen's mode
there; other FREQMAN keys are ignored. The first line that holds a frequency
wins (put specific lines first). A line that does not parse (no d=, no
frequency, a above b, an unknown m= / bw=, over 160 characters) is skipped;
at most 400 lines are read. Lines above 30 MHz count too in this app (RFI
Hunt reads the file below 30 MHz only; the name stayed HF_SEGMENTS.TXT). The
shipped file holds the US amateur sub-bands (47 CFR 97.301 / 97.305 /
97.303, 160 m split from the ARRL band plan), the HF broadcasting bands and
the standard frequency / time signal bands (ITU Radio Regulations Article
5), the AM broadcast band, CB, and above 30 MHz the FM broadcast band (88-108
MHz, WFM: 47 CFR 73.201); its header cites the sources. Without the file the
app shows no labels and Listen falls back to AM. The file is not held in
memory: it is read when a frequency below 30 MHz needs a label (a ~0.9 KB
block of M0 heap for the read, freed at once; the last answer is kept, ~44
bytes); a missing file is not looked for again until the app is reopened.

MORSE TEST AND MORSE VIEW
-------------------------
A Fox Hunt on a frequency below 30 MHz also runs a Morse test on the target
(the fox hunt image does it beside the meter; above 30 MHz, and for BLE,
Z-Wave and FSK targets, it is off: on VHF/UHF on-off keyed bursts are mostly
data, not Morse). The line under the status lines reads
  CW test: Morse ~18 wpm   keyed on and off with Morse timing, the speed
  CW test: voice-like      wideband level going up and down like syllables
                           (SSB or AM voice; music too)
  CW test: steady          narrow and on all the time (a carrier; FT8, PSK31
                           and other constant envelope modes read so too)
  CW test: unknown         a signal, but none of these (RTTY and other FSK,
                           fading carriers, keying too irregular, or too few
                           marks yet: Morse needs ~12 marks and ~1 s more)
  CW test: nothing         nothing narrow or voice-like near the target
  CW test: waiting         no report from the image yet
How: within +-1.2 kHz of the target the strongest 122 Hz wide bin is
followed (a frequency off by up to that much still works; the Morse view
shows by how much); its level is keyed with a threshold half way between the
noise and the mark level; the marks must come in two lengths about 1:3, the
gaps 1, 3 and 7 dots, the dot 24..300 ms (50..4 wpm), the mark level steady
from one mark to the next, nothing else in the band keyed with it (voice,
data) and no other tone coming on when it goes off (FSK), and the decoded
characters mostly in the code table. It says unknown rather than guess.
It needs the keyed signal ~8 dB over the noise in that bin (about -4 dB in
2.5 kHz); weaker Morse reads unknown or nothing. Two signals within +-1.2 kHz:
the stronger is followed. Tested on synthetic signals only (no on-air Morse
check yet): clean Morse 5..40 wpm decoded exactly; hand keying with +-20 %
timing; -1.1..+0.7 kHz off; fading and flutter; noise, carriers, SSB and AM
voice, RTTY, FT8-like and PSK31-like signals, random on-off data and static
crashes are never called Morse.
Decode (the button beside the line) opens the Morse view for the target:
  line 1   frequency, the verdict, the speed while it is Morse
  line 2   SNR (mark level over the noise in the tracked bin, dB), tone
           (the tracked bin minus the target, Hz, 122 Hz steps: tune by it),
           KEY while the key is down
  bars     the 21 bins around the target (+-1.2 kHz) over the noise, the
           followed one green, a tick under the target; under them the key,
           down (yellow) or up, the last ~4 s
  text     the decoded characters, scrolling. White: confident (the verdict
           is Morse, every mark and gap clearly a dot / dash / gap, no fade
           next to it); dark yellow: unsure (before the speed is known, a
           mark or gap near a boundary, a fading mark or one beside it, or
           the verdict not Morse); red '*': a pattern not in the code table.
           Unsure text is a guess; read it as one.
  Clear    empties the text; Back returns to the Fox Hunt (its meter ran on).
  Morse app  (build 23) opens the stock Morse receive app (Morse Radio,
           morse_radio.ppma) on the target, when that file of this build is on
           the card (else the button is not there: Clear and Back as before).
           This app hands over (see KEEPING THE SESSION); Back from Morse
           Radio returns to the Fox Hunt on the target. Morse Radio takes no
           frequency from another app, it reads its own settings, so this
           app writes them first in /SETTINGS/rx_morse_radio.ini (through
           Morse Radio's own keys, the rest kept): rx_frequency = the target
           minus 700 Hz, cwmode = AM/USB. Why USB: its "AM/CW" mode detects
           the envelope (tone-modulated CW), where a bare keyed carrier, what
           the CW test finds, has no tone; in AM/USB (a 300-1800 Hz filter,
           the tone tracker starting at 700 Hz) the carrier is a 700 Hz tone.
           Morse Radio saves both again when it closes; since build 26 this
           app puts the file back as it was before when it starts again
           (see OPEN IN APP). Never its transmitters (morseradiotx,
           morse_tx).
The speed follows the sender (from the last 24 marks; a new speed takes a
word or two, decoded unsure meanwhile). Receive only: nothing is sent.
Characters: A-Z, 0-9 and the punctuation of the stock Morse table; prosigns
show as their letters (AR = '+', BT = '=', KN = '('); SK and others as '*'.
Log: FOX rows (below 30 MHz) gain cw (off | none | unknown | steady | voice
| morse), cw_why (the first Morse criterion that failed: ok, weak, idle, few,
one_len, spread, speed, gaps, flat, fsk, wide, undecodable), cw_wpm, cw_snr
(dB), cw_off_hz. With the log on the Morse view writes the text as CW_TEXT
rows (see Events). Decoded text is what was on the air: keep logs private.

LIST COLUMNS
  ID (name), Src (receiver letters; signature rows: the label continues here),
  dB, then Dist / Kind: "Dist" in the Drones class (distance of a Remote ID
  drone; pattern rows: hits/s, RF rows: confidence L/M/H), "Kind" in a class
  without Remote ID, "D/K" in a class with both. Kind tags:
    TRKR tracker  LITE light  BCN beacon  PHON phone / PC  AUD audio
    SENS sensor   HOME home device  MESH mesh radio (LoRa, Meshtastic)
    METR meter    RAD land-mobile radio  NOIS interference  DRON drone
    SAT satellite downlink   OTHR other
  NB (energy) hits carry a '?' in their label: low confidence.
  One emitter is one row. A Remote ID drone heard by a new address is listed
  by that address (hex) until its UAS ID arrives; when the ID ties it to
  another row of the same drone (its old address, another radio, or its own
  grey row from before) the two rows become one: the cursor's row when the
  cursor is on either (the cursor stays), else the older row.


OWN POSITION AND THE SHARED POSITION FILE
-----------------------------------------
Own position (distance to a drone, lat/lon in the log): a live GPS fix (ESP32
add-on GPS or the USB shell "gotgps") while it is fresh (30 s), else the
manual position from Setup. The main status shows "ManPos" when the manual
one is used; Setup shows where it came from and how old it is ("Map 2h").
Every log row with our own position says which one in its detail:
pos_src=gps (live fix) | manual | map | saved_gps (a GPS fix loaded from
position.ini) and pos_age_s (seconds; -1 unknown). A manual position does not
follow you: in a moving vehicle every row carries the same one.

Setup, "Manual pos:" row:
  On map   pick the manual position on the map (source Map, time now; a
           position picked with the Drone Detect app before the rename kept
           no time: pos_age_s=-1 until it is picked again)
  Clear    forget it
  Load     copy the shared position from /SETTINGS/position.ini into the
           manual one (keeps its source and time); a POS_LOAD log row
  Save     write /SETTINGS/position.ini: the GPS fix while there is one
           (source GPS, time now, altitude, satellites), else the manual
           position with the source and time it came with; a POS_SAVE row
The SD card is used only when Load or Save is pressed.

Debug view (test builds only), "Demo": two made-up Remote ID drones (DEMOA..., DEMOB...) are
placed around our own position when one is known (GPS or manual: a screenshot
of the list or map then shows where you are), else around 1.0000000 N,
2.0000000 W, open sea in the Gulf of Guinea.

Debug view (test builds only), "Meas": a preview of the measure park. After each
verification park (verify=) a second park at the same frequency over the rule's
width (600 ms, baseband image PSDX, test builds only) measures what is there
(widths and shape, family, tones and shift, symbol rate, bursts) and logs it:
a MEAS row (id, label, kind, freq_khz, bw_khz, SNR; detail: fv version, groups,
flags, family and shape numbers, mod mask, snr_cdb, centre_hz, fs_w, obw3,
obw20, obw99 Hz, flat_m, line_m, line_cdb, kappa_m, dkurt_m, dev Hz, tones,
shift_chz, baud_chz (up to 3, /), bursts, duty_m, period_us, burst_us, R, clip,
park_ms, m4_pct, total_ms) and two MEASFV rows (fv1=, fv2=: the whole feature
vector, firmware/common/sigdet_feature.hpp, as hex).

With a rule file next to the class (/SIGDET/SIGS/<CLASS>.SDR, test builds only)
the park asks for the confirm measurements of the rules whose frequency windows
hold the row's frequency (their symbol rates, lags, tones and up to 2 SYNC
templates) and the vector is matched against those rules when the park ends:
a rule that fires names the row (its label replaces the row's label, with '*'
when it names a family, not one system), and the Detection view shows the rule
and how many of its measured keys agreed ("Named P25 Phase 1 4 of 4"), and the
runner-up on the line of the band plan. The park's width is the widest of the
row's rule, the obw= of the covering rules whose width is within x2 of it and
their FIND window's bw=; its length the longest park= of those rules (300 to
2000 ms; 600 ms without one). The MEAS row then also carries: rules= (ok,
nofile, nozone: no rule covers the frequency, bad + rerr=), conf=b<n>l<n>t<n>s<n>
(rates, lags, tones, SYNC slots asked), want= and lost= (asked for, left out:
rates/lags/tones/SYNC), cover= (rules covering), cbad= (lines rejected), robw=
(the fitting / widest obw= Hz), fbw=, rpark=, req_bw=, req_ms=, conf_reads=,
conf_bytes=, conf_ms=; art= (0 no descriptor, 1 sent, 2 an entry did not fit,
then :<rf lines>/<mod lines>/<dc>) and art_file= (entries/bad/lost); match=
(ok, none, nomatch: a dropped or re-park vector, vector, file; merr=), judged=,
nfired=, mbad=, the best rule rid= rlabel= fired= grade= (1 system, 2 family)
agree=<agreed>/<agreed + missed> unmeas= (keys whose measurement did not run)
na=, the runner-up rid2= rlabel2= fired2= grade2= agree2= unmeas2=,
match_reads=, match_bytes=, match_ms=. The rule file is generated on a PC from
the ID / SYNC / FIND rule set (mayhem-build sigid_host sigid_sdr_gen; the format
is described in firmware/common/sigdet_rules.hpp): text, one record a line,
each line ending in ";HH", its CRC-8. It is read per park, a few hundred bytes
to a few KB, never kept in memory; delete it to park without rules.

/SIGDET/ARTEFACT.TXT (test builds only): the receiver's own lines, read once
when Meas is ticked and attached to every measure park, reduced to that park's
tuning and input rate (the park's input is 1 MHz / R, R = 32 down to 2 for the
width). One entry a line, '#' starts a comment, numbers with at most two
decimals:
  dc[,<half Hz>]                 the LO's own line (the measure park's LO is
                                 1 MHz below the park: outside every park band)
  rf,<Hz>,<half Hz>              a line at <Hz> from the park frequency
  rfabs,<Hz>,<half Hz>           a line at an absolute frequency
  clock,<Hz>,<half Hz>           every harmonic of a clock
  mod,<Hz>,<tolerance Hz>,<k>    a line of the modulation spectra and its
                                 harmonics up to k (a symbol rate there is a
                                 receiver line, not the signal's)
  ,fs=<rate> after any entry: only for that input rate.
At most 12 entries; up to 8 RF lines and 4 mod lines go into one park. The
test packages' file comes from Capture recordings (mayhem-build sigid_host
sigid_art_sd.py from artefacts/hackrf_portapack_capture.txt); delete it to
measure without it.

/SETTINGS/position.ini is meant for every Mayhem app (the GPS receiver app's
"Save pos" writes it with source 2, "HackRF GPS"). Same format as the apps'
.ini files, one key=value per line, all integers:
  lat_e7   latitude, 1e-7 degree (WGS84), e.g. 12345678 = 1.2345678
  lon_e7   longitude, 1e-7 degree, e.g. -23456789 = -2.3456789
  alt_m    altitude, metres (0 = unknown)
  source   1 GPS (external module / shell), 2 HackRF as GPS receiver,
           3 typed in by hand, 4 picked on a map
  time     when the position was found, FAT date-time: bits 31-25 year-1980,
           24-21 month, 20-16 day, 15-11 hour, 10-5 minute, 4-0 seconds/2
           (0 = unknown); e.g. 2026-11-12 17:30:00 = 1567394752
  acc_m    estimated horizontal error, metres (0 = unknown)
  sats     satellites used (0 = unknown / not a GPS fix)
A file with source 0, latitude outside +-90, longitude outside +-180 or 0/0
is ignored ("No saved position on SD"). It can be written on a PC too.


LOG FILE (format 2)
-------------------
Tick "Log" on the main view. "Survey" (next to Sig) adds rows for what the app
received but could NOT classify, to write signatures from later; ticking it
ticks Log. Rows reach the card within about 3 s (synced when 2 s have passed,
checked once a second), so a pulled battery loses at most the last 3 s. A
write error shows "LOG! <why>" in red on the status line; the same file is
reopened after 2, 4, 8, 16 s, then every 30 s (a REOPEN row), and after 3
failures in a row a new part is started. Rows that could not be written
meanwhile are counted (lost= in HB and STOP). The status line shows LOG
(detections) or SRV (survey) while the file is open.

Every row has the same 14 columns (plain CSV; no field contains a comma or a
quote). The first line holds the column names:

  uptime_ms,time,event,src,id,label,kind,freq_khz,bw_khz,level,unit,lat,lon,detail

uptime_ms  ms since the PortaPack started (monotonic; the RTC may jump)
time       RTC date and time, YYYY-MM-DD HH:MM:SS
event      see below
src        receiver letters: B on-board BLE, H on-board Wi-Fi, R energy sweep,
           P pattern scan, O DJI DroneID detector, W / E ESP32 add-on, D demo
id         UAS ID or address, RF track (band:uid), NB rule (NB<n>), band ...
label      name of what was detected (or the class, in START / CLASS / HB rows)
kind       remote_id, an RF class tag (AV DV DW CL H24 TOY), a signature kind
           (tracker, light ...), ble, energy, droneid, dji_ble, a pattern class
freq_khz   centre frequency, kHz (sweep, pattern, DroneID, NB rules)
bw_khz     width, kHz
level      number in the unit of the next column
unit       dBFS (on-board receivers, uncalibrated), dBm (ESP32), dB>floor (sweep)
lat, lon   degrees: the drone's position (RID rows); our own position (GPS or
           the manual one) when known in SIG, SCN_*, BLE_SEEN / BLE_SUM,
           NRG_*, ZW_*, FSK_*, FOX*, HB, HB2, HB3 and HB_RX rows; the saved position
           in POS_LOAD / POS_SAVE. Never in RF, PAT, DJI, DID, CAP rows
detail     key=value pairs separated by ';' (keys below; empty ones left out)

Events
  REOPEN   the log reopened after an error (same detail as START)
  RESUME   back from another app, the same file goes on (same detail as
           START, plus gap_ms and from; see KEEPING THE SESSION)
  RESTORE  what came back from the state file (status, live, ghosts, rid,
           survey, screen, gap_s; see KEEPING THE SESSION)
  PIVOT    the app handed over to another one (see OPEN IN APP)
  START    the log opened: detail format, fw (version), build (date), log
           (detections|survey), class, part, lna, vga, amp; unlisted (class
           files past the 32 the wheel lists, only when there are some)
  CLASS    the signature class changed (same detail as START)
  STOP     the log closed (app exit or Log unticked): label = class; rows
           (this file's rows, the STOP row included, the header line not
           counted), lost, why (exit | log_off; listen / pivot / capture: a
           hand-off whose state file could not be written, see KEEPING THE
           SESSION), evictions, requeues. A hand-off with its state file
           writes no STOP: the next instance goes on in the file. Before
           it: a
           SIG_DROP (why=stop) for each signature entry and an SCN_DROP
           (drop=stop) for each scan finding still listed, and the survey's
           last summaries; the entries stay listed
  HB3      the interference scan's heartbeat (classes with SCAN lines; see
           INTERFERENCE SCAN)
  HB, HB2  heartbeat every 60 s, two rows (each under 512 bytes; HB2 starts at
           wifi_frames). HB detail: up_s, cyc_ms (cycle time), cpu (M4 %),
           ble_aa / ble_ok / ble_crc (BLE syncs, CRC good, CRC bad), rid_ok,
           rid_fwd, other_fwd / other_dup / other_lost (other adverts),
           dji_ok, drops, drops_ble, drops_sweep, drops_switch, drops_pat,
           drops_wifi (M4 messages dropped, in total and by receiver), qf
           (M4->M0 queue full), qf_rid, fsk_syncs / fsk_ok / fsk_bad (FSK
           rules incl. Z-Wave: patterns found, frames with a passing check,
           bad length / check or lost; were zw_*), m0_stack_free_w (the UI
           thread's stack never used since boot, in 4-byte words, as
           sysinfo), rid_skip (Remote ID / DJI frames not taken as detections:
           the class has no rid / dji), then gps (fix|nofix|none), survey,
           class_ok, class_bad_line, evictions / requeues (list entries
           pushed out by a full 12 entry table, and those back within 60 s,
           listed again without a NEW), pos_src, pos_age_s. The drops*, qf,
           qf_rid, other_dup and other_lost counters are 16-bit on the M4;
           the app sums them into 32-bit totals (they wrapped at 65,536
           before).
           HB2 detail: wifi_frames, wifi_fcs_ok, wifi_fcs_bad, wifi_beacon /
           _probe / _action, wifi_rid, pat_hits, pat_rx, did_cands, did_dets,
           slices (sweep replies), stalls, partial, i2c_faults, i2c_recov,
           clk_err, entities (list), heap_core / heap_free (M0 bytes), rows /
           lost / log_err / bytes (this log; rows as in STOP, HB and HB2 included), srv_drop (survey rows over the
           rate limit), srv_ble / srv_nrg (survey table entries), usb_drop,
           lna, vga, amp, fsk_nochk (frames of FSK rules without a check),
           fsk_rx (FSK frames the app got), gain_drops (sweep dwells
           dropped because LNA, VGA or AMP changed during them; see GAIN
           CHANGES).
           rid_fwd counts every frame the BLE receiver queued as SOURCE_BLE:
           Remote ID, and also the Fox Hunt view's BLE target / rule frames
           (rid_ok counts Remote ID only). Counters run from the app start.
  RID_NEW / RID_LOC / RID_DROP   Remote ID: level, unit, drone lat/lon; detail
           mac, id_type, ua_type, status, alt_geo_m, height_m, speed_ms,
           heading, vspeed_ms, op_lat, op_lon, op_alt_m, op_loc, operator_id,
           self_id
  RF_NEW / RF_CONF / RF_DROP     energy sweep track (candidate, confirmed,
           gone): label, class tag, freq, width, dB>floor; detail band, conf
           (L M H), duty (%), flat_db, step (the sweep's tune slice of the
           centre), step_off_khz (from the slice's lower edge), step_khz,
           lo_off_khz (where the LO sits in a slice). At 1.2 GHz a video
           verdict whose level repeats at the same slice offset in two other
           slices is dropped (a receiver artefact seen at high gain: 5-8 MHz
           humps ~4.3 MHz above the LO of several slices at once).
  PAT_NEW / PAT_DROP   pattern scan: name, class, channel, dBFS; detail class,
           name, freq_khz, rssi, hits_per_s
  DJI_NEW / DJI_DROP   DJI Bluetooth advert (presence): address, name, match
  DID_NEW / DID_DROP   DJI DroneID bursts (presence): freq, snr_cdb, zc_milli,
           nsym, bursts
  SIG_NEW / SIG_DROP   a signature class rule (a class change drops the old
           class's detections at once, so SIG_DROP names the class they came
           from): id (address or NB<n>), label,
           kind, freq/bw (NB; a raster rule: the channel's frequency, id
           NB<n>@<kHz>), level; detail class, rule (index in the file's
           BLE or NB rules), valid, frames, seen_s, max and why (DROP:
           expired = not heard for 60 s, evicted = pushed out of the full
           list, it may still be there, class = class change, stop = the log
           stopped), requeued=1 (DROP rows only, never NEW: an evicted entry
           heard again within 60 s is listed again silently, its first_s
           kept; its final DROP says requeued=1 and pairs with the NEW and
           the DROP why=evicted of the same id before it; every other DROP
           pairs with the last NEW of its id. RID_DROP, PAT_DROP, DJI_DROP,
           DID_DROP and SCN_DROP rows carry requeued=1 the same way). A class
           change forgets the evicted entries: the new class's first hit on
           an address or NB<n> is a SIG_NEW; NB: conf=low, duty, runs, burst_ms,
           period_ms, run_ms (the longest run of looks with energy, as min=
           counts it; 255 = 255 ms or more); a raster channel: conf=low,
           duty, run_ms (0 in DROP rows), chan (index from f=), chans_on
           (channels of the rule on in its last dwell), chans;
           BLE rules: pos=receiver (lat/lon are our own position, a presence
           log: not where the device is); pos_src, pos_age_s (see above)
  POS_LOAD / POS_SAVE   Setup Load / Save of /SETTINGS/position.ini: label
           the source (GPS, HackRF GPS, Manual, Map), kind position, lat/lon
           the position; detail source (number), alt_m, age_s (-1 unknown),
           acc_m, sats, file
  ZW_NEW / ZW_FRM / ZW_SUM   Z-Wave (src Z): ZW_NEW once per network and
           session (when it is listed), ZW_FRM for every valid frame of a listed
           network, ZW_SUM when it has been quiet for 60 s. id = home ID (hex;
           your own network's identifier: keep these logs private), label,
           kind, freq_khz 908420, bw 200, level dBFS (the frame's mean power),
           own position; detail src, dst (node IDs), type (singlecast,
           multicast, ack, routed), routed, ackreq, seq, len, cc (command class
           byte, when the frame has one), rep / hop (routed frames: repeaters,
           hop), nodes, frames, node_ids
  FSK_NEW / FSK_FRM / FSK_SUM   FSK rules (src F): FSK_NEW once per rule and
           session (when it is listed), FSK_FRM per frame (at most one a second
           a rule; skipped= counts the rest), FSK_SUM 60 s after the last frame.
           id = F<rule number>, label, kind, freq_khz, bw_khz, level dBFS (the
           frame's mean power), own position; detail rule, valid, len (bytes
           after the sync), check (ok | none), dev_khz (measured mean
           deviation), off_khz (carrier offset), rate (bit rate the clock
           settled to), viol (Manchester violations), hex (the first <= 8
           bytes: device identifiers, local only), frames.
  LISTEN   the Audio app hand-off (see LISTEN)
  CW_TEXT  text from the Morse view (see MORSE TEST AND MORSE VIEW), with
           the log on, a row per ~50 characters (at a word's end), at least
           every 20 s while text comes, on Clear and when the view closes:
           src M, id and freq_khz the target, label the text (unsure
           characters in [ ], '*' not in the table; ',' shows as ';' as in
           every label), kind cw, level the SNR, unit dB; detail wpm,
           verdict, sure, unsure, unknown (character counts of the row)
  FOX_START / FOX / FOX_STOP   the Fox Hunt view, FOX once a second (named
           TRK_START / TRK / TRK_STOP, kind track, before 2026-12, when the
           view was called Track). A frequency target runs on its own
           baseband image (the meter), loaded when the view opens (first
           reading after ~0.1 s) and swapped back for detection when it
           closes; below 1 MHz the receiver tunes above the target (before
           build 20 such a target was not tuned at all: the meter kept the
           frequency before it); the receiver counters in HB rows start again from 0
           after each swap. BLE, Z-Wave and FSK targets need no swap:
           src M (meter at a frequency) or B (BLE or frame target); id
           frequency kHz, BLE address, rule<n> (BLE rule), the home ID (hex,
           Z-Wave network) or fsk<n> (FSK rule number); label the target;
           kind fox; freq_khz / bw_khz (meter); level = strongest dBFS
           of that second; lat/lon own position; detail peak_hold, min,
           max (dBFS), lna, vga, amp, clip
           (1 = near full scale in the last 2 s), meter: mean, floor,
           pulse_ms (median pulse start to start) and width_ms, both 0
           unless the pulse train is regular and current, pulse_st (none:
           no pulse lately; wait: pulses, too few yet to judge; irr: pulses
           at irregular gaps, no period given; ok: the latest gap agreed with
           the median within 20 % for 4 new pulses in a row, cleared when no
           pulse comes within 3 periods, 0.25-5 s), reports, below 30 MHz
           cw, cw_why, cw_wpm, cw_snr, cw_off_hz (see MORSE TEST); BLE,
           Z-Wave and FSK targets (src B, no frequency or width): pkt_s
           (frames a second); pos_src, pos_age_s
  Survey rows (Survey ticked; at most 30 at once, then 1 a second):
  BLE_SEEN an advertiser no detector or rule took, first heard (once per
           address per session: the last 64 addresses reported are remembered,
           so one evicted and heard again gets no second BLE_SEEN; the tables
           and that memory stay across class changes; only BLE dwells of a
           class with BLE add to it): id address,
           level = strongest dBFS; detail pdu (the PDU types heard, '+'
           separated: ADV_IND, ADV_NONCONN_IND, ADV_SCAN_IND, SCAN_RSP; a
           scan response is the same entry and fills in its data), addr_type (public|random), cid (company
           ID, hex) and mfr (first <= 8 bytes after it, hex), uuid (16 bit
           service UUIDs, '/' separated), sd (service data UUID), len (AdvData
           bytes), name (1 = it has a name; the name is not logged), n (frames
           received), n_new (since its last row), rssi_min, rssi_max,
           gap_min_fwd_ms (shortest gap between frames forwarded: the M4
           passes an unchanged advert at most once a second, so values under
           1000 only appear for changing payloads; it is not the advertising
           interval), seen_s, ch (37+38+39 heard on); sd_data = the first <= 8
           bytes of the service data after its UUID (hex)
  BLE_SUM  the same, every 5 min while still heard, when its table slot is
           needed (32 slots by address, no time expiry: the one heard longest
           ago goes), and at the end
  NRG_NEW  energy in a sweep dwell that no confident detector took (no label or
           a low confidence one; mean >= 4 dB, or max hold >= 10 dB in 2 looks
           or more), once seen in 2 dwells (once per band and 1 MHz cell per
           session, last 64 remembered): id band, label the
           class tag of a wide segment over it (e.g. WFI = Wi-Fi traffic),
           freq (strongest point), bw (width of the run of points), level max
           hold dB>floor; detail band (custom bands of a class also lo_mhz,
           hi_mhz, class), mean_db, duty (% of looks, max of the dwells),
           dwells, dwells_new, seen_s, conf, pt_khz (point spacing). Not
           logged: a run whose strongest point is the band's first or last
           point (those points read high on the device: rows came at exactly
           420.000, 156.000, 449.999 MHz ...), and the receiver's own clock
           lines: within one point (at most 500 kHz) of a multiple of 10 MHz
           and at most 2 points or 1 MHz wide (as the interference scan
           leaves them out). An emitter right on a band's end point needs a
           band one point wider
  NRG_SUM  the same every 5 min while seen again (16 slots), at the end, and
           at a class change for the old class's custom bands (those entries
           go; the built-in bands' stay)
  NB_CHANS a raster NB rule's channels, once a minute per rule (at a dwell
           of its band): src R, id NB<n>, label the rule's, kind, freq_khz
           its first channel, bw_khz, level = channels with a hit, unit
           channels; detail class, rule, step_khz, chans, chans_on, map (a
           character a channel from f= on: '+' a hit in that dwell, 'o' a
           point over db= that failed duty / peak / min, '.' nothing): what
           is on beyond the 10 listed

Size: detections only, a few kB an hour without drones (HB rows ~0.6 kB a
minute: ~40 kB/h). Survey: the first build measured 1.15 MB/h in testing (1304
rows in 17 min, most of them repeated first-seen rows); with one BLE_SEEN per
address and one NRG_NEW per cell per session it should be ~0.1-0.2 MB/h at
home. The rate limit caps survey rows at ~3,600 an hour (~0.8 MB/h, a crowd),
so an 8 hour night is at most ~7 MB.


CAPTURES (IQ for the PC tool)
-----------------------------
Start a capture from a detection's detail view (Cap, for every rule, also
one that opens in another app, see OPEN IN APP), from the Fox Hunt view (Cap) or from the main view's Target button (a typed frequency, or
one of the survey's last unknowns: NRG energy events and unmatched BLE
advertisers, newest first; Survey must be on to collect them). Signature
Detect hands over (see KEEPING THE SESSION) and its capture view opens with the
stock capture baseband: the frequency field, gains, the stock bandwidth (=
sample rate) options, the stock RecordView (record button, file name, time
left on the card) and the stock waterfall. "Detect", or the title bar's Back
(build 23; it went to the menu before), returns to Sig Detect on the screen
it left (the Detection view, the Fox Hunt; from Target: the list), the list
and the log file as they were.

  Rate:   preset from the target (2.5 x its width, at least 500k; BLE 2000k;
          Z-Wave 500k), any stock option can be chosen. C16 below 1500k, C8
          from 1500k on (as the stock Capture app). Bytes per second: C16 = 4 x
          rate, C8 = 2 x rate (500k: 2 MB/s; 1000k: 4 MB/s; 2000k C8: 4 MB/s;
          4000k C8: 8 MB/s). The status line shows kB/s, the size of one
          capture and the free space (red when the card cannot hold it or one
          capture is over 500 MB). Above 2.5 MHz the M4 may drop samples (stock
          note); a fast card is needed above 1 MHz C16 / 2.25 MHz C8.
  Dur:    5 s, 10 s, 30 s (stops by itself) or man (stop with the button).
  device OFF / device ON:  the state of the device being captured. Record the
          baseline with OFF and the device active with ON: the two files of a
          pair share a pair number.
  Lbl:    a short label (letters, digits, - and _), Ant: an antenna note.

Files: /SIGDET/CAPTURES/<YYYYMMDD>_<HHMMSS>_<label>/ (made at the first
recording of the view; the label at that time), per capture:
  P<nn>_OFF.C16 (or .C8)  IQ, unchanged stock format: interleaved I, Q; C16
                          little endian int16, C8 int8
  P<nn>_OFF.TXT           the stock metadata: center_frequency=<Hz> and
                          sample_rate=<Hz>, plus latitude=, longitude=,
                          satinuse= when a GPS position was known
  P<nn>_OFF.SIG           the sidecar below
  (P<nn>_ON.* the same for the ON capture; a name already taken gets _2, _3)
Pairs: a capture joins the current pair unless that pair already has its state;
then pair nn+1 starts (OFF, ON -> P01_OFF, P01_ON; OFF -> P02_OFF ...).

The .SIG sidecar, format 1: key=value lines (CRLF), in this order:
  format=1
  file=P01_OFF.C16          data file (same folder)
  metadata=P01_OFF.TXT      stock metadata file
  center_hz=908420000       tuned centre frequency, Hz
  sample_rate=500000        Hz (the stock bandwidth option)
  sample_format=cs16        cs16 or cs8
  bb_filter_hz=1750000      baseband (anti-alias) filter of the capture
  lna=32 / vga=30 / amp=0   gains, dB / dB / 0-1 (three lines)
  time=2026-11-12T20:15:00  RTC at the start
  uptime_ms=1234567         PortaPack uptime at the start
  duration_ms=10000         from the data size (bytes / bytes per second)
  bytes=20000000            data file size
  dropped_pct=0             samples dropped while recording, % of
                            received_bytes (1 if any at all; > 1: the file's
                            timing is not continuous, don't use it for timing)
  received_bytes=20000000   bytes the baseband streamed for the file
  dropped_bytes=0           ... of them dropped (no empty buffer: the SD writes
                            fell behind); stream bytes, before any C8
                            conversion of the file
  dropped_buffers=0         dropped_bytes in write buffers (rounded up)
  write_size=16384          the capture thread's write buffer, bytes
  wall_ms=10000             start to stop, wall clock (duration_ms comes from
                            the data: a short duration_ms means drops)
  state=off                 off or on
  pair=P01                  shared by the OFF and ON files of a pair
  label=door_remote
  target_kind=zwave         manual, fox (track before 2026-12), rf, nb, ble,
                            energy, zwave, pattern,
                            droneid, remote_id, dji_ble, sig, fsk (target_extra
                            rule=<n>;bw_khz=<bw>)
  target_label=ZW 1A2B3C4D  the detection's name (local file: addresses and home
                            IDs may appear here)
  target_extra=home=1A2B3C4D;...   key=value;... about the target: bw_khz,
                            band, bw_seen_khz, db, class, conf, class_file,
                            rule_idx, rule, cid, mfr, uuid, sd, pdu_hdr, addr,
                            channel, home, and target_hz=<Hz> (the target's
                            own frequency) when the capture was tuned off it
  survey_log=LOGS/SIGDET_20261112201000.CSV   the session log, empty if off
  survey_uptime_ms=1200000  uptime of the row / detection it came from, 0 none
  firmware=<version>
  build=<build date and time>
  antenna=<note>
Log rows (session CSV, when Log was on): CAP_START and CAP_STOP, src C, id =
P01_OFF, label, kind capture, freq_khz, bw_khz = rate / 1000; detail state,
pair, folder, file, rate, lna, vga, amp, target, and on CAP_STOP duration_ms,
bytes. (The capture view appends them to the file Signature Detect was writing.)
CAP_START is written when Record is pressed, before the recording starts (the
recording begins up to a second later); CAP_STOP after the files are saved.
CAP_FAIL (no CAP_STOP) means the recording could not start. Nothing is written
to the card from the screen while a recording runs.
