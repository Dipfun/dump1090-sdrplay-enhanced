# Accuracy of messages corrected by V2

`tools/bench-v2-truth.py` generates 8 MHz signals with known content, has `dump1090` decode them, then compares each message received with the message sent. It requires Python 3 and NumPy.

```sh
python3 tools/bench-v2-truth.py
```

The four scenarios are noise only (`noise`), weak signals (`weak`), pairs of overlapping messages (`overlap`) and dense traffic with Mode A/C replies (`dense`). Use `--scenario`, `--runs`, `--seconds` and `--seed` to adjust the measurement, and `--json` to keep each wrong message.

## The quality threshold

The decoder gives each reading a quality score from 0 to 1000. Wrong corrections usually have a low score. The searches that can flip up to 5 bits (`mitm` and `hdr`) therefore require a minimum score:

| Corrected bits | Reading with phase | Reading without phase |
|---|---|---|
| 2 or 3 | 600 | 500 |
| 4 | 650 | 550 |
| 5 | 700 | 600 |

`--v2-soft-quality` changes the value 600, and the other thresholds follow. The value 0 removes this check.

## Results

Each scenario represents 160 seconds of signal, with 80 aircraft known to the decoder and seeds 301 to 308. These seeds were not used to choose the thresholds. "Before" corresponds to `--v2-soft-quality 0`. Each cell gives the share of wrong messages, then the number of wrong messages out of the total.

| Corrected bits | Overlap, before | Overlap, after | Dense, before | Dense, after |
|---|---|---|---|---|
| 0 | 0.00% (5 / 477,376) | 0.00% (5 / 477,553) | 0.00% (1 / 317,452) | 0.00% (1 / 317,501) |
| 1 | 0.05% (12 / 25,294) | 0.05% (12 / 25,315) | 0.03% (7 / 25,066) | 0.03% (7 / 25,087) |
| 2 | 0.27% (9 / 3,363) | 0.30% (10 / 3,365) | 0.07% (3 / 4,421) | 0.05% (2 / 4,407) |
| 3 | 0.58% (13 / 2,229) | 0.45% (10 / 2,221) | 0.18% (4 / 2,218) | 0.05% (1 / 2,205) |
| 4 | 1.3% (20 / 1,594) | 0.92% (14 / 1,526) | 1.1% (14 / 1,250) | 0.49% (6 / 1,221) |
| 5 | 4.8% (39 / 813) | 1.4% (9 / 625) | 4.0% (16 / 401) | 0.63% (2 / 316) |

Across the four scenarios, wrong messages drop from 152 to 88 and exact messages go from 1,618,850 to 1,618,718. With weak signals, no correction of 2 bits or more was wrong, before or after. Noise alone produced 2 wrong messages in both cases.

A second measurement confirms this setting on other signals (seeds 9001 to 9016, 320 seconds per scenario; 9001 to 9006 and 120 seconds for weak signals). It counts only the `mitm` and `hdr` corrections, the only ones subject to the threshold:

| Scenario | Exact, before | Exact, after | Wrong, before | Wrong, after |
|---|---|---|---|---|
| Overlap | 9,158 | 8,735 (−4.6%) | 168 | 68 (−60%) |
| Dense | 10,405 | 10,149 (−2.5%) | 91 | 23 (−75%) |
| Weak signals | 2,590 | 2,504 (−3.3%) | 0 | 0 |

A refused correction is not always a lost message: the decoder may still read it another way. Over all messages, the number of exact messages changes by less than 0.02% in each scenario.

Almost all wrong messages carry the address of an aircraft that is really being tracked: they do not create ghost aircraft, but they can distort its position, altitude or speed.

Some DF11 messages carry a wrong interrogator code with an exact aircraft address. The protocol does not protect these 7 bits. The tool counts them separately (`iid`), not as wrong messages.

## Limits

The model does not simulate multipath or receiver defects, and its traffic is fictional. These figures make it possible to compare corrections with each other. They do not predict the error rate of a station.

## Measuring on a station

`--v2-frame-log file` records each message decoded by V2: 12 MHz timestamp, content, number of corrected bits, correction method and whether signal separation was used. The file grows without limit, by about 50 bytes per message.
