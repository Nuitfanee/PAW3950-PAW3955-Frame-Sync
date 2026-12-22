# Mouse Frame Synchronization for the PAW3950 and PAW3955: Design and Implementation

[简体中文](./README.md) · **English**

Higher mouse polling rates and sensor sampling rates alone cannot guarantee low end-to-end latency. Without coordination, the sensor may finish sampling just after the mouse sends its radio packet, or the receiver may have a report ready just after the host polls the USB endpoint.

Frame synchronization coordinates sensor sampling, radio transmission, and USB polling. The goal is to let the sensor finish sampling as late as possible while still delivering the motion data in time for the intended USB IN transaction. This minimizes unnecessary waiting at each stage.

[Time base](#timebase) · [USB to RF](#usb-rf) · [RF to sensor](#rf-sensor) · [Hardware](#hardware) · [Report delivery](#delivery) · [Recovery](#recovery) · [Timing model simulation](#simulation)

## Two stages of frame synchronization driven by USB timing

**Timing flows from the host to the sensor. Motion data travels in the opposite direction.** A wireless mouse cannot observe the host's USB start-of-frame (SOF) events directly. Instead, the receiver uses the timing of radio slots to pass the USB timing reference to the mouse.

- **Stage 1: USB-to-RF phase control.** The receiver measures the phase error of the radio slots relative to SOF. It sends the error back to the mouse in an acknowledgment (ACK). The mouse adjusts its slot schedule, and the receiver checks the result on subsequent uplink packets.
- **Stage 2: RF-to-sensor phase tracking.** The mouse uses the corrected slot schedule to determine when each report will take motion data from the accumulator. It works backward from that deadline to schedule the sensor writes and read, so the latest valid motion sample reaches the accumulator in time.

The two stages share `U`, the next scheduled radio slot on the mouse's clock. The receiver sends a relative error, and the mouse applies the correction on its own timeline. The timers do not need a common origin.

```text
          Timing ↓                                 ↑ Motion data
┌───────────────────────────────────────────────────────────────────┐
│                        High-speed USB host                        │
└────────────────┬─────────────────────────────────┬────────────────┘
    SOF / 125 µs ↓                                 ↑ Successful IN
┌────────────────┴─────────────────────────────────┴────────────────┐
│                           Receiver MCU                            │
├─────────────────────────────────┬─────────────────────────────────┤
│ Stage 1: measure USB/RF phase   │ Confirm delivery, free record   │
│ Filter SOF to obtain S          │                ↑                │
│ Capture CRCOK in hardware: C    │ Load and arm the USB endpoint   │
│ Recover A = C − L + B           │                ↑                │
│ Compare the phases of A and S   │                ↑                │
│ Find shortest phase error e     │ Deduplicate, reconstruct, queue │
│   ↓ Send phase feedback         │        ↑ Valid uplink           │
└────────────────┬────────────────┴────────────────┬────────────────┘
    Phase in ACK ↓                                 ↑ Timing + motion
                     Bidirectional 2.4 GHz link
┌────────────────┴─────────────────────────────────┴────────────────┐
│                             Mouse MCU                             │
├─────────────────────────────────┬─────────────────────────────────┤
│ Stage 1: correct rate and phase │ Build and transmit in the slot  │
│   ↓ Update slot schedule U      │                ↑                │
│ Stage 2: track RF phase         │ Take data at first opportunity  │
│ Derive report time R from U     │                ↑                │
│ Schedule sensor writes and read │ Published X and Y deltas        │
│ Arm and start the frame at T0   │                ↑                │
│ Trigger two writes and one read │ Validate and add atomically     │
└────────────────┬────────────────┴────────────────┬────────────────┘
     SPI control ↓                                 ↑ Motion data
┌────────────────┴─────────────────────────────────┴────────────────┐
│                          Optical sensor                           │
└───────────────────────────────────────────────────────────────────┘
```

Offline calibration sets the target RF phase offset. It stays fixed at runtime. The mouse first aligns the slots using phase feedback. Once locked, it estimates the clock frequency offset over longer intervals to reduce the need for repeated phase corrections. If the USB endpoint is busy, the queue retains pending data. Queue depth never drives the phase loop.

A wired mouse skips stage 1. It tracks SOF directly and schedules sensor access around its own report deadlines. Both paths use the same sensor frame control, sample validation, and motion accumulation logic.

The parameters and register sequences below apply to the hardware configurations described. They do not imply that both sensors have identical register maps or exposure timing. The simulation results apply only to the stated model and inputs.

<a id="timebase"></a>

## 1. Timing objectives and time base

### 1.1 How asynchronous sampling affects reported motion

When sampling and report generation run asynchronously, different numbers of sensor frames can finish in consecutive report windows. This makes the reported displacement vary even when the mouse moves at constant speed.

Consider a sensor running at 12,000 frames per second and a mouse generating one report every `125 µs`. Each report covers 1.5 frames on average. If the mouse counts only complete frames, consecutive windows alternate between one frame and two. At four counts per frame, the host receives alternating deltas of 4 and 8, still averaging 6.

Even if both rates are set to 8 kHz, independent clocks drift. At a relative frequency offset of `100 ppm`, the phase difference grows by one microframe in just `1.25 s`. Aligning the clocks once at startup is not enough.

**Synchronization also aims to reduce the age of the data at delivery.** For a given USB IN transaction, a later latch time means a younger sample. But delaying a read by `1 µs` can cost another `125 µs` if the endpoint misses that IN. Schedule events in this order of priority:

1. Deliver valid motion, button transitions, and wheel events without loss, duplication, or reordering.
2. Identify the earliest eligible delivery opportunity the system can reliably meet.
3. Latch sensor data as late as the processing budget for that opportunity permits.
4. Submit ready data at the first eligible opportunity. Do not hold it for another sample.

### 1.2 Four distinct periods

| Symbol | Definition | Event |
| --- | --- | --- |
| `Pusb` | USB time base: `125 µs` at high speed, `1,000 µs` at full speed | SOF. Actual endpoint service opportunities depend on bus speed, endpoint descriptors, and host scheduling. |
| `Q` | Nominal radio slot period, selected by mode | Advance the radio schedule and adjust the next slot if necessary. |
| `P` | Sensor control period, `125 µs` on the timed path | Start a sequence of control writes and a read. |
| `H` | Report period in microseconds: `1,000,000 / polling rate in Hz` | Take the available motion deltas from the accumulator. |

With `Q=500 µs`, `H=250 µs`, and `P=125 µs`, one radio slot spans two report windows and four sensor control periods. The protocol determines how the two reports fit into a radio packet. One transmission does not necessarily correspond to one sensor read or one USB IN transaction.

| Polling rate | 8 kHz | 4 kHz | 2 kHz | 1 kHz | 500 Hz | 250 Hz | 125 Hz |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Report period `H` (µs) | 125 | 250 | 500 | 1,000 | 2,000 | 4,000 | 8,000 |
| Nominal control periods per report `H/P` | 1 | 2 | 4 | 8 | 16 | 32 | 64 |

### 1.3 Hardware responsibilities and calibration

Use hardware to timestamp events, trigger transactions, and move data. The MCU checks status, switches transactions, and validates samples. As long as it completes the switch before the deadline, interrupt jitter does not shift the start of the read.

| Phase | Work | Result |
| --- | --- | --- |
| Offline calibration | Measure packet timing offsets, sensor timing, endpoint loading time, and worst-case preemption. Check actual IN transactions and data age on representative hosts. | Select the RF phase target, sensor phase pair, timer compare template, and guard times for each hardware configuration and rate. |
| Link setup or rate change | Load the profile while keeping ordinary input active. The receiver establishes SOF and RF references. The mouse prepares the frame control resources. | Stage 1 starts correcting phase. Once locked, it supplies the slot schedule to stage 2. |
| Steady state | The mouse corrects frequency and phase from feedback and schedules sensor access using the timing table. | Each report takes the deltas already in the accumulator. The endpoint submits at the first eligible opportunity. |

### 1.4 Tracking SOF

For high-speed USB, take a 14-bit frame counter `f` and an SOF timestamp `t` in the same clock domain. Prefer hardware capture. If only interrupt timestamps are available, predict SOF from the frame counter and filter the observations. The first valid observation establishes the local reference `S`. For subsequent observations:

```text
df = (f − f_prev) mod 16384
S_pred = S_prev + df × 125
d = t − S_pred
```

Do not advance the reference twice when `df=0`. The transition from `16383` to `0` counts as one step. For `df` from 1 to 8 and `|d|≤8 µs`, start with the predicted value. Sum each group of eight qualifying deviations with their signs. Only when the absolute sum reaches `16 µs` does the reference move by `1 µs` in the direction of the sum. Opposite deviations cancel, while sustained drift gradually shifts the reference.

For advances of 1 to 8 steps with `|d|` in `9…1,000 µs`, the receiver continues on the predicted timeline. A wired mouse tracks the sign of the deviation instead. After 64 consecutive deviations in the same direction, it adds the smallest magnitude in that group with the common sign to the reference. A sign change restarts the count. If the counter advances more than 8 steps, or changes with `|d|>1,000 µs`, the receiver establishes a new reference. A wired mouse cancels pending schedules and waits for a new reference.

<a id="usb-rf"></a>

## 2. Stage 1: USB-to-RF slot phase control

### 2.1 Recovering the radio slot

The receiver captures the radio's `CRCOK` event with a hardware timer. Call this timestamp `C`. Packets of different lengths finish at different times even when they start in the same slot. Subtract the packet-specific offset `L` from the slot start to `CRCOK`, then add the mode-specific reference offset `B`. The resulting reference `A` can be compared with SOF.

```text
Slot start             = C − L
Next scheduled slot    next = C + Q − L
RF reference           A = next − Q + B = C − L + B
```

`Q` cancels when computing `A`, but predicting the next slot still requires it. In the table, `N` is the number of slots per group. The two values of `L` for ordinary packets correspond to duration flags 0 and 1, respectively. Times are in microseconds. Recalibrate `L` if the radio bit rate, packet format, or capture event changes.

| Mode | `Q` | `N` | Index within group | `B` | Ordinary packet `L` |
| ---: | ---: | ---: | --- | ---: | ---: |
| 0 | 500 | 40 | Even indices from 0 to 39 | 175 | 275 / 255 |
| 1 | 1,000 | 20 | Even indices from 0 to 19 | 175 | 275 / 255 |
| 2 | 2,000 | 10 | 0 to 9 | 175 | 275 / 255 |
| 3 | 4,000 | 5 | 0 to 4 | 175 | 275 / 255 |
| 4 | 4,000 | 5 | 0 to 4 | 150 | 250 / 230 |

If the capture register stores only the low 32 bits, reconstruct the latest capture as `now64−((now_low−capture_low) mod 2^32)`. The delay before processing must be shorter than one wrap of the low word. If a later packet has overwritten the capture, discard the observation for phase measurement.

**Slot continuity.** The first valid packet initializes the history. For subsequent packets, use the 16-bit group number `slot` and the index `index` within that group:

```text
gap   = (slot − slot_prev) mod 65536
steps = gap × N + index − index_prev
next_pred = next_prev + steps × Q
```

First check packet integrity, session, mode, sequence number, and index. Tracking also requires `0≤L<Q`, `gap≤3`, increasing indices within a group, `|next−next_pred|≤250 µs`, and a `next` time still in the future. Update history only after all checks pass. Acknowledge duplicates if necessary, but do not measure their phase twice. An unscheduled first-motion packet carries data only. After a mode change or a gap in observations, reestablish the correspondence between packets and slots.

### 2.2 Computing the shortest phase error

The receiver compares `A` and the SOF reference `S` on the same timer. The latest raw SOF must be no more than `500 µs` old, and the latest valid RF observation no more than `20 ms` old. Generate feedback only if both references are valid, time has not gone backward, and the radio schedule is continuous.

Let `φ` be the target phase offset of `A` relative to `S` for this profile. It is a position within the microframe, not the radio transmission time or the start of an IN transaction. During offline calibration, consider only positions that meet the limits on missed service opportunities and timing margins. Choose a position that gives low data age at delivery and tolerates jitter. The examples below use `φ=95 µs`.

```text
Measured phase   a = (A − S) mod 125
Feedback error   e = wrap125(φ − a)
wrap125(x)         = ((x + 62) mod 125) − 62
```

Here `mod` returns a nonnegative remainder. In whole microseconds, `wrap125` maps the error to `−62…+62`, choosing the shortest direction to the target. A positive error moves the slot later, a negative error moves it earlier, and zero means the phase is on target.

**Example 1: move the slot later.** In mode 0, `Q=500`, `B=175`, and `L=275`. The receiver observes `S=10010` and `C=10194`. All times are in microseconds:

```text
next = 10194 + 500 − 275 = 10419
A    = 10194 − 275 + 175 = 10094
a    = 94 − 10           = 84
e    = wrap125(95 − 84)  = +11
```

**Example 2: cross the microframe boundary.** For `a=5 µs`, direct subtraction gives `95−5=90 µs`. Moving in the opposite direction across the boundary takes only `35 µs`. Thus `wrap125(90)=−35`, and the mouse should advance the slot.

**Phase identifies a position within a period, not the period itself.** Two references `125 µs` apart have the same phase. Even with `e=0`, use report sequence numbers, the service schedule, and completion records to check which IN transaction delivered a report.

### 2.3 Feedback and acknowledgment

The receiver returns the phase error in the ACK. The mouse checks length, version, session, and integrity, followed by the slot and sequence number. The feedback slot may trail the local counter by at most two counts, and the error must be in `−62…+62 µs`. Once the mouse has feedback history, it accepts a new observation only if the signed sequence difference is positive after accounting for 16-bit wraparound.

If the protocol supports acknowledgment of feedback sequence numbers, the receiver keeps only one feedback item outstanding. Retransmissions carry the same sequence number and contents. The mouse echoes the accepted sequence number in a subsequent uplink packet. If the acknowledgment times out or the observation expires, stop retransmitting. Both ends must advance the feedback generation before resuming. Ignore feedback from older generations.

**Acceptance does not mean execution.** Once the receiver gets the acknowledgment, it computes the next error from a fresh, valid observation. Without sequence acknowledgments, it sends only the latest error and never retransmits an old correction. Both paths filter duplicates by sequence number. A duplicate neither resets the step budget nor refreshes the feedback timestamp. Only the acknowledgment-capable path repeats an acknowledgment.

### 2.4 Acquiring lock and correcting phase

During acquisition, the priority is to reduce the initial phase error. Once locked, the loop suppresses small fluctuations and distinguishes isolated spikes from sustained loss of lock. Only newly accepted, valid feedback advances the state counters.

| State | Error handling | Transition |
| --- | --- | --- |
| Acquisition | Allocate steps from the error immediately, without waiting for lock. | Lock after 3 consecutive absolute errors no greater than `5 µs`. Reset the count on any larger error. |
| Tracking | Stop phase steps inside the deadband. Outside it, allocate steps while the error remains within the limit. | Enter the outlier check if the absolute error exceeds `15 µs`. |
| Outlier check | Suspend steps and discard the current frequency estimation window. Do not correct for an isolated spike. | Lose lock after 3 consecutive errors beyond the limit. If the error returns to within `15 µs` first, clear the count and resume tracking. |

Set the deadband offline using measured jitter and the error budget for the profile. With a deadband of `±1 µs`, for example, neither `e=+1` nor `e=−1` triggers a phase step in steady state. The lock thresholds govern state transitions only. If the error exceeds the sensor scheduling budget, stop using that reference immediately, even if the loop is still locked.

When a correction is needed, the mouse applies a gain of one quarter. Each step is `1 µs`: positive delays the slot, negative advances it. Each new budget replaces the old one. Only the division remainder carries over.

```text
total     = e + remainder
q         = trunc_toward_zero(total / 4)
remainder = total − 4 × q
budget    = clamp(q, −8, +8)
```

For an initial `e=+11`, the result is `+2` steps with a remainder of `+3`. If the next error during acquisition is `−14`, then `total=−11`, yielding `−2` steps and a remainder of `−3`. Clear the old budget and remainder on entry into the deadband, an out-of-limit condition, or a state transition. This prevents stale corrections from resuming later.

### 2.5 Compensating for long-term clock drift

Phase steps remove the current error, but the clocks continue to drift. A relative frequency offset of `100 ppm` adds `6 µs` of error every `60 ms`. With phase feedback alone, the feedback interval limits how fast the loop can respond. Once locked, the mouse therefore estimates how much to lengthen or shorten the slot period.

Match observations to **transmit slots**, not ACK arrival times. Keep snapshots of the cumulative corrections only for slots that could still receive feedback. For observations `m` slots apart, subtract the snapshots to recover the phase steps `p` and period corrections `f` actually applied between them. Both are in microseconds, with a delay counted as positive.

```text
Correction required     r = wrap125(e_new − e_old) + p + f
Nominal duration        t = m × Q
Period correction     ppm = 1,000,000 × Σr / Σt
```

Delaying a slot reduces the observed error, so add the corrections back into the estimate. Suppose the mouse delays the schedule by a total of `2 µs` over `100 ms`. If the error falls from `+3` to `+1`, the underlying drift is zero. If the initial and final errors are equal, the `2 µs` exactly canceled the drift, so the period should increase by `20 ppm`. This is the **total** correction rate. Do not add it to the previous rate.

To exclude ambiguity by a whole cycle, each interval must satisfy `t × maximum offset (ppm) / 1,000,000 + |p+f| + combined error bound of both observations < 62.5 µs`. If this condition fails or the transmit slot cannot be matched, discard the window and suspend period correction. If the protocol cannot uniquely identify the observed slot, use phase feedback alone.

The measurement accuracy determines the window length. A combined error of at most `2 µs` at the two ends of a `1 s` window contributes at most `2 ppm` of estimation error. Update the rate once per complete window. Use calibrated limits for both the change per update and the absolute rate. Keep the previous rate while collecting a normal window. If estimation is interrupted, clear the rate and accumulator and wait for a complete new window before resuming.

### 2.6 Advancing the slot schedule

One scheduler applies both frequency and phase corrections. Let a correction be eligible every `k` slots, with `k=1` if every slot is adjustable. For an integer rate in ppm, precompute `inc=k×Q×ppm` whenever the rate changes. Each time the magnitude of `acc` reaches `1,000,000`, apply `1 µs` of period correction. Apply at most one step per opportunity. Never adjust the system counter itself.

```text
On each radio slot:
    U = U + Q
    if slot is ineligible, feedback has expired, or outlier check is active: return
    if period correction is enabled: acc = acc + inc
    if period correction is enabled and abs(acc) >= 1,000,000:
        step = sign(acc); acc = acc − step × 1,000,000
    else:
        step = sign(budget); budget = budget − step
    U = U + step
    record the actual step by source
    if step is nonzero: invalidate the old phase snapshot
```

For `Q=500 µs`, `k=1`, and `+20 ppm`, the correction accrues at `0.01 µs` per slot. The schedule moves later by `1 µs` every 100 slots. If both corrections are due, period correction takes priority. The phase step remains pending for the next eligible slot unless new feedback replaces the budget.

Each eligible opportunity permits only `1 µs` of adjustment. Thus `k × Q × maximum offset (ppm) / 1,000,000` must be less than `1 µs`, with enough headroom for phase correction. If this condition fails, phase feedback alone cannot guarantee lock either. Shorten the adjustment interval, improve clock accuracy, or disable synchronization for that profile.

<a id="rf-sensor"></a>

## 3. Stage 2: Tracking the RF schedule with sensor frames

### 3.1 Aligning reports and locating the motion snapshot

Stage 1 provides the scheduled time `U` of the next radio slot. A report, however, may take its motion data well before transmission. Stage 2 first converts `U` to a report reference `M`, then corrects the local report schedule. Using the modes in Section 2.1, with times in microseconds:

```text
Modes 0, 1, 2: M = U − Q + 175
Mode 3:        M = U − 4000 + 175 + 145
Mode 4:        M = U − 4000 + 150; if M >= 116, subtract another 115

F  = M + (t_calc − t_read) − 32
δ  = wrapH((F mod H) − (R0 mod H))
Rc = R0 + δ
```

`t_read` is the time the mouse reads the phase snapshot, and `t_calc` is the time it starts the calculation. `R0` is the previously scheduled time of the next report. `wrapH` returns the shortest signed distance within period `H`, preserving the original sign at exactly half a period. `U` already includes the period corrections and phase steps applied in stage 1. Do not apply `ppm` or `e` again.

1. Check the snapshot version, period, and age. Keep `R0` if the snapshot is invalid, time has gone backward, or the candidate time is negative.
2. Select a guard time of `g=32 µs` or `60 µs` for the active path. If `δ=0`, mark the snapshot as used. Otherwise, adopt `Rc` and mark the snapshot as used only if `Rc>t_check+g`. The `−32` in the formula is a phase adjustment, independent of the guard time.
3. Read the clock again just before committing the schedule. If the selected time is no later than `t_final+g`, advance it by whole multiples of `H` until it clears the guard. The result is `R`. Use it to schedule sensor access only when the session, mode, lock state, and residual error meet the profile requirements.

`R` is a scheduled time. What actually determines whether a delta enters report `j` is `X[j]`, the instant that report takes a snapshot of the accumulator.

| Path | How to identify `X[j]` |
| --- | --- |
| Wireless, report built before transmission | Use the instant the report takes X/Y from the accumulator. The later transmit slot cannot replace the contents of an already built report. |
| Wireless, motion read at packet assembly | Use the snapshot at the start of packet assembly. Latch the reference and build the packet first. Calculate later corrections afterward so they cannot delay this transmission. |
| Wired | Use the actual snapshot in the local report task. Calibrate its offset from SOF offline, allowing for the work from snapshot to endpoint submission and the guard time. |

Schedule against the earliest possible snapshot. If the report task can run `2 µs` early, either move `X[j]` earlier by `2 µs` or include that time in the guard, but not both. Neither `TXEN`, the end of the radio packet, IN completion, nor a host callback identifies the snapshot time.

### 3.2 Selecting the phase pair offline

Once the snapshot deadline is known, work backward to find the latest possible read start. Let `P=125 µs` be the control period. Use `Z=S` for wired operation and `Z=R−75` for wireless operation. `p1` sets the frame start, while `p1` and `p2` together set the interval inside the frame. `W_pub` covers the maximum expected time from the second `CC2` event until the sample reaches the accumulator. `G_tx` is an additional guard. All times below are in microseconds:

```text
Candidate start      c = Z + p1
In-frame interval    D = (p2 − p1 + 125) mod 125, 12 <= D <= 105
Control writes       T0 + 2, T0 + 6
Transaction switch   Trigger at T0 + 9.75; finish before T0 + D − 1
Read start           Tread  = T0 + D + 1
Result check         Tcheck = T0 + D + 16
Delivery constraint  Tcheck + W_pub + G_tx <= X[j]
```

Scheduling guards can shift the candidate `c`. Always calculate from `T0`, the start time the hardware actually accepts. Enumerate `p1,p2∈[0,124]` offline. Check the transaction switch, read completion, publication, and next-frame deadlines for each pair. Among feasible pairs, first preserve a validated `D`, then select the latest valid latch in the same report window. Changing `D` requires revalidating the sensor's behavior.

**Default phases.** The wired pair `(44,90)` gives `D=46` and a candidate start of `S+44`. The read starts at `S+91` and the result check occurs at `S+106`. The wireless pair `(119,50)` gives `D=56` and a candidate start of `R−75+119=R+44`. The read starts at `R+101` and the check occurs at `R+116`. These times assume the hardware accepts the original candidate without rescheduling. For a snapshot at `+125 µs`, the nominal windows after the check are `19 µs` and `9 µs`, respectively. They must cover interrupt response, validation, and publication.

**Wireless example at 8 kHz.** Set the local origin to `R` and assume the candidate is accepted unchanged. Let `X=125`, `W_pub=11`, and `G_tx=2`. The result check always occurs `15 µs` after the read starts. The latest read start is therefore `125−11−2−15=97 µs`.

| `(p1,p2)` | `D` | `T0` | Control writes | Read start | Check | Latest publication | Margin to snapshot |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `(119,50)` Default | 56 | 44 | 46, 50 | 101 | 116 | 127 | −2 |
| `(115,50)` Advance start only | 60 | 40 | 42, 46 | 101 | 116 | 127 | −2 |
| `(115,46)` Advance both | 56 | 40 | 42, 46 | 97 | 112 | 123 | +2 |
| `(119,46)` Advance read only | 52 | 44 | 46, 50 | 97 | 112 | 123 | +2 |

Changing only `p1` can leave the read time unchanged because the change in `D` offsets the shift in start time. If the control-to-read interval must stay at `56 µs`, choose `(115,46)` in this example. For another profile with `W_pub=6 µs`, the default pair already leaves `3 µs` of margin, so the later read can stay. When a schedule crosses a period boundary, check which report window actually contains the read.

If control frames still start every `125 µs` at a lower polling rate, align only the last valid read in the window close to `X[j]`. Space earlier frames by the control period. A 4 kHz report nominally spans two control periods, and a 1 kHz report spans eight. Take the available deltas at the deadline without waiting for a specific number of frames. Devices limited to one read every `250 µs` need separate calibration for their actual read period.

### 3.3 Arming and rescheduling frames

Define the safety boundary as `s=now+3 µs`. `pending` is the single target accepted by the hardware but not yet started. When the target fires, save `T0=pending`, clear the pending target, and mark the frame as active. External reference updates and next-frame scheduling must use a single writer or the same short critical section.

| State | Scheduling rule | Example (µs) |
| --- | --- | --- |
| No target armed | The wired path may first add one `P` if `S+p1` is too close. The common scheduler rejects `c≤s`; otherwise it selects `s+1+((c−s−1) mod P)`. | With `now=1000`, `c=1294` maps to `1044`; `1003` is rejected. |
| Target `t` armed | If the difference fits a signed 32-bit integer, compute `d=wrap125(c−t)`. Replace the target only if `d≠0` and both `t` and `t+d` are later than `s`. | With `t=1125` and `c=1249`, `d=−1`. The update is safe at `now=1120` but not at `1121`. |
| Active or finishing | Save only the latest candidate for the current generation and return. Do not change the active compare channels. | Both control writes must use the same configuration version. |
| Normal next frame | Start from `T0+P` and skip whole periods if necessary. Apply a still-valid deferred candidate once, using the armed-target rule. | With `T0=1000`, choose `1125` at `now=1121`, or `1250` at `1122`. |

Read the clock again before replacing a target and confirm that the hardware has not started. Keep the existing target if it is inside the guard but not yet due. If it has expired and the hardware definitely did not start, cancel and rearm it. Update `pending` only after the compare write succeeds. If the new time moves into another report window, update the corresponding `X[j]` as well.

<a id="hardware"></a>

## 4. Sensor control and hardware implementation

With the schedule established, the hardware must execute each transaction on time. If a timer can trigger SPI directly, use it to start the read. If an interrupt must start the read, budget for interrupt response time as well. After changing the MCU or sensor, verify the register sequence and latch point, then recalibrate each profile. Bus signals reveal the timing of external transactions. The actual exposure phase requires independent verification.

### 4.1 Taking control of the sensor

Register notation is hexadecimal: `Bank:address=value`. Writes set the most significant address bit. For example, `FF 07` selects bank `07`, and `C0 41` writes to register `40`. The following sequence applies to devices with this register layout and a two-write, one-read control cycle.

1. Complete power-on initialization and configure CPI and the operating profile. Save the user's MotionSync setting, suspend ordinary reads, and wait for any active SPI transaction to finish. Transfer only deltas not yet assigned to a report. Deliver queued and in-flight reports in order without adding their deltas back into the accumulator.
2. Send `FF 0D → C8 FC → FF 00`, equivalent to `0D:48=FC`, to disable built-in MotionSync. The MCU now schedules control frames.
3. Save `00:40`, `07:40`, `07:42`, `06:53`, `06:62`, `06:6D`, and `06:6E` in that order. Mark the snapshot complete only after all seven values are valid and bank `00` is selected again.
4. Write `00:40 = original value OR 0x80` to keep the sensor awake. Schedule the next status check in the background. If startup probing is enabled, require an observation no older than `100 ms` and surface quality above `94`.
5. Write the synchronization profile below and read back each setting. Abort the handoff on any mismatch. If all values match, load the control list and DMA buffers and prepare the first frame.

| Profile | `06:53` | `06:62` | `06:6D` | `06:6E` | `07:42` |
| --- | ---: | ---: | ---: | ---: | ---: |
| Baseline A, maximum CPI up to 4,000 | `03` | `02` | `8F` | `70` | `14` |
| Baseline B, maximum CPI from 4,001 to 40,000 | `01` | `01` | `78` | `60` | `25` |
| Synchronized operation | `03` | `03` | `8F` | `70` | `19` |

```text
Write        FF 06 → D3 03 → E2 03 → ED 8F → EE 70 → FF 07 → C2 19 → FF 00
Read back    FF 06 → read 53, 62, 6D, 6E → FF 07 → read 42 → FF 00
First frame  FF 07 → C0 40
Every frame  C0 41 → C0 40 → 16 FF FF FF FF FF FF FF FF
```

Keep bank `07` selected after preparing the first frame. In each frame, send `16` immediately after the two control writes. The driver must not insert automatic bank selection or background diagnostics. The value `19` in `07:42=19` is hexadecimal. On pause or exit, restore the saved register values, not the baseline table.

### 4.2 Hardware architecture

```text
On connection or rate change: select the hardware profile and preload
the control list, DMA descriptors, and timer compare template
                               │
           Wired S or wireless R → candidate frame start c
                               ↓
      One scheduler checks version, resources, frame, and lead time
                               ↓
                    GRTC compare → TIMER21 START
                               │
        ┌──────────────────────┴─────────────────────┐
        ↓                                            ↓
   Hardware event path                         Time-bounded CPU work
   CC0 / CC1 → SPIM START                      First CC2
   Two control writes complete ──────────────→ Verify END and pointers
   CC4 → burst read START ←────────────────── Switch to read descriptor
   CC3 / CC5 → suspend and resume              Wait for result check
   STARTED / END → hardware capture ─────────→ Second CC2
        │                                      Check lengths and status
        │                                      Publish deltas atomically
        └──── Reload template ← next frame OK ─┤
                                               └→ Recover on failure

   Independent snapshot X[j] → reserve space → take deltas → RF or USB
```

GRTC runs at `1 MHz` and schedules the absolute frame start. TIMER21 runs at `16 MHz` for comparisons within the frame. DPPI routes compare events directly to the start, suspend, and resume tasks of SPIM00. EasyDMA transfers the data. SPI uses mode 3, a `16 MHz` clock, and hardware chip select. Control TX, burst TX, and burst RX use separate buffers.

| Event | Timer count | Time from `T0` (µs) | Action |
| --- | ---: | ---: | --- |
| `CC0` | 32 | 2 | Send `C0 41` to set `07:40.bit0`. |
| `CC1` | 96 | 6 | Send `C0 40` to clear `07:40.bit0`. |
| First `CC2` | 156 | 9.75 | Verify both control writes and switch to the burst read. |
| `CC4` | `16D+16` | `D+1` | Send `16` to start a 9-byte full-duplex transaction. |
| `CC3` | `16D+36` | `D+2.25` | Request suspension after the command byte. |
| `CC5` | `16D+96` | `D+6` | Resume the clock and read 8 bytes. |
| Second `CC2` | `16D+256` | `D+16` | Stop the timer automatically, verify the transfer, and process the sample. |

### 4.3 Two interrupts and a reload

**Switching from writes to the read.** On the first `CC2`, clear the event and mask reentry. Verify `END`, `TX.AMOUNT=2`, and a total TX pointer advance of 4 bytes. Reprogram `CC2` for the final check, disconnect the `CC0/1` start events, update the TX and RX pointers and lengths, then connect `CC4`. The timer count must be below `16(D−1)` before the switch, after updating the pointers, and after connecting `CC4`. On timeout, disconnect the newly enabled read trigger.

**Validating the read.** Save the switch result. Reenable the compare interrupt only if `now+1<T0+D+16`; otherwise proceed directly to cleanup. At the second `CC2`, check `END` or a valid end capture for this frame, then verify `AMOUNT=9` in both directions. Without evidence of completion, use `STARTED` or a start capture from this frame to distinguish a missing start from an unfinished transfer. Do not publish a sample if an earlier error remains unresolved.

**Reloading.** Generate the compare template, DMA descriptors, and routing masks when selecting the profile. The read's `STARTED/END` captures overwrite `CC0/1`, and `CC2` has been repurposed. Before the next frame, stop and clear the timer, clear events, and restore the compare values and control write list. Arm the next target based on `T0+P` only if the reload succeeds and another frame is permitted.

Report snapshots and hardware reloads have separate deadlines. At `D=12`, the switch has only `1.25 µs` of margin. At `D=105`, the result check occurs at `T0+121`, and the next frame must pass the scheduling guard before `T0+122` to start on time. A sample can make the report deadline while the reload misses its own.

Compare events trigger hardware tasks. Check the actual bus intervals on `NCS`, `SCK`, `MOSI`, and `MISO`. The final data bits of the two writes must be at least `3 µs` apart. Allow at least `1 µs` between the final bit of the read address and the first data bit. Keep chip select asserted during suspension. After releasing it at the end of the burst read, wait at least `300 ns` before asserting it again.

<a id="delivery"></a>

## 5. Delivering motion data without unnecessary waits

### 5.1 Validating and accumulating samples

After the second `CC2` confirms transfer completion, the MCU checks the 9-byte DMA buffer. `RX[0]` is a placeholder from the command phase. `[1]` is `Motion`, `[2]` is `Observation`, `[3..4]` and `[5..6]` are signed little-endian 16-bit X and Y, `[7]` is surface quality `SQUAL`, and `[8]` is the raw data sum.

1. Accept only `Observation=B7/BF`. During initialization, also check the reset state in `Motion.bit5`. Reject a sample if the length or status byte is invalid.
2. Increment the repeat count if the quality value is unchanged; otherwise start at 1. For `SQUAL≤94`, clear the activity counter and wait for acceptable quality. Once quality passes, check motion, lift-off, and operating mode.
3. In normal mode, if the mouse is on the surface, `Motion.bit7=1`, and at least one axis is nonzero, set the activity counter to 1,600 and clear the repeat count. Lift-off or glass mode clears the activity counter. In other cases, decrement it toward zero. If the repeat count still reaches 16, pause and run background diagnostics.
4. `bit3=1` indicates lift-off. Skip the motion delta in that case. Otherwise, if `bit7=1`, rotate the delta before adding it to the accumulator. If `bit2=0`, then wait for the operating mode to recover. The last delta may already have been counted; never replay it on recovery.

For mounting angles of `0°`, `90°`, `180°`, and `270°`, use `(x,y)`, `(−y,x)`, `(−x,−y)`, and `(y,−x)`, respectively. Widen the operands before negation. Accumulate each axis in a signed 32-bit integer. Check the proposed sums for both axes in a wider type. If either overflows, update neither. Adding a sample and taking a report snapshot must be mutually exclusive.

### 5.2 Taking a snapshot, submitting a report, and handling completion

**Take the deltas available at the deadline. Do not wait to combine samples.** For example, if `(3,−2)` and `(6,1)` have both been published in a `250 µs` report window, take `(9,−1)`. If only the first has been published, take `(3,−2)` immediately and leave the second for the next window. Button transitions and wheel events do not wait for new motion either.

```text
On a report snapshot:
    if the snapshot is not allowed or a queue slot cannot be reserved:
        keep the accumulated deltas and return
    with concurrent sample updates excluded:
        clamp X and Y separately to [−32768, 32767]
        subtract only the amounts taken and assign them to the reserved record
    publish the record in order and wake the sole submitter

On report arrival, a service opportunity, endpoint completion, or a retry:
    if a request is in flight, the head is not due, or the endpoint is busy: return
    claim the queue head, bind a token, and submit without waiting for a second report
    if rejected synchronously:
        release the claim, keep the record, and wait for the next eligible event
        return
    if accepted:
        the in-flight request owns the deltas; do not submit them again

On completion:
    locate the request by generation, endpoint, buffer slot, and token
    count only full success as delivery; handle failures using the driver's result
    release this request and try the next report immediately if it is due
```

For an accumulated `(33000,−33000)`, take `(32767,−32768)` this time and leave `(233,−232)` in the accumulator. After a synchronous rejection, the first report remains at the head of the queue. Do not add its deltas back to the accumulator. Retry in order only if the driver confirms that no transfer occurred. If delivery is uncertain, check the driver and session state first. Blindly resending relative motion can duplicate it.

### 5.3 Reconstructing wireless reports and delivering them over USB

The mouse numbers reports consecutively and sends both the current deltas and cumulative totals modulo `65536`. The receiver checks the session, packet type, sequence number, and available capacity before reconstructing the report, enqueuing it, and updating motion history. If the radio layer has already filtered duplicates but enqueueing fails, retain a pending record. A retransmission with the same sequence number may never reach the consumer again.

If cumulative X goes from `65534` to `3`, the modular delta is `+5`, provided the possible displacement is strictly less than half the counter range. Cumulative differences recover net motion, not reversals within a missing interval. Preserve ordering boundaries at button transitions, wheel events, lift-off, and changes of direction. Do not cancel opposing deltas just to shorten the queue.

In a 7-byte HID report without a Report ID, byte 0 holds the buttons, bytes 1 through 4 hold little-endian X and Y, and bytes 5 and 6 hold vertical and horizontal scrolling. Submit using the actual endpoint and report format. A queue may remove the head when the driver accepts the request or when the matching completion arrives. The first approach requires a separate, complete in-flight record. The second must mark the head as claimed. Both require a matching successful completion before confirming delivery.

### 5.4 Backpressure and ordering

Let `b[n]` be the number of undelivered logical reports at the start of interval `n`, `a[n]` the number of arrivals, and `d[n]` the number actually delivered. Without splitting or merging reports:

```text
b[n+1] = b[n] + a[n] − d[n]
```

If one report arrives per interval and at most one can leave, a single missed delivery creates a backlog. Even perfect scheduling afterward can only keep the backlog constant. Sampling faster or changing the RF phase does not add delivery capacity. The queue can shrink only when there is spare capacity, arrivals stop, or the protocol permits lossless aggregation.

When a packet carries two independent motion reports, first reserve enough capacity for both. Associate each with its own sequence number and snapshot boundary. A single arbiter handles periodic submissions during motion, the first report after idle, and submissions triggered by completion. A completion callback may wake a queue head that is already due, but must not send the next window's report early. After motion stops, completion or service events must still drive retries for the remaining reports. Do not wait for the next movement.

### 5.5 One motion delta from sensor to host

Consider wireless operation at 8 kHz in mode 0. Use the target phase from Section 2.2 and the phase pair from Section 3.2. Match events across the link by slot and report sequence number. Each device uses its own local microsecond counter. Never subtract the two devices' absolute timestamps. This example follows one report without assuming that each `500 µs` slot carries only one `125 µs` report.

| Stage | Local calculation | Result |
| --- | --- | --- |
| Mouse: align the report | `U=10500`, `M=10500−500+175=10175`. Set `t_read=t_calc=10200`, `F=10143`, `R0=10270`. | `F mod 125=18`, `R0 mod 125=20`, so the offset is `−2`. After the guard checks, `R=10268`. |
| Mouse: arm the frame | With `(p1,p2)=(115,46)` and `D=56`, the candidate is `10268−75+115=10308`. | If accepted unchanged, `T0=10308`. The two writes start at `10310` and `10314`. |
| Mouse: read and publish | `Tread=10308+57=10365`, `Tcheck=10308+72=10380`. Assume publication takes `11`. | The sample is available at `10391`. The next snapshot is `X=10268+125=10393`, leaving `2` of margin. |
| Mouse: take the snapshot | This frame contributes `(3,−2)`. There are no other deltas, no rotation, and sufficient queue space. | Take `(3,−2)` for the corresponding uplink packet. Deltas published after the snapshot go into the next report. |
| Receiver: recover the slot | `C=10070`, `L=275`, `B=175`, so `A=10070−275+175=9970`. | With `S=10000`, `a=(9970−10000) mod 125=95` and `e=0`. |
| Receiver: submit | If the path from `CRCOK` to endpoint readiness takes `15`, the endpoint is ready at `10070+15=10085`. | For an IN starting at `10086`, the report is ready `1 µs` early. |
| Receiver: confirm delivery | Match the endpoint, buffer slot, and request token. Confirm that this IN transferred the entire report successfully. | Mark the delta as delivered and release the record. If the next report is due, try it immediately. |

The mouse has `2 µs` between publication and the snapshot. The receiver has `1 µs` between endpoint readiness and IN. If the mouse publishes `3 µs` later, the delta misses this report. If receiver processing increases from `15 µs` to `17 µs`, the endpoint is not ready until `10087`, after the intended IN. In both cases, the RF phase error can still be zero.

<a id="recovery"></a>

## 6. Startup, loss of lock, and shutdown

### 6.1 Startup conditions and reference age

When the user enables synchronization, the mouse prepares the timers and DMA while keeping ordinary input and timing packets active. The receiver checks the configuration version, pairing, and operating mode, then establishes its SOF and RF references.

**Acquire first, then track.** The wireless path starts with zero frequency compensation and uses phase feedback to approach the target. Once locked, it begins collecting observations for frequency estimation. Stage 2 need not wait for the first complete estimation window. As soon as local resources are ready, the reference is valid, and the error fits the scheduling budget, the mouse can take control of the sensor as described in Section 4.1. Enter the running state after three consecutive successful timed samples. A wired mouse uses local SOF directly and skips RF acquisition.

| Check | Valid while | Action on expiry |
| --- | --- | --- |
| Receiver: raw SOF | Latest raw SOF age `≤500 µs` | Suspend feedback and wait for a valid SOF. |
| Receiver: RF observation | Latest valid capture age `≤20 ms` | Suspend feedback and wait for a qualifying timing packet. |
| Mouse: scheduling reference | Latest valid timing reference age `<20 ms` | Cancel pending timed operations and prepare again. |
| Mouse: phase feedback | Most recently accepted feedback age `<100 ms` | Stop phase steps and period corrections. Clear stale feedback history and reacquire. |

The two `20 ms` timers start from different events. The receiver uses the last valid RF capture, while the mouse uses its last valid scheduling reference. At an age of exactly `20 ms`, the receiver's observation is still valid, but the mouse's scheduling reference has expired. Simply advancing the frame schedule by one period does not refresh the reference.

### 6.2 Loss of lock, fault handling, and shutdown

| State or event | Action |
| --- | --- |
| Insufficient scheduling margin | Stop using a reference that exceeds the budget even if the loop is still locked. Cancel affected targets that have not started. Resume with a fresh snapshot after three consecutive observations within budget, provided the loop remains locked. |
| Loss of RF lock | Return to acquisition as in Section 2.4. Stop arming new control frames from the RF reference. Keep ordinary input and timing packets active while measuring phase again. |
| Lock regained | Check reference age, mode, scheduling margin, and hardware state. Take a fresh snapshot of the current radio schedule and restart frequency estimation. |
| Reference expired | Apply the individual timeouts in Section 6.1. Finish active transactions safely. Never change configuration between the two control writes. |
| Late transaction switch or read start | Discard this frame's sample. A result callback more than `25 µs` late may set a diagnostic flag. Even without an earlier error, skip the sample if the callback is more than `80 µs` late. Continue only if cleanup, reload, and next-frame eligibility checks all pass. |
| Low quality, lift-off, or stalled sampling | Pause frame control. Wait for recovery or run diagnostics in the background. Do not resubmit the last delta if it was already counted. |
| Start without evidence of completion, stop timeout, invalid length or status, accumulator overflow, or failure to arm the next frame | End this timed run. Do not reuse stale DMA data. Let the background task clean up and establish new references. |
| Rate or connection change, sleep, or disconnect | Invalidate the affected schedules and feedback generations. Finish active work before releasing resources. A late completion can release only its own record, never the head of the new session's queue. |

On loss of lock, feedback expiry, or a change in session, mode, or time base, clear the phase step budget, division remainder, frequency estimation window, correction rate, and rate accumulator. Invalidate old phase snapshots and outstanding corrections. Reacquire using only new observations. Resetting control state must not erase accumulated motion.

To exit, block new scheduling, cancel compare targets, and disconnect trigger routes. Stop SPI and the frame timer, then clear events, interrupts, and DMA ownership. Only if the register snapshot is complete, restore `07:40, 07:42 → 06:53, 06:62, 06:6D, 06:6E → 00:40` in that order. Finally, restore the user's MotionSync setting. Clear the snapshot-valid flag only after every write succeeds.

<a id="simulation"></a>

## 7. Timing model simulation

### 7.1 Data age

The simulation records the sample latch time `t_latch`, the start `t_in` of the successful IN transaction, and its completion time `t_done` on one timeline. The choice of delivery boundary gives two measures of data age:

```text
Age at IN start       = t_in − t_latch
Age at bus completion = t_done − t_latch
```

The next example does not model the sensor's internal latch. It substitutes the SPI read start for `t_latch` and measures the interval from that read start to the start of IN. This proxy excludes exposure before the read and host scheduling delays after transfer completion.

If a report contains multiple samples, track each sample by input sequence number. Record the ages of both the earliest and latest contributing samples. Looking only at the newest one can hide a backlog.

### 7.2 Missed polls and queue buildup

To isolate receiver queueing, assume that 128 reports arrive in order at period `H`. The model does not simulate radio packet assembly. For report `n`, the target microframe starts at `S_n=nH`. Following the phase relationship in Section 5.5, set `A_n=S_n−30`. Each microframe provides one service opportunity at `+86 µs`. If a report becomes ready at that exact instant, process readiness first. The IN time here is a simulation input.

Use the read start in Section 5.5 as a proxy for the latch time. On the mouse, the read starts `10500−10365=135 µs` before the corresponding transmit slot. The RF reference is `B=175 µs` after the slot starts, placing the proxy latch at `A_n−310`. This calculation maps relative intervals between ideal clocks running at equal rates. It never subtracts absolute timestamps from different devices.

The capture occurs `L−B=100 µs` after the RF reference. Let `d_n` be the processing time from capture to endpoint readiness for report `n` in isolation. Compare a constant `15 µs` with alternating `15/17 µs`. The model excludes packet loss, report merging, and additional service overhead.

```text
I_n = S_n + 86                                      Target IN
J_n = A_n + 100 + d_n                               Ready time in isolation
F_n = I_n + 125 × ceil((J_n − I_n) / 125)           Earliest eligible IN
Y_n = max(F_n, Y_prev + 125)                        Actual IN in queue order
Age_n = Y_n − (A_n − 310)                           Proxy age from read start to IN
```

Set `Y_0=F_0`. The alternating case starts at `15 µs`. A report misses its target when `Y_n>I_n`. Times in the table are in microseconds. P99 is the value at one-based rank `ceil(0.99×128)` after sorting in ascending order.

| Period `H` | Processing `d_n` | Missed target | 127 intervals between deliveries | Mean proxy age | P99 proxy age |
| ---: | ---: | ---: | --- | ---: | ---: |
| 250 | Constant 15 | 0 / 128 | 127 at 250 | 426.00 | 426 |
| 250 | Alternating 15 / 17 | 64 / 128 | 63 at 125, 64 at 375 | 488.50 | 551 |
| 125 | Constant 15 | 0 / 128 | 127 at 125 | 426.00 | 426 |
| 125 | Alternating 15 / 17 | 127 / 128 | 126 at 125, 1 at 250 | 550.02 | 551 |

With alternating processing times, the endpoint is ready at `+85` or `+87`, on opposite sides of the IN at `+86`. At 4 kHz, the next microframe offers spare capacity, so delivery intervals alternate between `375 µs` and `125 µs`. At 8 kHz, a new report arrives every microframe. One missed poll leaves every subsequent report one microframe behind. The interval returns to `125 µs`, but the proxy age increases from `426 µs` to `551 µs`.

**Regular delivery intervals do not mean the queue has caught up.** The RF reference phase is identical in all four cases. The difference comes from endpoint readiness and the number of available service opportunities. To judge whether delivery is timely, look at both the report interval and the age of the data.

### 7.3 Replaying the control loop and delivery path

Model RF capture, feedback acceptance, slot advancement, endpoint readiness, hardware completion, and software callbacks as separate events. Check deliveries by report sequence number and request token. Record results separately for acquisition, steady state, loss of lock, and recovery.

| Case | Input | Expected result |
| --- | --- | --- |
| Fixed target | Mode 0, `S=10010`, `C=10194`, `L=275`, `B=175` | `A=10094`, phase `84`, feedback `+11`. With zero initial remainder, delay by two steps and retain `+3`. |
| Microframe wrap | `A mod 125=5`, `S mod 125=30` | After normalization, `a=100` and `e=−5`. Advance the slot. |
| Duplicate feedback | After the first step, receive feedback again with the same session and sequence number. | Acknowledge again if supported. Leave the remainder, remaining steps, and feedback timestamp unchanged. |
| Tracking deadband | Deadband `±1 µs`, consecutive errors `+1, −1, +1` | No phase steps. Normal period correction continues. |
| Separating corrections from drift | Observe for `1 s` with equal initial and final error. Phase steps and period corrections total `+20 µs`. | Estimate a total correction rate of `+20 ppm`. Do not add the previous rate again. |
| Positive and negative frequency offsets | With `Q=500 µs`, `k=1`, `acc=0`, advance 100 slots at `+20 ppm` and repeat at `−20 ppm`. | Delay and advance by `1 µs`, respectively. If a phase step is also due on the final slot, defer it to the next eligible slot. |
| Discontinuous observations | Change mode during an estimation window or make a feedback item impossible to match to a unique transmit slot. | Do not estimate across the discontinuity. Start at zero compensation after a mode change. If slot matching is impossible, use phase correction alone. |
| Lock and loss of lock | Start unlocked and accept `5, −5, 0, 16, 15, 16, 16, 16` in sequence. | Lock on the third observation, reset the outlier count on the fifth, and lose lock on the eighth. |
| Delivery backpressure | Keep `e=0`, make the endpoint busy for one interval, then restore service. | Do not change RF phase. Retain the queue head and drain reports in order when spare service opportunities become available. |
| Session change | A completion callback for an old request arrives after a new session starts. | Release only the old request's record. Do not remove the new queue head or refresh the new session's timing. |

During replay, check each axis independently: `valid input = successfully delivered motion + undelivered motion`. Count each delta only once across the accumulator, queue, and in-flight requests. Even if the totals match, verify individual sequence numbers and deltas. Losing both `+1` and `−1` would leave the sum unchanged.

Only the simulation records per-frame timestamps and motion traces. They do not feed the phase loop or add radio traffic or logging overhead to production firmware.
