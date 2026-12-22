# Frame synchronization: from sensor frames to USB reports

**[简体中文](./README.md)** · **English**

At an 8 kHz report rate, the mouse MCU generates one motion report every `125 µs`. If the sensor samples at the beginning of a period, that motion can wait almost a full period before it is reported. If sampling happens too late, the MCU may not finish reading and adding the motion before the current report is taken.

Frame synchronization lets the MCU choose **when the sensor samples within each period**. The offset from the USB microframe start to that sampling instant is the frame phase. The aim is to sample as late as possible while leaving enough time to read the frame and put its displacement into the current report.

For PAW3955, the MCU first sets `07:40.bit0` to `1` over SPI and then clears it back to `0`. **Each complete `0 → 1 → 0` transition generates one frame.** Moving both writes earlier or later moves the frame phase.

[Where the latency goes](#cadence) · [How a frame is generated](#frame-control) · [How to adjust phase](#phase) · [Two-level synchronization architecture](#architecture) · [Hardware timing](#events) · [Latency lower bound and parameter selection](#minimum)

<a id="cadence"></a>

## 1. Where the time goes from sampling to reporting

### 1.1 Why a 2 µs delay can push motion into the next report

A frame of displacement passes through two reads before it enters a report:

1. **SPI read.** The MCU reads the displacement from the sensor, checks the result, and adds the X and Y increments to an in-memory accumulator.
2. **Report snapshot.** The report task periodically takes the current displacement from the accumulator and builds a report. It uses only increments already written at that instant; it does not wait for an SPI read that is still in progress.

For an 8 kHz wireless path, suppose the report task takes a snapshot at `125 µs` and `250 µs`. A few microseconds difference in when the MCU writes the accumulator changes the result:

| Time the displacement is written to the accumulator | At the `125 µs` snapshot | Report that contains the displacement |
| --- | --- | --- |
| `124 µs` | Already written | Current report, `125 µs` |
| `127 µs` | Not written yet | Next report, `250 µs` |

In the second case, the MCU finishes only `2 µs` later, but the report task does not take the displacement until another `123 µs` has passed. The displacement is one whole report later than in the first case.

The wireless link and USB path add similar waits. The device must transmit in a scheduled radio slot, the receiver must prepare a USB report after reception, and the host reads that report in an IN transaction. If the receiver is not ready when the host polls, the host waits for the next poll. A wired connection removes the radio transmit and receive stages.

### 1.2 Why frame generation must be controlled directly

Consider the report taken at `125 µs`. If the sensor produces a frame at `30 µs`, the interval from sampling to the report snapshot is `95 µs`. Moving frame generation to `46 µs` reduces that interval to `79 µs`, provided the MCU still reads and accumulates the displacement in time.

Delaying only the SPI read command by `16 µs` is different. If the MCU still reads the frame generated at `30 µs`, the sampling-to-snapshot interval remains `95 µs`.

| Method | What is synchronized | Effect on latency |
| --- | --- | --- |
| Fixed SPI read phase | The MCU reads at the same point in every USB period | The sensor generates frames independently, so the sampling-to-read interval still varies. |
| Built-in MotionSync | The sensor distributes accumulated motion according to the time between reads | To calculate motion through the read instant, the sensor may wait for the next frame and return the result on the following read. |
| Frame synchronization | The MCU schedules both the frame-control pulse and the read command | The MCU can shorten the sampling-to-report interval while leaving enough time to read and process the displacement. |

Even when both the sensor and MCU run at 8 kHz, their relative phase can drift if they use independent clocks. A relative frequency error of `100 ppm` produces about `100 µs` of offset in one second, almost one complete microframe. Firmware therefore aligns the clocks at startup and continues correcting the phase.

### 1.3 How long a frame waits before it is reported

The MCU writes the register twice to generate a frame. This article labels the first write's start time `G` and the time when the report task takes that frame's displacement `T`. Their difference, `T−G`, is the **frame age**.

A frame generated at `46 µs` has an age of `79 µs` if it enters the `125 µs` report, or `204 µs` if it is taken at `250 µs`. The calculation must use the report that actually receives the displacement.

The full path from physical motion to the host also includes the wait for the next sampling instant and the transfer time after the report is built. The next sections first show how firmware controls `G`, then show how the displacement enters a report.

<a id="frame-control"></a>

## 2. How the MCU decides when to generate each frame

### 2.1 Two writes generate one frame

`07:40.bit0` is the lowest bit of register `40` in Bank `07`. Register addresses and SPI bytes below are written in hexadecimal. The MCU first selects the bank with `FF 07`, then initializes the bit to 0 with `C0 40`. The command byte `C0` is address `40` ORed with the write flag `80`.

| Operation | SPI bytes | Register value (binary) | Purpose |
| --- | --- | --- | --- |
| Once before the first frame | `C0 40` | `0100 0000` | Establish the initial 0 |
| First write of every frame | `C0 41` | `0100 0001` | `0 → 1`, start the frame-control pulse |
| Second write of every frame | `C0 40` | `0100 0000` | `1 → 0`, complete the frame and restore the value needed for the next frame |

Only the lowest bit differs between the two writes. The first sets it to 1 and the second clears it to 0. The register returns to `40`, so the MCU can repeat the same pair for the next frame. Each pair of square brackets below is a separate chip-select transaction.

```text
Initialize once  [FF 07]  [C0 40]
Frame 1          [C0 41]  [C0 40]     [16 FF FF FF FF FF FF FF FF]
Frame 2          [C0 41]  [C0 40]     [16 FF FF FF FF FF FF FF FF]
                  set 1     clear 0       read status and accumulated motion
```

The third SPI transfer for each frame is `Motion_Burst`. The MCU sends read command `16`, then clocks eight `FF` bytes while receiving the sensor's 8-byte motion result. The sensor clears the increment that has been read and starts accumulating motion for the next read.

### 2.2 Pulse width, frame period, and frame phase

The following figure expands three consecutive wired 8 kHz frames. `S` is the USB microframe reference, `G` and `Z` are the start times of the two writes, and `B` is the start of the burst read. Numbers are absolute times in microseconds; horizontal spacing shows order only.

```text
                 Frame 1             Frame 2             Frame 3
             ├───────────────────┼───────────────────┼───────────────────┤
USB reference S  0                   125                 250                 375

Write value       41    40            41    40            41    40
                  G     Z             G     Z             G     Z
bit0    1         ┌─────┐             ┌─────┐             ┌─────┐
        0   ──────┘     └─────────────┘     └─────────────┘     └─────────
Write start       46    50           171   175           296   300
                  └─────┘             │                   │
                    4 µs              └───── 125 µs ──────┘

Burst read B                    ↑                   ↑                   ↑
                               91                 216                 341
```

*Figure 1. Write `41`, then `40`, in each microframe, and then read the displacement.*

For the first two frames in the figure, the three time differences are:

| Quantity | Calculation | What it determines |
| --- | --- | --- |
| Pulse width | `Z[1]−G[1] = 50−46 = 4 µs` | The interval between the two writes of one frame |
| Frame period `P` | `G[2]−G[1] = 171−46 = 125 µs` | Frames per second, 8,000 here |
| Frame phase | `G[1]−S[1] = 46−0 = 46 µs` | Where each frame is generated within the reference period |

The second frame has the same phase, `171−125=46 µs`. If both writes in every period are delayed by `3 µs`, the first frame is written at `49` and `53 µs`, and the second at `174` and `178 µs`. The writes remain `4 µs` apart, adjacent frames remain `125 µs` apart, and only the frame phase changes from `46 µs` to `49 µs`.

<a id="phase"></a>

### 2.3 Use p1 to control frame generation and p2 to control the read

How can the MCU delay both writes together? A single timer triggers both SPI writes, so delaying the timer start time `T0` delays both. The timer runs at `16 MHz`; it starts the first write at count 32 and the second at count 96, corresponding to `T0+2 µs` and `T0+6 µs`. To start the first write at `+46 µs`, the timer must start at `+44 µs`.

The same timer triggers the read. Firmware uses two parameters so the read can be adjusted independently: `p1` is the delay from reference `b` to the timer start, and `p2` is the read phase. Let `D` be the time needed to move through one period from `p1` to `p2`. In wired mode, `b` is the USB microframe reference `S`. All times below are in microseconds.

```text
P  = 125                         frame period
D  = (p2 − p1 + P) mod P         interval between the two phase parameters
T0 = b + p1                      timer start within the frame
G  = T0 + 2                      start of write 41; this labels the frame phase
Z  = T0 + 6                      start of write 40
B  = T0 + D + 1                  start of the burst read
I  = T0 + D + 16 = B + 15        trigger the result-check interrupt
```

When `p2≥p1`, substituting `D=p2−p1` into the read start gives `B=b+p1+(p2−p1)+1=b+p2+1`; `p1` cancels. In other words, **increasing only `p1` by 3 makes the timer start 3 µs later, but also shortens the timer-to-read interval by 3 µs, so the read time does not move.**

When `p2<p1`, the timer waits for `p2` in the next period, so `B=b+p2+P+1`. In both cases, `p2` determines the read's position within the period.

With `S=0`, all times in the table are microseconds. The last three rows each change the first row by `3 µs`.

| Adjustment | `(p1,p2)` | `D` | Write `41 / 40` | Read start `B` | Check interrupt `I` | From second write to read start |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Default | `(44,90)` | 46 | 46 / 50 | 91 | 106 | 41 |
| Delay frame only | `(47,90)` | 43 | 49 / 53 | 91 | 106 | 38 |
| Delay read only | `(44,93)` | 49 | 46 / 50 | 94 | 109 | 44 |
| Delay frame and read together | `(47,93)` | 46 | 49 / 53 | 94 | 109 | 41 |

The second row shows that delaying frame generation alone reduces the sensor's preparation time from `41 µs` to `38 µs`. The third row gives the sensor `3 µs` more, but leaves the MCU `3 µs` less to process the result. To keep the original write-to-read interval, increase both parameters by 3 as in the fourth row.

<a id="example"></a>

### 2.4 How to delay the frame phase by 3 µs while running

The first two frames use `(44,90)`; frame 3 onward uses `(47,90)`. Times in the table are absolute times on the same timer, in microseconds.

| Frame | USB reference `S` | Timer start `T0` | Write `41` | Write `40` | Start read | Interval from previous frame |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 0 | 44 | 46 | 50 | 91 | First frame |
| 2 | 125 | 169 | 171 | 175 | 216 | 125 |
| 3 | 250 | 297 | 299 | 303 | 341 | **128** |
| 4 | 375 | 422 | 424 | 428 | 466 | 125 |

The third frame was originally scheduled to start its first write at `296 µs`; it now starts at `299 µs`. The interval from frame 2 to frame 3 stretches to `128 µs` to make this one-time phase shift. From frame 4 onward it returns to `125 µs`, with the phase held at `+49 µs`. Moving the phase earlier by `3 µs` would produce a `122 µs` transition interval.

The third frame's second write starts at `303 µs`, while the MCU still starts reading at `341 µs`, leaving `38 µs` between them. If the read captures frame 3 and the MCU writes the displacement to the accumulator before `375 µs`, the frame age decreases from `375−296=79 µs` to `375−299=76 µs`. Increasing `p1` further shortens this `38 µs` interval until the frame is not ready when the read command is sent.



<a id="architecture"></a>

## 3. Two stages of synchronization from USB to the sensor

### 3.1 How USB timing reaches the mouse MCU

In the previous example, `S` marks the start of each USB microframe. A high-speed USB host sends a start of frame (SOF) packet every `125 µs`. With a wired connection, the mouse MCU receives SOF directly, records the microframe start on its local clock, and schedules the frame timer to start at `S+p1`.

With a wireless connection, the receiver sits on the USB bus. It knows both when SOF arrived and when it finished receiving the mouse's radio packet. From these two timestamps, the receiver can tell the mouse MCU **how many microseconds earlier or later to send the next packet**. The MCU adjusts its transmit schedule and uses it to time sensor frames. The two clocks stay in sync even if their counters started at different times.

```text
        Timing and control ↓                ↑ Motion and reports
┌───────────────────────────────────────────────────────────────────────┐
│                          High-speed USB host                          │
└─────────────────┬───────────────────────────────────┬─────────────────┘
                  ↓                                   ↑
          SOF every 125 µs              Host reads report via USB IN
                  ↓                                   ↑
┌─────────────────┴───────────────────────────────────┴─────────────────┐
│                               Receiver                                │
├───────────────────────────────────┬───────────────────────────────────┤
│       Track SOF to obtain S       │ Queue HID report at USB endpoint  │
│   Capture packet arrival time C   │                 ↑                 │
│     Recover A = C − L + B_rf      │  Drop duplicates, recover motion  │
│    Compare A with S to find e     │      ↑ Decode uplink packet       │
└─────────────────┬─────────────────┴─────────────────┬─────────────────┘
                  ↓                                   ↑
          Phase feedback e             Timing packets and motion data
                  ↓                                   ↑
┌─────────────────┴───────────────────────────────────┴─────────────────┐
│                               Mouse MCU                               │
├───────────────────────────────────┬───────────────────────────────────┤
│    Stage 1: Align radio slots     │     Transmit at slot start U      │
│  Adjust by at most 1 µs per slot  │                 ↑                 │
│  ↓ Update local slot schedule U   │  Pack sequence number and motion  │
├───────────────────────────────────┼───────────────────────────────────┤
│  Stage 2: Set sensor frame phase  │     Take report snapshot at R     │
│   Derive snapshot time R from U   │                 ↑                 │
│     Set timer start T0 from R     │  Accumulate valid X and Y deltas  │
│  ↓ Trigger two writes and a read  │      ↑ Check status and data      │
└─────────────────┬─────────────────┴─────────────────┬─────────────────┘
                  ↓                                   ↑
         C0 41 → C0 40 → 16                8 bytes of motion data
                  ↓                                   ↑
┌─────────────────┴───────────────────────────────────┴─────────────────┐
│                                Sensor                                 │
│        Each 0 → 1 → 0 pulse on 07:40.bit0 generates one frame         │
└───────────────────────────────────────────────────────────────────────┘
```

*Figure 2. Two-stage wireless synchronization. Follow the left column down to see how USB timing reaches the sensor, then the right column up to see how motion reaches the host.*

**Stage 1: Align the radio slots.** The receiver derives a radio reference time `A` from the packet reception timestamp, compares it with the USB reference `S`, and sends the phase error `e` back to the mouse. The mouse MCU shifts the slot start `U` in small steps. Each subsequent packet lets the receiver measure how much correction is still needed.

**Stage 2: Time the frame control pulse and burst read.** The mouse MCU uses `U` to set the time `R` at which the report task takes a snapshot of the motion accumulator. From `R` it calculates when to start the frame timer, `T0`. The timer triggers both writes and the burst read.

For example, suppose the MCU advances `U` by `1 µs` and `R` follows by the same amount. The timer start `T0`, both writes, and the read all move `1 µs` earlier. The interval `D` stays constant. Applying the error to `T0` again would count the same correction twice.

### 3.2 How many sensor frames contribute to each report?

In this example, the sensor generates one frame every `125 µs` (`P=125 µs`) at every report rate. Lowering the report rate increases the interval `H` between report snapshots. In steady state, each report contains the motion accumulated over `H/P` frames.

| Report rate | 8,000 Hz | 4,000 Hz | 2,000 Hz | 1,000 Hz | 500 Hz | 250 Hz | 125 Hz |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `H` (µs) | 125 | 250 | 500 | 1,000 | 2,000 | 4,000 | 8,000 |
| Frames per report | 1 | 2 | 4 | 8 | 16 | 32 | 64 |

The radio mode determines the slot duration `Q`. For example, with `Q=500 µs` and `H=250 µs`, the sensor generates four frames per slot. The report task takes two snapshots, each covering two frames. Counting radio packets alone cannot tell you how many frames the sensor generated.

### 3.3 Combining two frames into one report

At 4 kHz, suppose two successive frames contribute `(3,−2)` and `(6,1)`. If the MCU has accumulated both by the time the report task takes its snapshot, the report carries `(9,−1)`. If the second frame arrives late, the current report carries only `(3,−2)`, and `(6,1)` goes into the next report.

The elapsed time from a frame control pulse to the report snapshot that consumes that frame's motion is its **frame age**. If the frame misses one snapshot, its age includes the additional report interval before the next snapshot.

Each burst read supplies one pair of deltas. The MCU discards the dummy byte `RX[0]` received during the command, checks the status in `RX[1]` and `RX[2]`, then reads X from `RX[3..4]` and Y from `RX[5..6]`. Each axis is a signed 16-bit integer, low byte first. The MCU checks surface quality, transforms the coordinates to match the sensor's mounting orientation, and adds the deltas to separate 32-bit accumulators.

The MCU prevents accumulator updates and report snapshots from overlapping so that X and Y from the same frame always reach the same report. Each report allows at most 16 bits per axis. If the X accumulator holds `33,000`, for example, the report carries `32,767` and the remaining `233` carries over to the next report.

In wired mode, the mouse MCU writes the deltas directly into a USB Human Interface Device (HID) report. In wireless mode, the mouse sends motion data and a sequence number to the receiver. The receiver uses the sequence number to discard duplicates. If it misses a packet, it can recover the total motion over the gap by subtracting the last cumulative values from the new ones. It then queues the HID report at the USB endpoint for the host's next IN transaction.

<a id="usb-rf"></a>

## 4. Stage 1: Aligning radio slots with USB microframes

### 4.1 Deriving a stable time reference from SOF

When SOF arrives, the receiver's CPU may be servicing another interrupt. If the receiver timestamps the start of the SOF handler, a `3 µs` delay in servicing the interrupt makes the microframe appear `3 µs` late. Instead, the receiver predicts when SOF should arrive from the microframe number, then refines the prediction over several observations. The mouse MCU uses the same method in wired mode.

The firmware reads the 14-bit counter `f` from `DSTS[21:8]` on the high-speed USB controller. The first valid SOF establishes `S`. For each subsequent SOF, the firmware calculates the following values, with times in microseconds:

```text
df        = (f − f_prev) mod 16384
predicted = S_prev + df × 125
error     = now − predicted
```

When the counter wraps from `16383` to `0`, `df=1`. If the firmware misses one interrupt, `df=2` advances the prediction by two microframes. This keeps the timing of the previous interrupt handler from shifting the next prediction.

| Observation | Wired mouse MCU | Wireless receiver |
| --- | --- | --- |
| `df=0` | Do not advance twice | Keep `S` and refresh the last SOF timestamp |
| `df>8`, or the counter changed and the absolute error exceeds `1,000 µs` | Discard the reference and schedule. Wait for the next valid SOF. | Rebuild the reference from the current timestamp |
| `df=1…8`, error within `±8 µs` | Use the prediction and apply the small-error correction below | Same as the wired MCU |
| `df=1…8`, absolute error of `9…1,000 µs` | Track consecutive errors of the same sign | Keep the prediction |

For errors within `±8 µs`, the firmware sums each group of eight observations. A sum of `+16 µs` or more moves `S` later by `1 µs`. A sum of `−16 µs` or less moves it earlier by `1 µs`. Otherwise, the prediction stands. For example, eight observations that are each `2 µs` late move `S` just `1 µs` later. If four early observations exactly cancel four late ones, `S` stays unchanged.

The wired MCU also tracks larger errors. After 64 consecutive errors of the same sign, it adds the smallest signed value in the group to `S`. In wired mode, `S` is enough to schedule sensor frames. The wireless receiver also needs to locate the radio slot within the USB microframe.

### 4.2 Recovering the radio slot start from packet reception time

When a packet passes its CRC check, the receiver's radio generates a `CRCOK` event and a hardware timer captures the timestamp `C`. Even if the mouse transmits exactly on schedule, a change in packet length or transmit settings can shift `C`. Comparing `C` directly with SOF could make a change in transmission time look like clock drift.

Let `L` be the time from the slot start to `CRCOK`, and `B_rf` the fixed reference offset for the radio mode. Then:

```text
slot start          = C − L
next                = C − L + Q
radio reference A   = C − L + B_rf
```

In mode 0, the value of a single flag changes `L` by `20 µs` even for two standard packets of the same length, 18 bytes. Suppose both slots start at the same time in separate runs:

```text
Flag 0: 10,194 − 275 = 9,919 µs
Flag 1: 10,174 − 255 = 9,919 µs
```

The receiver finishes receiving the second packet `20 µs` earlier. Subtracting the appropriate `L` gives the same slot start in both cases. Adding the mode 0 offset of `175 µs` gives `A=10,094 µs` for both. All times in the table are in microseconds.

| Radio mode | Slot duration `Q` | Slots per group `N` | Valid indices in group | `B_rf` | Standard packet `L`, flag 0 / 1 |
| ---: | ---: | ---: | --- | ---: | ---: |
| 0 | 500 | 40 | Even indices from 0 to 39 | 175 | 275 / 255 |
| 1 | 1,000 | 20 | Even indices from 0 to 19 | 175 | 275 / 255 |
| 2 | 2,000 | 10 | 0 to 9 | 175 | 275 / 255 |
| 3 | 4,000 | 5 | 0 to 4 | 175 | 275 / 255 |
| 4 | 4,000 | 5 | 0 to 4 | 150 | 250 / 230 |

For an 18-byte standard packet, the high bit of the sixth byte selects `L`. For a 20-byte extended packet, the receiver also adds the little-endian value in the last two bytes (up to `80`) and another `4 µs`. Once a slot schedule exists, the receiver uses `L=263 µs` for 12-byte short packets in modes 0 through 3 and `L=218 µs` in mode 4.

The receiver also checks that packets arrive in the expected order. It uses the 16-bit group number `slot` and the index within the group `index` to count the slots between packets. This gives an independent prediction to compare with the current measurement:

```text
gap        = (slot − slot_prev) mod 65536
steps      = gap × N + index − index_prev
prediction = next_prev + steps × Q
```

Both `prediction` and `next` refer to the start of the next slot. The former comes from the previous schedule, the latter from the current packet timestamp. During normal tracking, the receiver checks the session, mode, and index range. It requires `gap≤3` and increasing indices within a group. It updates the schedule only if `0≤L<Q`, `next` is still in the future, and the two estimates agree to within `250 µs`. To calculate feedback, the receiver needs an SOF from the last `500 µs` and a valid packet from the last `20 ms`.

### 4.3 Choosing whether to advance or delay the slot

The target in this example is for `A` to fall `95 µs` after the start of a USB microframe. That phase repeats every `125 µs`, so the receiver can choose the shorter adjustment in either direction. The function `wrap125(x)` adds or subtracts whole periods to bring the error into the range `−62…+62 µs`:

```text
phase = (A mod 125) − (S mod 125)
e     = wrap125(95 − phase)
```

With `S=10,010` and `A=10,094` from the example above, the phase difference is `84 µs`. The error `e=+11 µs` calls for a delay. Now suppose `S mod 125=30` and `A mod 125=5`. The raw correction is `95−(5−30)=120`, which wraps to `−5 µs`. Advancing the slot by 5 microseconds reaches the same phase.

### 4.4 How the mouse MCU adjusts the slot in small steps

When the receiver first reports `+11 µs`, the mouse MCU divides the error by 4. That gives two steps and a remainder of 3, which the MCU saves for the next update. It delays each of the next two eligible slots by `1 µs`. This limits each adjustment while letting errors smaller than `4 µs` accumulate over time.

The MCU accepts feedback only if it passes validation, belongs to the current session, has a newer sequence number, and refers to a slot no more than two slots behind the current one. Each update schedules at most eight steps. Positive steps delay the slot and negative steps advance it. `U` is the next slot start calculated at the nominal interval:

```text
On accepting new feedback:
    total     = e + remainder
    quotient  = truncate_toward_zero(total / 4)
    remainder = total − 4 × quotient
    budget    = clamp(quotient, −8, +8)

For each slot eligible for correction:
    If the last valid feedback is less than 100 ms old and budget ≠ 0:
        step   = sign(budget)          # ±1 µs per slot
        U      = U + step
        budget = budget − step
        Invalidate the cached local phase
```

If the next error is `−14 µs`, adding the saved remainder gives `−14+3=−11`. Dividing by 4 and truncating toward zero gives a quotient of `−2` and a remainder of `−3`. The MCU now advances the schedule in two steps of `1 µs` each. The new step count replaces any steps left over from the previous update.

The receiver measures the error again on subsequent packets. After three consecutive valid feedback samples within `±5 µs`, the mouse MCU considers the radio slots locked, and stage 2 can start tracking them. Once locked, the MCU requires three consecutive absolute errors greater than `15 µs` to declare loss of lock. If `100 ms` pass without new valid feedback, it stops applying any remaining steps.


<a id="rf-sensor"></a>

## 5. Second level: schedule reporting and sampling around the radio slot

### 5.1 Correct the report snapshot time in the mouse MCU

The first level corrects the radio-slot start `U`. A slot can contain several reports, so the mouse MCU also needs to know when to take each snapshot inside the slot. It first derives a reference time `M` from the radio mode and then uses it to correct the report task's original snapshot time `R0`. All times below are in microseconds.

```text
Modes 0, 1, 2: M = U − Q + 175
Mode 3:        M = U − 4000 + 175 + 145
Mode 4:        M = U − 4000 + 150; if M ≥ 116, subtract 115
```

The mouse MCU reads the slot schedule at `t_snap` and does not start the calculation until `t_calc`. Add the elapsed time between them to `M`, then subtract the fixed `32 µs` compensation to obtain `F`. The quantity to align is the position of `F` within the report period. For example, if the target is at `18 µs` in the period and the original schedule is at `20 µs`, move the original schedule forward by `2 µs`.

`wrapH` finds the shortest adjustment `δ` within period `H`; when the difference is exactly half a period, it keeps the original sign. Adding `δ` gives the corrected snapshot time `Rc`:

```text
F  = M + (t_calc − t_snap) − 32
δ  = wrapH((F mod H) − (R0 mod H))
Rc = R0 + δ
```

Changing the timer requires a lead time `g`, which is `32` or `60 µs` in this design, depending on the operating state. The mouse MCU changes the original schedule to `Rc` only when `Rc > now + g`; otherwise it keeps `R0`. It reads the clock once more immediately before programming the timer. If even the selected time is now too close, it postpones the event by whole periods `H` until the required lead time is available. The final snapshot time is `R`.

Here is the `2 µs` example expanded. In mode 0, `U=10,500`, `Q=500`, and the mouse MCU reads the slot schedule at `10,200 µs` and calculates immediately. The report period is `125 µs`, and the original snapshot is scheduled for `10,270 µs`.

```text
Reference time   M = 10,500 − 500 + 175 = 10,175
After compensation
                 F = 10,175 + 0 − 32    = 10,143
Phase difference δ = (10,143 mod 125) − (10,270 mod 125) = 18 − 20 = −2
New time        Rc = 10,270 − 2 = 10,268
```

If the lead-time check passes both times, the mouse MCU takes the snapshot at `R=10,268 µs`. Every time in this example comes from the mouse MCU's timer.

### 5.2 When the mouse MCU emits a frame and reads motion between two report snapshots

In the wireless 8 kHz steady state, the report task takes the previous frame's displacement from the accumulator at `R`, and only then does the mouse MCU issue this frame's control pulse. **This frame's displacement must be written to the accumulator before the next snapshot at `T=R+125 µs`.**

The two phase parameters in wired mode are measured from `S`; in the wireless case they are measured from `R−75 µs`. For wireless, `p1=119`, so the timer starts at `R−75+119=R+44`. There are `6 µs` left in the period after `119 µs`; after another `50 µs` comes `p2=50` in the next period, so `D=6+50=56 µs`.

| Connection | Calculation base `b` | `(p1,p2)` | `D` | Timer start | Two writes | Burst read start | Trigger check |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| Wired, relative to `S` | `S` | `(44,90)` | 46 | 44 | 46 / 50 | 91 | 106 |
| Wireless, relative to `R` | `R−75` | `(119,50)` | 56 | 44 | 46 / 50 | 101 | 116 |

```text
                    Wired: relative to S       Wireless: relative to R
                              │                         │
       Start timer T0        44                        44
                              ↓                         ↓
       Write 41   G          46                        46
                              │ 4 µs                    │ 4 µs
       Write 40   Z          50                        50
                              │                         │
                              │ 41 µs                   │ 51 µs
                              ↓                         ↓
       Start burst read B    91                       101
                              │ 15 µs                   │ 15 µs
       Trigger check I      106                       116
                              │                         │
       Processing budget      │ 19 µs                   │  9 µs
                              ↓                         ↓
       Report snapshot T    125                       125
```

*Figure 3. One frame at 8 kHz. Read each column from top to bottom. Numbers are relative times; intervals beside the vertical lines are in microseconds.*

Using `R=10,268 µs` from section 5.1 and adding the times in the right column of Figure 3 to `R` gives the complete schedule for this frame:

```text
10,268   R, report task takes the previous frame's displacement
10,312   T0 = R − 75 + 119, start the frame timer
10,314   G  = T0 + 2, write 41
10,318   Z  = T0 + 6, write 40, complete the frame control pulse
10,369   B  = T0 + 56 + 1, start the burst read of accumulated motion
10,384   I  = B + 15, trigger the result check
10,393   T  = R + 125, next report snapshot
```

The wireless mouse MCU has `10,393−10,384=9 µs` to service the interrupt, validate the data, and add the displacement to the accumulator. The wired mouse MCU has `125−106=19 µs`. Both emit the frame at relative time `46 µs`; if both reach the `125 µs` report snapshot, their frame age is `79 µs`. The wireless burst read starts `10 µs` later, leaving those `10 µs` to the sensor and reducing the mouse MCU's result-processing time by the same amount.

### 5.3 Correct the phase while emitting continuous frames

The mouse MCU uses a `1 MHz` system counter, GRTC, to schedule the next frame. `c=b+p1` is the start time calculated from the newest reference, and `t` is the start time already written to GRTC but not yet executed. The mouse MCU schedules only one frame ahead. At least `3 µs` must remain before the start when writing or changing a time. Let `s=now+3 µs`; a writable time must be strictly greater than `s`.

| Situation | Scheduling rule | Example, in microseconds |
| --- | --- | --- |
| First frame, no reservation | Reject when `c≤s`; otherwise use `s + 1 + ((c−s−1) mod P)`, folding the candidate forward to the nearest available period. | `now=1000`, `c=1294` gives `1044`; `c=1003` is rejected. |
| Reservation exists, new reference arrives | Set `δ=wrap125(c−t)`; change the schedule only when both `t` and `t+δ` are later than `s`. | `t=1125`, `c=1249`, shortest difference `−1`. With `now=1120`, change to `1124`; with `now=1121`, keep `1125`. |
| Continuous frame output | Add `P` to the planned start of the current frame and skip complete periods that can no longer be executed. | `T0=1000`: with `now=1121`, use `1125`; with `now=1122`, use `1250`. |

If the mouse MCU waits for interrupt handling to finish before timing the next `125 µs`, the extra time spent on the current frame pushes the next frame later and the error accumulates from frame to frame. The mouse MCU therefore starts from the current frame's planned start `T0`. If `p1` changes while running and the next frame has not yet been adjusted to the new value, add the difference between the new and old `p1` to the next frame's start:

```text
Δp = wrap125(p1_new − p1_current)
Next start = T0 + P + Δp
```

Section 2.4 changes `p1` from 44 to 47, so one frame interval becomes `125+3=128 µs`. If the mouse MCU has already adjusted the next frame's start to the new `p1` when the new reference arrives, do not add the `3 µs` again. Changing only `p2` does not change the timer start.

Continuous output must also be checked by comparing adjacent frame times. For example, the first write occurs at `46`, `171`, and `421 µs`. All three times have remainder `46` modulo `125`, but the latter two frames are `250 µs` apart: the frame that was due at `296 µs` has already been missed.

<a id="events"></a>

## 6. How the timer emits the pulse and read command at the scheduled times

### 6.1 Registers set only when entering frame synchronization

Before emitting the first pulse, the mouse MCU must keep the sensor running. Do not confuse the two registers that both use address `40`: `bit7` in Bank `00` keeps the sensor awake, while `bit0` in Bank `07` controls frame generation. Only the latter is toggled for every frame.

1. Save the user's MotionSync option. Send `FF 0D → C8 FC → FF 00`; this writes `0D:48=FC` to disable built-in synchronization and then switches back to Bank `00`. `FD` enables it.
2. Save the original values of `00:40`, `07:40`, `07:42`, `06:53`, `06:62`, `06:6D`, and `06:6E`. Write the original value of `00:40` ORed with `0x80` back to the register to set `AWAKE`, leaving the other bits unchanged.
3. Change the five parameters in the table below to the synchronization configuration and read each one back for verification. This example chooses the base configuration according to the maximum CPI: use A for up to `4,000` and B for `4,001…40,000`. On exit, restore the values that were actually saved.

| Stage | `06:53` | `06:62` | `06:6D` | `06:6E` | `07:42` |
| --- | ---: | ---: | ---: | ---: | ---: |
| Base configuration A | `03` | `02` | `8F` | `70` | `14` |
| Base configuration B | `01` | `01` | `78` | `60` | `25` |
| Synchronization configuration | `03` | `03` | `8F` | `70` | `19` |

```text
Write configuration  FF 06 → D3 03 → E2 03 → ED 8F → EE 70 → FF 07 → C2 19 → FF 00
Read back           FF 06 → read 53, 62, 6D, 6E → FF 07 → read 42 → FF 00
Prepare first frame FF 07 → C0 40
```

After initialization, the mouse MCU leaves the sensor in Bank `07`; after each frame it writes `C0 41 → C0 40` and immediately sends `16`. If a normal driver inserts `FF 00` before a read and does not switch back to Bank `07`, the next `C0 41` would be written to `00:40` by mistake. To prevent this, the mouse MCU first moves any displacement still waiting in the normal read queue into the accumulator, then gives the frame-synchronization task exclusive use of SPI.

The timer triggers the next frame on schedule even when the displacement is zero; it does not wait for the `MOTION` pin to go low. When entering wireless sleep, the mouse MCU stops the periodic writes and reads and restores the original configuration. The `MOTION` pin can then be used for motion wake-up.

### 6.2 Keep the 4 µs write interval with hardware compare events

If the CPU waits after the first write before issuing the second, a USB or radio interrupt could be inserted between them. To keep the two writes exactly `4 µs` apart, the mouse MCU places the transmit data in memory in advance and lets the timer start SPI directly.

The system counter GRTC starts the frame timer TIMER21 at `T0`. Whenever TIMER21 reaches a programmed compare value, a hardware DPPI channel forwards the event to the SPI controller SPIM00. On the first two starts, EasyDMA takes two bytes from the transmit list below:

```text
Control transmit list  [C0 41] [C0 40]               one item per START, 2 bytes per item
Burst-read transmit    [16 FF FF FF FF FF FF FF FF]  command and data clocks under one chip select
Burst-read receive     [placeholder] [8 bytes of valid data]
```

`CC0` through `CC5` are TIMER21 compare registers. The table starts at the timer's `T0`. For the first write, `CC0=32` means `32÷16=2 µs`; adding the `44 µs` before the timer starts gives the `46 µs` shown in Figure 3.

| Event | Compare count | Wired relative time | Wireless relative time | Action |
| --- | ---: | ---: | ---: | --- |
| `CC0` | 32 | 2 µs | 2 µs | Start the first write, `C0 41`. |
| `CC1` | 96 | 6 µs | 6 µs | Start the second write, `C0 40`. |
| First `CC2` | 156 | 9.75 µs | 9.75 µs | Check both writes and switch to the burst read. |
| `CC4` | `16D+16` | 47 µs | 57 µs | Start the `0x16` read transaction. |
| `CC3` | `16D+36` | 48.25 µs | 58.25 µs | Request a clock pause after the command byte ends. |
| `CC5` | `16D+96` | 52 µs | 62 µs | Resume the clock and read back 8 bytes. |
| Second `CC2` | `16(D+16)` | 62 µs | 72 µs | Stop the timer automatically and trigger result checking. |

`CC2` triggers two interrupts in the same frame: the first after the two writes, and the second after the burst read.

**First interrupt: prepare the read.** At `T0+9.75 µs`, the mouse MCU checks the SPI `END` flag, the transmit length of the last operation, and the DMA pointer. The last operation must be 2 bytes, and the DMA pointer must have advanced by 4 bytes in total. After confirming that both writes completed, the mouse MCU disconnects `CC0` and `CC1` from SPI, changes SPI to a 9-byte full-duplex transfer, makes `CC4` start the read, and sets `CC2` to `16(D+16)` for the second interrupt.

The mouse MCU checks the counter three times: before switching, after updating the transmit and receive pointers, and after connecting `CC4`. Each check must be less than `16(D−1)`. For example, with wired `D=46`, the last check must occur before `T0+45 µs`, while the read starts at `T0+47 µs`. The reserved `2 µs` enables timing capture, pausing, and resuming for the read transaction.

**Second interrupt: accumulate the displacement and prepare the next frame.** The timer stops automatically. The mouse MCU confirms that the read has ended, that both transmit and receive lengths are 9 bytes, checks the status, and adds valid displacement to the accumulator.

The timer cannot be restarted immediately. During the read, the SPI `STARTED` and `END` events capture the start and end counts in `CC0` and `CC1`, overwriting the compare values that originally triggered the two writes. The mouse MCU therefore disables capture, clears the timer, restores `CC0`, `CC1`, and `CC2` to `32`, `96`, and `156`, points DMA back to `C0 41`, and schedules the next frame.

### 6.3 Which instant determines which frame this read contains

When the sensor receives the last bit of the read address `16`, it decides which motion data to return. Call this action **latching**. Displacement produced after the latch, even if the mouse MCU has not received the first data byte yet, waits for the next read. To include a later-generated frame in this read, adjust `p2` and send the read command later. Extending the pause between the command and the data clocks only delays reception of the same data.

SPI uses Mode 3 at `16 MHz`, so each byte takes `0.5 µs`. If chip-select setup needs `1 µs`, the second write finishes its two bytes at about `Z+2`, and the last bit of the read address arrives at about `B+1.5`. With the default parameters, the following times are in microseconds:

| Timing point | Wired relative to `S` | Wireless relative to `R` |
| --- | ---: | ---: |
| Second write starts, `Z` | 50 | 50 |
| Last bit of the second write | 52 | 52 |
| Read starts, `B` | 91 | 101 |
| Last bit of the read address, data latch | 92.5 | 102.5 |
| From the last bit of the second write to the latch | 40.5 | 50.5 |

In wired mode, the two SPI starts are `91−50=41 µs` apart. From the end of the second write to the read-address latch, however, the interval is `92.5−52=40.5 µs`. The `0.5 µs` difference is exactly one extra byte in the write transaction compared with the read address. In general, the two intervals are `D−5` and `D−5.5`.

At `B+1.25`, `CC3` requests a pause; the pause takes effect after the command byte finishes. `CC5` resumes the clock at `B+5`, and the sensor takes about `4 µs` to send the 8 data bytes. The timer triggers the checking interrupt at `I=B+15`. Even when this read contains the newest displacement, the mouse MCU must finish validation and accumulation before the report snapshot.

<a id="minimum"></a>

## 7. Latest feasible sampling time on the existing hardware

### 7.1 First find the shortest usable write-to-read interval

Assume that the next report snapshot time is known. To make the sample in that report as late as possible, answer two questions first: after the frame-control pulse, how long must the mouse MCU wait before it can read this frame, and after the read starts, how much time must remain for the MCU to write the displacement into the accumulator?

For the first question, section 2.3 gives `B−Z=D−5` between the second write and the read start. Reducing `D` shortens this wait. The firmware accepts integer `p1` and `p2` values from `0…124`, requires `D≥12`, and requires `P−D≥20`; therefore `12≤D≤105`. The two extremes show why:

- At `D=12`, the first interrupt fires at `T0+9.75`; the mouse MCU must switch SPI from the writes to the read before `T0+11`, leaving only `1.25 µs`.
- At `D=105`, the second interrupt fires at `T0+121`. If the next frame still starts at `T0+125`, the mouse MCU must check its start time before `T0+122`, leaving less than `1 µs` for this step.

`12` is the smallest value allowed by the firmware. Whether the sensor can return this frame's displacement that quickly still needs to be measured. Hold the two write times fixed and make a brief movement at the same point in each test run. Move the read `1 µs` earlier in each run, still reading once per frame. If displacement that originally appeared in the current read moves to the next read, the read has become too early.

Under the expected USB and radio load, find the smallest `D` that both reads this frame reliably and leaves enough time to switch SPI and prepare the next frame. Call it `D_min`.

### 7.2 Work backward from the snapshot deadline to the latest frame start

Now consider the second question. The timer setup in section 6 takes `15 µs` from the start of the SPI read to the result-check interrupt. After that interrupt, the CPU still needs time to service it, validate the data, and add the displacement. Let the worst-case time for this work be `τ`, and reserve another `m` microseconds of margin.

If `T` is the earliest time at which the report task can take the data, the result-check interrupt must fire no later than `T−τ−m`. Section 2.3 says that the interval from the first write to the checking interrupt is `D+14 µs`. Subtracting it gives the latest possible start `G_max` for the first write:

```text
From first write to read start     B − G = D − 1
From read start to check interrupt I − B = 15
From first write to check          I − G = D + 14

Accumulation complete before read  I + τ + m ≤ T
Latest first-write start           G_max = floor(T − D − 14 − τ − m)
```

GRTC can schedule only whole microseconds, so use `floor` to round down. For a fixed `D`, the smallest frame age that can still be written into this report is `T−G_max`. If processing time and margin are the same for different configurations, choosing `D_min` minimizes the frame age. If processing time also changes, substitute each parameter set and compare which one permits the latest frame start.

Convert the resulting `G` and `B` back to firmware parameters by subtracting the timer's fixed offsets:

```text
p1 = (G − b − 2) mod 125
p2 = (B − b − 1) mod 125
```

Use `b=S` for wired mode and `b=R−75` for wireless mode. Taking the modulus loses the period number, so substitute the parameters back into section 2.3 and verify the absolute times. If `p1` and `p2` must be set independently, use the two-parameter interface. The wired single-parameter interface in this example accepts one offset `x` and sets `p2=(x+56) mod 125` automatically, so `D` is always 56.

### 7.3 Why move the frame and read 3 µs earlier together

Return to the wireless 8 kHz example from section 1.1. Let the current snapshot be `R=0` and the next one `T=125 µs`. With the default configuration, the mouse MCU checks the result only at `116 µs`. If checking and accumulation take at most `11 µs`, the write may finish at `127 µs`, which is `2 µs` after the snapshot.

Moving it only `2 µs` earlier can still make the write and snapshot occur at the same time, with no guaranteed ordering. To finish `1 µs` earlier, move the check interrupt from `116 µs` to `113 µs`. To keep the write-to-read interval `D=56`, move both writes and the read `3 µs` earlier:

```text
G_max = 125 − 56 − 14 − 11 − 1 = 43 µs
B     = 43 + 56 − 1 = 98 µs
p1    = (43 + 75 − 2) mod 125 = 116
p2    = (98 + 75 − 1) mod 125 = 47
```

| Wireless phase parameters | Two writes | Read start | Check interrupt | Latest accumulator write | Effect on the `125 µs` snapshot |
| --- | ---: | ---: | ---: | ---: | --- |
| Default `(119,50)` | 46 / 50 | 101 | 116 | 127 | May miss this snapshot in the worst case |
| 2 µs earlier `(117,48)` | 44 / 48 | 99 | 114 | 125 | Arrives at the same time; ordering is uncertain |
| 3 µs earlier `(116,47)` | 43 / 47 | 98 | 113 | 124 | Leaves `1 µs` and reaches this snapshot |

**The report task still takes data at `125 µs` and `250 µs`. The change is which report receives this displacement.** If processing uses the full `11 µs`, the default configuration leaves this displacement until the `250 µs` snapshot, giving a frame age of `250−46=204 µs`. After the adjustment, the `125 µs` snapshot takes it, giving an age of `125−43=82 µs`. Sampling began `3 µs` earlier, but the displacement entered a report `125 µs` earlier, so the frame age fell by `122 µs`.

### 7.4 How long it takes from frame generation to the host reading the report

The `82 µs` in the example ends when the report task takes the displacement. The host still needs time before it starts reading this report. Find the USB IN transaction that carries the displacement and call its start time `t_IN`; the two parts can then be calculated separately:

```text
Frame generation to report snapshot       T − G
Report snapshot to host read start        t_IN − T
Total                                      t_IN − G = (T − G) + (t_IN − T)
```

In wired mode, the second part includes assembling the report, preparing the USB endpoint, and waiting for the host to read it. In wireless mode, it also includes packet assembly, waiting for the radio slot, transmission, and receiver processing. When analyzing a wireless trace, first use the slot and sequence number to identify the corresponding packet, then convert the mouse and receiver timestamps to one common time axis.

When designing the wireless schedule, if the expected start of the host's IN transaction is known, calculate the latest time at which the mouse must have this displacement ready. The receiver needs `d_usb` from packet reception to USB endpoint readiness, and the mouse needs `d_tx` from taking the displacement to preparing the radio packet. In section 4.2, `L` is the time from the radio-slot start to completion of packet reception by the receiver.

```text
Latest receiver packet completion     C_max = t_IN − d_usb
Latest target slot start              U_max = C_max − L
Latest device snapshot                T_max = U_max − d_tx
```

`U_max` is the calculated latest time; an actual radio slot may not start exactly then. If the latest available slot before `U_max` is `10 µs` earlier, the mouse must also move packet assembly `10 µs` earlier. First choose the last available slot `U` no later than `U_max`, then choose the last report snapshot `T` no later than `U−d_tx`. Substitute this `T` into the formula in section 7.2 to find the latest frame-generation time that this report allows.

The public [SensorLock article](https://xbabtech.com/blog/sensorlock/) reports two end-to-end measurements from frame capture to the corresponding USB transfer: about `37 µs` wired and about `80 µs` wireless. In its wired implementation, frame-data processing takes about `28 µs` and SPI reading about `5 µs`, or about `33 µs` in total. The remaining `4 µs` to reach `37 µs` suggests that when each stage runs immediately after the previous one, total latency can approach the time required for the serial processing and transfer steps.

Those measurements include the USB transfer, so they are not the same interval as the `82 µs` example above, which starts at the first write and ends at the report snapshot. To determine whether phase adjustment makes the host receive a displacement earlier, follow the report sequence number to the corresponding IN transaction and compare which transfer carries the displacement before and after the adjustment.

## References

- qsxcv, XBAB Tech, [SensorLock: minimizing timing jitter and latency simultaneously](https://xbabtech.com/blog/sensorlock/). Differences between frame synchronization and MotionSync, and timing measurements from frame capture to USB transfer.
- USB-IF, [Universal Serial Bus Specification Revision 2.0](https://www.usb.org/document-library/usb-20-specification). High-speed microframes, SOF, interrupt-endpoint service intervals, and IN transactions.
- Nordic Semiconductor, [nRF54LM20A Product Specification](https://docs.nordicsemi.com/r/bundle/ps_nrf54lm20a/) and [nrfx SPIM driver](https://github.com/NordicSemiconductor/nrfx/blob/master/drivers/src/nrfx_spim.c). Timers, hardware event channels, and SPI data transfer.
