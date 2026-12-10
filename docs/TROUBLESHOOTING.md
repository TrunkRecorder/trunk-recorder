---
sidebar_label: 'Decode Quality'
sidebar_position: 5.5
---

# Troubleshooting Decode Quality

This page is for when Trunk Recorder is running and following a system, but the recordings are empty, broken up, robotic or noisy. If Trunk Recorder is crashing, see [Debugging](./DEBUG.md). If a conventional channel never opens or never closes, see [Squelch](./SQUELCH.md).

Decode problems usually come down to one of four things: the SDR is tuned slightly off, the gain is wrong, the signal reaching the SDR is damaged (simulcast, overload, interference), or the computer can't keep up. The numbers Trunk Recorder logs can usually tell you which.

## Start here: what kind of bad?

| What you see | Check first | Go to |
|---|---|---|
| No control channel lock, or a low control channel decode rate | Tuning error, gain, modulation | [Low control channel decode rate](#low-control-channel-decode-rate) |
| Control channel is fine, but voice recordings are empty (44-byte or silent files) | Gain, tuning error on the voice frequencies, modulation | [Control channel fine, voice empty](#control-channel-fine-voice-empty) |
| Voice is there, but with gaps, warbles or a robotic sound | Per-transmission errors, simulcast, tuning | [Gaps, warbles and robotic audio](#gaps-warbles-and-robotic-audio) |
| Loud bursts of noise, or big jumps in volume | Open mics and loudness normalization | [Noise bursts and volume jumps](#noise-bursts-and-volume-jumps) |
| Only some frequencies fail | A strong nearby transmitter, band edges, the center frequency | [Only some frequencies fail](#only-some-frequencies-fail) |
| Calls cut off early, or audio from one call ends up in another | CPU load, version | [Cut-off calls and audio in the wrong file](#cut-off-calls-and-audio-in-the-wrong-file) |

## Reading the numbers

### Control channel decode rate

Trunk Recorder counts the messages it decodes from the control channel each second. If the rate falls below `controlWarnRate` (default 10), it logs:

```
[mysystem]	freq: 851.012500 MHz	Control Channel Message Decode Rate: 4/sec, count:  12
```

Set `controlWarnRate` to `-1` in the top level of `config.json` to log the rate all the time, not only when it is low. It should be around 30 or 40 messages a second ([FAQ](./FAQ.md#i-am-receiving-control-messages-but-i-am-only-getting-empty-recordings)).

A good control channel rate does not prove the voice channels are good. Voice channels are on other frequencies, and they can be more sensitive to tuning error than the control channel ([FAQ](./FAQ.md#i-am-receiving-control-messages-but-i-am-only-getting-empty-recordings)). In one reported case the control channel held a steady 40 messages a second while voice recordings came out empty; turning up the gain fixed it ([#215](https://github.com/TrunkRecorder/trunk-recorder/issues/215)).

### Tuning error

When a P25 recorder stops, it logs how far off frequency the signal was, as measured by the [band-edge FLL](https://wiki.gnuradio.org/index.php/FLL_Band-Edge):

```
Stopping P25 Recorder Num [0]	TDMA: true	Slot: 0	TuningErr: +222 Hz
```

The same value is saved as `freq_error` in the call's JSON file. A couple of hundred Hz is close enough for P25; SDR sticks commonly wander by a few hundred Hz ([#840](https://github.com/TrunkRecorder/trunk-recorder/issues/840)). If the number is consistently large, or always on the same side, correct it with `error` or `ppm` on the source (see [Frequency](./CONFIGURE.md#frequency)), or turn on [`autoTune`](./CONFIGURE.md#source-object---experimental-options).

Check the sign when you set `error`. A correction with the wrong sign doubles the error instead of removing it; one user's control channel decode rate dropped to 1 message a second because of exactly that ([#173](https://github.com/TrunkRecorder/trunk-recorder/issues/173)).

Some SDRs drift with temperature. A HackRF without a TCXO can need a different correction once it warms up or cools down; users in [#173](https://github.com/TrunkRecorder/trunk-recorder/issues/173) fixed it with a TCXO, and keeping the SDR's temperature steady with a fan or heatsinks also helped.

### Errors per transmission: `error_count` and `spike_count`

At the end of a call, Trunk Recorder lists each transmission in the log. A transmission with errors shows the counts:

```
- Transmission src: 1234567 pos:  0.00 length:  4.10 errors: 38 spikes: 6
```

The same counts are in the call's JSON file, one entry per transmission in `freqList`:

```json
"freqList": [
  { "freq": 851012500, "time": 1700000000, "pos": 0.0, "len": 4.1, "error_count": 38, "spike_count": 6 }
]
```

What they count, for P25 Phase 1:

- **`error_count`** is the number of bit corrections the error-correcting codes made during the transmission. A Phase 1 voice frame carries nine 20 ms voice codewords. Each voice codeword is protected by four Golay words and three Hamming words; its error count is the sum of the corrections those seven words made, so it can be anything from 0 to 15. Each frame also adds the corrections made in its header (NID). The counts add up over the whole transmission.
- **`spike_count`** is how many voice codewords had more errors than the standard deviation of the last 20 codewords. After a run of clean codewords even a single corrected bit counts as a spike, so treat it as a rough sign of bursts of errors.

How to read them:

- Longer transmissions have more codewords, so compare errors per second of audio (`error_count` divided by `len`), not raw totals.
- The counts are of corrections the codes *attempted*, not of errors known to be fixed. Each Golay word can correct at most 3 bits and each Hamming word 1. When one of those words has more errors than that, the decoder silently "corrects" it to the wrong value and still reports at most 3 (or 1) for that word. A badly damaged voice codeword can therefore look no worse than a marginal one. A low `error_count` does not prove clean audio; a high one means the signal is being damaged on the way in.
- **P25 Phase 2 (TDMA) calls show 0.** Only the Phase 1 decoder feeds these counts. Phase 2 voice has its own error tracking, used for concealment, but none of it reaches the log or the JSON. For Phase 2, judge by ear and by the control channel and tuning numbers.

### Why a few bad frames mean audible gaps

The vocoder does not play a badly damaged frame. On Phase 1, following the P25 vocoder standard, it repeats the previous frame when a frame's error counts are too high. It allows up to three repeats in a row and mutes on the fourth bad frame in a row; it also mutes whenever its running average of the error rate gets too high. Phase 2 has its own repeat and mute rules. A short burst of errors therefore sounds like a stutter, a held syllable or a gap, not like static. The exact thresholds are in the [vocoder notes](./Notes/VOCODER-IMPROVEMENTS.md#error-concealment).

That is why a transmission with only a handful of bad frames can still have audible holes, especially when the bad frames come in a burst.

### Signal and noise levels

The call JSON has `signal` and `noise` fields, but only conventional channels measure them; they come from the channel's squelch block. On trunked P25 calls both stay at `999`, which means "not measured". Trunk Recorder does not currently report an SNR for trunked P25 voice.

### Hearing the audio before post-processing

By default every call is loudness-normalized before it is saved. That can make a quiet hiss loud and hide how the signal really sounded. Set `outputRawAudio` in the system's [`audio_postprocess`](./CONFIGURE.md#audio-post-processing) object to save an untouched `.raw.wav` next to each call for comparison.

## Diagnosing by symptom

### Low control channel decode rate

1. **Wrong tuning error.** Find the control channel in GQRX or SDR# and set `error` or `ppm` as described in [Frequency](./CONFIGURE.md#frequency). Double-check the sign.
2. **Wrong gain.** See [Gain and overload](#gain-and-overload).
3. **Wrong modulation.** `modulation` on the system defaults to `qpsk`, which is what simulcast systems need (see [Simulcast](#simulcast)). If the system is not simulcast, also try `fsk4` (C4FM) and compare ([FAQ](./FAQ.md#i-am-receiving-control-messages-but-i-am-only-getting-empty-recordings)).
4. **Control channel near a band edge or on the center frequency.** See [SDR and host side](#sdr-and-host-side).

### Control channel fine, voice empty

1. **Gain too low for the voice channels.** This is the case in [#215](https://github.com/TrunkRecorder/trunk-recorder/issues/215). Raise the gain a few steps and compare.
2. **Tuning error.** Voice channels can be more sensitive to tuning error than the control channel ([FAQ](./FAQ.md#i-am-receiving-control-messages-but-i-am-only-getting-empty-recordings)). Look at `TuningErr` for the failing calls.
3. **Squelch set on a P25 system.** Unless you are recording analog, remove any `squelch` settings ([FAQ](./FAQ.md#i-am-receiving-control-messages-but-i-am-only-getting-empty-recordings)).
4. **Wrong modulation.** See step 3 of [Low control channel decode rate](#low-control-channel-decode-rate).

### Gaps, warbles and robotic audio

1. **Look at the per-transmission errors.** If `error_count` per second is high on the bad calls and low on the good ones, the signal is being damaged before it reaches Trunk Recorder. Work through [Physical setup](#physical-setup).
2. **Simulcast.** If the system is simulcast and you can hear more than one of its sites, see [Simulcast](#simulcast). It is a likely cause when the signal looks strong but the audio still breaks up.
3. **Tuning error** on the affected calls.
4. **CPU load.** A computer that can't keep up drops samples, and the audio comes out garbled. One user's garbled audio came from a CPU that slowed down because it was overheating ([#677](https://github.com/TrunkRecorder/trunk-recorder/issues/677)). See [Overruns and CPU](#overruns-and-cpu).
5. **Vocoder.** `softVocoder` picks between two P25 vocoders and defaults to `true`. If the audio is clean but you don't like how it sounds, try the other one. It changes how decoded speech sounds, not the error counts, which are taken before the vocoder ([#752](https://github.com/TrunkRecorder/trunk-recorder/issues/752), [vocoder notes](./Notes/VOCODER-IMPROVEMENTS.md)).

### Noise bursts and volume jumps

A loud burst of noise in an otherwise quiet call can be an open mic: a radio keyed without anyone talking. Loudness normalization then turns that low-level noise up to full volume ([#677](https://github.com/TrunkRecorder/trunk-recorder/issues/677)). To confirm, compare with the `.raw.wav` from `outputRawAudio`. To change the behaviour, see `loudnorm` in [Audio Post-Processing](./CONFIGURE.md#audio-post-processing).

### Only some frequencies fail

- **A strong nearby transmitter** can overload the SDR and wipe out reception on some frequencies. The maintainer has seen this with a HackRF, which "doesn't seem to have the best filtering" ([#215](https://github.com/TrunkRecorder/trunk-recorder/issues/215)). See [Gain and overload](#gain-and-overload).
- **Channel too close to the edge of a source's range, or on its center frequency.** See [SDR and host side](#sdr-and-host-side).
- **Frequency outside every source.** Those calls are not recorded at all, and the log says `Not Recording: no source covering Freq`. Add or move a source to cover it.

### Cut-off calls and audio in the wrong file

- **CPU load or slow storage.** On a busy or underpowered computer the voice channel can fall behind the control channel, so a call may be closed before all its audio is written. The reports were mostly from Raspberry Pis. Suggested checks were a faster computer, and writing `captureDir` to a RAM disk to rule out a slow SD card ([#731](https://github.com/TrunkRecorder/trunk-recorder/issues/731), [#701](https://github.com/TrunkRecorder/trunk-recorder/issues/701)).
- **Version.** Call handling has changed several times. Cut-off recordings in [#438](https://github.com/TrunkRecorder/trunk-recorder/issues/438) went away after the 4.x changes to how calls end. Update before digging further.
- **Analog calls on a SmartNet system** depend on `squelch`. If the signal doesn't open the squelch, nothing is recorded ([#438](https://github.com/TrunkRecorder/trunk-recorder/issues/438)).

If it persists on a current version, open an issue with the logs and the call JSON (see [Before asking for help](#before-asking-for-help)).

## Physical setup

### Antenna and placement

If no setting gives a clean signal, look at the antenna: one made for the band you are receiving, in a better spot, can fix what gain can't ([Gain](./CONFIGURE.md#gain)). Keep it away from computers and other noisy electronics. Moving the receiver and its antenna a few inches can change reception noticeably, because signals have peaks and nulls ([RadioReference wiki: Simulcast Distortion](https://wiki.radioreference.com/index.php/Simulcast_Distortion)).

### Simulcast

In a simulcast system, several sites transmit the same signal on the same frequency at the same time ([Tait](https://www.taitcommunications.com/en/about-us/news/2018/01/31/what-is-the-difference-between-c4fm-and-lsm-modulation-for-p25)). If you receive two or more of those sites strongly enough that none of them dominates, their signals arrive a little apart in time and overlap. The overlap blurs one symbol into the next (intersymbol interference), and that causes bit errors even when the signal is strong. It is worst outside the area the system was designed to cover, where the sites' timing is not lined up for your location ([RadioReference wiki](https://wiki.radioreference.com/index.php/Simulcast_Distortion)). How much delay between sites a receiver can tolerate depends on the modulation: C4FM tolerates less than half the delay spread of analog simulcast, while LSM tolerates about as much as analog ([Tait](https://www.taitcommunications.com/en/about-us/news/2018/01/31/what-is-the-difference-between-c4fm-and-lsm-modulation-for-p25)). For scale, P25 Phase 1 sends one symbol every 208.33 µs. One patent describes earlier P25 simulcast implementations reaching over 5% bit errors at 60 µs of delay spread, and a wider-eye CQPSK variant tolerating over 170 µs before reaching 5% ([US7729441B2](https://patents.google.com/patent/US7729441B2/en)). There is no single threshold that applies to every system and receiver.

This is the classic case of a strong signal, a clean log, and audio that still breaks up.

What helps:

- **Use `qpsk` modulation.** P25 simulcast systems usually use CQPSK / LSM modulation, which tolerates simulcast better than C4FM. Receivers should demodulate it as QPSK ([RadioReference wiki](https://wiki.radioreference.com/index.php/Simulcast_Distortion), [Tait](https://www.taitcommunications.com/en/about-us/news/2018/01/31/what-is-the-difference-between-c4fm-and-lsm-modulation-for-p25)). `qpsk` is Trunk Recorder's default.
- **Hear one site much more strongly than the others.** A directional antenna such as a Yagi, aimed at one site, makes that site dominate. Aiming it slightly off can put a null on a second site. Moving the antenna can also change the balance ([RadioReference wiki](https://wiki.radioreference.com/index.php/Simulcast_Distortion)).
- **Attenuation.** Weakening every signal with a fixed attenuator sometimes helps, because the receiver may stop hearing the interfering site ([RadioReference wiki](https://wiki.radioreference.com/index.php/Simulcast_Distortion)).
- **QPSK loop settings.** `qpskGainMu` and `qpskCostasLoopBw` on the system object tune the demodulator's timing and carrier loops. Lower values "may improve steady-state tracking in some simulcast environments, but can slow acquisition" ([Configure](./CONFIGURE.md#system-object)). Change one at a time, in small steps, and compare `error_count` per second before and after.

The [`multiSite`](./CONFIGURE.md#system-object---experimental-options) setting is a different thing: it avoids recording the same call twice when you follow more than one site of a system. It does not reduce simulcast distortion.

### Gain and overload

Too little gain and weak signals don't decode. Too much distorts the signal and amplifies the background RF into noise ([Gain](./CONFIGURE.md#gain)). Raising the gain raises both the signal and the noise, so don't judge by the noise floor alone. Aim for the best signal-to-noise ratio. Past some point the noise floor starts rising faster than the signal, and more gain only hurts ([RTL-SDR.com SDR# guide](https://www.rtl-sdr.com/sdrsharp-users-guide/)). A clear sign of overload is copies of FM broadcast stations, or wide FM-like interference, appearing at other frequencies as you turn the gain up ([RTL-SDR.com](https://www.rtl-sdr.com/rtl-sdr-com-broadcast-fm-band-stop-filter-88-108-mhz-reject-now-for-sale/)). An overloaded SDR can lose weak signals because of a strong one hundreds of MHz away ([SDR# guide](https://www.rtl-sdr.com/sdrsharp-users-guide/)). To check whether a gain change helped, compare the control channel decode rate and, on Phase 1, the `error_count` per second before and after.

- Set the gain by hand. `agc` is off by default and is not recommended ([Configure](./CONFIGURE.md#usrp-osmosdr-or-iio-sources)).
- On SDRs with several gain stages (HackRF `gain`/`ifGain`/`bbGain`, Airspy `lnaGain`/`mixGain`/`ifGain`, bladeRF `lnaGain`/`vga1Gain`/`vga2Gain`), change one stage at a time.
- Strong FM broadcast stations (88 to 108 MHz) are a common cause of overload in cheap SDRs. An FM broadcast band-stop filter can fix it ([RTL-SDR.com](https://www.rtl-sdr.com/rtl-sdr-com-broadcast-fm-band-stop-filter-88-108-mhz-reject-now-for-sale/)).

### Preamps, splitters and coax

- **Preamp (LNA) at the antenna, not the radio.** A preamp helps most when it is placed right at the antenna, before the coax run, because coax loss in front of the preamp adds straight to the system's noise figure. A good antenna system feeding a receiver that already has a built-in LNA may not benefit from one at all ([RTL-SDR.com](https://www.rtl-sdr.com/tutorial-on-properly-positioning-a-preamp-lna-in-a-radio-system/)). Adding a preamp in front of a receiver that already has one reduces linearity and makes overload and intermodulation easier ([RTL-SDR.com](https://www.rtl-sdr.com/tutorial-on-properly-positioning-a-preamp-lna-in-a-radio-system/)), so if strong signals are already the problem, a preamp can make it worse.
- **Splitters cost signal.** A splitter divides the power between its ports, so even an ideal 2-way splitter costs about 3 dB on each port, and an ideal 4-way about 6 dB.
- **Coax loss is large at 800-900 MHz.** Typical figures per 100 ft: about 4 dB for LMR-400 and 15 to 20 dB for RG-58 at 900 MHz ([coax table](https://www.hamuniverse.com/coaxdata.html)), and about 5.5 dB for one RG-6 cable at 862 MHz ([Belden 7915A datasheet](https://catalog.belden.com/techdata/EN/7915A_techdata.pdf)). Check your own cable's datasheet. Keep runs short or use low-loss cable.

### USB and local noise

Computers, poorly grounded equipment and cheap USB hubs can produce RF noise across the spectrum ([Gain](./CONFIGURE.md#gain)). Ferrite chokes on the SDR's USB cable can significantly reduce this interference. The shield of a USB extension cable can itself pick up noise and act as an antenna ([RTL-SDR.com](https://www.rtl-sdr.com/tip-reduce-radio-interference-rtl-sdr/)).

## SDR and host side

### Sample rate, band edges and the center frequency

- Most RTL-SDRs run reliably at about 2.4 MS/s. Higher rates can drop samples ([Configure](./CONFIGURE.md#helpful-tools), [osmocom](https://osmocom.org/projects/sdr/wiki/Rtl-sdr)). In [#281](https://github.com/TrunkRecorder/trunk-recorder/issues/281), garbled audio on RTL-SDRs at 2.5 MS/s was the suggested cause.
- SDRs perform worse near the edges of the range they are set to. Leave some margin on both sides ([Center Frequency](./CONFIGURE.md#center-frequency)).
- Almost all SDRs show a spike in the middle of the spectrum, at the center frequency, wherever they are tuned ([RTL-SDR.com](https://www.rtl-sdr.com/removing-that-center-frequency-dc-spike-in-gnuradio-the-easy-way/)). Pick a center frequency that doesn't land on a channel you need ([Center Frequency](./CONFIGURE.md#center-frequency)).
- If the system is wider than one SDR can cover, use more SDRs (see [Multiple Sources](./CONFIGURE.md#multiple-sources)).

### Overruns and CPU

A row of `O`s (`OOOO`) in the console usually means the computer can't keep up with the SDR. The cause is usually CPU load, or a source set up with too much bandwidth or too many recorders ([wiki FAQ](https://github.com/TrunkRecorder/trunk-recorder/wiki/FAQ)). Dropped samples cause garbled audio and missed calls ([wiki](https://github.com/TrunkRecorder/trunk-recorder/wiki/Monitoring-system-performance,-activity-&-email-alerts)). Watch the load with `top` during busy periods. Lower the sample rate, use fewer recorders, split the system across more SDRs, or use a faster computer. With 5 or more RTL-SDRs, a smaller `buflen` can help ([Configure](./CONFIGURE.md#usrp-osmosdr-or-iio-sources)).

### Old settings that no longer apply

Older guides and the wiki FAQ suggest `fskGain`. Current Trunk Recorder doesn't read that setting, so it has no effect.

## Before asking for help

Post on the [Discord server](https://discord.gg/btJAhESnks) or open an issue with:

- The Trunk Recorder version, and how you installed it.
- Your SDR model(s), and whether they have a TCXO.
- The `sources` and `systems` parts of `config.json` (remove API keys).
- The modulation the system uses, and whether it is simulcast.
- Log lines around a bad call: the control channel decode rate (with `controlWarnRate` set to `-1`), the `TuningErr` line, and the transmission lines with `errors:` and `spikes:`.
- The call's JSON file, and the audio, ideally both the normal file and the `.raw.wav`.
- If you can, a short IQ recording of the problem (see [How to Capture an IQ Sample](./DEBUG.md#how-to-capture-an-iq-sample)).
