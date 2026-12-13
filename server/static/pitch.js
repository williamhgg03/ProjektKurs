// Audio -> steps the robot's buzzer can play: [[ms, [hz, ...]], ...], each step a chord of up to
// 3 notes held for `ms` (an empty chord is a rest). The robot plays a chord as an arpeggio,
// cycling through its notes every ARP_MS (`arpeggiate` does the same for a preview).
//
// Two ways in:
//
// melodyFromSamples: one voice, by YIN pitch tracking. Fast and needs nothing else, but follows
// only the main pitch: chords and drums come out as the loudest pitch or as rests.
//   1. frames of 512 samples (46 ms at 11025 Hz), every 256 samples (23 ms)
//   2. quiet frames (below `gate` x the loudest frame's RMS) are rests
//   3. pitch per frame by YIN (de Cheveigné & Kawahara 2002), 80..2000 Hz; no clear pitch = rest
//   4. rounded to the nearest semitone, then a 5-frame median removes single-frame glitches
//   5. equal neighbours merge into notes; notes shorter than `minNoteMs` and rests shorter than
//      `minRestMs` are absorbed by the note before them; leading and trailing rests are dropped
//   6. shifted by `octaveShift`, folded by octaves into lowHz..highHz (what the buzzer plays
//      well), notes over maxNoteMs split, at most maxNotes
//
// chordsFromNotes: several voices, from note events of a polyphonic transcription (Spotify's
// Basic Pitch on the page):
//   1. notes shorter than minNoteMs or quieter than minAmplitude are dropped
//   2. the timeline is cut at every note start and end. In each piece, the notes at least
//      relAmplitude as loud as the loudest one sounding are candidates (this drops the faint
//      overtones the transcription reports as extra notes). Up to `voices` of them are kept: the
//      highest (the melody), then the lowest (the bass), then the loudest of the rest. They are
//      shifted and folded like above, as a chord sorted low to high
//   3. equal neighbouring chords merge; pieces shorter than minStepMs join the one before
//
// Used by piano.html in the browser (global `Pitch`) and by node for testing (module.exports).

(function (root) {
  'use strict';

  const DEFAULTS = {
    frame: 512,
    hop: 256,
    minHz: 80,
    maxHz: 2000,
    yinThreshold: 0.15,
    gate: 0.08,
    median: 5,
    minNoteMs: 60,
    minRestMs: 40,
    octaveShift: 0,
    lowHz: 130,
    highHz: 4000,
    maxNoteMs: 10000,
    maxNotes: 4000,
    voices: 3,
    minAmplitude: 0.35,
    relAmplitude: 0.6,
    minStepMs: 30,
  };

  /** Most notes in one chord, and how fast the robot cycles through them (config.rs). */
  const MAX_VOICES = 3;
  const ARP_MS = 20;

  const REST = -1;

  /** Fundamental frequency of x[start..start+frame] by YIN, or 0 if there is no clear pitch. */
  function yin(x, start, frame, rate, o, d) {
    const tauMin = Math.max(2, Math.floor(rate / o.maxHz));
    const tauMax = Math.min(Math.ceil(rate / o.minHz), Math.floor(frame / 2));
    const w = frame - tauMax;
    // Difference function
    for (let tau = 1; tau <= tauMax; tau++) {
      let sum = 0;
      for (let j = 0; j < w; j++) {
        const diff = x[start + j] - x[start + j + tau];
        sum += diff * diff;
      }
      d[tau] = sum;
    }
    // Cumulative mean normalised difference
    d[0] = 1;
    let running = 0;
    for (let tau = 1; tau <= tauMax; tau++) {
      running += d[tau];
      d[tau] = running > 0 ? (d[tau] * tau) / running : 1;
    }
    // First dip below the threshold, then down to its local minimum
    let tau = tauMin;
    while (tau <= tauMax && d[tau] >= o.yinThreshold) tau++;
    if (tau > tauMax) return 0;
    while (tau + 1 <= tauMax && d[tau + 1] < d[tau]) tau++;
    // Parabolic interpolation around the minimum
    let better = tau;
    if (tau > 1 && tau < tauMax) {
      const a = d[tau - 1], b = d[tau], c = d[tau + 1];
      const denom = a + c - 2 * b;
      if (denom > 0) better = tau + (a - c) / (2 * denom);
    }
    return rate / better;
  }

  function hzToMidi(hz) {
    return 69 + 12 * Math.log2(hz / 440);
  }

  function midiToHz(midi) {
    return 440 * Math.pow(2, (midi - 69) / 12);
  }

  const NAMES = ['C', 'C#', 'D', 'D#', 'E', 'F', 'F#', 'G', 'G#', 'A', 'A#', 'B'];
  function noteName(midi) {
    return NAMES[((midi % 12) + 12) % 12] + (Math.floor(midi / 12) - 1);
  }

  function medianFilter(values, size) {
    if (size <= 1) return values.slice();
    const half = Math.floor(size / 2);
    const out = new Array(values.length);
    const win = [];
    for (let i = 0; i < values.length; i++) {
      win.length = 0;
      for (let j = Math.max(0, i - half); j <= Math.min(values.length - 1, i + half); j++) win.push(values[j]);
      win.sort((a, b) => a - b);
      out[i] = win[Math.floor(win.length / 2)];
    }
    return out;
  }

  /** A MIDI note as buzzer Hz: shifted by octaves, then folded into lowHz..highHz. */
  function buzzerHz(midi, o) {
    let hz = midiToHz(midi) * Math.pow(2, o.octaveShift);
    while (hz < o.lowHz) hz *= 2;
    while (hz > o.highHz) hz /= 2;
    return Math.round(hz);
  }

  /** Steps [[ms, chord]] -> at most maxSteps, none longer than maxNoteMs. */
  function limitSteps(steps, o) {
    const out = [];
    for (const [ms, chord] of steps) {
      let left = Math.round(ms);
      while (left > 0) {
        if (out.length >= o.maxNotes) return { steps: out, truncated: true };
        const part = Math.min(left, o.maxNoteMs);
        out.push([part, chord]);
        left -= part;
      }
    }
    return { steps: out, truncated: false };
  }

  /**
   * One voice from mono samples. Returns {steps: [[ms, [hz] or []], ...], midi: per-frame
   * semitone or -1, frameMs, truncated}. `progress(fraction)` is called (and awaited) now and then, so a page
   * stays responsive.
   */
  async function melodyFromSamples(x, rate, options, progress) {
    const o = Object.assign({}, DEFAULTS, options || {});
    const frames = Math.max(0, Math.floor((x.length - o.frame) / o.hop) + 1);
    const frameMs = (o.hop / rate) * 1000;

    // Loudness per frame
    const rms = new Float32Array(frames);
    let peak = 0;
    for (let f = 0; f < frames; f++) {
      let sum = 0;
      const s = f * o.hop;
      for (let j = 0; j < o.frame; j++) sum += x[s + j] * x[s + j];
      rms[f] = Math.sqrt(sum / o.frame);
      peak = Math.max(peak, rms[f]);
    }

    // Pitch per frame
    const raw = new Array(frames);
    const d = new Float64Array(o.frame);
    for (let f = 0; f < frames; f++) {
      if (peak === 0 || rms[f] < o.gate * peak) {
        raw[f] = REST;
      } else {
        const hz = yin(x, f * o.hop, o.frame, rate, o, d);
        raw[f] = hz > 0 ? Math.round(hzToMidi(hz)) : REST;
      }
      if (progress && f % 500 === 499) await progress(f / frames);
    }
    const midi = medianFilter(raw, o.median);

    // Runs of equal frames
    const runs = [];
    for (const m of midi) {
      const last = runs[runs.length - 1];
      if (last && last.midi === m) last.ms += frameMs;
      else runs.push({ midi: m, ms: frameMs });
    }
    // Absorb short notes and rests into the one before
    const merged = [];
    for (const r of runs) {
      const last = merged[merged.length - 1];
      const short = r.midi === REST ? r.ms < o.minRestMs : r.ms < o.minNoteMs;
      if (last && (short || last.midi === r.midi)) last.ms += r.ms;
      else merged.push({ midi: r.midi, ms: r.ms });
    }
    while (merged.length && merged[0].midi === REST) merged.shift();
    while (merged.length && merged[merged.length - 1].midi === REST) merged.pop();

    const { steps, truncated } = limitSteps(
      merged.map(n => [n.ms, n.midi === REST ? [] : [buzzerHz(n.midi, o)]]), o);
    if (progress) await progress(1);
    return { steps, midi, frameMs, truncated };
  }

  /**
   * Several voices from note events [{start, dur, midi, amp}] (seconds, MIDI, 0..1), e.g. Basic
   * Pitch's. Returns {steps: [[ms, [hz, ...]], ...], truncated}.
   */
  function chordsFromNotes(events, options) {
    const o = Object.assign({}, DEFAULTS, options || {});
    const voices = Math.max(1, Math.min(MAX_VOICES, o.voices | 0));
    const notes = events
      .filter(n => n.dur * 1000 >= o.minNoteMs && n.amp >= o.minAmplitude)
      .map(n => ({ start: Math.round(n.start * 1000), end: Math.round((n.start + n.dur) * 1000), midi: n.midi, amp: n.amp }));
    const cuts = [...new Set(notes.flatMap(n => [n.start, n.end]))].sort((a, b) => a - b);

    // Melody, bass, then the loudest others, in each piece of the timeline
    const pieces = [];
    for (let i = 0; i + 1 < cuts.length; i++) {
      const at = cuts[i];
      const sounding = notes.filter(n => n.start <= at && at < n.end);
      const loudest = Math.max(0, ...sounding.map(n => n.amp));
      const low = sounding.filter(n => n.amp >= o.relAmplitude * loudest).sort((a, b) => a.midi - b.midi);
      const pick = low.length ? [low[low.length - 1]] : [];
      if (voices > 1 && low.length > 1) pick.push(low[0]);
      pick.push(...low.slice(1, -1).sort((a, b) => b.amp - a.amp).slice(0, voices - pick.length));
      const chord = [...new Set(pick.map(n => buzzerHz(n.midi, o)))].sort((a, b) => a - b);
      pieces.push([cuts[i + 1] - at, chord]);
    }

    // Merge equal neighbours, absorb short pieces into the one before
    const same = (a, b) => a.length === b.length && a.every((v, i) => v === b[i]);
    const merged = [];
    for (const [ms, chord] of pieces) {
      const last = merged[merged.length - 1];
      if (last && (ms < o.minStepMs || same(last[1], chord))) last[0] += ms;
      else merged.push([ms, chord]);
    }
    // A short piece first may have been followed by its equal: merge again
    const steps = [];
    for (const step of merged) {
      const last = steps[steps.length - 1];
      if (last && same(last[1], step[1])) last[0] += step[0];
      else steps.push(step);
    }
    while (steps.length && !steps[0][1].length) steps.shift();
    while (steps.length && !steps[steps.length - 1][1].length) steps.pop();
    return limitSteps(steps, o);
  }

  /**
   * What the robot plays for `steps`, as single notes [[hz, ms]] (0 Hz = rest): a chord cycles
   * through its notes low to high every `arpMs`, starting again at each step.
   */
  function arpeggiate(steps, arpMs) {
    const out = [];
    for (const [ms, chord] of steps) {
      if (chord.length <= 1) {
        out.push([chord[0] || 0, ms]);
        continue;
      }
      for (let t = 0, i = 0; t < ms; t += arpMs, i++) out.push([chord[i % chord.length], Math.min(arpMs, ms - t)]);
    }
    return out;
  }

  const api = {
    DEFAULTS, MAX_VOICES, ARP_MS, yin, hzToMidi, midiToHz, noteName, medianFilter, buzzerHz,
    melodyFromSamples, chordsFromNotes, arpeggiate,
  };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else root.Pitch = api;
})(this);
